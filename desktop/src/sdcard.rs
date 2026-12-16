//! Virtual microSD card image in the program's directory.
//!
//! The card's contents are a plain 32 MiB FAT16 "superfloppy" image (`virtual_sdcard.img`)
//! next to `CardputerAdvSim.exe`. Sectors are served to the emulated card on demand by the
//! core's file-backed `SdStore`; the image is never loaded into RAM as a whole. Firmware reads
//! and writes go straight to this file (write-through), and fresh images are pre-formatted so
//! FAT drivers can mount them immediately.

use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

pub const IMAGE_NAME: &str = "virtual_sdcard.img";
pub const SECTOR_SIZE: u64 = 512;
pub const TOTAL_SECTORS: u64 = 65536; // 32 MiB
pub const IMAGE_BYTES: u64 = SECTOR_SIZE * TOTAL_SECTORS;
const RESERVED_SECTORS: u64 = 1;
const NUM_FATS: u64 = 2;
const SECTORS_PER_FAT: u64 = 64;
const ROOT_ENTRIES: u64 = 512;
const ROOT_DIR_OFFSET: u64 = (RESERVED_SECTORS + NUM_FATS * SECTORS_PER_FAT) * SECTOR_SIZE;

/// Directory the simulator runs from: the folder holding the executable.
pub fn run_dir() -> PathBuf {
    std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|p| p.to_path_buf()))
        .or_else(|| std::env::current_dir().ok())
        .unwrap_or_else(|| PathBuf::from("."))
}

pub fn image_path() -> PathBuf {
    run_dir().join(IMAGE_NAME)
}

#[derive(Clone, Debug)]
pub struct SdImageInfo {
    pub path: PathBuf,
    pub size_bytes: u64,
    pub root_files: Vec<String>,
}

impl SdImageInfo {
    pub fn size_mb(&self) -> u64 {
        (self.size_bytes / (1 << 20)).max(1)
    }
}

/// Byte-for-byte the same 32 MiB FAT16 superfloppy layout the Android version formats:
/// 512-byte sectors, 4 sectors/cluster, 2 FATs of 64 sectors, 512 root entries, volume label
/// `CARDPUTER  ` and filesystem type `FAT16   `.
fn fresh_fat16_header() -> Vec<u8> {
    let mut h = vec![0u8; ROOT_DIR_OFFSET as usize];
    h[0] = 0xEB;
    h[1] = 0x3C;
    h[2] = 0x90;
    h[3..11].copy_from_slice(b"MSDOS5.0");
    h[11..13].copy_from_slice(&(SECTOR_SIZE as u16).to_le_bytes());
    h[13] = 4; // sectors per cluster (2 KiB clusters)
    h[14..16].copy_from_slice(&(RESERVED_SECTORS as u16).to_le_bytes());
    h[16] = NUM_FATS as u8;
    h[17..19].copy_from_slice(&(ROOT_ENTRIES as u16).to_le_bytes());
    h[19..21].copy_from_slice(&0u16.to_le_bytes()); // TotSec16 = 0 (>= 65536 sectors)
    h[21] = 0xF8;
    h[22..24].copy_from_slice(&(SECTORS_PER_FAT as u16).to_le_bytes());
    h[24..26].copy_from_slice(&32u16.to_le_bytes()); // sectors per track
    h[26..28].copy_from_slice(&64u16.to_le_bytes()); // heads
    h[32..36].copy_from_slice(&(TOTAL_SECTORS as u32).to_le_bytes());
    h[36] = 0x80; // BIOS drive number
    h[38] = 0x29; // extended boot signature
    h[39..43].copy_from_slice(&0x4D35_4144u32.to_le_bytes()); // volume serial "M5AD"
    h[43..54].copy_from_slice(b"CARDPUTER  ");
    h[54..62].copy_from_slice(b"FAT16   ");
    h[510] = 0x55;
    h[511] = 0xAA;
    for f in 0..NUM_FATS {
        let off = ((RESERVED_SECTORS + f * SECTORS_PER_FAT) * SECTOR_SIZE) as usize;
        h[off] = 0xF8;
        h[off + 1] = 0xFF;
        h[off + 2] = 0xFF;
        h[off + 3] = 0xFF;
    }
    h
}

/// (Re)write `path` as an empty 32 MiB FAT16 card.
pub fn format_image(path: &Path) -> Result<(), String> {
    let mut file = OpenOptions::new()
        .create(true)
        .truncate(true)
        .read(true)
        .write(true)
        .open(path)
        .map_err(|e| format!("创建 {} 失败: {e}", path.display()))?;
    file.write_all(&fresh_fat16_header())
        .map_err(|e| format!("写入 FAT16 引导区失败: {e}"))?;
    file.set_len(IMAGE_BYTES)
        .map_err(|e| format!("设置镜像大小失败: {e}"))?;
    file.sync_all().map_err(|e| format!("刷新镜像失败: {e}"))?;
    Ok(())
}

/// Create the image if missing (fresh formatted 32 MiB FAT16) and check that an existing file is
/// a usable block image (multiple of 512 bytes, at least 512 KiB).
pub fn ensure_image() -> Result<PathBuf, String> {
    let path = image_path();
    if !path.exists() {
        format_image(&path)?;
    }
    let len = std::fs::metadata(&path)
        .map_err(|e| format!("读取 {} 失败: {e}", path.display()))?
        .len();
    if len < 512 * 1024 {
        return Err(format!(
            "{} 只有 {len} 字节，SD 卡镜像至少需要 512 KiB（删除该文件会自动重建 32MB FAT16 镜像）",
            path.display()
        ));
    }
    if len % SECTOR_SIZE != 0 {
        return Err(format!(
            "{} 大小 {len} 不是 512 字节扇区的整数倍",
            path.display()
        ));
    }
    Ok(path)
}

fn read_u16(b: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}

/// Short 8.3 entries of a FAT16 root directory (LFN/volume/deleted entries skipped).
pub fn parse_fat16_root(root: &[u8]) -> Vec<String> {
    let mut files = Vec::new();
    let mut pos = 0;
    while pos + 32 <= root.len() {
        let first = root[pos];
        if first == 0x00 {
            break;
        }
        let attr = root[pos + 11];
        pos += 32;
        if first == 0xE5 || (attr & 0x0F) == 0x0F || attr & 0x08 != 0 {
            continue;
        }
        let base = String::from_utf8_lossy(&root[pos - 32..pos - 32 + 8]).trim_end().to_string();
        let ext = String::from_utf8_lossy(&root[pos - 32 + 8..pos - 32 + 11]).trim_end().to_string();
        if base.is_empty() {
            continue;
        }
        let mut name = base.clone();
        if !ext.is_empty() {
            name.push('.');
            name.push_str(&ext);
        }
        if attr & 0x10 != 0 {
            name.push('/');
        }
        files.push(name);
    }
    files
}

/// Read the image's BPB and list root-directory entries (for the hardware panel).
pub fn inspect_image(path: &Path) -> Result<SdImageInfo, String> {
    let mut file = File::open(path).map_err(|e| format!("打开 {} 失败: {e}", path.display()))?;
    let size_bytes = file.metadata().map_err(|e| e.to_string())?.len();
    let mut bpb = [0u8; 512];
    file.read_exact(&mut bpb).map_err(|e| format!("读取引导扇区失败: {e}"))?;
    let bps = read_u16(&bpb, 11) as u64;
    let reserved = read_u16(&bpb, 14) as u64;
    let fats = bpb[16] as u64;
    let root_entries = read_u16(&bpb, 17) as u64;
    let spf = read_u16(&bpb, 22) as u64;
    let mut root_files = Vec::new();
    if bps == 512 && fats > 0 && root_entries > 0 && spf > 0 {
        let root_off = (reserved + fats * spf) * bps;
        let root_len = (root_entries * 32).min(1 << 20);
        let mut root = vec![0u8; root_len as usize];
        if file.seek(SeekFrom::Start(root_off)).is_ok() && file.read_exact(&mut root).is_ok() {
            root_files = parse_fat16_root(&root);
        }
    }
    Ok(SdImageInfo { path: path.to_path_buf(), size_bytes, root_files })
}

/// Inspect the configured image without creating it first (UI display only).
pub fn inspect() -> Result<SdImageInfo, String> {
    inspect_image(&image_path())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Seek;

    #[test]
    fn fresh_image_formats_and_parses() {
        let path = std::env::temp_dir().join(format!("cardputeradv-sd-{}.img", std::process::id()));
        let _ = std::fs::remove_file(&path);
        format_image(&path).unwrap();
        let info = inspect_image(&path).unwrap();
        assert_eq!(info.size_bytes, IMAGE_BYTES);
        assert!(info.root_files.is_empty());
        let mut f = File::open(&path).unwrap();
        let mut b = [0u8; 512];
        f.read_exact(&mut b).unwrap();
        assert_eq!(&b[54..62], b"FAT16   ");
        assert_eq!((b[510], b[511]), (0x55, 0xAA));
        // Write one root entry: HELLO.TXT
        let mut f = OpenOptions::new().write(true).open(&path).unwrap();
        let mut entry = [0u8; 32];
        entry[..8].copy_from_slice(b"HELLO   ");
        entry[8..11].copy_from_slice(b"TXT");
        entry[11] = 0x20;
        f.seek(SeekFrom::Start(ROOT_DIR_OFFSET)).unwrap();
        f.write_all(&entry).unwrap();
        let info = inspect_image(&path).unwrap();
        assert_eq!(info.root_files, vec!["HELLO.TXT".to_string()]);
        let _ = std::fs::remove_file(&path);
    }
}
