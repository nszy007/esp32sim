//! ESP32-S3 firmware inspection, flash-image reconstruction and the firmware slot library.
//! Ported from the Android app's Esp32BinaryParser / Esp32FlashImageBuilder.

use std::fs;
use std::path::PathBuf;
use std::sync::Arc;

use md5::Md5;
use sha2::{Digest, Sha256};

pub const FACTORY_FLASH: &[u8] = include_bytes!("../assets/factory_flash.bin");
pub const FACTORY_ID: &str = "builtin_factory";
pub const APP_OFFSET: usize = 0x10000;
pub const PART_TABLE_OFFSET: usize = 0x8000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ImageKind {
    MergedFlash,
    SingleAppEsp32S3,
    WrongChip,
    RawOrUnknown,
}

impl ImageKind {
    pub fn label(self) -> &'static str {
        match self {
            ImageKind::MergedFlash => "完整合并 Flash 镜像",
            ImageKind::SingleAppEsp32S3 => "ESP32-S3 单应用分区镜像",
            ImageKind::WrongChip => "非 ESP32-S3 芯片镜像",
            ImageKind::RawOrUnknown => "原始/未知二进制镜像",
        }
    }
}

#[derive(Clone, Debug)]
pub struct BinaryMeta {
    pub kind: ImageKind,
    pub is_valid: bool,
    pub is_merged: bool,
    pub recommended_offset: &'static str,
    pub chip_name: String,
    pub spi_mode: &'static str,
    pub spi_speed: &'static str,
    pub flash_size: &'static str,
    pub segment_count: usize,
    pub entry_hex: String,
    pub project_name: String,
    pub sdk_build_name: String,
    pub sha256_short: String,
    pub size_bytes: usize,
    pub capabilities: Vec<String>,
}

#[derive(Clone)]
pub struct FirmwareSlot {
    pub id: String,
    pub display_name: String,
    pub file_name: String,
    pub description: String,
    pub is_built_in: bool,
    /// Loaded for this run only from `--bin <path>`: shown in the library but never persisted
    /// and not deletable.
    pub runtime_only: bool,
    pub offset_hex: String,
    pub source_bytes: Vec<u8>,
    pub flash: Arc<Vec<u8>>,
    pub meta: BinaryMeta,
    pub file_size_bytes: usize,
}

fn read_u16(b: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}

fn read_u32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

fn read_cstring(b: &[u8], off: usize, max_len: usize) -> String {
    let end = (off + max_len).min(b.len());
    let mut s = String::new();
    for &c in &b[off.min(b.len())..end] {
        if c == 0 {
            break;
        }
        if (32..127).contains(&c) {
            s.push(c as char);
        }
    }
    s.trim().to_string()
}

pub fn sha256_short(b: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(b);
    let d = h.finalize();
    let mut out = String::new();
    for byte in d.iter().take(8) {
        out.push_str(&format!("{byte:02x}"));
    }
    out
}

pub fn classify_image(b: &[u8]) -> ImageKind {
    if b.len() < 48 || b[0] != 0xE9 {
        return ImageKind::RawOrUnknown;
    }
    let chip_id = read_u16(b, 12);
    if chip_id != 0x0009 {
        return ImageKind::WrongChip;
    }
    if b.len() >= 0x24 && read_u32(b, 0x20) == 0xABCD5432 {
        return ImageKind::SingleAppEsp32S3;
    }
    // Merged image: valid partition table at 0x8000 or 0x10000 pointing at an S3 app
    for table_off in [0x8000usize, 0x10000usize] {
        if table_off + 32 > b.len() {
            continue;
        }
        let mut pos = table_off;
        let limit = (table_off + 0xC00).min(b.len().saturating_sub(32));
        while pos <= limit {
            if b[pos] != 0xAA || b[pos + 1] != 0x50 {
                break;
            }
            let part_type = b[pos + 2];
            let part_off = read_u32(b, pos + 4) as usize;
            if part_type == 0x00
                && part_off > table_off
                && (part_off & 0xFFFF) == 0
                && part_off + 0x24 <= b.len()
                && b[part_off] == 0xE9
                && read_u16(b, part_off + 12) == 0x0009
            {
                return ImageKind::MergedFlash;
            }
            pos += 32;
        }
    }
    for cand in [0x10000usize, 0x20000usize] {
        if b.len() >= cand + 0x24 && b[cand] == 0xE9 && read_u16(b, cand + 12) == 0x0009 {
            return ImageKind::MergedFlash;
        }
    }
    ImageKind::SingleAppEsp32S3
}

fn scan_app_desc(b: &[u8], preferred_start: usize) -> Option<(String, String, String, String)> {
    // returns (version, project_name, compile_dt, idf_version)
    let limit = b.len().min(2 * 1024 * 1024).saturating_sub(160);
    if limit == 0 {
        return None;
    }
    let scan = |start: usize, end: usize| -> Option<(String, String, String, String)> {
        let mut i = start - (start % 4);
        while i + 4 <= end {
            if b[i] == 0x32 && b[i + 1] == 0x54 && b[i + 2] == 0xCD && b[i + 3] == 0xAB {
                let version = read_cstring(b, i + 16, 32);
                let project = read_cstring(b, i + 48, 32);
                let time = read_cstring(b, i + 80, 16);
                let date = read_cstring(b, i + 96, 16);
                let idf = read_cstring(b, i + 112, 32);
                return Some((version, project, format!("{date} {time}").trim().to_string(), idf));
            }
            i += 4;
        }
        None
    };
    if preferred_start > 0 && preferred_start < limit {
        scan(preferred_start, limit).or_else(|| scan(0, preferred_start))
    } else {
        scan(0, limit)
    }
}

fn extract_strings(b: &[u8], start: usize, max: usize) -> Vec<String> {
    let begin = start.min(b.len());
    let end = (begin + 512 * 1024).min(b.len());
    let mut out: Vec<String> = Vec::new();
    let mut cur = String::new();
    let take_limit = max.min(400 * 1024);
    for &byte in b[begin..end.min(begin + take_limit)].iter() {
        if (32..127).contains(&byte) {
            cur.push(byte as char);
        } else {
            if (5..=44).contains(&cur.len()) {
                let s = cur.trim();
                let letters = s.chars().filter(|c| c.is_ascii_alphabetic()).count();
                let same = s.chars().all(|c| c == s.chars().next().unwrap_or('\0'));
                if letters >= 3 && !same && !out.iter().any(|x| x == s) {
                    out.push(s.to_string());
                    if out.len() >= 48 {
                        break;
                    }
                }
            }
            cur.clear();
        }
    }
    out
}

pub fn parse_meta(b: &[u8], fallback_name: &str) -> BinaryMeta {
    let kind = classify_image(b);
    let sha256_short = sha256_short(b);

    // Locate app image header
    let mut app_off: Option<usize> = None;
    if kind == ImageKind::MergedFlash {
        for cand in [0x10000usize, 0x20000usize] {
            if b.len() >= cand + 0x24 && b[cand] == 0xE9 && read_u16(b, cand + 12) == 0x0009 {
                app_off = Some(cand);
                break;
            }
        }
    } else if b.len() >= 24 && b[0] == 0xE9 && read_u16(b, 12) == 0x0009 {
        app_off = Some(0);
    }

    let mut chip_id = 0x0009u16;
    let mut spi_mode = "DIO";
    let mut spi_speed = "80MHz";
    let mut flash_size = "8MB";
    let mut seg_count = 0usize;
    let mut entry_hex = "0x00000000".to_string();

    if let Some(off) = app_off {
        if b.len() >= off + 24 {
            seg_count = b[off + 1] as usize;
            spi_mode = match b[off + 2] {
                0 => "QIO",
                1 => "QOUT",
                2 => "DIO",
                3 => "DOUT",
                4 => "FAST_READ",
                5 => "SLOW_READ",
                _ => "DIO",
            };
            let speed_size = b[off + 3];
            spi_speed = match speed_size & 0x0F {
                0x0 => "40MHz",
                0x1 => "26MHz",
                0x2 => "20MHz",
                0xF => "80MHz",
                _ => "80MHz",
            };
            flash_size = match (speed_size >> 4) & 0x0F {
                0x0 => "1MB",
                0x1 => "2MB",
                0x2 => "4MB",
                0x3 => "8MB",
                0x4 => "16MB",
                _ => "8MB",
            };
            entry_hex = format!("0x{:08X}", read_u32(b, off + 4));
            chip_id = read_u16(b, off + 12);
        }
    }
    let chip_name = match chip_id {
        0x0000 => "ESP32 (0x0000)".to_string(),
        0x0002 => "ESP32-S2 (0x0002)".to_string(),
        0x0005 => "ESP32-C3 (0x0005)".to_string(),
        0x0009 => "ESP32-S3 (0x0009)".to_string(),
        0x000C => "ESP32-C2 (0x000C)".to_string(),
        0x000D => "ESP32-C6 (0x000D)".to_string(),
        0x0010 => "ESP32-H2 (0x0010)".to_string(),
        other => format!("ESP32-S3 (0x{other:04X})"),
    };

    let desc = scan_app_desc(b, app_off.unwrap_or(0));
    let clean_name = fallback_name
        .rsplit('/')
        .next()
        .unwrap_or(fallback_name)
        .trim_end_matches(".bin")
        .trim_end_matches(".BIN")
        .trim()
        .to_string();
    let clean_name = if clean_name.is_empty() { "Custom_Firmware".to_string() } else { clean_name };
    let raw_desc_name = desc.as_ref().map(|d| d.1.clone()).unwrap_or_default();
    let generic = ["arduino-lib-builder", "esp-idf", "app", "firmware", "bootloader", "main", "sketch", "project"];
    let is_generic = raw_desc_name.is_empty() || generic.contains(&raw_desc_name.to_lowercase().as_str());
    let project_name = if is_generic { clean_name.chars().take(30).collect() } else { raw_desc_name.chars().take(30).collect() };
    let sdk_build_name = if !raw_desc_name.is_empty() { raw_desc_name } else { "ESP32-S3 Raw".to_string() };

    // Capabilities
    let strings = extract_strings(b, app_off.unwrap_or(0), 400 * 1024);
    let joined = format!("{} {} {fallback_name}", strings.join(" "), project_name).to_lowercase();
    let mut caps: Vec<&'static str> = Vec::new();
    let has = |kw: &[&str]| kw.iter().any(|k| joined.contains(k));
    if has(&["st7789", "m5", "tft", "display"]) {
        caps.push("ST7789V2 TFT");
    }
    if has(&["wifi", "http", "ssid", "net"]) {
        caps.push("Wi-Fi / TCP");
    }
    if has(&["es8311", "audio", "speaker", "i2s"]) {
        caps.push("ES8311 Audio");
    }
    if has(&["ble", "bluetooth"]) {
        caps.push("BLE 5.0");
    }
    if has(&["infrared", "tv-b", "ir "]) {
        caps.push("IR Emitter");
    }
    if has(&["sd", "spiffs", "littlefs"]) {
        caps.push("SD / Flash FS");
    }
    if has(&["micropython", "hydra"]) {
        caps.push("MicroPython");
    }
    let capabilities = if caps.is_empty() {
        vec![format!("ESP32-S3 Binary ({}KB)", (b.len() / 1024).max(1))]
    } else {
        caps.into_iter().map(str::to_string).collect()
    };

    let (is_valid, is_merged, recommended_offset) = match kind {
        ImageKind::MergedFlash => (true, true, "0x0000"),
        ImageKind::SingleAppEsp32S3 => (true, false, "0x10000"),
        ImageKind::WrongChip => (false, false, "0x10000"),
        ImageKind::RawOrUnknown => (false, false, "0x10000"),
    };
    let _ = desc;

    BinaryMeta {
        kind,
        is_valid,
        is_merged,
        recommended_offset,
        chip_name,
        spi_mode,
        spi_speed,
        flash_size,
        segment_count: seg_count,
        entry_hex,
        project_name,
        sdk_build_name,
        sha256_short,
        size_bytes: b.len(),
        capabilities,
    }
}

// ---------------------------------------------------------------------------------------------
// Flash image reconstruction for single-app ESP32-S3 .bin files (Arduino / PlatformIO builds)
// ---------------------------------------------------------------------------------------------

fn build_partition_table() -> Vec<u8> {
    // nvs, otadata, app0 (dynamic so 2.5MB+ apps fit), spiffs, coredump  — total = 8 MB
    let total: u32 = 8 * 1024 * 1024;
    let app0_size: u32 = 0x330000;
    let after_app0 = 0x10000u32 + app0_size;
    let coredump_size: u32 = 0x10000;
    let spiffs_size = total - after_app0 - coredump_size;
    let parts: [(&str, u8, u8, u32, u32); 5] = [
        ("nvs", 0x01, 0x02, 0x9000, 0x5000),
        ("otadata", 0x01, 0x00, 0xE000, 0x2000),
        ("app0", 0x00, 0x10, 0x10000, app0_size),
        ("spiffs", 0x01, 0x82, after_app0, spiffs_size),
        ("coredump", 0x01, 0x03, total - coredump_size, coredump_size),
    ];
    let mut entries = Vec::with_capacity(parts.len() * 32);
    for (label, ptype, subtype, offset, size) in parts {
        entries.push(0xAA);
        entries.push(0x50);
        entries.push(ptype);
        entries.push(subtype);
        entries.extend_from_slice(&offset.to_le_bytes());
        entries.extend_from_slice(&size.to_le_bytes());
        let raw = label.as_bytes();
        let copy = raw.len().min(15);
        entries.extend_from_slice(&raw[..copy]);
        entries.resize(entries.len() + (16 - copy), 0);
        entries.extend_from_slice(&0u32.to_le_bytes()); // flags
    }
    let mut table = vec![0xFFu8; 0x1000];
    table[..entries.len()].copy_from_slice(&entries);
    let md5_off = entries.len();
    table[md5_off] = 0xEB;
    table[md5_off + 1] = 0xEB;
    let mut h = Md5::new();
    h.update(&entries);
    let digest = h.finalize();
    table[md5_off + 16..md5_off + 32].copy_from_slice(&digest);
    table
}

fn patch_bootloader(raw: &[u8], spi_mode: u8, spi_speed_size: u8) -> Vec<u8> {
    let mut copy = raw.to_vec();
    if copy.len() < 24 || copy[0] != 0xE9 {
        return copy;
    }
    copy[2] = spi_mode;
    copy[3] = spi_speed_size;
    let hash_appended = copy[23] == 1;
    if hash_appended {
        let seg_count = copy[1] as usize;
        let mut pos = 24usize;
        let mut valid = true;
        for _ in 0..seg_count {
            if pos + 8 > copy.len() {
                valid = false;
                break;
            }
            let seg_len = read_u32(&copy, pos + 4) as usize;
            let next = pos + 8 + seg_len;
            if next > copy.len() {
                valid = false;
                break;
            }
            pos = next;
        }
        if valid {
            let sha_off = (pos / 16 + 1) * 16;
            if sha_off + 32 <= copy.len() {
                let mut h = Sha256::new();
                h.update(&copy[..sha_off]);
                let digest = h.finalize();
                copy[sha_off..sha_off + 32].copy_from_slice(&digest);
            }
        }
    }
    copy
}

fn reconstruct_single_app(app: &[u8]) -> (Vec<u8>, String) {
    let spi_mode = app.get(2).copied().unwrap_or(0x02);
    let spi_speed_nibble = app.get(3).copied().unwrap_or(0x0F) & 0x0F;
    let flash_size_code: u8 = 0x3; // 8 MB
    let total = 8 * 1024 * 1024usize;
    let app0_size = 0x330000usize;
    let _ = total;

    let boot = patch_bootloader(&FACTORY_FLASH[..PART_TABLE_OFFSET.min(FACTORY_FLASH.len())], spi_mode, (flash_size_code << 4) | spi_speed_nibble);
    let table = build_partition_table();
    let end = APP_OFFSET + app.len();
    let aligned_len = ((end + 0xFFFF) / 0x10000) * 0x10000;
    let mut merged = vec![0xFFu8; aligned_len];
    let boot_n = boot.len().min(PART_TABLE_OFFSET).min(merged.len());
    merged[..boot_n].copy_from_slice(&boot[..boot_n]);
    let t_n = table.len().min(merged.len() - PART_TABLE_OFFSET);
    merged[PART_TABLE_OFFSET..PART_TABLE_OFFSET + t_n].copy_from_slice(&table[..t_n]);
    merged[APP_OFFSET..APP_OFFSET + app.len()].copy_from_slice(app);
    let summary = format!(
        "自动合成 8MB Flash: boot@0x0 + ptable@0x8000 + app0({:.2}MB)@0x10000",
        app0_size as f64 / (1024.0 * 1024.0)
    );
    (merged, summary)
}

pub struct PreparedFlash {
    pub flash: Vec<u8>,
    pub meta: BinaryMeta,
    pub was_reconstructed: bool,
    pub summary: String,
    pub note: String,
}

pub fn prepare_flash(source: Vec<u8>, fallback_name: &str) -> PreparedFlash {
    let meta = parse_meta(&source, fallback_name);
    match meta.kind {
        ImageKind::MergedFlash => {
            let len_kb = source.len() / 1024;
            PreparedFlash {
                flash: source,
                meta,
                was_reconstructed: false,
                summary: format!("原镜像内置分区表 ({len_kb} KB)"),
                note: "检测到完整 ESP32-S3 合并烧录包，直接加载至虚拟 Flash 0x0000。".into(),
            }
        }
        ImageKind::SingleAppEsp32S3 => {
            let (merged, summary) = reconstruct_single_app(&source);
            let app_kb = source.len() / 1024;
            PreparedFlash {
                flash: merged,
                meta,
                was_reconstructed: true,
                summary,
                note: format!("已为单应用镜像 ({app_kb} KB) 自动补齐 ESP32-S3 Bootloader 与 MD5 校验分区表，可直接由 Xtensa 引擎启动。"),
            }
        }
        ImageKind::WrongChip => PreparedFlash {
            flash: source,
            meta,
            was_reconstructed: false,
            summary: "芯片不匹配 (非 ESP32-S3)".into(),
            note: "警告：该固件目标芯片不是 ESP32-S3 (0x0009)，仅支持静态解析预览。".into(),
        },
        ImageKind::RawOrUnknown => PreparedFlash {
            flash: source,
            meta,
            was_reconstructed: false,
            summary: "原始二进制镜像".into(),
            note: "未检测到标准 ESP32 镜像头 (0xE9)，已按原始镜像载入。".into(),
        },
    }
}

// ---------------------------------------------------------------------------------------------
// Slot library + persistence of user-imported .bin files
// ---------------------------------------------------------------------------------------------

impl FirmwareSlot {
    pub fn make(id: String, display_name: String, file_name: String, bytes: Vec<u8>, is_built_in: bool) -> Self {
        let file_size_bytes = bytes.len();
        let prepared = prepare_flash(bytes.clone(), &file_name);
        let offset_hex = prepared.meta.recommended_offset.to_string();
        let description = format!("{} · {}", prepared.summary, prepared.note);
        FirmwareSlot {
            id,
            display_name,
            file_name,
            description,
            is_built_in,
            runtime_only: false,
            offset_hex,
            source_bytes: bytes,
            flash: Arc::new(prepared.flash),
            meta: prepared.meta,
            file_size_bytes,
        }
    }

    pub fn factory() -> Self {
        Self::make(
            FACTORY_ID.to_string(),
            "OnlineFM 电台固件（出厂测试）".to_string(),
            "OnlineFM.bin".to_string(),
            FACTORY_FLASH.to_vec(),
            true,
        )
    }
}

/// Build an in-memory slot for `--bin <path>` without touching the persisted firmware library.
pub fn load_runtime_bin(path: &std::path::Path) -> Result<FirmwareSlot, String> {
    let bytes = fs::read(path).map_err(|e| format!("读取失败: {e}"))?;
    if bytes.is_empty() {
        return Err("文件内容为空".into());
    }
    if bytes.len() > 16 * 1024 * 1024 {
        return Err("镜像超过 16MB 虚拟 Flash 上限".into());
    }
    let file_name = path
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "firmware.bin".into());
    let stem = file_name.trim_end_matches(".bin").trim_end_matches(".BIN").to_string();
    let mut slot = FirmwareSlot::make(String::new(), stem.clone(), file_name, bytes, false);
    if !slot.meta.project_name.is_empty() {
        slot.display_name = slot.meta.project_name.clone();
    }
    slot.runtime_only = true;
    Ok(slot)
}

pub fn firmware_dir() -> Option<PathBuf> {
    let base = std::env::var_os("APPDATA").map(PathBuf::from)?;
    Some(base.join("CardputerAdvSim").join("firmware"))
}

fn index_path() -> Option<PathBuf> {
    firmware_dir().map(|d| d.join("slots.txt"))
}

fn sanitize(s: &str) -> String {
    s.replace(['\t', '\n', '\r'], " ")
}

pub fn load_user_slots() -> Vec<FirmwareSlot> {
    let Some(path) = index_path() else { return Vec::new() };
    let Ok(text) = fs::read_to_string(&path) else { return Vec::new() };
    let dir = firmware_dir().unwrap();
    let mut out = Vec::new();
    for line in text.lines() {
        let parts: Vec<&str> = line.split('\t').collect();
        if parts.len() < 4 {
            continue;
        }
        let id = parts[0].to_string();
        let display = parts[1].to_string();
        let file_name = parts[2].to_string();
        let bin_path = dir.join(format!("{id}.bin"));
        let Ok(bytes) = fs::read(&bin_path) else { continue };
        if bytes.is_empty() || bytes.len() > 16 * 1024 * 1024 {
            continue;
        }
        out.push(FirmwareSlot::make(id, display, file_name, bytes, false));
    }
    out
}

pub fn save_user_slot(slot: &FirmwareSlot) -> Result<(), String> {
    let Some(dir) = firmware_dir() else { return Err("找不到 APPDATA 目录".into()) };
    fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    fs::write(dir.join(format!("{}.bin", slot.id)), &slot.source_bytes).map_err(|e| e.to_string())?;
    let mut index = fs::read_to_string(dir.join("slots.txt")).unwrap_or_default();
    if !index.is_empty() && !index.ends_with('\n') {
        index.push('\n');
    }
    index.push_str(&format!(
        "{}\t{}\t{}\t{}\n",
        slot.id,
        sanitize(&slot.display_name),
        sanitize(&slot.file_name),
        slot.offset_hex
    ));
    fs::write(dir.join("slots.txt"), index).map_err(|e| e.to_string())?;
    Ok(())
}

pub fn delete_user_slot(slot: &FirmwareSlot) {
    let Some(dir) = firmware_dir() else { return };
    let _ = fs::remove_file(dir.join(format!("{}.bin", slot.id)));
    if let Ok(text) = fs::read_to_string(dir.join("slots.txt")) {
        let kept: Vec<&str> = text
            .lines()
            .filter(|l| !l.starts_with(&format!("{}\t", slot.id)))
            .collect();
        let mut s = kept.join("\n");
        if !s.is_empty() {
            s.push('\n');
        }
        let _ = fs::write(dir.join("slots.txt"), s);
    }
}

pub fn new_user_id() -> String {
    let ms = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0);
    format!("user_{ms}")
}
