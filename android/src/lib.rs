//! Native host ABI for running the Cardputer-Adv board in the Android app.
//!
//! The machine is the ESP32-S3 with the `cardputer-adv` board (ST7789V2 240x135 on GP-SPI,
//! TCA8418 keyboard at I2C0 0x34, ES8311 at 0x18). The host drives it directly:
//!
//! `esp32sim_a_new` -> `esp32sim_a_load` (ROM ELF, whole flash image, ...) -> `esp32sim_a_boot`
//! -> repeated `esp32sim_a_run(cycles)` with `esp32sim_a_frame` / `esp32sim_a_audio` /
//! `esp32sim_a_serial` draining what the machine produced, and `esp32sim_a_key` /
//! `esp32sim_a_g0` / `esp32sim_a_uart` feeding input. WiFi is a virtual access point named by
//! `esp32sim_a_wifi`, with the station NATed onto the host's real sockets (StdTransport).
//!
//! Every call is single-threaded: the caller owns the emulator handle and must not call from two
//! threads at once.
use std::sync::Mutex;

use esp_soc::load::LoadKind;
use esp_soc::nat::Nat;
use esp_soc::wifi::ApConfig;
use esp_soc::{SocBus, Stop};

static LOGS: Mutex<Vec<u8>> = Mutex::new(Vec::new());

fn log(s: &str) {
    if let Ok(mut l) = LOGS.lock() {
        l.extend_from_slice(s.as_bytes());
        l.push(b'\n');
        let len = l.len();
        if len > 65536 {
            l.drain(..len - 32768);
        }
    }
}

pub struct Emu {
    m: esp32s3::Machine,
    booted: bool,
    rom_loaded: bool,
    /// display change counter of the last frame handed to the host
    frame_ver: u64,
    /// audio samples (mono, at `audio_rate`) already handed to the host
    audio_sent: u64,
    audio_rate: u32,
    /// console text not yet handed to the host
    serial: Vec<u8>,
    /// last GPIO11 (keyboard interrupt) level applied to the chip
    irq_level: Option<bool>,
}

fn audio_new(frames: u64, sent: u64, held: usize) -> usize {
    frames.checked_sub(sent).unwrap_or(frames).min(held as u64) as usize
}

impl Emu {
    /// Mirror the TCA8418 KEY_INT line onto GPIO11 so the guest sees a real edge.
    fn sync_key_irq(&mut self) {
        let level = self
            .m
            .bus
            .board_ref()
            .input_levels()
            .into_iter()
            .find(|(pin, _)| *pin == esp32s3::board::cardputer_adv::PIN_TCA_INT)
            .map(|(_, level)| level);
        if let Some(level) = level {
            if self.irq_level != Some(level) {
                self.irq_level = Some(level);
                self.m.bus.gpio_set_input(esp32s3::board::cardputer_adv::PIN_TCA_INT, level);
                *self.m.bus.irq_dirty() = true;
            }
        }
    }

    fn drain_serial(&mut self) {
        self.m.drain_console();
        let mut moved = std::mem::take(&mut self.m.console.uart0);
        let usb = std::mem::take(&mut self.m.console.usb);
        if !usb.is_empty() {
            moved.extend_from_slice(&usb);
        }
        // `console.all` mirrors every stream too; drop it so it cannot grow without bound.
        self.m.console.all.clear();
        self.serial.extend_from_slice(&moved);
        let len = self.serial.len();
        if len > 1 << 20 {
            self.serial.drain(..len - (1 << 19));
        }
    }

    fn run_slice(&mut self, cycles: u32) -> u32 {
        self.m.max_cycles = self.m.bus.cycles() + cycles as u64;
        let code = loop {
            match self.m.run(u64::MAX) {
                Stop::Halted | Stop::MaxInsns => break 0,
                Stop::SwReset => {
                    let cause = self.m.bus.reset_cause();
                    log(&format!("[emu] chip reset at t={:.3}s: cause {:#x}", self.m.seconds(), cause));
                    self.m.reboot();
                }
                Stop::Unimplemented(pc, raw) => {
                    log(&format!("[emu] unimplemented instruction at {:08x} {}", pc, self.m.sym(pc)));
                    let _ = raw;
                    break 2;
                }
                Stop::Ebreak(pc) => {
                    log(&format!("[emu] ebreak at {:08x} {}", pc, self.m.sym(pc)));
                    break 3;
                }
                Stop::Breakpoint(_) => break 3,
                Stop::Exceptions(_) => break 4,
                Stop::Simcall(_) => break 5,
                Stop::Watch(..) => break 6,
                Stop::CostModel { .. } | Stop::CostModelLifecycle { .. } => break 7,
            }
        };
        self.sync_key_irq();
        code
    }
}

fn bytes<'a>(ptr: *const u8, len: usize) -> &'a [u8] {
    if len == 0 || ptr.is_null() {
        &[]
    } else {
        // SAFETY: the caller guarantees `ptr` is readable for `len` bytes for the duration of the call.
        unsafe { std::slice::from_raw_parts(ptr, len) }
    }
}

/// Create a Cardputer-Adv emulator. `flash_mb` is the SPI flash size (8 for the ESP32-S3FN8),
/// `psram_mb` 0 for the Cardputer-Adv. Returns null on failure.
#[no_mangle]
pub extern "C" fn esp32sim_a_new(flash_mb: u32, psram_mb: u32) -> *mut Emu {
    std::panic::set_hook(Box::new(|info| log(&format!("[emu] panic: {info}"))));
    let flash_mb = flash_mb.clamp(1, 32);
    let psram_mb = psram_mb.min(32);
    let mut m = esp32s3::machine([0x44, 0x1b, 0xf6, 0x75, 0xdc, 0xe0]);
    let Some(board) = esp32s3::board::make_board("cardputer-adv") else {
        log("[emu] cardputer-adv board missing");
        return std::ptr::null_mut();
    };
    m.bus.board = board;
    m.bus.attach_board_devices();
    if flash_mb != 8 {
        m.bus.set_flash_size((flash_mb as usize) << 20);
    }
    if psram_mb != 2 {
        if let Err(reason) = m.bus.set_psram_size((psram_mb as usize) << 20) {
            log(&format!("[emu] {reason}"));
            return std::ptr::null_mut();
        }
    }
    m.bus.periph.lcd_cam.frame_cycles = esp32s3::periph::CPU_HZ / 10;
    m.rt.enabled = false;
    m.console.capture = true;
    if std::env::var_os("ESP32SIM_I2C_LOG").is_some() {
        m.bus.periph.i2c[0].log = true;
        m.bus.periph.i2c[1].log = true;
    }
    if std::env::var_os("ESP32SIM_SPI_LOG").is_some() {
        m.bus.periph.spi2.log = true;
        m.bus.periph.spi3.log = true;
    }
    Box::into_raw(Box::new(Emu {
        m,
        booted: false,
        rom_loaded: false,
        frame_ver: u64::MAX,
        audio_sent: 0,
        audio_rate: 0,
        serial: Vec::new(),
        irq_level: None,
    }))
}

/// Destroy an emulator. A null pointer is ignored.
///
/// # Safety
/// `e` must be the live pointer returned by `esp32sim_a_new` and not used afterwards.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_delete(e: *mut Emu) {
    if !e.is_null() {
        // SAFETY: caller hands ownership back exactly once.
        drop(unsafe { Box::from_raw(e) });
    }
}

/// Load an image: 0 mask-ROM ELF, 1 bootloader, 2 partition table, 3 app, 4 ELF symbols,
/// 5 whole flash image, 6 script text. Returns 0, or 1 with the reason in the log.
///
/// # Safety
/// `e` must be live and exclusively borrowed; `ptr` must be readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_load(e: *mut Emu, kind: u32, ptr: *const u8, len: usize) -> u32 {
    let e = unsafe { &mut *e };
    let data = bytes(ptr, len);
    let kind = match LoadKind::try_from(kind) {
        Ok(k) => k,
        Err(reason) => {
            log(&format!("[emu] load kind {kind}: {reason}"));
            return 1;
        }
    };
    match e.m.load_input(kind, data) {
        Ok(()) => {
            if matches!(kind, LoadKind::Rom) {
                e.rom_loaded = true;
            }
            0
        }
        Err(msg) => {
            log(&format!("[emu] load: {msg}"));
            1
        }
    }
}

/// Write bytes into flash at an arbitrary offset (0x9D5C0 = app0 offset, etc.).
///
/// # Safety
/// `e` must be live and exclusively borrowed; `ptr` must be readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_load_at(e: *mut Emu, offset: u32, ptr: *const u8, len: usize) -> u32 {
    let e = unsafe { &mut *e };
    match e.m.write_flash(offset as usize, bytes(ptr, len)) {
        Ok(()) => 0,
        Err(msg) => {
            log(&format!("[emu] flash {offset:#x}: {msg}"));
            1
        }
    }
}

/// Boot from the mask ROM (0) or straight into the app at 0x10000 (1). Returns 0 on success.
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_boot(e: *mut Emu, app_direct: u32) -> u32 {
    let e = unsafe { &mut *e };
    if app_direct == 0 && !e.rom_loaded {
        log("[emu] boot: no mask ROM loaded");
    }
    e.m.web_restart = false;
    let r = if app_direct != 0 {
        e.m.boot_app(0x10000).map(|_| ())
    } else {
        e.m.boot_rom();
        Ok(())
    };
    match r {
        Ok(()) => {
            e.booted = true;
            0
        }
        Err(msg) => {
            log(&format!("[emu] boot: {msg}"));
            1
        }
    }
}

/// Run `cycles` emulated CPU cycles. Returns 0 to go on, or a stop code (2 unimplemented,
/// 3 ebreak, 4 exception limit, 5 semihosting call, 7 cost model). A chip reset keeps going.
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_run(e: *mut Emu, cycles: u32) -> u32 {
    let e = unsafe { &mut *e };
    if !e.booted {
        return 9;
    }
    e.run_slice(cycles)
}

/// Emulated cycles since power-on.
///
/// # Safety
/// `e` must be live.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_cycles(e: *mut Emu) -> u64 {
    unsafe { &*e }.m.bus.cycles()
}

/// Instructions retired by compiled blocks (0 when the JIT backend is not in use).
///
/// # Safety
/// `e` must be live.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_jit_instructions(e: *mut Emu) -> u64 {
    let e = unsafe { &*e };
    e.m.cores.iter().map(|c| c.blocks.jit_instructions).sum()
}

/// 1 when the block JIT has executable code memory and is active on any core (0: interpreter).
///
/// # Safety
/// `e` must be live.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_jit_active(e: *mut Emu) -> u32 {
    let e = unsafe { &*e };
    u32::from(e.m.cores.iter().any(|c| c.blocks.jit_active()))
}

/// Enable (1) or disable (0) the block JIT. It is on by default where the host has a backend.
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_set_jit(e: *mut Emu, on: u32) {
    let e = unsafe { &mut *e };
    for core in &mut e.m.cores {
        xtensa_lx7::Core::set_jit(core, on != 0);
    }
}

/// Deliver a key press/release: `row` and `col` are the Cardputer keymap coordinates (4 x 14).
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_key(e: *mut Emu, row: u32, col: u32, down: u32) -> u32 {
    let e = unsafe { &mut *e };
    if row >= 4 || col >= 14 {
        return 1;
    }
    let code = esp32s3::board::cardputer_adv::tca_key_code(row as u8, col as u8);
    let ok = e.m.bus.board().key_event(code, down != 0);
    e.sync_key_irq();
    if ok { 0 } else { 1 }
}

/// The Cardputer's G0 button (GPIO0, active low).
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_g0(e: *mut Emu, pressed: u32) {
    let e = unsafe { &mut *e };
    e.m.bus.gpio_set_input(0, pressed == 0);
    *e.m.bus.irq_dirty() = true;
}


/// Set the scheduler quantum (64..=4096, a multiple of 64) before boot. Larger quanta tick the
/// shared peripherals less often, which speeds up the interpreter on hosts without a JIT.
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_set_quantum(e: *mut Emu, instructions: u32) -> u32 {
    let e = unsafe { &mut *e };
    if !(64..=4096).contains(&instructions) || !instructions.is_multiple_of(64) {
        return 1;
    }
    e.m.quantum = u64::from(instructions);
    0
}

/// EX177 both-busy round batching (1 = off, bit-exact with the per-round schedule).
///
/// # Safety
/// `e` must be live and exclusively borrowed.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_set_round_batch(e: *mut Emu, rounds: u32) -> u32 {
    let e = unsafe { &mut *e };
    if rounds == 0 || rounds > 4096 {
        return 1;
    }
    e.m.bb_max = u64::from(rounds);
    0
}

/// Bytes typed into the console (USB-Serial/JTAG -> UART0).
///
/// # Safety
/// `e` must be live and exclusively borrowed; `ptr` must be readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_uart(e: *mut Emu, ptr: *const u8, len: usize) {
    let e = unsafe { &mut *e };
    e.m.bus.serial_input(bytes(ptr, len));
}

/// Copy the new 240 x 135 RGB565 frame into `out` (little-endian u16 pixels) when the display
/// changed since the last copy. Returns the display change counter, or 0 if nothing was copied.
///
/// # Safety
/// `e` must be live and exclusively borrowed; `out` must be writable for `cap` u16 values.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_frame(e: *mut Emu, out: *mut u16, cap: usize) -> u64 {
    let e = unsafe { &mut *e };
    if out.is_null() {
        return 0;
    }
    let ver = e.m.bus.board_ref().display_version();
    if ver == e.frame_ver {
        return 0;
    }
    let Some((w, h, px, _)) = e.m.bus.board_ref().display() else { return 0 };
    let n = (w as usize * h as usize).min(cap).min(px.len());
    if n == 0 {
        return 0;
    }
    // SAFETY: `out` is writable for `cap` elements and `n <= cap`; the source is a fresh Vec.
    unsafe { std::ptr::copy_nonoverlapping(px.as_ptr(), out, n) };
    e.frame_ver = ver;
    ver
}

/// Frame geometry in pixels (normally 240 x 135).
///
/// # Safety
/// `e` must be live; `w` and `h` must be writable.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_frame_size(e: *mut Emu, w: *mut u32, h: *mut u32) {
    let e = unsafe { &*e };
    let (fw, fh) = e
        .m
        .bus
        .board_ref()
        .display()
        .map(|(w, h, _, _)| (w, h))
        .unwrap_or((240, 135));
    // SAFETY: caller provides valid out pointers.
    unsafe {
        if !w.is_null() {
            *w = fw;
        }
        if !h.is_null() {
            *h = fh;
        }
    }
}

/// Copy newly produced mono i16 PCM samples (`esp32sim_a_audio_rate` Hz) into `out`.
/// Returns the number of samples copied; fill `cap` with room for at least one run slice of audio
/// (e.g. 16384 samples); anything beyond `cap` stays queued for the next call.
///
/// # Safety
/// `e` must be live and exclusively borrowed; `out` must be writable for `cap` i16 values.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_audio(e: *mut Emu, out: *mut i16, cap: usize) -> u32 {
    let e = unsafe { &mut *e };
    if out.is_null() || cap == 0 {
        return 0;
    }
    let (pcm, rate) = e.m.bus.audio();
    let frames = e.m.bus.audio_frames();
    e.audio_rate = rate;
    let new = audio_new(frames, e.audio_sent, pcm.len());
    if new == 0 {
        return 0;
    }
    let take = new.min(cap);
    let src = &pcm[pcm.len() - new..pcm.len() - new + take];
    // SAFETY: `take <= cap` and the source slice is inside `pcm`.
    unsafe { std::ptr::copy_nonoverlapping(src.as_ptr(), out, take) };
    e.audio_sent = frames.saturating_sub((new - take) as u64);
    take as u32
}

/// Sample rate of the captured I2S stream (0 until audio has been produced).
///
/// # Safety
/// `e` must be live.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_audio_rate(e: *mut Emu) -> u32 {
    let e = unsafe { &*e };
    if e.audio_rate != 0 {
        e.audio_rate
    } else {
        e.m.bus.audio().1
    }
}

/// Copy captured console text (UART0 + USB-Serial/JTAG) as UTF-8 bytes into `out`.
/// Returns the number of bytes copied; the rest stays queued.
///
/// # Safety
/// `e` must be live and exclusively borrowed; `out` must be writable for `cap` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_serial(e: *mut Emu, out: *mut u8, cap: usize) -> u32 {
    let e = unsafe { &mut *e };
    e.drain_serial();
    if out.is_null() || cap == 0 || e.serial.is_empty() {
        return 0;
    }
    let take = e.serial.len().min(cap);
    // SAFETY: `take <= cap` and the source is inside `e.serial`.
    unsafe { std::ptr::copy_nonoverlapping(e.serial.as_ptr(), out, take) };
    e.serial.drain(..take);
    take as u32
}

/// Put up the virtual access point (`spec` as `ssid=NAME,psk=PASS`, empty for the default open
/// `esp32sim` AP). `nat` != 0 relays the guest's TCP/UDP/DNS through the host's real network.
/// Returns 0 on success.
///
/// # Safety
/// `e` must be live and exclusively borrowed; `spec` must be readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_wifi(e: *mut Emu, spec: *const u8, len: usize, nat: u32) -> u32 {
    let e = unsafe { &mut *e };
    let Ok(text) = std::str::from_utf8(bytes(spec, len)) else {
        log("[emu] wifi: configuration is not UTF-8");
        return 1;
    };
    let cfg = match ApConfig::parse(text) {
        Ok(cfg) => cfg,
        Err(reason) => {
            log(&format!("[emu] wifi: {reason}"));
            return 1;
        }
    };
    let nat_log = std::env::var_os("ESP32SIM_NAT_LOG").is_some();
    let nat = if nat != 0 { Some(Nat::new(nat_log)) } else { None };
    log(&format!(
        "[emu] virtual AP '{}' ({}){}",
        cfg.ssid,
        if cfg.psk.is_some() { "WPA2-PSK" } else { "open" },
        if nat.is_some() { " + NAT to the host network" } else { "" }
    ));
    match e.m.bus.attach_wifi(cfg, nat) {
        Ok(()) => 0,
        Err(reason) => {
            log(&format!("[emu] wifi: {reason}"));
            1
        }
    }
}

/// Copy pending host-facing log lines (load/boot/wifi errors, panics) into `out`. Returns bytes.
///
/// # Safety
/// `out` must be writable for `cap` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_log_take(e: *mut Emu, out: *mut u8, cap: usize) -> u32 {
    let _ = e;
    let mut logs = match LOGS.lock() {
        Ok(l) => l,
        Err(_) => return 0,
    };
    if out.is_null() || cap == 0 || logs.is_empty() {
        return 0;
    }
    let take = logs.len().min(cap);
    // SAFETY: `take <= cap` and the source is inside the locked Vec.
    unsafe { std::ptr::copy_nonoverlapping(logs.as_ptr(), out, take) };
    logs.drain(..take);
    take as u32
}

/// Copy the board's end-of-run report (LCD/TCA/SPI counters) into `out` as UTF-8. Returns bytes.
///
/// # Safety
/// `e` must be live; `out` must be writable for `cap` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_report(e: *mut Emu, out: *mut u8, cap: usize) -> u32 {
    let e = unsafe { &*e };
    let s = e.m.bus.board_ref().report();
    let b = s.as_bytes();
    let take = b.len().min(cap);
    // SAFETY: `take <= cap`; bytes come from a live String.
    unsafe { std::ptr::copy_nonoverlapping(b.as_ptr(), out, take) };
    take as u32
}

/// Debug: programmed GPIO state bits for the host: bit0 output latch, bit1 output enable,
/// bit2 pull-up, bit3 pull-down; u32::MAX for an unknown pin.
///
/// # Safety
/// `e` must be live.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_gpio(e: *mut Emu, pin: u32) -> u32 {
    let e = unsafe { &*e };
    match e.m.bus.gpio_state(pin as u8) {
        Some(s) => (s.output as u32) | ((s.output_enable as u32) << 1) | ((s.pull_up as u32) << 2) | ((s.pull_down as u32) << 3),
        None => u32::MAX,
    }
}

/// Debug: completed I2C transactions on controller `bus` (0 or 1).
///
/// # Safety
/// `e` must be live.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_i2c_transactions(e: *mut Emu, bus: u32) -> u64 {
    let e = unsafe { &*e };
    e.m.bus.periph.i2c[(bus as usize).min(1)].transactions
}


/// Insert a microSD card in the board's SPI socket, backed by an image file on the host: sectors
/// are read from and written to `path` on demand (never loaded whole into memory). `write_through`
/// nonzero writes sectors back to the file immediately; 0 keeps writes in a copy-on-write overlay.
/// Returns 0 on success, 1 for a bad argument/UTF-8 path, 2 if the file cannot be opened, 3 if the
/// board has no SPI SD socket, 4 if the image is too small (needs at least 512 KiB).
///
/// # Safety
/// `e` must be live and exclusively borrowed; `path` must be readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_a_attach_sd_file(
    e: *mut Emu,
    path: *const u8,
    len: usize,
    write_through: u32,
) -> u32 {
    let e = unsafe { &mut *e };
    if path.is_null() || len == 0 {
        return 1;
    }
    let raw = unsafe { std::slice::from_raw_parts(path, len) };
    let Ok(path) = std::str::from_utf8(raw) else {
        return 1;
    };
    let store = if write_through != 0 {
        esp_periph::sdmmc::FileStore::write_through(path)
    } else {
        esp_periph::sdmmc::FileStore::copy_on_write(path)
    };
    let Ok(store) = store else {
        return 2;
    };
    let store: Box<dyn esp_periph::sdmmc::SdStore> = Box::new(store);
    match e.m.bus.board.attach_sd_store(store) {
        Ok(what) => {
            log(&format!("[SD] {what}"));
            0
        }
        Err(msg) => {
            log(&format!("[SD] attach failed: {msg}"));
            if msg.contains("512 KiB") || msg.contains("at least") { 4 } else { 3 }
        }
    }
}
