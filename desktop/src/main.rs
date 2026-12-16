#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

//! CardputerAdv Windows 桌面模拟器 — 原生 Rust 工作台（egui/eframe）+ esp32sim ESP32-S3 内核。
//!
//! 界面参照 Android 版 CardputerAdv 模拟器：整机外观 + 实时屏幕 + 可点击 4x14 键盘 + 顶边
//! PWR / RST / G0(BTN0) 物理按键 + 快捷方向键 + 调试台（烧录台 / 串口 UART0 / 外设总线）。

mod audio;
mod emu;
mod firmware;
mod sdcard;
mod serial_net;

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align, Align2, Color32, CursorIcon, FontFamily, FontId, Key, Layout, Margin, Rect, RichText,
    Rounding, ScrollArea, Sense, Stroke, TextureHandle, TextureOptions, Ui, Vec2,
};

use emu::{Cmd, Emu, Level, PowerState, Shared};
use firmware::FirmwareSlot;

const APP_VERSION: &str = "1.0.0";
const PHOTO_PNG: &[u8] = include_bytes!("../assets/cardputer_adv_photo.png");
const KEYBED_PNG: &[u8] = include_bytes!("../assets/cardputer_adv_keybed.png");
const ICON_PNG: &[u8] = include_bytes!("../assets/icon.png");

// ---- palette (same as the Android workbench theme) ----
const C_BG: Color32 = Color32::from_rgb(0x11, 0x13, 0x16);
const C_CHASSIS_DARK: Color32 = Color32::from_rgb(0x1C, 0x1F, 0x24);
const C_SURFACE: Color32 = Color32::from_rgb(0x25, 0x29, 0x32);
const C_BEZEL: Color32 = Color32::from_rgb(0x14, 0x16, 0x1A);
const C_ORANGE: Color32 = Color32::from_rgb(0xFF, 0x6B, 0x00);
const C_ORANGE_DARK: Color32 = Color32::from_rgb(0xC5, 0x4B, 0x00);
const C_CYAN: Color32 = Color32::from_rgb(0x00, 0xD1, 0xB2);
const C_AMBER: Color32 = Color32::from_rgb(0xFF, 0xB0, 0x20);
const C_RED: Color32 = Color32::from_rgb(0xFF, 0x4D, 0x4F);
const C_GREEN: Color32 = Color32::from_rgb(0x3D, 0xDC, 0x84);
const C_WHITE: Color32 = Color32::from_rgb(0xEC, 0xEF, 0xF4);
const C_MUTED: Color32 = Color32::from_rgb(0x9A, 0xA3, 0xB2);
const C_HAIRLINE: Color32 = Color32::from_rgb(0x38, 0x3E, 0x4A);
const C_BLACK: Color32 = Color32::from_rgb(0, 0, 0);

fn alpha(c: Color32, a: u8) -> Color32 {
    Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), a)
}

// ---- 4 x 14 Cardputer-Adv key legends ----
const KEY_ROWS: [[&str; 14]; 4] = [
    ["`", "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "-", "=", "DEL"],
    ["TAB", "q", "w", "e", "r", "t", "y", "u", "i", "o", "p", "[", "]", "\\"],
    ["Fn", "Aa", "a", "s", "d", "f", "g", "h", "j", "k", "l", ";", "'", "OK"],
    ["CTRL", "OPT", "ALT", "z", "x", "c", "v", "b", "n", "m", ",", ".", "/", "SPC"],
];

fn is_modifier(row: u8, col: u8) -> bool {
    matches!((row, col), (2, 0) | (2, 1) | (3, 0) | (3, 1) | (3, 2))
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    Flasher,
    Serial,
    Hardware,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum AudioRoute {
    Speaker,
    Headphone,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Waveform {
    Square,
    Sine,
    Triangle,
    Saw,
}

impl Waveform {
    fn short(self) -> &'static str {
        match self {
            Waveform::Square => "SQR",
            Waveform::Sine => "SIN",
            Waveform::Triangle => "TRI",
            Waveform::Saw => "SAW",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum MicSource {
    TestSignal,
    RealMic,
}

struct FlashJob {
    start: Instant,
    slot_idx: usize,
    name: String,
}

enum ScriptAct {
    VirtualDown(u8, u8),
    VirtualUp,
    HostKey(Key, bool),
}

struct ScriptStep {
    due: Instant,
    act: ScriptAct,
}

struct App {
    emu: Emu,
    audio_bus: Option<Arc<audio::AudioBus>>,
    gain_bits: Arc<AtomicU32>,
    _host_audio: Option<audio::HostAudio>,

    // textures
    photo_tex: TextureHandle,
    keybed_tex: TextureHandle,
    screen_tex: Option<TextureHandle>,
    screen_ver: u64,
    screen_rgba: Vec<u8>,

    // shared mirrors
    logs: Vec<emu::LogLine>,
    next_log_seq: u64,
    frame: Vec<u16>,
    power_state: PowerState,
    emu_sec: f64,
    speed: f32,
    last_tx_pulse: u64,
    last_rx_pulse: u64,
    tx_at: Option<Instant>,
    rx_at: Option<Instant>,
    error_msg: Option<String>,

    // layout / view state
    tab: Tab,
    drawer_open: bool,
    fullscreen: bool,
    enlarged: bool,
    started_at: Instant,

    // firmware
    slots: Vec<FirmwareSlot>,
    selected_slot: usize,
    inspected_slot: Option<usize>,
    selected_offset: &'static str,
    active_slot: Option<usize>,
    flash_job: Option<FlashJob>,
    pending_boot_wifi: Option<bool>,

    // hardware state
    powered_on: bool,
    wifi_enabled: bool,
    sd_enabled: bool,
    /// Cached `virtual_sdcard.img` info for the hardware tab (refreshed once a second).
    sd_info: Option<sdcard::SdImageInfo>,
    sd_info_at: Instant,
    backlight_pwm: i32,
    scanline: bool,
    volume: i32,
    key_click: bool,
    audio_route: AudioRoute,
    waveform: Waveform,
    mic_source: MicSource,
    g0_down: bool,

    // keyboard state
    latch_state: [bool; 5], // Fn, Shift, Ctrl, Opt, Alt (mouse latches)
    pressed: HashSet<(u8, u8)>,
    mouse_grab: Option<(u8, u8, Vec<(u8, u8)>)>,
    host_down: HashMap<Key, Vec<(u8, u8)>>,
    mods_down: [bool; 3], // shift, ctrl, alt

    // serial tab
    uart_input: String,
    /// Loopback TCP log bridge (`--serial-tcp <port>`), when enabled.
    serial_net: Option<serial_net::SerialTcpServer>,

    // misc
    toast: Option<(String, Instant)>,
    script: Vec<ScriptStep>,
    shot_path: Option<String>,
    shot_at: Option<Instant>,
    exit_at: Option<Instant>,
    frames_done: u64,
}

// =============================================================================================
// Boot / setup
// =============================================================================================

struct CliArgs {
    shot: Option<String>,
    after: f64,
    keys: Option<String>,
    duration: Option<f64>,
    tab: Option<String>,
    enlarged: bool,
    no_drawer: bool,
    size: Option<(f32, f32)>,
    /// `--bin <path>`: boot this firmware file directly (temporary slot, not persisted).
    bin: Option<String>,
    /// `--serial-tcp <port>`: broadcast the UART0 console over 127.0.0.1:<port>.
    serial_tcp: Option<u16>,
}

fn parse_args() -> CliArgs {
    let mut args = CliArgs {
        shot: None, after: 6.0, keys: None, duration: None, tab: None, enlarged: false, no_drawer: false,
        size: None, bin: None, serial_tcp: None,
    };
    let argv: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < argv.len() {
        match argv[i].as_str() {
            "--shot" if i + 1 < argv.len() => {
                args.shot = Some(argv[i + 1].clone());
                i += 2;
            }
            "--after" if i + 1 < argv.len() => {
                args.after = argv[i + 1].parse().unwrap_or(6.0);
                i += 2;
            }
            "--keys" if i + 1 < argv.len() => {
                args.keys = Some(argv[i + 1].clone());
                i += 2;
            }
            "--duration" if i + 1 < argv.len() => {
                args.duration = argv[i + 1].parse().ok();
                i += 2;
            }
            "--tab" if i + 1 < argv.len() => {
                args.tab = Some(argv[i + 1].clone());
                i += 2;
            }
            "--enlarged" => {
                args.enlarged = true;
                i += 1;
            }
            "--no-drawer" => {
                args.no_drawer = true;
                i += 1;
            }
            "--size" if i + 1 < argv.len() => {
                if let Some((w, h)) = argv[i + 1].split_once('x') {
                    if let (Ok(w), Ok(h)) = (w.parse::<f32>(), h.parse::<f32>()) {
                        args.size = Some((w, h));
                    }
                }
                i += 2;
            }
            "--bin" if i + 1 < argv.len() => {
                args.bin = Some(argv[i + 1].clone());
                i += 2;
            }
            "--serial-tcp" if i + 1 < argv.len() => {
                match argv[i + 1].parse::<u16>() {
                    Ok(port) if port > 0 => args.serial_tcp = Some(port),
                    _ => eprintln!("[args] --serial-tcp 需要 1..65535 的端口号，收到: {}", argv[i + 1]),
                }
                i += 2;
            }
            _ => i += 1,
        }
    }
    args
}

fn key_from_name(name: &str) -> Option<Key> {
    Some(match name {
        "A" => Key::A, "B" => Key::B, "C" => Key::C, "D" => Key::D, "E" => Key::E, "F" => Key::F,
        "G" => Key::G, "H" => Key::H, "I" => Key::I, "J" => Key::J, "K" => Key::K, "L" => Key::L,
        "M" => Key::M, "N" => Key::N, "O" => Key::O, "P" => Key::P, "Q" => Key::Q, "R" => Key::R,
        "S" => Key::S, "T" => Key::T, "U" => Key::U, "V" => Key::V, "W" => Key::W, "X" => Key::X,
        "Y" => Key::Y, "Z" => Key::Z,
        "0" => Key::Num0, "1" => Key::Num1, "2" => Key::Num2, "3" => Key::Num3, "4" => Key::Num4,
        "5" => Key::Num5, "6" => Key::Num6, "7" => Key::Num7, "8" => Key::Num8, "9" => Key::Num9,
        "Enter" => Key::Enter, "Space" => Key::Space, "Backspace" => Key::Backspace, "Tab" => Key::Tab,
        "Escape" => Key::Escape, "ArrowUp" => Key::ArrowUp, "ArrowDown" => Key::ArrowDown,
        "ArrowLeft" => Key::ArrowLeft, "ArrowRight" => Key::ArrowRight, "Delete" => Key::Delete,
        "Minus" => Key::Minus, "Equals" => Key::Equals, "Semicolon" => Key::Semicolon,
        "Quote" => Key::Quote, "Comma" => Key::Comma, "Period" => Key::Period, "Slash" => Key::Slash,
        "OpenBracket" => Key::OpenBracket, "CloseBracket" => Key::CloseBracket,
        "Backslash" => Key::Backslash, "Backtick" => Key::Backtick, "Plus" => Key::Plus,
        "Colon" => Key::Colon, "Questionmark" => Key::Questionmark, "Pipe" => Key::Pipe,
        _ => return None,
    })
}

fn parse_script(spec: &str, t0: Instant) -> Vec<ScriptStep> {
    let mut steps = Vec::new();
    for part in spec.split(';') {
        let p: Vec<&str> = part.trim().split(':').collect();
        if p.len() < 3 {
            continue;
        }
        let Ok(t) = p[0].parse::<f64>() else { continue };
        let due = t0 + Duration::from_secs_f64(t);
        match p[1] {
            "click" if p.len() >= 4 => {
                let (Ok(r), Ok(c)) = (p[2].parse::<u8>(), p[3].parse::<u8>()) else { continue };
                let hold = p.get(4).and_then(|s| s.parse::<u64>().ok()).unwrap_or(140);
                steps.push(ScriptStep { due, act: ScriptAct::VirtualDown(r, c) });
                steps.push(ScriptStep { due: due + Duration::from_millis(hold), act: ScriptAct::VirtualUp });
            }
            "key" if p.len() >= 3 => {
                let Some(k) = key_from_name(p[2]) else { continue };
                let hold = p.get(3).and_then(|s| s.parse::<u64>().ok()).unwrap_or(130);
                steps.push(ScriptStep { due, act: ScriptAct::HostKey(k, true) });
                steps.push(ScriptStep { due: due + Duration::from_millis(hold), act: ScriptAct::HostKey(k, false) });
            }
            _ => {}
        }
    }
    steps.sort_by_key(|s| s.due);
    steps
}

fn load_texture(ctx: &egui::Context, name: &str, bytes: &[u8], nearest: bool) -> TextureHandle {
    let img = image::load_from_memory(bytes).expect("embedded image decode").to_rgba8();
    let (w, h) = img.dimensions();
    let color = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], img.as_raw());
    ctx.load_texture(
        name,
        color,
        if nearest { TextureOptions::NEAREST } else { TextureOptions::LINEAR },
    )
}

fn install_style(ctx: &egui::Context) {
    // CJK font: Microsoft YaHei (fallback to SimHei/DengXian/SimSun) from the system.
    let candidates = [
        "C:\\Windows\\Fonts\\msyh.ttc",
        "C:\\Windows\\Fonts\\msyh.ttf",
        "C:\\Windows\\Fonts\\simhei.ttf",
        "C:\\Windows\\Fonts\\Deng.ttf",
        "C:\\Windows\\Fonts\\simsun.ttc",
    ];
    for path in candidates {
        if let Ok(bytes) = std::fs::read(path) {
            let mut fonts = egui::FontDefinitions::default();
            fonts.font_data.insert("cjk".to_owned(), egui::FontData::from_owned(bytes));
            for fam in [FontFamily::Proportional, FontFamily::Monospace] {
                fonts.families.entry(fam).or_default().push("cjk".to_owned());
            }
            ctx.set_fonts(fonts);
            break;
        }
    }

    let mut style = (*ctx.style()).clone();
    style.visuals = egui::Visuals::dark();
    style.visuals.panel_fill = C_BG;
    style.visuals.window_fill = C_CHASSIS_DARK;
    style.visuals.extreme_bg_color = C_BEZEL;
    style.visuals.faint_bg_color = C_SURFACE;
    style.visuals.widgets.noninteractive.bg_fill = C_SURFACE;
    style.visuals.widgets.inactive.bg_fill = C_SURFACE;
    style.visuals.widgets.inactive.weak_bg_fill = C_SURFACE;
    style.visuals.widgets.hovered.bg_fill = Color32::from_rgb(0x30, 0x35, 0x40);
    style.visuals.widgets.hovered.weak_bg_fill = Color32::from_rgb(0x30, 0x35, 0x40);
    style.visuals.widgets.active.bg_fill = C_ORANGE;
    style.visuals.widgets.active.weak_bg_fill = C_ORANGE;
    style.visuals.selection.bg_fill = alpha(C_ORANGE, 110);
    style.visuals.selection.stroke = Stroke::new(1.0, C_ORANGE);
    style.visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, C_WHITE);
    style.visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, C_WHITE);
    style.visuals.widgets.hovered.fg_stroke = Stroke::new(1.0, C_WHITE);
    style.spacing.item_spacing = Vec2::new(6.0, 6.0);
    style.spacing.button_padding = Vec2::new(8.0, 4.0);
    ctx.set_style(style);
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>, args: CliArgs) -> Self {
        install_style(&cc.egui_ctx);
        let photo_tex = load_texture(&cc.egui_ctx, "photo", PHOTO_PNG, false);
        let keybed_tex = load_texture(&cc.egui_ctx, "keybed", KEYBED_PNG, false);

        let audio_bus = audio::AudioBus::new();
        let gain_bits = Arc::new(AtomicU32::new(0.72f32.to_bits()));
        let host_audio = match audio::start(audio_bus.clone(), gain_bits.clone()) {
            Ok(a) => Some(a),
            Err(e) => {
                eprintln!("[audio] {e}");
                None
            }
        };

        let emu = emu::spawn(audio_bus.clone());

        let mut slots = vec![FirmwareSlot::factory()];
        slots.extend(firmware::load_user_slots());

        // Optional `--bin <path>`: an in-memory runtime slot on top of the persisted library.
        let mut startup_notes: Vec<(Level, String)> = Vec::new();
        let mut runtime_slot: Option<usize> = None;
        if let Some(path) = &args.bin {
            match firmware::load_runtime_bin(std::path::Path::new(path)) {
                Ok(slot) => {
                    startup_notes.push((Level::Info, format!("--bin {} -> {}", slot.file_name, slot.display_name)));
                    slots.push(slot);
                    runtime_slot = Some(slots.len() - 1);
                }
                Err(e) => startup_notes.push((Level::Err, format!("--bin 加载失败 ({path}): {e}"))),
            }
        }

        // Optional `--serial-tcp <port>`: line-oriented loopback TCP bridge for the serial console.
        let (serial_net, serial_note) = match args.serial_tcp {
            Some(port) => match serial_net::SerialTcpServer::start(port) {
                Ok(server) => {
                    let note = format!("串口 TCP 日志服务已监听 {}（按行输出，客户端可发送 UART 指令）", server.local_addr());
                    (Some(server), Some((Level::Info, note)))
                }
                Err(e) => (None, Some((Level::Err, format!("--serial-tcp 启动失败: {e}")))),
            },
            None => (None, None),
        };

        let t0 = Instant::now();
        let mut script = Vec::new();
        if let Some(keys) = &args.keys {
            script = parse_script(keys, t0);
        }
        let (shot_path, shot_at, exit_at) = match &args.shot {
            Some(p) => (
                Some(p.clone()),
                Some(t0 + Duration::from_secs_f64(args.after)),
                Some(t0 + Duration::from_secs_f64(args.after + 0.6)),
            ),
            None => (
                None,
                None,
                args.duration.map(|d| t0 + Duration::from_secs_f64(d)),
            ),
        };

        let mut app = App {
            emu,
            audio_bus: Some(audio_bus),
            gain_bits,
            _host_audio: host_audio,
            photo_tex,
            keybed_tex,
            screen_tex: None,
            screen_ver: 0,
            screen_rgba: vec![0u8; 240 * 135 * 4],
            logs: Vec::new(),
            next_log_seq: 0,
            frame: vec![0u16; emu::FRAME_PIXELS],
            power_state: PowerState::Off,
            emu_sec: 0.0,
            speed: 1.0,
            last_tx_pulse: 0,
            last_rx_pulse: 0,
            tx_at: None,
            rx_at: None,
            error_msg: None,
            tab: Tab::Flasher,
            drawer_open: true,
            fullscreen: false,
            enlarged: false,
            started_at: t0,
            slots,
            selected_slot: 0,
            inspected_slot: Some(0),
            selected_offset: "0x0000",
            active_slot: None,
            flash_job: None,
            pending_boot_wifi: None,
            powered_on: true,
            wifi_enabled: true,
            sd_enabled: true,
            sd_info: None,
            sd_info_at: t0 - Duration::from_secs(2),
            backlight_pwm: 230,
            scanline: true,
            volume: 72,
            key_click: true,
            audio_route: AudioRoute::Speaker,
            waveform: Waveform::Square,
            mic_source: MicSource::TestSignal,
            g0_down: false,
            latch_state: [false; 5],
            pressed: HashSet::new(),
            mouse_grab: None,
            host_down: HashMap::new(),
            mods_down: [false; 3],
            uart_input: String::new(),
            serial_net,
            toast: None,
            script,
            shot_path,
            shot_at,
            exit_at,
            frames_done: 0,
        };
        app.selected_offset = app.slots[0].offset_hex.clone().leak();
        match args.tab.as_deref() {
            Some("serial") => app.tab = Tab::Serial,
            Some("hardware") => app.tab = Tab::Hardware,
            Some("flasher") => app.tab = Tab::Flasher,
            _ => {}
        }
        app.enlarged = args.enlarged;
        if args.no_drawer {
            app.drawer_open = false;
        }
        app.update_gain();
        // Surface CLI / runtime-slot notices in the serial log (and to TCP listeners).
        let mut first_error: Option<String> = None;
        for (level, text) in startup_notes.into_iter().chain(serial_note) {
            if level == Level::Err && first_error.is_none() {
                first_error = Some(text.clone());
            }
            app.push_local_log(level, text);
        }
        // Boot `--bin` when given, otherwise the built-in factory firmware (like the Android app).
        app.flash_and_run(runtime_slot.unwrap_or(0));
        if let Some(msg) = first_error {
            app.toast(msg);
        }
        app
    }

    fn raw_gain(&self) -> f32 {
        let route_scale = if self.audio_route == AudioRoute::Headphone { 0.85 } else { 1.0 };
        (self.volume as f32 / 100.0) * 0.92 * route_scale
    }

    fn update_gain(&self) {
        self.gain_bits.store(self.raw_gain().to_bits(), Ordering::Relaxed);
    }

    fn toast(&mut self, msg: impl Into<String>) {
        self.toast = Some((msg.into(), Instant::now() + Duration::from_secs(3)));
    }

    fn push_local_log(&mut self, level: Level, text: impl Into<String>) {
        let text = text.into();
        if let Some(net) = &self.serial_net {
            net.publish(&text);
        }
        self.logs.push(emu::LogLine { level, text });
        if self.logs.len() > 3000 {
            self.logs.drain(..500);
        }
    }

    /// Inject lines received from TCP serial clients into UART0 (same path as the send box).
    fn pump_serial_net(&mut self) {
        loop {
            let line = self.serial_net.as_ref().and_then(|n| n.try_recv_input());
            match line {
                Some(line) => self.send_uart_command(&line),
                None => break,
            }
        }
    }

    fn selected(&self) -> &FirmwareSlot {
        &self.slots[self.selected_slot.min(self.slots.len() - 1)]
    }

    // ---------------------------------------------------------------------------------------
    // Actions
    // ---------------------------------------------------------------------------------------

    fn flash_and_run(&mut self, idx: usize) {
        if idx >= self.slots.len() {
            return;
        }
        self.selected_slot = idx;
        self.inspected_slot = Some(idx);
        let offset = self.slots[idx].offset_hex.clone();
        self.selected_offset = leak_offset(&offset);
        let name = self.slots[idx].display_name.clone();
        let file = self.slots[idx].file_name.clone();
        let size_kb = (self.slots[idx].file_size_bytes / 1024).max(1);
        let wifi = self.wifi_enabled;
        self.powered_on = true;
        self.release_all_keys();
        self.flash_job = Some(FlashJob { start: Instant::now(), slot_idx: idx, name: name.clone() });
        self.push_local_log(
            Level::Boot,
            format!("esptool.py --chip esp32s3 --baud 115200 write_flash 0x0000 {file}"),
        );
        self.push_local_log(
            Level::Info,
            format!("正在烧录 {name} · 0x0000 · {size_kb} KB (Wi-Fi NAT {})", if wifi { "ON" } else { "OFF" }),
        );
    }

    fn boot_slot_now(&mut self, idx: usize) {
        if idx >= self.slots.len() {
            return;
        }
        let slot = &self.slots[idx];
        self.active_slot = Some(idx);
        self.emu.send(Cmd::Boot {
            flash: slot.flash.clone(),
            label: slot.display_name.clone(),
            wifi: self.wifi_enabled,
            sd: self.sd_enabled,
        });
    }

    fn reboot_active(&mut self) {
        self.release_all_keys();
        if self.flash_job.is_none() && self.slots.is_empty() {
            return;
        }
        let idx = self.active_slot.unwrap_or(self.selected_slot);
        self.powered_on = true;
        self.flash_job = Some(FlashJob {
            start: Instant::now(),
            slot_idx: idx,
            name: self.slots[idx].display_name.clone(),
        });
        self.push_local_log(Level::Boot, "PWR / RST -> 重新烧录并启动当前固件");
    }

    fn power_off(&mut self) {
        self.release_all_keys();
        self.flash_job = None;
        self.powered_on = false;
        self.emu.send(Cmd::Stop);
        self.push_local_log(Level::Warn, "PWR SWITCH -> OFF (ESP32-S3 Deep Halt)");
    }

    fn toggle_power(&mut self) {
        if self.powered_on {
            self.power_off();
        } else {
            self.powered_on = true;
            self.reboot_active();
        }
    }

    fn hardware_reset(&mut self) {
        if !self.powered_on {
            return;
        }
        self.release_all_keys();
        self.emu.send(Cmd::Reset);
    }

    fn import_bin(&mut self) {
        let picked = rfd::FileDialog::new()
            .set_title("选择 ESP32-S3 固件 .bin")
            .add_filter("ESP32 固件 (*.bin)", &["bin"])
            .add_filter("所有文件", &["*"])
            .pick_file();
        let Some(path) = picked else { return };
        let file_name = path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "firmware.bin".into());
        let bytes = match std::fs::read(&path) {
            Ok(b) => b,
            Err(e) => {
                self.toast(format!("读取失败: {e}"));
                return;
            }
        };
        if bytes.is_empty() {
            self.toast("文件内容为空");
            return;
        }
        if bytes.len() > 16 * 1024 * 1024 {
            self.toast("镜像超过 16MB 虚拟 Flash 上限");
            return;
        }
        let stem = file_name.trim_end_matches(".bin").trim_end_matches(".BIN").to_string();
        let id = firmware::new_user_id();
        let slot = FirmwareSlot::make(id, stem.clone(), file_name.clone(), bytes.clone(), false);
        let display = if slot.meta.project_name.is_empty() { stem } else { slot.meta.project_name.clone() };
        let mut slot = slot;
        slot.display_name = display;
        if let Err(e) = firmware::save_user_slot(&slot) {
            self.toast(format!("保存固件失败: {e}"));
        }
        self.push_local_log(
            Level::Info,
            format!("Imported {file_name} ({}B) | chip={} offset={}", bytes.len(), slot.meta.chip_name, slot.meta.recommended_offset),
        );
        self.slots.push(slot);
        let idx = self.slots.len() - 1;
        self.flash_and_run(idx);
    }

    fn delete_slot(&mut self, idx: usize) {
        if idx == 0 || idx >= self.slots.len() || self.slots[idx].is_built_in || self.slots[idx].runtime_only {
            return;
        }
        let slot = self.slots.remove(idx);
        firmware::delete_user_slot(&slot);
        self.toast(format!("已删除 {}", slot.file_name));
        if self.selected_slot >= self.slots.len() {
            self.selected_slot = 0;
        }
        if let Some(insp) = self.inspected_slot {
            if insp == idx {
                self.inspected_slot = Some(self.selected_slot);
            } else if insp > idx {
                self.inspected_slot = Some(insp - 1);
            }
        }
        if let Some(active) = self.active_slot {
            if active == idx {
                self.active_slot = None;
                self.power_off();
            } else if active > idx {
                self.active_slot = Some(active - 1);
            }
        }
    }

    fn send_uart_command(&mut self, cmd: &str) {
        if !self.powered_on {
            return;
        }
        let cmd = cmd.trim();
        if cmd.is_empty() {
            return;
        }
        self.push_local_log(Level::Tx, format!("> {cmd}"));
        let mut bytes = cmd.as_bytes().to_vec();
        bytes.extend_from_slice(b"\r\n");
        self.emu.send(Cmd::Uart(bytes));
    }

    // ---------------------------------------------------------------------------------------
    // Keyboard / pointer input
    // ---------------------------------------------------------------------------------------

    fn click_sound(&self) {
        if self.key_click {
            if let Some(bus) = &self.audio_bus {
                audio::push_key_click(bus, self.raw_gain().max(0.05));
            }
        }
    }

    fn virtual_press(&mut self, row: u8, col: u8) {
        if !self.powered_on || row >= 4 || col >= 14 {
            return;
        }
        self.click_sound();
        if is_modifier(row, col) {
            let slot = match (row, col) {
                (2, 0) => 0,
                (2, 1) => 1,
                (3, 0) => 2,
                (3, 1) => 3,
                (3, 2) => 4,
                _ => return,
            };
            self.latch_state[slot] = !self.latch_state[slot];
            return;
        }
        let latched = self.latch_state;
        let mod_coords: [(u8, u8); 5] = [(2, 0), (2, 1), (3, 0), (3, 1), (3, 2)];
        let mut mods = Vec::new();
        for i in 0..5 {
            if latched[i] {
                let (r, c) = mod_coords[i];
                mods.push((r, c));
                self.emu.send(Cmd::Key { row: r, col: c, down: true });
                self.pressed.insert((r, c));
            }
        }
        self.emu.send(Cmd::Key { row, col, down: true });
        self.pressed.insert((row, col));
        if !self.mouse_grab.is_some() {
            self.mouse_grab = Some((row, col, mods));
        }
    }

    fn virtual_release(&mut self) {
        let Some((row, col, mods)) = self.mouse_grab.take() else { return };
        self.emu.send(Cmd::Key { row, col, down: false });
        self.pressed.remove(&(row, col));
        for &(r, c) in mods.iter().rev() {
            self.emu.send(Cmd::Key { row: r, col: c, down: false });
            self.pressed.remove(&(r, c));
        }
        if !mods.is_empty() {
            self.latch_state = [false; 5];
        }
    }

    fn release_all_keys(&mut self) {
        self.virtual_release();
        for key in self.host_down.keys().cloned().collect::<Vec<_>>() {
            self.host_key(key, false);
        }
        self.pressed.clear();
    }

    /// Map a host PC key to the Cardputer key matrix. `with_fn` keys are pressed as Fn+target.
    /// Native events are mapped by physical key first (the guest firmware applies its own Shift
    /// layer), so a logical `+` on Shift+= arrives as physical `Equals` + the Aa modifier. The
    /// shifted symbol variants (`Plus`, `Colon`, `Questionmark`, `Pipe`) are kept as fallbacks
    /// for hosts without physical keys (or the numpad `+`), synthesizing the Aa shift there.
    fn host_key_map(key: Key) -> Option<(Vec<(u8, u8)>, bool)> {
        let single = |r: u8, c: u8| Some((vec![(r, c)], false));
        let fn_combo = |r: u8, c: u8| Some((vec![(2, 0), (r, c)], true));
        let shifted = |r: u8, c: u8| Some((vec![(2, 1), (r, c)], true));
        match key {
            Key::Backtick => single(0, 0),
            Key::Num1 => single(0, 1), Key::Num2 => single(0, 2), Key::Num3 => single(0, 3),
            Key::Num4 => single(0, 4), Key::Num5 => single(0, 5), Key::Num6 => single(0, 6),
            Key::Num7 => single(0, 7), Key::Num8 => single(0, 8), Key::Num9 => single(0, 9),
            Key::Num0 => single(0, 10), Key::Minus => single(0, 11), Key::Equals => single(0, 12),
            Key::Backspace => single(0, 13),
            Key::Tab => single(1, 0), Key::Q => single(1, 1), Key::W => single(1, 2), Key::E => single(1, 3),
            Key::R => single(1, 4), Key::T => single(1, 5), Key::Y => single(1, 6), Key::U => single(1, 7),
            Key::I => single(1, 8), Key::O => single(1, 9), Key::P => single(1, 10),
            Key::OpenBracket => single(1, 11), Key::CloseBracket => single(1, 12), Key::Backslash => single(1, 13),
            Key::A => single(2, 2), Key::S => single(2, 3), Key::D => single(2, 4), Key::F => single(2, 5),
            Key::G => single(2, 6), Key::H => single(2, 7), Key::J => single(2, 8), Key::K => single(2, 9),
            Key::L => single(2, 10), Key::Semicolon => single(2, 11), Key::Quote => single(2, 12),
            Key::Enter => single(2, 13),
            Key::Z => single(3, 3), Key::X => single(3, 4), Key::C => single(3, 5), Key::V => single(3, 6),
            Key::B => single(3, 7), Key::N => single(3, 8), Key::M => single(3, 9),
            Key::Comma => single(3, 10), Key::Period => single(3, 11), Key::Slash => single(3, 12),
            Key::Space => single(3, 13),
            Key::ArrowUp => fn_combo(2, 11), Key::ArrowDown => fn_combo(3, 11),
            Key::ArrowLeft => fn_combo(3, 10), Key::ArrowRight => fn_combo(3, 12),
            Key::Escape => fn_combo(0, 0), Key::Delete => fn_combo(0, 13),
            Key::F1 => fn_combo(0, 1), Key::F2 => fn_combo(0, 2), Key::F3 => fn_combo(0, 3),
            Key::F4 => fn_combo(0, 4), Key::F5 => fn_combo(0, 5), Key::F6 => fn_combo(0, 6),
            Key::F7 => fn_combo(0, 7), Key::F8 => fn_combo(0, 8), Key::F9 => fn_combo(0, 9),
            Key::F10 => fn_combo(0, 10), Key::F11 => fn_combo(0, 11), Key::F12 => fn_combo(0, 12),
            // Shifted symbols whose logical key replaces the physical key before Aa arrives.
            Key::Plus => shifted(0, 12),         // Shift+= / numpad +
            Key::Colon => shifted(2, 11),        // Shift+;
            Key::Questionmark => shifted(3, 12), // Shift+/
            Key::Pipe => shifted(1, 13),         // Shift+\
            _ => None,
        }
    }

    fn host_key(&mut self, key: Key, pressed: bool) {
        if pressed {
            if self.host_down.contains_key(&key) {
                return;
            }
            let Some((coords, _with_fn)) = Self::host_key_map(key) else { return };
            if !self.powered_on {
                return;
            }
            self.click_sound();
            for &(r, c) in &coords {
                self.emu.send(Cmd::Key { row: r, col: c, down: true });
                self.pressed.insert((r, c));
            }
            self.host_down.insert(key, coords);
        } else if let Some(coords) = self.host_down.remove(&key) {
            for &(r, c) in coords.iter().rev() {
                self.emu.send(Cmd::Key { row: r, col: c, down: false });
                self.pressed.remove(&(r, c));
            }
        }
    }

    fn handle_input(&mut self, ctx: &egui::Context) {
        // Host keyboard events (skip while typing in a text field)
        let typing = ctx.wants_keyboard_input();
        if !typing {
            let events = ctx.input(|i| i.events.clone());
            for ev in events {
                if let egui::Event::Key { key, physical_key, pressed, repeat, .. } = ev {
                    if !repeat {
                        // Prefer the physical key position: with Shift held, egui/winit report
                        // shifted logical keys (Key::Plus / Colon / Questionmark / Pipe), while
                        // the Cardputer keyboard is a fixed US matrix whose firmware produces
                        // the shifted character from the Aa (Shift) modifier + physical key.
                        self.host_key(physical_key.unwrap_or(key), pressed);
                    }
                }
            }
            // Shift / Ctrl / Alt held state -> Cardputer modifier keys
            let (shift, ctrl, alt) = ctx.input(|i| (i.modifiers.shift, i.modifiers.ctrl, i.modifiers.alt));
            let now = [shift, ctrl, alt];
            let coords = [(2u8, 1u8), (3, 0), (3, 2)];
            for i in 0..3 {
                if now[i] != self.mods_down[i] {
                    self.mods_down[i] = now[i];
                    let (r, c) = coords[i];
                    if self.powered_on {
                        self.emu.send(Cmd::Key { row: r, col: c, down: now[i] });
                        if now[i] {
                            self.pressed.insert((r, c));
                        } else {
                            self.pressed.remove(&(r, c));
                        }
                    }
                }
            }
        }

        // Scripted automation (--keys)
        if !self.script.is_empty() {
            let now = Instant::now();
            let mut due: Vec<ScriptAct> = Vec::new();
            let mut keep = Vec::new();
            for step in self.script.drain(..) {
                if step.due <= now {
                    due.push(step.act);
                } else {
                    keep.push(step);
                }
            }
            self.script = keep;
            for act in due {
                match act {
                    ScriptAct::VirtualDown(r, c) => self.virtual_press(r, c),
                    ScriptAct::VirtualUp => self.virtual_release(),
                    ScriptAct::HostKey(k, p) => self.host_key(k, p),
                }
            }
        }
    }

    // ---------------------------------------------------------------------------------------
    // Shared-state sync + timed jobs
    // ---------------------------------------------------------------------------------------

    fn sync_shared(&mut self, ctx: &egui::Context) {
        let mut new_frame = false;
        let mut new_logs: Vec<emu::LogLine> = Vec::new();
        {
            let sh: std::sync::MutexGuard<Shared> = self.emu.shared.lock().unwrap();
            self.power_state = sh.power;
            self.emu_sec = sh.emu_sec;
            self.speed = sh.speed;
            self.error_msg = sh.error.clone();
            if sh.frame_ver != self.screen_ver {
                self.screen_ver = sh.frame_ver;
                self.frame.copy_from_slice(&sh.frame);
                new_frame = true;
            }
            if sh.tx_pulse != self.last_tx_pulse {
                self.last_tx_pulse = sh.tx_pulse;
                self.tx_at = Some(Instant::now());
            }
            if sh.rx_pulse != self.last_rx_pulse {
                self.last_rx_pulse = sh.rx_pulse;
                self.rx_at = Some(Instant::now());
            }
            let base = sh.log_base;
            let len = sh.logs.len() as u64;
            if self.next_log_seq < base {
                self.next_log_seq = base;
            }
            let start = (self.next_log_seq - base) as usize;
            if start < sh.logs.len() {
                new_logs.extend(sh.logs[start..].iter().cloned());
                self.next_log_seq = base + len;
            }
        }
        if !new_logs.is_empty() {
            for line in new_logs {
                if let Some(net) = &self.serial_net {
                    net.publish(&line.text);
                }
                self.logs.push(line);
            }
            if self.logs.len() > 3000 {
                let drop = self.logs.len() - 2500;
                self.logs.drain(..drop);
            }
        }
        if new_frame {
            self.frames_done += 1;
            for (i, &p) in self.frame.iter().enumerate() {
                let r = ((p >> 11) & 0x1F) as u8;
                let g = ((p >> 5) & 0x3F) as u8;
                let b = (p & 0x1F) as u8;
                let o = i * 4;
                self.screen_rgba[o] = (r << 3) | (r >> 2);
                self.screen_rgba[o + 1] = (g << 2) | (g >> 4);
                self.screen_rgba[o + 2] = (b << 3) | (b >> 2);
                self.screen_rgba[o + 3] = 255;
            }
            let img = egui::ColorImage::from_rgba_unmultiplied([240, 135], &self.screen_rgba);
            match &mut self.screen_tex {
                Some(t) => t.set(img, TextureOptions::NEAREST),
                None => self.screen_tex = Some(ctx.load_texture("screen", img, TextureOptions::NEAREST)),
            }
        }
    }

    fn tick(&mut self, ctx: &egui::Context) {
        self.pump_serial_net();
        let now = Instant::now();
        // Flash job timeline (~0.9 s staged progress banner, then boot)
        if let Some(job) = &self.flash_job {
            let elapsed = now.duration_since(job.start).as_secs_f32();
            if elapsed >= 0.9 {
                let idx = job.slot_idx;
                let name = job.name.clone();
                self.flash_job = None;
                self.push_local_log(Level::Boot, format!("Hash of data verified · {name}"));
                self.push_local_log(Level::Boot, "Hard resetting via RTS pin...");
                self.boot_slot_now(idx);
            }
        }
        if let Some((_, until)) = &self.toast {
            if now >= *until {
                self.toast = None;
            }
        }
        if now.duration_since(self.sd_info_at) >= Duration::from_secs(1) {
            self.sd_info_at = now;
            self.sd_info = if self.sd_enabled {
                Some(sdcard::inspect().unwrap_or_else(|_| sdcard::SdImageInfo {
                    path: sdcard::image_path(),
                    size_bytes: 0,
                    root_files: Vec::new(),
                }))
            } else {
                None
            };
        }
        // scripted screenshot / auto exit
        if let Some(at) = self.shot_at {
            if now >= at {
                self.shot_at = None;
                if let Some(path) = self.shot_path.clone() {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot);
                    let _ = path;
                }
            }
        }
        if let Some(at) = self.exit_at {
            if now >= at {
                self.exit_at = None;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    // ---------------------------------------------------------------------------------------
    // Drawing helpers
    // ---------------------------------------------------------------------------------------

    fn screen_texture(&self) -> Option<&TextureHandle> {
        self.screen_tex.as_ref()
    }

    fn draw_screen(&self, painter: &egui::Painter, inner: Rect) {
        painter.rect_filled(inner, Rounding::same(2.0), Color32::from_rgb(4, 6, 8));
        let tex = self.screen_texture();
        let powered = self.powered_on;
        let bright = if powered {
            ((self.backlight_pwm as f32 / 255.0).clamp(0.18, 1.0) * 255.0) as u8
        } else {
            10
        };
        if let Some(t) = tex {
            painter.image(
                t.id(),
                inner,
                Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                Color32::from_rgb(bright, bright, bright),
            );
        }
        if powered && self.scanline {
            let step = (inner.height() / 68.0).max(2.0);
            let mut y = inner.top();
            while y < inner.bottom() {
                painter.line_segment(
                    [egui::pos2(inner.left(), y), egui::pos2(inner.right(), y)],
                    Stroke::new(1.0, Color32::from_black_alpha(30)),
                );
                y += step;
            }
        }
    }

    fn draw_key_grid(&self, painter: &egui::Painter, grid: Rect, hover_cell: Option<(u8, u8)>) {
        let cw = grid.width() / 14.0;
        let ch = grid.height() / 4.0;
        let mod_coords: [(u8, u8); 5] = [(2, 0), (2, 1), (3, 0), (3, 1), (3, 2)];
        for row in 0..4u8 {
            for col in 0..14u8 {
                let cell = Rect::from_min_size(
                    egui::pos2(grid.left() + col as f32 * cw, grid.top() + row as f32 * ch),
                    Vec2::new(cw, ch),
                );
                if let Some(mi) = mod_coords.iter().position(|&(r, c)| r == row && c == col) {
                    if self.latch_state[mi] {
                        let color = if row == 2 && col == 0 { C_ORANGE } else { C_CYAN };
                        let r = Rect::from_min_size(
                            egui::pos2(cell.center().x - cw * 0.44, cell.top() + ch * 0.05),
                            Vec2::new(cw * 0.88, ch * 0.40),
                        );
                        painter.rect_filled(r, Rounding::same(3.0), alpha(color, 72));
                        painter.rect_stroke(r, Rounding::same(3.0), Stroke::new(1.2, color));
                    }
                }
                if self.pressed.contains(&(row, col)) {
                    let r = Rect::from_min_size(
                        egui::pos2(cell.center().x - cw * 0.38, cell.top() + ch * 0.60),
                        Vec2::new(cw * 0.76, ch * 0.32),
                    );
                    painter.rect_filled(r, Rounding::same(r.height() * 0.5), alpha(C_ORANGE, 168));
                    painter.rect_stroke(
                        r,
                        Rounding::same(r.height() * 0.5),
                        Stroke::new(1.0, Color32::from_rgb(0xFF, 0xD1, 0xA6)),
                    );
                }
                if let Some((hr, hc)) = hover_cell {
                    if hr == row && hc == col && !is_modifier(row, col) {
                        painter.rect_stroke(
                            cell.shrink(1.0),
                            Rounding::same(3.0),
                            Stroke::new(1.0, alpha(C_WHITE, 60)),
                        );
                    }
                }
            }
        }
    }

    fn cell_at(grid: Rect, pos: egui::Pos2) -> Option<(u8, u8)> {
        if !grid.contains(pos) {
            return None;
        }
        let col = (((pos.x - grid.left()) / grid.width()) * 14.0).floor() as i32;
        let row = (((pos.y - grid.top()) / grid.height()) * 4.0).floor() as i32;
        Some((row.clamp(0, 3) as u8, col.clamp(0, 13) as u8))
    }

    // ---------------------------------------------------------------------------------------
    // UI: top bars
    // ---------------------------------------------------------------------------------------

    fn top_bar(&mut self, ui: &mut Ui) {
        let frame = egui::Frame::none()
            .fill(C_CHASSIS_DARK)
            .stroke(Stroke::new(1.0, C_HAIRLINE))
            .rounding(Rounding::same(12.0))
            .inner_margin(Margin::symmetric(12.0, 6.0));
        frame.show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("CARDPUTER-ADV SIM").size(13.0).strong().color(C_WHITE));
                        let badge = egui::Frame::none()
                            .fill(C_SURFACE)
                            .stroke(Stroke::new(1.0, alpha(C_ORANGE, 140)))
                            .rounding(Rounding::same(4.0))
                            .inner_margin(Margin::symmetric(5.0, 1.0));
                        badge.show(ui, |ui| {
                            ui.label(RichText::new(format!("v{APP_VERSION}")).size(10.0).monospace().color(C_ORANGE));
                        });
                    });
                    let fw_name = self
                        .active_slot
                        .and_then(|i| self.slots.get(i))
                        .map(|s| s.display_name.clone())
                        .unwrap_or_else(|| "未载入固件".to_string());
                    ui.label(RichText::new(format!("FW: {fw_name}")).size(10.5).monospace().color(C_CYAN));
                });
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button(RichText::new(if self.fullscreen { "退出全屏" } else { "全屏" }).size(11.0).monospace()).clicked() {
                        self.fullscreen = !self.fullscreen;
                        if self.fullscreen {
                            self.drawer_open = false;
                        }
                    }
                    if ui.button(RichText::new(if self.drawer_open { "收起调台" } else { "打开调台" }).size(11.0).monospace()).clicked() {
                        self.drawer_open = !self.drawer_open;
                        if self.drawer_open {
                            self.fullscreen = false;
                        }
                    }
                    // status pill
                    let (txt, col) = match self.power_state {
                        PowerState::Running => ("运行中", C_GREEN),
                        PowerState::Booting => ("启动中…", C_AMBER),
                        PowerState::Stopped => ("已停止", C_RED),
                        PowerState::Off => ("已断电", C_MUTED),
                    };
                    ui.label(RichText::new(format!("● {txt}  {:.2}×  {:02}:{:04.1}", self.speed, (self.emu_sec / 60.0).floor(), self.emu_sec % 60.0))
                        .size(10.5)
                        .monospace()
                        .color(col));
                });
            });
        });
    }

    fn edge_bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            // PWR
            let pwr_col = if self.powered_on { C_GREEN } else { C_RED };
            let pwr = egui::Frame::none()
                .fill(Color32::from_rgb(0x28, 0x2D, 0x37))
                .stroke(Stroke::new(0.8, pwr_col))
                .rounding(Rounding { nw: 6.0, ne: 6.0, sw: 0.0, se: 0.0 })
                .inner_margin(Margin::symmetric(8.0, 3.0));
            let pwr_resp = pwr.show(ui, |ui| {
                ui.horizontal(|ui| {
                    let (dot_rect, _) = ui.allocate_exact_size(Vec2::new(7.0, 7.0), Sense::hover());
                    ui.painter().circle_filled(dot_rect.center(), 3.2, pwr_col);
                    ui.label(RichText::new(if self.powered_on { "PWR" } else { "OFF" }).size(9.5).monospace().strong().color(C_WHITE));
                });
            });
            if pwr_resp.response.interact(Sense::click()).clicked() {
                self.toggle_power();
            }
            // RST
            let rst = egui::Frame::none()
                .fill(Color32::from_rgb(0x28, 0x2D, 0x37))
                .stroke(Stroke::new(0.8, C_HAIRLINE))
                .rounding(Rounding { nw: 6.0, ne: 6.0, sw: 0.0, se: 0.0 })
                .inner_margin(Margin::symmetric(9.0, 3.0));
            let rst_resp = rst.show(ui, |ui| {
                ui.label(RichText::new("RST").size(9.5).monospace().strong().color(C_AMBER));
            });
            if rst_resp.response.interact(Sense::click()).clicked() {
                self.hardware_reset();
            }
            // G0 / BTN0 (press & hold)
            let g0_col = if self.g0_down { C_ORANGE_DARK } else { C_ORANGE };
            let g0 = egui::Frame::none()
                .fill(g0_col)
                .rounding(Rounding { nw: 6.0, ne: 6.0, sw: 0.0, se: 0.0 })
                .inner_margin(Margin::symmetric(10.0, 3.0));
            let g0_resp = g0.show(ui, |ui| {
                ui.label(RichText::new("G0").size(9.5).monospace().strong().color(C_BEZEL));
            });
            let g0_id = ui.id().with("g0btn");
            let g0_rect = g0_resp.response.rect;
            let g0_int = ui.interact(g0_rect, g0_id, Sense::click_and_drag());
            if g0_int.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
            }
            let down = g0_int.is_pointer_button_down_on();
            if down != self.g0_down {
                self.g0_down = down;
                if self.powered_on {
                    self.emu.send(Cmd::G0(down));
                    self.push_local_log(Level::Info, if down { "GPIO0 (BtnG0) pressed" } else { "GPIO0 (BtnG0) released" });
                }
            }
            if g0_int.hovered() {
                g0_int.on_hover_text("BTN0 / G0 侧键（GPIO0）");
            }

            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                // view mode toggle
                let mode_label = if self.enlarged { "整机外观" } else { "放大屏幕" };
                if ui
                    .add(egui::Button::new(RichText::new(mode_label).size(9.5).monospace().color(C_WHITE))
                        .fill(Color32::from_rgb(0x23, 0x28, 0x33))
                        .stroke(Stroke::new(0.8, if self.enlarged { C_ORANGE } else { Color32::from_rgb(0x47, 0x50, 0x63) }))
                        .rounding(Rounding { nw: 6.0, ne: 6.0, sw: 0.0, se: 0.0 }))
                    .on_hover_text("切换整机外观 / 放大屏幕")
                    .clicked()
                {
                    self.enlarged = !self.enlarged;
                }
                // S3 LED
                let now = Instant::now();
                let led = if !self.powered_on {
                    Color32::from_rgb(0x34, 0x39, 0x42)
                } else if self.tx_at.map(|t| now.duration_since(t) < Duration::from_millis(120)).unwrap_or(false) {
                    C_AMBER
                } else if self.rx_at.map(|t| now.duration_since(t) < Duration::from_millis(120)).unwrap_or(false) {
                    C_CYAN
                } else if self.power_state == PowerState::Running {
                    C_GREEN
                } else {
                    Color32::from_rgb(0x34, 0x39, 0x42)
                };
                ui.label(RichText::new("S3").size(8.5).monospace().strong().color(if self.power_state == PowerState::Running { C_CYAN } else { C_MUTED }));
                let (dot_rect, _) = ui.allocate_exact_size(Vec2::new(7.0, 7.0), Sense::hover());
                ui.painter().circle_filled(dot_rect.center(), 3.0, led);
            });
        });
    }

    // ---------------------------------------------------------------------------------------
    // UI: chassis
    // ---------------------------------------------------------------------------------------

    fn chassis(&mut self, ui: &mut Ui, area: Vec2) {
        let (outer, _) = ui.allocate_exact_size(area, Sense::hover());
        let pointer = ui.ctx().input(|i| (i.pointer.primary_pressed(), i.pointer.primary_released(), i.pointer.hover_pos()));
        let (pressed_now, released_now, hover_pos) = pointer;

        if !self.enlarged {
            // Fit the photo chassis into the allotted area keeping its 866:558 aspect.
            let aspect = 866.0 / 558.0;
            let mut w = outer.width().max(1.0);
            let mut h = w / aspect;
            if h > outer.height() {
                h = outer.height().max(1.0);
                w = h * aspect;
            }
            let rect = Rect::from_center_size(outer.center(), Vec2::new(w, h));
            let painter = ui.painter_at(rect);
            painter.image(self.photo_tex.id(), rect, Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);

            // Live 240x135 ST7789V2 display inside the recessed black glass cutout
            let srect = Rect::from_min_size(
                egui::pos2(rect.left() + w * 0.2565, rect.top() + h * 0.0645),
                Vec2::new(w * 0.2930, h * 0.2700),
            );
            let inner = srect.shrink(2.0);
            let target_aspect = 240.0 / 135.0;
            let mut sw = inner.width();
            let mut sh = sw / target_aspect;
            if sh > inner.height() {
                sh = inner.height();
                sw = sh * target_aspect;
            }
            let screen_rect = Rect::from_center_size(inner.center(), Vec2::new(sw, sh));
            self.draw_screen(&painter, screen_rect);

            // BTN0 / STAMP S3A hotspot
            let btn_rect = Rect::from_min_size(
                egui::pos2(rect.left() + w * 0.790, rect.top() + h * 0.080),
                Vec2::new(w * 0.070, h * 0.175),
            );
            if self.g0_down {
                painter.rect_filled(btn_rect, Rounding::same(5.0), alpha(C_ORANGE, 107));
                painter.rect_stroke(btn_rect, Rounding::same(5.0), Stroke::new(1.5, C_ORANGE));
            }

            // 4x14 key grid overlay
            let grid = Rect::from_min_size(
                egui::pos2(rect.left() + w * 0.0285, rect.top() + h * 0.3980),
                Vec2::new(w * 0.9460, h * 0.5440),
            );
            let hover_cell = hover_pos.and_then(|p| Self::cell_at(grid, p));
            self.draw_key_grid(&painter, grid, hover_cell);

            // Pointer interactions
            if let Some(p) = hover_pos {
                if Self::cell_at(grid, p).is_some() {
                    ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
                } else if btn_rect.contains(p) || screen_rect.contains(p) {
                    ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
                }
            }
            if pressed_now {
                if let Some(pos) = hover_pos {
                    if let Some((r, c)) = Self::cell_at(grid, pos) {
                        self.virtual_press(r, c);
                    } else if btn_rect.contains(pos) {
                        self.g0_down = true;
                        if self.powered_on {
                            self.emu.send(Cmd::G0(true));
                        }
                    } else if screen_rect.contains(pos) {
                        self.enlarged = true;
                    }
                }
            }
            if released_now {
                self.virtual_release();
                if self.g0_down {
                    self.g0_down = false;
                    if self.powered_on {
                        self.emu.send(Cmd::G0(false));
                    }
                }
            }
        } else {
            // Enlarged screen + photo keybed, fitted into the allotted area.
            let pad = 8.0;
            let max_by_height = ((outer.height() - 34.0).max(120.0)) / 0.9431;
            let w = outer.width().min(max_by_height).max(120.0);
            let head_h = (w - pad * 2.0) * 135.0 / 240.0 + 24.0;
            let keybed_w = w - pad * 2.0;
            let keybed_h = keybed_w * 322.0 / 846.0;
            let total_h = pad + head_h + 10.0 + keybed_h + pad;
            let rect = Rect::from_center_size(outer.center(), Vec2::new(w, total_h));
            let painter = ui.painter_at(rect);
            // matte silver card
            painter.rect_filled(rect, Rounding::same(14.0), Color32::from_rgb(0xD2, 0xD7, 0xDE));
            painter.rect_stroke(rect, Rounding::same(14.0), Stroke::new(1.0, Color32::from_rgb(0x9E, 0xA6, 0xB2)));

            // black glass bezel for the screen
            let bezel = Rect::from_min_size(
                egui::pos2(rect.left() + pad, rect.top() + pad),
                Vec2::new(w - pad * 2.0, head_h),
            );
            painter.rect_filled(bezel, Rounding::same(9.0), Color32::from_rgb(7, 9, 13));
            painter.rect_stroke(bezel, Rounding::same(9.0), Stroke::new(1.5, Color32::from_rgb(0x2F, 0x35, 0x42)));
            let inner = bezel.shrink2(Vec2::new(8.0, 6.0));
            let aspect = 240.0 / 135.0;
            let mut sw = inner.width();
            let mut sh = sw / aspect;
            if sh > inner.height() {
                sh = inner.height();
                sw = sh * aspect;
            }
            let screen_rect = Rect::from_center_size(inner.center(), Vec2::new(sw, sh));
            self.draw_screen(&painter, screen_rect);

            // keybed photo
            let keybed = Rect::from_min_size(
                egui::pos2(rect.left() + pad, rect.top() + pad + head_h + 10.0),
                Vec2::new(keybed_w, keybed_h),
            );
            painter.image(self.keybed_tex.id(), keybed, Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
            let grid = Rect::from_min_size(
                egui::pos2(keybed.left() + keybed_w * 0.018, keybed.top() + keybed_h * 0.016),
                Vec2::new(keybed_w * 0.968, keybed_h * 0.944),
            );
            let hover_cell = hover_pos.and_then(|p| Self::cell_at(grid, p));
            self.draw_key_grid(&painter, grid, hover_cell);
            if hover_pos.map(|p| Self::cell_at(grid, p).is_some() || screen_rect.contains(p)).unwrap_or(false) {
                ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
            }
            if pressed_now {
                if let Some(pos) = hover_pos {
                    if let Some((r, c)) = Self::cell_at(grid, pos) {
                        self.virtual_press(r, c);
                    } else if screen_rect.contains(pos) {
                        self.enlarged = false;
                    }
                }
            }
            if released_now {
                self.virtual_release();
            }
        }
    }

    // ---------------------------------------------------------------------------------------
    // UI: quick strip
    // ---------------------------------------------------------------------------------------

    fn quick_strip(&mut self, ui: &mut Ui) {
        let frame = egui::Frame::none()
            .fill(C_CHASSIS_DARK)
            .stroke(Stroke::new(1.0, C_HAIRLINE))
            .rounding(Rounding::same(12.0))
            .inner_margin(Margin::symmetric(8.0, 4.0));
        frame.show(ui, |ui| {
            ui.horizontal(|ui| {
                // Quick D-pad using Fn + arrow taps
                let navs: [(&str, &str, u8, u8); 4] = [
                    ("◀", "左方向键 (Fn + ,)", 3, 10),
                    ("▲", "上方向键 (Fn + ;)", 2, 11),
                    ("▼", "下方向键 (Fn + .)", 3, 11),
                    ("▶", "右方向键 (Fn + /)", 3, 12),
                ];
                for (label, tip, r, c) in navs {
                    if ui
                        .add(egui::Button::new(RichText::new(label).size(14.0).color(C_WHITE)).fill(Color32::TRANSPARENT).min_size(Vec2::new(30.0, 30.0)))
                        .on_hover_text(tip)
                        .clicked()
                    {
                        if self.powered_on {
                            self.click_sound();
                            self.emu.send(Cmd::Tap { row: r, col: c, with_fn: true });
                        }
                    }
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let tabs = [(Tab::Hardware, "外设"), (Tab::Serial, "串口"), (Tab::Flasher, "烧录")];
                    for (tab, label) in tabs {
                        let active = self.drawer_open && self.tab == tab;
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(11.5)
                                .strong()
                                .color(if active { C_BEZEL } else { C_WHITE }),
                        )
                        .fill(if active { C_ORANGE } else { C_SURFACE })
                        .min_size(Vec2::new(58.0, 28.0));
                        if ui.add(btn).clicked() {
                            if active {
                                self.drawer_open = false;
                            } else {
                                self.tab = tab;
                                self.drawer_open = true;
                                self.fullscreen = false;
                            }
                        }
                    }
                });
            });
        });
    }

    // ---------------------------------------------------------------------------------------
    // UI: debug drawer
    // ---------------------------------------------------------------------------------------

    fn drawer(&mut self, ui: &mut Ui) {
        let frame = egui::Frame::none()
            .fill(C_CHASSIS_DARK)
            .stroke(Stroke::new(1.0, C_HAIRLINE))
            .rounding(Rounding { nw: 16.0, ne: 16.0, sw: 0.0, se: 0.0 })
            .inner_margin(Margin::symmetric(0.0, 0.0));
        frame.show(ui, |ui| {
            ui.set_width(ui.available_width());
            // Tab header
            let tab_frame = egui::Frame::none().fill(C_SURFACE).inner_margin(Margin::symmetric(6.0, 4.0));
            tab_frame.show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.columns(3, |cols| {
                    let tabs = [
                        (Tab::Flasher, "◈ 烧录台"),
                        (Tab::Serial, "▣ 串口 UART0"),
                        (Tab::Hardware, "⚙ 外设总线"),
                    ];
                    for (i, (tab, label)) in tabs.iter().enumerate() {
                        let active = self.tab == *tab;
                        let btn = egui::Button::new(
                            RichText::new(*label)
                                .size(12.0)
                                .color(if active { C_ORANGE } else { C_WHITE }),
                        )
                        .fill(if active { alpha(C_ORANGE, 26) } else { Color32::TRANSPARENT })
                        .stroke(if active { Stroke::new(1.0, alpha(C_ORANGE, 140)) } else { Stroke::NONE })
                        .min_size(Vec2::new(cols[i].available_width(), 30.0));
                        if cols[i].add(btn).clicked() {
                            self.tab = *tab;
                        }
                    }
                });
            });
            let content = ui.available_size();
            match self.tab {
                Tab::Flasher => self.flasher_tab(ui, content),
                Tab::Serial => self.serial_tab(ui, content),
                Tab::Hardware => self.hardware_tab(ui, content),
            }
        });
    }

    fn flasher_tab(&mut self, ui: &mut Ui, content: Vec2) {
        let mut action_select: Option<usize> = None;
        let mut action_flash: Option<usize> = None;
        let mut action_delete: Option<usize> = None;
        let mut action_import = false;
        let mut action_offset: Option<&'static str> = None;
        let _ = content;
        ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            egui::Frame::none().inner_margin(Margin::symmetric(12.0, 10.0)).show(ui, |ui| {
                ui.horizontal(|ui| {
                    let btn = egui::Button::new(
                        RichText::new("导入 .bin 并烧录").size(14.0).strong().color(C_BEZEL),
                    )
                    .fill(C_ORANGE)
                    .min_size(Vec2::new(ui.available_width() - 160.0, 34.0));
                    if ui.add(btn).clicked() {
                        action_import = true;
                    }
                    for off in ["0x10000", "0x0000"] {
                        let sel = self.selected_offset == off;
                        let b = egui::Button::new(
                            RichText::new(off).size(11.0).monospace().color(if sel { C_ORANGE } else { C_MUTED }),
                        )
                        .fill(if sel { alpha(C_ORANGE, 56) } else { C_SURFACE })
                        .stroke(Stroke::new(1.0, if sel { alpha(C_ORANGE, 150) } else { C_HAIRLINE }))
                        .min_size(Vec2::new(62.0, 30.0));
                        if ui.add(b).clicked() {
                            action_offset = Some(if off == "0x10000" { "0x10000" } else { "0x0000" });
                        }
                    }
                });

                if let Some(job) = &self.flash_job {
                    let elapsed = Instant::now().duration_since(job.start).as_secs_f32();
                    let progress = (elapsed / 0.9).clamp(0.0, 1.0);
                    let stage = if progress < 0.25 {
                        "正在连接 ESP32-S3 ROM Bootloader…"
                    } else if progress < 0.55 {
                        "芯片识别：ESP32-S3 · 加载 Flash Stub…"
                    } else if progress < 0.85 {
                        "写入 Flash 0x0000 …"
                    } else {
                        "校验并重启固件…"
                    };
                    ui.add_space(8.0);
                    let f = egui::Frame::none()
                        .fill(Color32::from_rgb(0x2B, 0x1C, 0x10))
                        .stroke(Stroke::new(1.0, C_ORANGE))
                        .rounding(Rounding::same(10.0))
                        .inner_margin(Margin::same(10.0));
                    f.show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.label(RichText::new(format!("ESPTOOL 烧录中 · {}", job.name)).size(12.5).strong().color(C_ORANGE));
                        ui.label(RichText::new(stage).size(11.0).color(C_WHITE));
                        ui.add(egui::ProgressBar::new(progress).desired_width(ui.available_width()).fill(C_ORANGE));
                    });
                }

                // Inspected binary metadata card
                if let Some(idx) = self.inspected_slot {
                    if let Some(slot) = self.slots.get(idx) {
                        let meta = slot.meta.clone();
                        ui.add_space(8.0);
                        let f = egui::Frame::none()
                            .fill(C_BEZEL)
                            .stroke(Stroke::new(1.0, C_HAIRLINE))
                            .rounding(Rounding::same(10.0))
                            .inner_margin(Margin::same(10.0));
                        f.show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(format!("BIN 解析 · {}", meta.project_name)).size(12.5).strong().color(C_CYAN));
                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                    let (txt, col) = if meta.kind == firmware::ImageKind::MergedFlash || meta.kind == firmware::ImageKind::SingleAppEsp32S3 {
                                        ("0xE9 VALID", C_GREEN)
                                    } else {
                                        ("RAW BIN", C_AMBER)
                                    };
                                    ui.label(RichText::new(txt).size(10.0).monospace().color(col));
                                });
                            });
                            ui.label(RichText::new(format!("芯片: {} · {} {} · Flash {}", meta.chip_name, meta.spi_mode, meta.spi_speed, meta.flash_size)).size(11.0).color(C_WHITE));
                            ui.label(RichText::new(format!("入口: {} · 段数: {} · SDK: {}", meta.entry_hex, meta.segment_count, meta.sdk_build_name)).size(11.0).color(C_MUTED));
                            ui.label(RichText::new(format!("SHA256: {} · 特征: {}", meta.sha256_short, meta.capabilities.join(", "))).size(11.0).color(C_AMBER));
                        });
                    }
                }

                ui.add_space(8.0);
                let user_count = self.slots.iter().filter(|s| !s.is_built_in && !s.runtime_only).count();
                let runtime_count = self.slots.iter().filter(|s| s.runtime_only).count();
                let hint = match (user_count, runtime_count) {
                    (0, 0) => "点击上方「导入 .bin 并烧录」刷入您的固件（内置 1 个出厂测试固件）".to_string(),
                    (u, 0) => format!("虚拟 SPI Flash 固件库（已导入 {u} 个自定义 .bin + 1 个出厂固件）"),
                    (u, r) => format!("虚拟 SPI Flash 固件库（已导入 {u} 个自定义 .bin + 1 个出厂固件 + {r} 个命令行 --bin 临时固件）"),
                };
                ui.label(RichText::new(hint).size(11.0).color(C_MUTED));
                ui.add_space(2.0);

                for idx in 0..self.slots.len() {
                    let slot = &self.slots[idx];
                    let is_selected = idx == self.selected_slot;
                    let is_running = self.powered_on && self.active_slot == Some(idx) && self.flash_job.is_none();
                    let border = if is_running { C_GREEN } else if is_selected { C_ORANGE } else { C_HAIRLINE };
                    let f = egui::Frame::none()
                        .fill(C_SURFACE)
                        .stroke(Stroke::new(1.0, border))
                        .rounding(Rounding::same(10.0))
                        .inner_margin(Margin::same(10.0));
                    let resp = f.show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.horizontal(|ui| {
                            ui.vertical(|ui| {
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(&slot.display_name).size(12.5).strong().color(C_WHITE));
                                    if is_running {
                                        ui.label(RichText::new("RUNNING").size(9.5).monospace().color(C_GREEN));
                                    } else if slot.runtime_only {
                                        ui.label(RichText::new("CLI BIN").size(9.5).monospace().color(C_AMBER));
                                    } else if !slot.is_built_in {
                                        ui.label(RichText::new("USER .BIN").size(9.5).monospace().color(C_CYAN));
                                    }
                                });
                                ui.label(
                                    RichText::new(format!(
                                        "{} · {}KB · {}",
                                        slot.file_name,
                                        (slot.file_size_bytes / 1024).max(1),
                                        slot.offset_hex
                                    ))
                                    .size(10.5)
                                    .color(C_MUTED),
                                );
                            });
                            if !slot.is_built_in && !slot.runtime_only {
                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                    if ui
                                        .add(egui::Button::new(RichText::new("删除").size(10.5).color(C_RED)).fill(Color32::TRANSPARENT))
                                        .clicked()
                                    {
                                        action_delete = Some(idx);
                                    }
                                });
                            }
                        });
                        ui.label(RichText::new(&slot.description).size(10.5).color(C_MUTED));
                        ui.horizontal(|ui| {
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                let label = if is_running { "重新烧录启动" } else { "烧录并运行" };
                                let btn = egui::Button::new(
                                    RichText::new(label)
                                        .size(11.5)
                                        .strong()
                                        .color(if is_running { C_GREEN } else { C_BEZEL }),
                                )
                                .fill(if is_running { Color32::from_rgb(0x1F, 0x3D, 0x2F) } else { C_ORANGE })
                                .min_size(Vec2::new(110.0, 28.0));
                                if ui.add(btn).clicked() {
                                    action_flash = Some(idx);
                                }
                            });
                        });
                    });
                    // Card selection is derived from the raw pointer click inside the card rect
                    // instead of an overlaid `.interact(Sense::click())`: an interact registered
                    // after the children is hit-tested on top and would swallow the button /
                    // delete clicks inside the card.
                    let card_rect = resp.response.rect;
                    let clicked_inside = ui.input(|i| {
                        i.pointer.primary_clicked()
                            && i.pointer.interact_pos().is_some_and(|p| card_rect.contains(p))
                    });
                    if clicked_inside && action_flash.is_none() && action_delete.is_none() {
                        action_select = Some(idx);
                    }
                    if resp.response.hovered() {
                        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
                    }
                    ui.add_space(6.0);
                }
            });
        });

        if let Some(off) = action_offset {
            self.selected_offset = off;
        }
        if let Some(idx) = action_select {
            self.selected_slot = idx;
            self.inspected_slot = Some(idx);
        }
        if let Some(idx) = action_flash {
            self.flash_and_run(idx);
        }
        if let Some(idx) = action_delete {
            self.delete_slot(idx);
        }
        if action_import {
            self.import_bin();
        }
    }

    fn serial_tab(&mut self, ui: &mut Ui, content: Vec2) {
        let mut clear = false;
        let mut send: Option<String> = None;
        let mut quick: Option<String> = None;
        egui::Frame::none().inner_margin(Margin::symmetric(10.0, 8.0)).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.set_height(content.y - 8.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("UART0 · 115200 8N1 · USB-CDC").size(11.0).color(C_CYAN));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button(RichText::new("清空").size(11.0)).clicked() {
                        clear = true;
                    }
                    if let Some(net) = &self.serial_net {
                        let addr = net.local_addr();
                        ui.label(
                            RichText::new(format!("TCP {addr} · {} 客户端", net.client_count()))
                                .size(10.0)
                                .monospace()
                                .color(C_GREEN),
                        );
                    }
                });
            });
            ui.horizontal_wrapped(|ui| {
                for cmd in ["help", "info", "wifi", "ping 1.1.1.1", "http httpbin.org/get", "tone 523", "reboot"] {
                    let b = egui::Button::new(RichText::new(cmd).size(10.5).monospace().color(C_WHITE))
                        .fill(C_SURFACE)
                        .stroke(Stroke::new(1.0, C_HAIRLINE))
                        .rounding(Rounding::same(12.0));
                    if ui.add(b).clicked() {
                        quick = Some(cmd.to_string());
                    }
                }
            });

            // Live console
            let console_h = (ui.available_height() - 58.0).max(80.0);
            let console_frame = egui::Frame::none()
                .fill(C_BEZEL)
                .stroke(Stroke::new(1.0, C_HAIRLINE))
                .rounding(Rounding::same(8.0))
                .inner_margin(Margin::same(8.0));
            console_frame.show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.set_height(console_h);
                let scroll = ScrollArea::vertical().auto_shrink([false, false]).stick_to_bottom(true);
                scroll.show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    if self.logs.is_empty() {
                        ui.label(RichText::new("UART0 已就绪，等待 ESP32-S3 串口输出...").size(10.5).color(C_MUTED));
                    } else {
                        for line in &self.logs {
                            let (tag, color) = match line.level {
                                Level::Rom => ("ROM", C_AMBER),
                                Level::Boot => ("BOOT", C_ORANGE),
                                Level::Net => ("NET", C_CYAN),
                                Level::Audio => ("AUDIO", C_GREEN),
                                Level::Tx => ("TX", C_WHITE),
                                Level::Warn => ("WARN", C_AMBER),
                                Level::Err => ("ERR", C_RED),
                                Level::Info => ("INFO", C_MUTED),
                            };
                            ui.add(
                                egui::Label::new(
                                    RichText::new(format!("[{tag}] {}", line.text))
                                        .size(10.5)
                                        .monospace()
                                        .color(color),
                                )
                                .wrap(),
                            );
                        }
                    }
                });
            });
            ui.add_space(4.0);

            // Command bar
            ui.horizontal(|ui| {
                let edit = egui::TextEdit::singleline(&mut self.uart_input)
                    .hint_text("输入 UART 指令（如 ping 1.1.1.1）")
                    .desired_width(ui.available_width() - 66.0)
                    .font(FontId::monospace(11.0));
                let resp = ui.add(edit);
                let enter = resp.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
                let btn = egui::Button::new(RichText::new("发送").size(11.5).strong().color(C_BEZEL))
                    .fill(C_ORANGE)
                    .min_size(Vec2::new(54.0, 26.0));
                if ui.add(btn).clicked() || enter {
                    send = Some(self.uart_input.trim().to_string());
                    self.uart_input.clear();
                }
            });
        });
        if clear {
            self.logs.clear();
        }
        if let Some(c) = quick {
            self.send_uart_command(&c);
        }
        if let Some(s) = send {
            self.send_uart_command(&s);
        }
    }

    fn section(ui: &mut Ui, title: &str, add: impl FnOnce(&mut Ui)) {
        let f = egui::Frame::none()
            .fill(C_SURFACE)
            .stroke(Stroke::new(1.0, C_HAIRLINE))
            .rounding(Rounding::same(10.0))
            .inner_margin(Margin::same(10.0));
        f.show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(title).size(11.0).strong().color(C_ORANGE));
            ui.add_space(2.0);
            add(ui);
        });
        ui.add_space(8.0);
    }

    fn toggle(ui: &mut Ui, on: &mut bool) -> bool {
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(42.0, 22.0), Sense::click());
        let changed = resp.clicked();
        if changed {
            *on = !*on;
        }
        let bg = if *on { C_ORANGE } else { Color32::from_rgb(0x3A, 0x40, 0x4C) };
        ui.painter().rect_filled(rect, Rounding::same(11.0), bg);
        let knob_x = if *on { rect.right() - 11.0 } else { rect.left() + 11.0 };
        ui.painter().circle_filled(egui::pos2(knob_x, rect.center().y), 8.0, Color32::from_rgb(0xF2, 0xF4, 0xF8));
        if resp.hovered() {
            ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
        }
        changed
    }

    fn slider_row(ui: &mut Ui, label: &str, value_text: &str, value: &mut i32, range: std::ops::RangeInclusive<i32>, accent: Color32) -> bool {
        ui.horizontal(|ui| {
            ui.label(RichText::new(label).size(11.5).color(C_WHITE));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.label(RichText::new(value_text).size(11.0).monospace().color(accent));
            });
        });
        let mut v = *value as f32;
        let resp = ui.add(
            egui::Slider::new(&mut v, *range.start() as f32..=*range.end() as f32)
                .show_value(false)
                .handle_shape(egui::style::HandleShape::Circle)
                .trailing_fill(true),
        );
        let mut changed = false;
        if resp.changed() {
            let nv = v.round() as i32;
            if nv != *value {
                *value = nv;
                changed = true;
            }
        }
        changed
    }

    fn chip(ui: &mut Ui, label: &str, selected: bool, width: f32) -> bool {
        let b = egui::Button::new(
            RichText::new(label)
                .size(11.0)
                .strong()
                .color(if selected { C_ORANGE } else { C_WHITE }),
        )
        .fill(if selected { Color32::from_rgb(0x3E, 0x20, 0x0B) } else { C_SURFACE })
        .stroke(Stroke::new(1.0, if selected { C_ORANGE } else { C_HAIRLINE }))
        .rounding(Rounding::same(8.0))
        .min_size(Vec2::new(width, 28.0));
        ui.add(b).clicked()
    }

    fn hardware_tab(&mut self, ui: &mut Ui, content: Vec2) {
        let mut wifi_changed = false;
        let mut sd_changed = false;
        let mut gain_changed = false;
        let mut route_changed = false;
        let _ = content;
        ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            egui::Frame::none().inner_margin(Margin::symmetric(12.0, 10.0)).show(ui, |ui| {
                ui.set_width(ui.available_width());

                // 1. ST7789V2 display
                let mut backlight = self.backlight_pwm;
                Self::section(ui, "ST7789V2 显示屏 · GPIO 33-38", |ui| {
                    let txt = format!("{backlight} / 255");
                    let mut pwm = backlight;
                    if Self::slider_row(ui, "背光 PWM (GPIO 38)", &txt, &mut pwm, 40..=255, C_ORANGE) {
                        backlight = pwm;
                    }
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("LCD 像素扫描线质感").size(11.5).color(C_WHITE));
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            Self::toggle(ui, &mut self.scanline);
                        });
                    });
                });
                self.backlight_pwm = backlight.clamp(40, 255);

                // 2. ES8311 audio
                let mut volume = self.volume;
                let mut click = self.key_click;
                let mut route = self.audio_route;
                let mut wave = self.waveform;
                let mut mic = self.mic_source;
                Self::section(ui, "ES8311 音频编解码 · NS4150B / MEMS", |ui| {
                    let txt = format!("{volume}%");
                    let mut v = volume;
                    if Self::slider_row(ui, "ES8311 输出增益", &txt, &mut v, 0..=100, C_CYAN) {
                        volume = v;
                    }
                    ui.horizontal(|ui| {
                        let w = (ui.available_width() - 6.0) / 2.0;
                        if Self::chip(ui, "NS4150B 扬声器", route == AudioRoute::Speaker, w) {
                            route = AudioRoute::Speaker;
                        }
                        if Self::chip(ui, "3.5mm 耳机孔", route == AudioRoute::Headphone, w) {
                            route = AudioRoute::Headphone;
                        }
                    });
                    ui.label(RichText::new("合成波形（拨号音/提示音）").size(10.0).color(C_MUTED));
                    ui.horizontal(|ui| {
                        let w = (ui.available_width() - 18.0) / 4.0;
                        for (wf, on) in [
                            (Waveform::Square, "SQR"),
                            (Waveform::Sine, "SIN"),
                            (Waveform::Triangle, "TRI"),
                            (Waveform::Saw, "SAW"),
                        ] {
                            if Self::chip(ui, on, wave == wf, w) {
                                wave = wf;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("实体键盘微动按键音").size(11.5).color(C_WHITE));
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if Self::toggle(ui, &mut click) {
                                self.push_local_log(Level::Audio, format!("键击音 {}", if click { "ON" } else { "OFF" }));
                            }
                        });
                    });
                    ui.separator();
                    ui.horizontal(|ui| {
                        let w = (ui.available_width() - 6.0) / 2.0;
                        if Self::chip(ui, "MEMS 真实麦克风", mic == MicSource::RealMic, w) {
                            mic = MicSource::RealMic;
                        }
                        if Self::chip(ui, "内置信号发生器", mic == MicSource::TestSignal, w) {
                            mic = MicSource::TestSignal;
                        }
                    });
                    if mic == MicSource::RealMic {
                        ui.label(RichText::new("桌面版未接入实体麦克风采集：ES8311 ADC 仍由固件寄存器模拟，宿主侧使用内置信号源。").size(10.0).color(C_AMBER));
                    }
                });
                if volume != self.volume {
                    self.volume = volume;
                    self.update_gain();
                    gain_changed = true;
                }
                self.key_click = click;
                if route != self.audio_route {
                    self.audio_route = route;
                    self.update_gain();
                    route_changed = true;
                    self.push_local_log(
                        Level::Audio,
                        format!("Audio output route -> {}", if route == AudioRoute::Speaker { "NS4150B 扬声器" } else { "3.5mm 耳机孔" }),
                    );
                }
                if wave != self.waveform {
                    self.waveform = wave;
                    self.push_local_log(Level::Audio, format!("ES8311 waveform -> {}", wave.short()));
                }
                if mic != self.mic_source {
                    self.mic_source = mic;
                    self.push_local_log(
                        Level::Audio,
                        format!("Mic source -> {}", if mic == MicSource::RealMic { "MEMS 真实麦克风" } else { "内置信号发生器" }),
                    );
                }
                let _ = (gain_changed, route_changed);

                // 3. Wi-Fi
                let mut wifi = self.wifi_enabled;
                Self::section(ui, "ESP32-S3 Wi-Fi 开放热点与真实互联网 NAT 桥接", |ui| {
                    ui.horizontal(|ui| {
                        ui.vertical(|ui| {
                            ui.label(RichText::new("Cardputer-WiFi（无密码开放连接）").size(12.0).strong().color(C_WHITE));
                            ui.label(
                                RichText::new("宿主网络 NAT（TCP / UDP / DNS 直连互联网）· 切换后重新启动固件生效")
                                    .size(10.5)
                                    .color(C_MUTED),
                            );
                        });
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if Self::toggle(ui, &mut wifi) {
                                wifi_changed = true;
                            }
                            ui.label(RichText::new(if wifi { "已启用" } else { "已停用" }).size(10.5).color(if wifi { C_CYAN } else { C_MUTED }));
                        });
                    });
                });
                if wifi_changed {
                    self.wifi_enabled = wifi;
                    self.push_local_log(Level::Net, format!("Wi-Fi Bridge {}", if wifi { "ENABLED" } else { "DISABLED (重启固件生效)" }));
                    if self.powered_on && self.flash_job.is_none() {
                        self.reboot_active();
                    }
                }

                // 4. Virtual SD card
                let mut sd = self.sd_enabled;
                let sd_info = self.sd_info.clone();
                let sd_path = sdcard::image_path();
                Self::section(ui, "虚拟 microSD 卡 · SPI (CS=GPIO12)", |ui| {
                    ui.horizontal(|ui| {
                        ui.vertical(|ui| {
                            ui.label(
                                RichText::new(if sd { "32MB FAT16 · 已插入（镜像读写写回）" } else { "microSD 卡槽未插卡" })
                                    .size(12.0)
                                    .strong()
                                    .color(if sd { C_WHITE } else { C_MUTED }),
                            );
                            if sd {
                                if let Some(info) = &sd_info {
                                    ui.label(
                                        RichText::new(format!(
                                            "镜像: {}（程序目录）· {} MB · 根目录 {} 项",
                                            sdcard::IMAGE_NAME,
                                            info.size_mb(),
                                            info.root_files.len()
                                        ))
                                        .size(10.5)
                                        .monospace()
                                        .color(C_CYAN),
                                    )
                                    .on_hover_text(info.path.display().to_string());
                                    if !info.root_files.is_empty() {
                                        let names: Vec<&str> = info.root_files.iter().take(8).map(String::as_str).collect();
                                        let more = info.root_files.len().saturating_sub(names.len());
                                        let mut text = format!("文件: {}", names.join(" · "));
                                        if more > 0 {
                                            text.push_str(&format!(" 等 {} 项", info.root_files.len()));
                                        }
                                        ui.label(RichText::new(text).size(10.5).color(C_MUTED));
                                    }
                                } else {
                                    ui.label(
                                        RichText::new(format!("镜像: {}（程序目录）", sdcard::IMAGE_NAME))
                                            .size(10.5)
                                            .monospace()
                                            .color(C_CYAN),
                                    )
                                    .on_hover_text(sd_path.display().to_string());
                                }
                                ui.label(
                                    RichText::new("扇区按需直读直写该镜像（不整卡载入内存），切换插拔会重启当前固件")
                                        .size(10.0)
                                        .color(C_MUTED),
                                );
                            } else {
                                ui.label(
                                    RichText::new(format!("镜像: {}（程序目录，插卡时自动创建 32MB FAT16）", sdcard::IMAGE_NAME))
                                        .size(10.5)
                                        .monospace()
                                        .color(C_MUTED),
                                )
                                .on_hover_text(sd_path.display().to_string());
                            }
                        });
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if Self::toggle(ui, &mut sd) {
                                sd_changed = true;
                            }
                        });
                    });
                });
                if sd_changed {
                    self.sd_enabled = sd;
                    self.sd_info_at = Instant::now() - Duration::from_secs(2);
                    self.push_local_log(
                        Level::Info,
                        if sd {
                            format!("[SD] 虚拟 microSD 卡已插入 ({})", sdcard::image_path().display())
                        } else {
                            "[SD] 虚拟 microSD 卡已弹出".to_string()
                        },
                    );
                    if self.powered_on && self.flash_job.is_none() {
                        self.reboot_active();
                    }
                }

                // 5. Version / build info
                Self::section(ui, "应用版本与构建信息", |ui| {
                    let rows = [
                        ("版本号", format!("v{APP_VERSION}"), C_ORANGE),
                        ("模拟内核", "esp32sim · native Rust (x86-64 解释器)".to_string(), C_CYAN),
                        ("界面框架", "eframe / egui · 纯 Rust 原生窗口".to_string(), C_WHITE),
                        ("内核时钟", "ESP32-S3 240 MHz · 8MB Flash · Wi-Fi NAT".to_string(), C_MUTED),
                    ];
                    for (k, v, col) in rows {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(k).size(11.0).color(C_MUTED));
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.label(RichText::new(v).size(10.5).monospace().color(col));
                            });
                        });
                    }
                });
            });
        });
    }

    fn toast_overlay(&mut self, ctx: &egui::Context) {
        if let Some((msg, _)) = &self.toast {
            egui::Area::new(egui::Id::new("toast"))
                .anchor(Align2::CENTER_BOTTOM, [0.0, -18.0])
                .show(ctx, |ui| {
                    egui::Frame::none()
                        .fill(Color32::from_rgb(0x2A, 0x30, 0x3C))
                        .stroke(Stroke::new(1.0, C_ORANGE))
                        .rounding(Rounding::same(10.0))
                        .inner_margin(Margin::symmetric(14.0, 8.0))
                        .show(ui, |ui| {
                            ui.label(RichText::new(msg).size(12.0).color(C_WHITE));
                        });
                });
        }
    }
}

fn leak_offset(s: &str) -> &'static str {
    match s {
        "0x0000" => "0x0000",
        "0x10000" => "0x10000",
        _ => Box::leak(s.to_string().into_boxed_str()),
    }
}


impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.handle_input(ctx);
        self.sync_shared(ctx);
        self.tick(ctx);

        // Screenshot capture (--shot): egui delivers the composited frame as an event
        let shot_events: Vec<std::sync::Arc<egui::ColorImage>> = ctx.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::Screenshot { image, .. } => Some(image.clone()),
                    _ => None,
                })
                .collect()
        });
        if let (Some(path), Some(image)) = (self.shot_path.clone(), shot_events.into_iter().last()) {
            let (w, h) = (image.size[0], image.size[1]);
            let mut buf = Vec::with_capacity(w * h * 4);
            for p in &image.pixels {
                buf.extend_from_slice(&[p.r(), p.g(), p.b(), p.a()]);
            }
            match image::save_buffer(&path, &buf, w as u32, h as u32, image::ColorType::Rgba8) {
                Ok(()) => println!("[shot] saved {path} ({w}x{h})"),
                Err(e) => eprintln!("[shot] failed: {e}"),
            }
            self.shot_path = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }

        egui::CentralPanel::default()
            .frame(
                egui::Frame::none()
                    .fill(C_BG)
                    .inner_margin(Margin::symmetric(10.0, 8.0)),
            )
            .show(ctx, |ui| {
                // anti-static workbench grid mat
                {
                    let rect = ui.max_rect();
                    let painter = ui.painter();
                    let step = 28.0;
                    let line = Color32::from_rgb(0x1A, 0x1E, 0x26);
                    let mut x = rect.left();
                    while x < rect.right() {
                        painter.line_segment([egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())], Stroke::new(1.0, line));
                        x += step;
                    }
                    let mut y = rect.top();
                    while y < rect.bottom() {
                        painter.line_segment([egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)], Stroke::new(1.0, line));
                        y += step;
                    }
                }


                // Full-width workbench: wide windows put the debug drawer on the right
                // (landscape layout); narrower/taller windows keep it below the chassis.
                if !self.fullscreen {
                    self.top_bar(ui);
                    ui.add_space(2.0);
                }
                let full = ui.available_size();
                let landscape = full.x > full.y * 1.15 && full.y > 280.0;
                if landscape && !self.fullscreen && self.drawer_open {
                    let gap = 8.0;
                    let drawer_w = (full.x * 0.36)
                        .clamp(330.0, 560.0)
                        .min((full.x - 360.0).max(200.0));
                    let left_w = (full.x - drawer_w - gap).max(120.0);
                    ui.horizontal_top(|ui| {
                        ui.allocate_ui_with_layout(
                            Vec2::new(left_w, full.y),
                            Layout::top_down(Align::Center),
                            |ui| {
                                ui.set_width(left_w);
                                ui.set_height(full.y);
                                let y0 = ui.available_height();
                                self.edge_bar(ui);
                                let edge_used = y0 - ui.available_height();
                                let avail_h = (full.y - edge_used).max(100.0);
                                let strip_h = 42.0;
                                let max_h = (avail_h - strip_h - 12.0).max(140.0);
                                let fitted_h = if self.enlarged {
                                    max_h
                                } else {
                                    left_w / (866.0 / 558.0)
                                };
                                let chassis_h = fitted_h.min(max_h);
                                let pad_top = ((avail_h - (chassis_h + 2.0 + strip_h)) / 2.0).max(0.0);
                                ui.add_space(pad_top);
                                self.chassis(ui, Vec2::new(left_w, chassis_h));
                                ui.add_space(2.0);
                                self.quick_strip(ui);
                            },
                        );
                        ui.add_space(gap - 2.0);
                        ui.allocate_ui_with_layout(
                            Vec2::new(drawer_w, full.y),
                            Layout::top_down(Align::Min),
                            |ui| {
                                ui.set_width(drawer_w);
                                ui.set_height(full.y);
                                self.drawer(ui);
                            },
                        );
                    });
                } else {
                    if !self.fullscreen {
                        self.edge_bar(ui);
                        ui.add_space(2.0);
                    }
                    let after_edge = ui.available_height();
                    let strip_block = if self.fullscreen { 0.0 } else { 46.0 };
                    let min_drawer = if !self.fullscreen && self.drawer_open { 190.0 } else { 0.0 };
                    let max_chassis = (after_edge - strip_block - min_drawer - 6.0).max(140.0);
                    let avail_w = ui.available_width();
                    let fitted = if self.enlarged {
                        (avail_w - 16.0).max(120.0) * 0.9431 + 34.9
                    } else {
                        avail_w / (866.0 / 558.0)
                    };
                    let chassis_h = fitted.min(max_chassis);
                    self.chassis(ui, Vec2::new(avail_w, chassis_h));
                    if !self.fullscreen {
                        ui.add_space(2.0);
                        self.quick_strip(ui);
                        if self.drawer_open {
                            ui.add_space(6.0);
                            let w = ui.available_width();
                            let h = ui.available_height().max(100.0);
                            ui.allocate_ui_with_layout(
                                Vec2::new(w, h),
                                Layout::top_down(Align::Min),
                                |ui| {
                                    ui.set_width(w);
                                    ui.set_height(h);
                                    self.drawer(ui);
                                },
                            );
                        }
                    }
                }
            });

        self.toast_overlay(ctx);
        ctx.request_repaint_after(Duration::from_millis(16));
    }
}

fn load_icon() -> Option<Arc<egui::IconData>> {
    let img = image::load_from_memory(ICON_PNG).ok()?.to_rgba8();
    let (width, height) = img.dimensions();
    Some(Arc::new(egui::IconData { rgba: img.into_raw(), width, height }))
}

fn main() -> eframe::Result<()> {
    let args = parse_args();
    let (w, h) = args.size.unwrap_or((1280.0, 860.0));
    let mut viewport = egui::ViewportBuilder::default()
        .with_title("CardputerAdv 模拟器")
        .with_inner_size([w, h])
        .with_min_inner_size([880.0, 640.0]);
    if let Some(icon) = load_icon() {
        viewport = viewport.with_icon(icon);
    }
    let options = eframe::NativeOptions {
        viewport,
        ..Default::default()
    };
    eframe::run_native(
        "CardputerAdv 模拟器",
        options,
        Box::new(move |cc| Ok(Box::new(App::new(cc, args)))),
    )
}


#[cfg(test)]
mod keyboard_tests {
    use super::*;

    fn coords(key: Key) -> Option<Vec<(u8, u8)>> {
        App::host_key_map(key).map(|(c, _)| c)
    }

    #[test]
    fn shifted_symbol_keys_and_backtick_are_mapped() {
        // The physical keys used by Shift+symbols on a US layout.
        assert_eq!(coords(Key::Equals), Some(vec![(0, 12)]));
        assert_eq!(coords(Key::Plus), Some(vec![(2, 1), (0, 12)]));
        assert_eq!(coords(Key::Semicolon), Some(vec![(2, 11)]));
        assert_eq!(coords(Key::Colon), Some(vec![(2, 1), (2, 11)]));
        assert_eq!(coords(Key::Slash), Some(vec![(3, 12)]));
        assert_eq!(coords(Key::Questionmark), Some(vec![(2, 1), (3, 12)]));
        assert_eq!(coords(Key::Backslash), Some(vec![(1, 13)]));
        assert_eq!(coords(Key::Pipe), Some(vec![(2, 1), (1, 13)]));
        assert_eq!(coords(Key::Backtick), Some(vec![(0, 0)]));
    }
}
