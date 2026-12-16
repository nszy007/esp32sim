//! Emulator host: owns the ESP32-S3 (Cardputer-Adv) machine on a dedicated thread and talks to
//! the UI through a command channel and shared state. Uses the same esp32sim core as the Android
//! app (`esp32sim-android` crate).

use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use esp32sim_android as sim;

use crate::audio::AudioBus;

pub const CPU_HZ: f64 = 240_000_000.0;
pub const FRAME_W: u32 = 240;
pub const FRAME_H: u32 = 135;
pub const FRAME_PIXELS: usize = (FRAME_W * FRAME_H) as usize;
pub static ROM_ELF: &[u8] = include_bytes!("../assets/rom.elf");

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Level {
    Rom,
    Boot,
    Info,
    Net,
    Audio,
    Tx,
    Warn,
    Err,
}

#[derive(Clone, Debug)]
pub struct LogLine {
    pub level: Level,
    pub text: String,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PowerState {
    Off,
    Booting,
    Running,
    Stopped,
}

pub struct Shared {
    pub frame: Vec<u16>,
    pub frame_ver: u64,
    pub logs: Vec<LogLine>,
    pub log_base: u64,
    pub power: PowerState,
    pub active_name: String,
    pub detail: String,
    pub emu_sec: f64,
    pub speed: f32,
    pub error: Option<String>,
    pub tx_pulse: u64,
    pub rx_pulse: u64,
}

impl Shared {
    fn new() -> Self {
        Self {
            frame: vec![0u16; FRAME_PIXELS],
            frame_ver: 0,
            logs: Vec::new(),
            log_base: 0,
            power: PowerState::Off,
            active_name: String::new(),
            detail: String::new(),
            emu_sec: 0.0,
            speed: 1.0,
            error: None,
            tx_pulse: 0,
            rx_pulse: 0,
        }
    }

    fn push_log(&mut self, level: Level, text: impl Into<String>) {
        self.logs.push(LogLine { level, text: text.into() });
        if self.logs.len() > 3000 {
            let drop = self.logs.len() - 2500;
            self.logs.drain(..drop);
            self.log_base += drop as u64;
        }
    }
}

pub enum Cmd {
    Boot {
        flash: Arc<Vec<u8>>,
        label: String,
        wifi: bool,
        sd: bool,
    },
    Key {
        row: u8,
        col: u8,
        down: bool,
    },
    Tap {
        row: u8,
        col: u8,
        with_fn: bool,
    },
    G0(bool),
    Uart(Vec<u8>),
    Reset,
    Stop,
    Shutdown,
}

pub struct Emu {
    pub tx: Sender<Cmd>,
    pub shared: Arc<Mutex<Shared>>,
}

impl Emu {
    pub fn send(&self, cmd: Cmd) {
        let _ = self.tx.send(cmd);
    }
}

pub fn spawn(audio: Arc<AudioBus>) -> Emu {
    let (tx, rx) = mpsc::channel();
    let shared = Arc::new(Mutex::new(Shared::new()));
    let sh = shared.clone();
    thread::Builder::new()
        .name("esp32sim".into())
        .spawn(move || worker(rx, sh, audio))
        .expect("failed to spawn emulator thread");
    Emu { tx, shared }
}

fn classify(raw: &str) -> Level {
    let t = raw.trim();
    if t.starts_with("ESP-ROM") || t.starts_with("rst:") || t.starts_with("load:0x") || t.starts_with("entry 0x") {
        Level::Rom
    } else if t.starts_with("[boot]") || t.starts_with("esptool") || t.starts_with("Chip is") {
        Level::Boot
    } else if t.starts_with("[wifi]") || t.starts_with("[http") || t.starts_with("[net") || t.starts_with("[nat") || t.starts_with("[radio") || t.starts_with("[hls") {
        Level::Net
    } else if t.starts_with("[audio]") || t.starts_with("[es8311]") || t.starts_with("[i2s]") {
        Level::Audio
    } else if t.starts_with("> ") {
        Level::Tx
    } else if t.contains("ERROR") || t.contains("Guru Meditation") || t.contains("abort()") || t.contains("panic") || t.contains("E (") {
        Level::Err
    } else if t.contains("WARN") || t.contains("failed") || t.contains("timeout") || t.contains("W (") {
        Level::Warn
    } else {
        Level::Info
    }
}

struct TapEvent {
    due: Instant,
    row: u8,
    col: u8,
    down: bool,
}

struct Session {
    handle: *mut sim::Emu,
    start: Instant,
    flash: Arc<Vec<u8>>,
    label: String,
    wifi: bool,
    frame_buf: Vec<u16>,
    audio_buf: Vec<i16>,
    serial_acc: Vec<u8>,
    last_stat: Instant,
    last_cycles: u64,
    audio_rate: u32,
}

impl Drop for Session {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe { sim::esp32sim_a_delete(self.handle) };
            self.handle = std::ptr::null_mut();
        }
    }
}

impl Session {
    fn create(flash: Arc<Vec<u8>>, label: String, wifi: bool, sd: bool, notes: &mut Vec<String>) -> Result<Self, String> {
        unsafe {
            let handle = sim::esp32sim_a_new(8, 0);
            if handle.is_null() {
                return Err("无法创建 CardputerAdv 模拟器".into());
            }
            let guard = Session {
                handle,
                start: Instant::now(),
                flash,
                label,
                wifi,
                frame_buf: vec![0u16; FRAME_PIXELS],
                audio_buf: vec![0i16; 8192],
                serial_acc: Vec::new(),
                last_stat: Instant::now(),
                last_cycles: 0,
                audio_rate: 48_000,
            };
            // Faster peripheral scheduling on hosts without a native JIT (deterministic).
            let _ = sim::esp32sim_a_set_quantum(handle, 4096);
            let _ = sim::esp32sim_a_set_round_batch(handle, 256);

            let rc = sim::esp32sim_a_load(handle, 0, ROM_ELF.as_ptr(), ROM_ELF.len());
            if rc != 0 {
                return Err("加载 ESP32-S3 ROM 失败".into());
            }
            let rc = sim::esp32sim_a_load(handle, 5, guard.flash.as_ptr(), guard.flash.len());
            if rc != 0 {
                return Err("加载 Flash 镜像失败（镜像格式不受支持）".into());
            }
            if wifi {
                let spec = b"ssid=Cardputer-WiFi";
                let _ = sim::esp32sim_a_wifi(handle, spec.as_ptr(), spec.len(), 1);
            }
            if sd {
                match crate::sdcard::ensure_image() {
                    Ok(path) => {
                        let p = path.to_string_lossy();
                        let rc = sim::esp32sim_a_attach_sd_file(handle, p.as_ptr(), p.len(), 1);
                        if rc == 0 {
                            notes.push(format!(
                                "[SD] 虚拟 microSD 卡已挂载: {} ({} 字节，读写写回镜像)",
                                path.display(),
                                std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0)
                            ));
                        } else {
                            notes.push(format!("[SD] 虚拟 microSD 卡挂载失败 (code {rc}): {}", path.display()));
                        }
                    }
                    Err(e) => notes.push(format!("[SD] 虚拟 microSD 卡不可用: {e}")),
                }
            } else {
                notes.push("[SD] microSD 卡槽为空".into());
            }
            let rc = sim::esp32sim_a_boot(handle, 0);
            if rc != 0 {
                return Err("固件启动失败".into());
            }
            Ok(guard)
        }
    }

    fn cycles(&self) -> u64 {
        unsafe { sim::esp32sim_a_cycles(self.handle) }
    }

    fn drain(&mut self, shared: &Arc<Mutex<Shared>>, audio: &Arc<AudioBus>) {
        unsafe {
            let ver = sim::esp32sim_a_frame(self.handle, self.frame_buf.as_mut_ptr(), FRAME_PIXELS);
            if ver != 0 {
                let mut sh = shared.lock().unwrap();
                sh.frame.copy_from_slice(&self.frame_buf);
                sh.frame_ver = ver;
            }
            let n = sim::esp32sim_a_audio(self.handle, self.audio_buf.as_mut_ptr(), self.audio_buf.len());
            if n > 0 {
                let rate = sim::esp32sim_a_audio_rate(self.handle);
                if rate != 0 {
                    self.audio_rate = rate;
                }
                audio.push_i16(&self.audio_buf[..n as usize]);
            }
        }
        // Serial console (UART0 + USB-Serial/JTAG)
        let mut buf = [0u8; 2048];
        loop {
            let n = unsafe { sim::esp32sim_a_serial(self.handle, buf.as_mut_ptr(), buf.len()) } as usize;
            if n == 0 {
                break;
            }
            self.serial_acc.extend_from_slice(&buf[..n]);
            if self.serial_acc.len() > 16384 {
                self.flush_serial(shared, true);
            }
        }
        self.flush_serial(shared, false);
        // Host-facing diagnostic log lines from the core
        let mut lbuf = [0u8; 1024];
        let mut lines = Vec::new();
        loop {
            let n = unsafe { sim::esp32sim_a_log_take(self.handle, lbuf.as_mut_ptr(), lbuf.len()) } as usize;
            if n == 0 {
                break;
            }
            for line in String::from_utf8_lossy(&lbuf[..n]).lines() {
                if !line.trim().is_empty() {
                    lines.push(line.to_owned());
                }
            }
        }
        if !lines.is_empty() {
            let mut sh = shared.lock().unwrap();
            for l in lines {
                sh.push_log(Level::Info, l);
            }
        }
    }

    fn flush_serial(&mut self, shared: &Arc<Mutex<Shared>>, force: bool) {
        let mut out: Vec<LogLine> = Vec::new();
        loop {
            match self.serial_acc.iter().position(|&b| b == b'\n') {
                Some(pos) => {
                    let raw: Vec<u8> = self.serial_acc.drain(..=pos).collect();
                    let text = String::from_utf8_lossy(&raw[..raw.len() - 1]).trim_end_matches('\r').to_owned();
                    if !text.trim().is_empty() {
                        let level = classify(&text);
                        out.push(LogLine { level, text });
                    }
                }
                None => break,
            }
        }
        if force && !self.serial_acc.is_empty() {
            let raw = std::mem::take(&mut self.serial_acc);
            let text = String::from_utf8_lossy(&raw).into_owned();
            let level = classify(&text);
            out.push(LogLine { level, text });
        }
        if !out.is_empty() {
            let mut sh = shared.lock().unwrap();
            for l in out {
                if matches!(l.level, Level::Net) {
                    sh.rx_pulse += 1;
                }
                sh.push_log(l.level, l.text);
            }
        }
    }

    fn key(&mut self, row: u8, col: u8, down: bool) {
        if row < 4 && col < 14 {
            unsafe {
                sim::esp32sim_a_key(self.handle, row as u32, col as u32, u32::from(down));
            }
        }
    }
}

fn worker(rx: Receiver<Cmd>, shared: Arc<Mutex<Shared>>, audio: Arc<AudioBus>) {
    let mut session: Option<Session> = None;
    let mut taps: VecDeque<TapEvent> = VecDeque::new();
    let mut last_flash: Option<(Arc<Vec<u8>>, String, bool, bool)> = None;

    let start_session = |flash: Arc<Vec<u8>>, label: String, wifi: bool, sd: bool,
                             session: &mut Option<Session>, shared: &Arc<Mutex<Shared>>| {
        *session = None;
        {
            let mut sh = shared.lock().unwrap();
            sh.power = PowerState::Booting;
            sh.error = None;
            sh.active_name = label.clone();
            sh.detail = "正在启动固件…".into();
            sh.emu_sec = 0.0;
            sh.speed = 1.0;
            sh.frame.fill(0);
            sh.frame_ver += 1;
            sh.push_log(Level::Boot, format!("ESP32-S3 CPU booting {label} ({}B Flash)", flash.len()));
        }
        let mut notes = Vec::new();
        match Session::create(flash, label, wifi, sd, &mut notes) {
            Ok(s) => {
                {
                    let mut sh = shared.lock().unwrap();
                    sh.power = PowerState::Running;
                    sh.detail.clear();
                    for n in notes {
                        sh.push_log(Level::Info, n);
                    }
                }
                *session = Some(s);
            }
            Err(msg) => {
                let mut sh = shared.lock().unwrap();
                sh.power = PowerState::Stopped;
                sh.error = Some(msg.clone());
                sh.push_log(Level::Err, format!("启动失败: {msg}"));
            }
        }
    };

    loop {
        // Drain queued commands first.
        let mut disconnected = false;
        loop {
            match rx.try_recv() {
                Ok(cmd) => match cmd {
                    Cmd::Boot { flash, label, wifi, sd } => {
                        last_flash = Some((flash.clone(), label.clone(), wifi, sd));
                        start_session(flash, label, wifi, sd, &mut session, &shared);
                    }
                    Cmd::Key { row, col, down } => {
                        if let Some(s) = session.as_mut() {
                            s.key(row, col, down);
                            let mut sh = shared.lock().unwrap();
                            sh.tx_pulse += 1;
                        }
                    }
                    Cmd::Tap { row, col, with_fn } => {
                        let now = Instant::now();
                        let mut at = 0u64;
                        if with_fn {
                            taps.push_back(TapEvent { due: now, row: 2, col: 0, down: true });
                            at = 18;
                        }
                        taps.push_back(TapEvent { due: now + Duration::from_millis(at), row, col, down: true });
                        taps.push_back(TapEvent { due: now + Duration::from_millis(at + 70), row, col, down: false });
                        if with_fn {
                            taps.push_back(TapEvent { due: now + Duration::from_millis(at + 88), row: 2, col: 0, down: false });
                        }
                    }
                    Cmd::G0(pressed) => {
                        if let Some(s) = session.as_mut() {
                            unsafe { sim::esp32sim_a_g0(s.handle, u32::from(pressed)) };
                        }
                    }
                    Cmd::Uart(bytes) => {
                        if let Some(s) = session.as_mut() {
                            unsafe { sim::esp32sim_a_uart(s.handle, bytes.as_ptr(), bytes.len()) };
                            let mut sh = shared.lock().unwrap();
                            sh.tx_pulse += 1;
                        }
                    }
                    Cmd::Reset => {
                        if let Some((flash, label, wifi, sd)) = last_flash.clone() {
                            drop(session.take());
                            {
                                let mut sh = shared.lock().unwrap();
                                sh.push_log(Level::Boot, "Sent hardware RST to ESP32-S3");
                            }
                            start_session(flash, label, wifi, sd, &mut session, &shared);
                        }
                    }
                    Cmd::Stop => {
                        drop(session.take());
                        taps.clear();
                        let mut sh = shared.lock().unwrap();
                        sh.power = PowerState::Off;
                        sh.detail.clear();
                        sh.emu_sec = 0.0;
                    }
                    Cmd::Shutdown => {
                        drop(session.take());
                        return;
                    }
                },
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if disconnected {
            return;
        }

        // Deliver scheduled key taps.
        if let Some(s) = session.as_mut() {
            let now = Instant::now();
            while taps.front().map(|t| t.due <= now).unwrap_or(false) {
                let t = taps.pop_front().unwrap();
                s.key(t.row, t.col, t.down);
                let mut sh = shared.lock().unwrap();
                sh.tx_pulse += 1;
            }
        }

        // Run emulated CPU paced to wall time.
        let mut ran = false;
        if let Some(s) = session.as_mut() {
            let target = s.start.elapsed().as_secs_f64() * CPU_HZ;
            let cur = s.cycles();
            let mut behind = target - cur as f64;
            if behind > CPU_HZ * 0.5 {
                // Resync after a host stall instead of fast-forwarding the guest.
                s.start = Instant::now() - Duration::from_secs_f64(cur as f64 / CPU_HZ);
                behind = 0.0;
            }
            if behind >= 120_000.0 {
                let slice = behind.min(6_000_000.0).max(240_000.0) as u32;
                let rc = unsafe { sim::esp32sim_a_run(s.handle, slice) };
                if rc != 0 {
                    let mut sh = shared.lock().unwrap();
                    sh.power = PowerState::Stopped;
                    sh.error = Some(format!("固件停止（code {rc}）"));
                    sh.detail = format!("固件停止：code {rc}");
                    sh.push_log(Level::Err, format!("固件停止（code {rc}）"));
                    drop(sh);
                    session = None;
                } else {
                    s.drain(&shared, &audio);
                    let now = Instant::now();
                    let dt = now.duration_since(s.last_stat).as_secs_f64();
                    if dt >= 0.5 {
                        let c = s.cycles();
                        let speed = (c.saturating_sub(s.last_cycles)) as f64 / CPU_HZ / dt;
                        s.last_stat = now;
                        s.last_cycles = c;
                        let mut sh = shared.lock().unwrap();
                        sh.emu_sec = c as f64 / CPU_HZ;
                        sh.speed = speed as f32;
                    }
                    ran = true;
                }
            }
        }
        if !ran {
            thread::sleep(Duration::from_micros(400));
        }
    }
}
