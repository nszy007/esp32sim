//! Host smoke test for the native ABI: boots a flash image on the Cardputer-Adv board, runs it,
//! and reports speed, frames, audio and serial output. Optional key presses are scheduled on the
//! emulated clock: `key=SEC:ROW:COL:HOLD_MS` (repeatable). `wifi=0` skips the virtual AP + NAT.
//!
//! cargo run -p esp32sim-android --example smoke -- <rom.elf> <flash.bin> <emu_seconds> [opts]

use std::time::Instant;

use esp32sim_android::*;

const CYCLES_PER_MS: u32 = 240_000;

fn take_serial(e: *mut Emu, out: &mut Vec<u8>) -> usize {
    let mut buf = [0u8; 8192];
    let mut total = 0;
    loop {
        let n = unsafe { esp32sim_a_serial(e, buf.as_mut_ptr(), buf.len()) } as usize;
        if n == 0 {
            break;
        }
        out.extend_from_slice(&buf[..n]);
        total += n;
        if n < buf.len() {
            break;
        }
    }
    total
}

fn take_audio(e: *mut Emu, out: &mut Vec<i16>) -> usize {
    let mut buf = vec![0i16; 16384];
    let n = unsafe { esp32sim_a_audio(e, buf.as_mut_ptr(), buf.len()) } as usize;
    out.extend_from_slice(&buf[..n]);
    n
}

fn read_file(path: &str) -> Vec<u8> {
    std::fs::read(path).unwrap_or_else(|e| panic!("read {path}: {e}"))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: smoke <rom.elf> <flash.bin> <emu_seconds> [key=SEC:ROW:COL:HOLD_MS]... [wifi=0|1] [ssid=NAME]");
        std::process::exit(2);
    }
    let rom = read_file(&args[1]);
    let flash = read_file(&args[2]);
    let seconds: f64 = args[3].parse().expect("emu_seconds");
    let mut keys: Vec<(f64, u32, u32, u32)> = Vec::new();
    let mut wifi_on = true;
    let mut ssid = String::from("Cardputer-WiFi");
    for a in &args[4..] {
        if let Some(spec) = a.strip_prefix("key=") {
            let p: Vec<&str> = spec.split(':').collect();
            keys.push((
                p[0].parse().expect("sec"),
                p[1].parse().expect("row"),
                p[2].parse().expect("col"),
                p.get(3).map(|v| v.parse().unwrap()).unwrap_or(80),
            ));
        } else if a == "wifi=0" {
            wifi_on = false;
        } else if let Some(s) = a.strip_prefix("ssid=") {
            ssid = s.to_string();
        }
    }
    keys.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

    let emu = unsafe { esp32sim_a_new(8, 0) };
    assert!(!emu.is_null(), "esp32sim_a_new failed");
    let r = unsafe { esp32sim_a_load(emu, 0, rom.as_ptr(), rom.len()) };
    assert_eq!(r, 0, "load rom");
    let r = unsafe { esp32sim_a_load(emu, 5, flash.as_ptr(), flash.len()) };
    assert_eq!(r, 0, "load flash");
    if wifi_on {
        let spec = format!("ssid={ssid}");
        let r = unsafe { esp32sim_a_wifi(emu, spec.as_ptr(), spec.len(), 1) };
        assert_eq!(r, 0, "wifi");
    }
    let r = unsafe { esp32sim_a_boot(emu, 0) };
    assert_eq!(r, 0, "boot");

    let mut w = 0u32;
    let mut h = 0u32;
    unsafe { esp32sim_a_frame_size(emu, &mut w, &mut h) };
    let mut frame = vec![0u16; (w * h) as usize];
    let mut serial: Vec<u8> = Vec::new();
    let mut audio: Vec<i16> = Vec::new();
    let mut serial_printed = 0usize;
    let mut frames = 0u64;
    let mut audio_total = 0usize;
    let mut peak = 0i16;
    let mut jit_off = false;
    let mut wav_file = std::env::var("SMOKE_WAV").ok().map(|p| std::fs::File::create(p).expect("create SMOKE_WAV"));
    let mut pcm_log = std::env::var("SMOKE_PCM_LOG").ok().map(|p| std::fs::File::create(p).expect("create SMOKE_PCM_LOG"));

    let wall0 = Instant::now();
    let total_ms = (seconds * 1000.0) as u64;
    let mut next_report_ms = 1000u64;
    let mut key_idx = 0usize;
    let mut pending_release: Option<(u64, u32, u32)> = None;
    let mut frame_hash: u64 = 0;

    for ms in 0..total_ms {
        if ms == 4000 && !jit_off {
            // Option: run with the interpreter to compare, enabled only via env SMOKE_NOJIT
            if std::env::var("SMOKE_NOJIT").is_ok() {
                unsafe { esp32sim_a_set_jit(emu, 0) };
                jit_off = true;
            }
        }
        while key_idx < keys.len() && keys[key_idx].0 * 1000.0 <= ms as f64 {
            let (_, row, col, hold) = keys[key_idx];
            unsafe { esp32sim_a_key(emu, row, col, 1) };
            pending_release = Some((ms + hold.max(1) as u64, row, col));
            key_idx += 1;
        }
        if let Some((at, row, col)) = pending_release {
            if ms >= at {
                unsafe { esp32sim_a_key(emu, row, col, 0) };
                pending_release = None;
            }
        }
        let stop = unsafe { esp32sim_a_run(emu, CYCLES_PER_MS) };
        if stop != 0 {
            eprintln!("[smoke] stop code {stop} at {ms} ms");
            break;
        }
        if take_serial(emu, &mut serial) > 0 {
            print!("{}", String::from_utf8_lossy(&serial[serial_printed..]));
            serial_printed = serial.len();
        }
        let ver = unsafe { esp32sim_a_frame(emu, frame.as_mut_ptr(), frame.len()) };
        if ver != 0 {
            frames += 1;
            frame_hash = frame.iter().fold(1469598103934665603u64, |h, &p| (h ^ p as u64).wrapping_mul(1099511628211));
        }
        let before = audio.len();
        let n = take_audio(emu, &mut audio);
        audio_total += n;
        if let Some(f) = wav_file.as_mut() {
            use std::io::Write;
            for s in &audio[before..] { f.write_all(&s.to_le_bytes()).expect("wav write"); }
        }
        if let Some(f) = pcm_log.as_mut() {
            use std::io::Write;
            writeln!(f, "{ms} {n}").expect("pcm log write");
        }
        if wav_file.is_some() || pcm_log.is_some() { audio.clear(); }
        if n > 0 {
            let m = audio.iter().map(|s| s.abs()).max().unwrap_or(0);
            if m > peak {
                peak = m;
            }
        }
        if ms + 1 == next_report_ms || ms + 1 == total_ms {
            let wall = wall0.elapsed().as_secs_f64();
            let cyc = unsafe { esp32sim_a_cycles(emu) };
            let jit = unsafe { esp32sim_a_jit_instructions(emu) };
            let rate = unsafe { esp32sim_a_audio_rate(emu) };
            println!(
                "[smoke] emu={:.1}s wall={:.2}s speed={:.2}x frames={} audio={} (rate={} peak={}) jit={}",
                (ms + 1) as f64 / 1000.0,
                wall,
                cyc as f64 / 240e6 / wall.max(0.001),
                frames,
                audio_total,
                rate,
                peak,
                jit
            );
            next_report_ms += 1000;
        }
    }
    let mut line = String::new();
    for pin in 0..22u32 {
        let st = unsafe { esp32sim_a_gpio(emu, pin) };
        if st != 0 && st != u32::MAX {
            line.push_str(&format!(" g{pin}={st:#x}"));
        }
    }
    println!("[smoke] gpio (output|oe|pu|pd):{line}");
    println!(
        "[smoke] i2c transactions: bus0={} bus1={}",
        unsafe { esp32sim_a_i2c_transactions(emu, 0) },
        unsafe { esp32sim_a_i2c_transactions(emu, 1) }
    );
    println!(
        "[smoke] jit_active={} jit_instructions={}",
        unsafe { esp32sim_a_jit_active(emu) },
        unsafe { esp32sim_a_jit_instructions(emu) }
    );
    let mut rep = vec![0u8; 2048];
    let n = unsafe { esp32sim_a_report(emu, rep.as_mut_ptr(), rep.len()) } as usize;
    println!("{}", String::from_utf8_lossy(&rep[..n]));
    let mut logs = vec![0u8; 16384];
    let n = unsafe { esp32sim_a_log_take(emu, logs.as_mut_ptr(), logs.len()) } as usize;
    if n > 0 {
        println!("[smoke] host log:\n{}", String::from_utf8_lossy(&logs[..n]));
    }
    unsafe { esp32sim_a_delete(emu) };
    if let Ok(path) = std::env::var("SMOKE_FRAME") {
        let mut bytes = Vec::with_capacity(frame.len() * 2);
        for &p in &frame {
            bytes.push((p >> 8) as u8);
            bytes.push(p as u8);
        }
        std::fs::write(&path, &bytes).expect("write frame");
        println!("[smoke] frame dump {} bytes -> {}", bytes.len(), path);
    }
    let _ = frame_hash;
}
