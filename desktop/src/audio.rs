//! Host audio output: guest I2S PCM (mono, 48 kHz) is pushed into a ring and played through the
//! default Windows output device via cpal. Kept deliberately simple — the native core is slower
//! than real time on x64, so gaps are filled with silence rather than time-stretched.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::SampleFormat;

pub struct AudioBus {
    ring: Mutex<VecDeque<f32>>,
    capacity: usize,
}

impl AudioBus {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            ring: Mutex::new(VecDeque::with_capacity(24_000)),
            capacity: 24_000, // 0.5 s at 48 kHz; excess is dropped
        })
    }

    pub fn push_i16(&self, samples: &[i16]) {
        if samples.is_empty() {
            return;
        }
        let mut r = self.ring.lock().unwrap();
        let room = self.capacity.saturating_sub(r.len());
        for &s in samples.iter().take(room) {
            r.push_back(s as f32 / 32768.0);
        }
    }

    pub fn push_f32(&self, samples: &[f32]) {
        let mut r = self.ring.lock().unwrap();
        let room = self.capacity.saturating_sub(r.len());
        for &s in samples.iter().take(room) {
            r.push_back(s);
        }
    }

    fn next(&self) -> Option<f32> {
        self.ring.lock().unwrap().pop_front()
    }
}

struct Puller {
    phase: f64,
    last: f32,
}

impl Puller {
    fn render(&mut self, bus: &AudioBus, frames: usize, step: f64, gain: f32, out: &mut [f32]) {
        for v in out.iter_mut().take(frames) {
            self.phase += step;
            while self.phase >= 1.0 {
                self.phase -= 1.0;
                self.last = bus.next().unwrap_or(0.0);
            }
            *v = self.last * gain;
        }
    }
}

pub struct HostAudio {
    _stream: cpal::Stream,
    pub rate: u32,
}

/// Start playing from `bus`. `gain` is an f32 bit-pattern (0.0..=1.0).
pub fn start(bus: Arc<AudioBus>, gain: Arc<AtomicU32>) -> Result<HostAudio, String> {
    let host = cpal::default_host();
    let device = host
        .default_output_device()
        .ok_or_else(|| "未找到音频输出设备".to_string())?;
    let supported = device
        .default_output_config()
        .map_err(|e| format!("读取默认输出配置失败: {e}"))?;
    let format = supported.sample_format();
    let config: cpal::StreamConfig = supported.into();
    let out_rate = config.sample_rate.0;
    let channels = config.channels.max(1) as usize;
    let step = 48_000.0 / out_rate as f64;

    let make_puller = || Arc::new(Mutex::new(Puller { phase: 0.0, last: 0.0 }));

    let stream = match format {
        SampleFormat::F32 => {
            let p = make_puller();
            let bus = bus.clone();
            device
                .build_output_stream(
                    &config,
                    move |data: &mut [f32], _| {
                        let frames = data.len() / channels;
                        let g = f32::from_bits(gain.load(Ordering::Relaxed));
                        let mut mono = vec![0f32; frames];
                        p.lock().unwrap().render(&bus, frames, step, g, &mut mono);
                        for (i, frame) in data.chunks_mut(channels).enumerate() {
                            let s = mono.get(i).copied().unwrap_or(0.0);
                            for c in frame.iter_mut() {
                                *c = s;
                            }
                        }
                    },
                    |e| eprintln!("[audio] stream error: {e}"),
                    None,
                )
                .map_err(|e| format!("打开音频流失败: {e}"))?
        }
        SampleFormat::I16 => {
            let p = make_puller();
            let bus = bus.clone();
            device
                .build_output_stream(
                    &config,
                    move |data: &mut [i16], _| {
                        let frames = data.len() / channels;
                        let g = f32::from_bits(gain.load(Ordering::Relaxed));
                        let mut mono = vec![0f32; frames];
                        p.lock().unwrap().render(&bus, frames, step, g, &mut mono);
                        for (i, frame) in data.chunks_mut(channels).enumerate() {
                            let s = (mono.get(i).copied().unwrap_or(0.0).clamp(-1.0, 1.0) * 32767.0) as i16;
                            for c in frame.iter_mut() {
                                *c = s;
                            }
                        }
                    },
                    |e| eprintln!("[audio] stream error: {e}"),
                    None,
                )
                .map_err(|e| format!("打开音频流失败: {e}"))?
        }
        SampleFormat::U16 => {
            let p = make_puller();
            let bus = bus.clone();
            device
                .build_output_stream(
                    &config,
                    move |data: &mut [u16], _| {
                        let frames = data.len() / channels;
                        let g = f32::from_bits(gain.load(Ordering::Relaxed));
                        let mut mono = vec![0f32; frames];
                        p.lock().unwrap().render(&bus, frames, step, g, &mut mono);
                        for (i, frame) in data.chunks_mut(channels).enumerate() {
                            let s = ((mono.get(i).copied().unwrap_or(0.0).clamp(-1.0, 1.0) * 0.5 + 0.5) * 65535.0) as u16;
                            for c in frame.iter_mut() {
                                *c = s;
                            }
                        }
                    },
                    |e| eprintln!("[audio] stream error: {e}"),
                    None,
                )
                .map_err(|e| format!("打开音频流失败: {e}"))?
        }
        other => return Err(format!("不支持的输出采样格式: {other:?}")),
    };
    stream.play().map_err(|e| format!("启动音频输出失败: {e}"))?;
    Ok(HostAudio { _stream: stream, rate: out_rate })
}

/// Synthesize a short mechanical key click into the ring (host-side switch sound).
pub fn push_key_click(bus: &AudioBus, gain: f32) {
    let mut buf = [0f32; 480];
    for (i, v) in buf.iter_mut().enumerate() {
        let t = i as f32 / 48_000.0;
        let env = (-t * 420.0).exp();
        // Tiny noisy knock: two decaying partials
        *v = env * ((2.0 * std::f32::consts::PI * 1850.0 * t).sin() * 0.55
            + (2.0 * std::f32::consts::PI * 3900.0 * t).sin() * 0.25) * 0.22 * gain;
    }
    bus.push_f32(&buf);
}
