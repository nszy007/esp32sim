//! M5Stack Cardputer-Adv (ESP32-S3FN8): ST7789V2 240x135 LCD on GP-SPI2, TCA8418 keyboard
//! controller at I2C0 0x34, BMI270 IMU at 0x69, ES8311 codec at 0x18 with I2S1 TX
//! (BCLK 41, WS 43, DOUT 42). Backlight on GPIO 38, keyboard interrupt on GPIO 11 (active low).
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use esp_periph::i2c::{I2cDevice, Reg8Device};
use esp_soc::board::{BoardEdge, BoardModel, VirtualCycle};
use esp_soc::devices::DcsPanel;

pub const PANEL_W: usize = 240;
pub const PANEL_H: usize = 135;
/// ST7789V2 controller RAM (240 x 320); the Cardputer-Adv glass shows a 240 x 135 window of it.
pub const RAM_W: usize = 240;
pub const RAM_H: usize = 320;

pub const PIN_LCD_DC: u8 = 34;
pub const PIN_LCD_MOSI: u8 = 35;
pub const PIN_LCD_SCLK: u8 = 36;
pub const PIN_LCD_CS: u8 = 37;
pub const PIN_LCD_BL: u8 = 38;
pub const PIN_TCA_INT: u8 = 11;
/// microSD socket on the second SPI bus (CS GPIO12, MOSI GPIO14, MISO GPIO39, SCK GPIO40).
pub const PIN_SD_CS: u8 = 12;
pub const PIN_SD_MOSI: u8 = 14;
pub const PIN_SD_MISO: u8 = 39;
pub const PIN_SD_SCLK: u8 = 40;

/// The Cardputer v1-style 74HC138 GPIO keypad matrix that some firmware (e.g. OnlineFM) scans
/// even on the -Adv: three address outputs (GPIO 8, 9, 11) select one of eight rows, seven column
/// inputs (GPIO 13, 15, 3, 4, 5, 6, 7) read low (against their pull-ups) for a pressed key.
pub const MATRIX_ROW_PINS: [u8; 3] = [8, 9, 11];
pub const MATRIX_COL_PINS: [u8; 7] = [13, 15, 3, 4, 5, 6, 7];

/// The 74HC138 row a key code (see `tca_key_code`) sits on when scanned, and its column bit.
pub fn matrix_row_of(code: u8) -> Option<u8> {
    let key_row = (code % 10).checked_sub(1)?;
    if key_row >= 8 || code / 10 >= 7 {
        return None;
    }
    Some(if key_row < 4 { 7 - key_row } else { 3 - (key_row - 4) })
}

/// Key code for a Cardputer keymap coordinate, as the TCA8418 and the matrix both number it.
pub fn tca_key_code(row: u8, col: u8) -> u8 { (col / 2) * 10 + row + (col % 2) * 4 + 1 }

/// RDDID answer of the Cardputer-Adv ST7789V2 glass (M5GFX probes it bit-banged before SPI2).
const PANEL_ID: [u8; 4] = [0x85, 0x85, 0x52, 0xFF];

/// TCA8418 keypad controller as the firmware drives it: register pointer + auto-increment,
/// key-event count at 0x03, ten FIFO bytes at 0x04..=0x0D, and the KEY_INT status at 0x02.
pub struct Tca8418State {
    pub regs: [u8; 256],
    pub ptr: u8,
    pub first: bool,
    pub fifo: VecDeque<u8>,
    pub reads: u64,
    pub writes: u64,
}

impl Tca8418State {
    pub fn new() -> Self {
        Tca8418State {
            regs: [0u8; 256],
            ptr: 0,
            first: false,
            fifo: VecDeque::new(),
            reads: 0,
            writes: 0,
        }
    }

    /// Queue one key transition in TCA8418 event format: bit 7 = press, bits 0..6 = code.
    pub fn push_key(&mut self, code: u8, down: bool) {
        if self.fifo.len() >= 10 {
            return;
        }
        let ev = (if down { 0x80 } else { 0x00 }) | (code & 0x7f);
        self.fifo.push_back(ev);
        self.regs[0x02] |= 1; // KEY_INT
    }

    pub fn irq_asserted(&self) -> bool {
        !self.fifo.is_empty()
    }

    fn write_reg(&mut self, addr: u8, val: u8) {
        if addr == 0x02 {
            // write-one-to-clear status bits
            self.regs[0x02] &= !val;
            if !self.fifo.is_empty() {
                self.regs[0x02] |= 1;
            }
        } else {
            self.regs[addr as usize] = val;
        }
        self.writes += 1;
    }

    fn read_reg(&mut self) -> u8 {
        let v = if self.ptr == 0x03 {
            (self.fifo.len() as u8) & 0x0f
        } else if (0x04..=0x0d).contains(&self.ptr) {
            self.fifo.pop_front().unwrap_or(0)
        } else {
            self.regs[self.ptr as usize]
        };
        self.ptr = self.ptr.wrapping_add(1);
        v
    }
}

impl Default for Tca8418State {
    fn default() -> Self {
        Self::new()
    }
}

pub struct Tca8418Dev {
    state: Arc<Mutex<Tca8418State>>,
}

impl Tca8418Dev {
    pub fn new(state: Arc<Mutex<Tca8418State>>) -> Self {
        Tca8418Dev { state }
    }
}

impl I2cDevice for Tca8418Dev {
    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.state.lock().unwrap().first = true;
        }
        true
    }

    fn write(&mut self, b: u8) -> bool {
        let mut s = self.state.lock().unwrap();
        if s.first {
            s.ptr = b;
            s.first = false;
        } else {
            let addr = s.ptr;
            s.write_reg(addr, b);
            s.ptr = addr.wrapping_add(1);
        }
        true
    }

    fn read(&mut self) -> u8 {
        let mut s = self.state.lock().unwrap();
        let v = s.read_reg();
        s.reads += 1;
        v
    }
}

pub struct CardputerAdv {
    pub panel: DcsPanel,
    tca: Arc<Mutex<Tca8418State>>,
    gpio_events: u64,
    probe_selected: bool,
    probe_prev_clk: bool,
    probe_cmd: u8,
    probe_bits: u8,
    probe_read_bit: i32,
    probe_level: bool,
    probe_reads: u64,
    release_probe_miso: bool,
    edges: Vec<BoardEdge>,
    frames: u64,
    spi_bytes: [u64; 4],
    /// key codes currently held (both TCA8418 and the legacy GPIO matrix read them)
    keys_down: Vec<u8>,
    /// which matrix column lines are currently driven low (bit i = MATRIX_COL_PINS[i])
    matrix_low_mask: u8,
    /// Card in the SPI microSD socket, when one is inserted.
    sd: Option<esp_periph::sdspi::SdSpiCard>,
    sd_cs_low: bool,
}

impl Default for CardputerAdv {
    fn default() -> Self {
        Self::new()
    }
}

impl CardputerAdv {
    pub fn new() -> Self {
        CardputerAdv {
            panel: DcsPanel::new(RAM_W, RAM_H),
            tca: Arc::new(Mutex::new(Tca8418State::new())),
            gpio_events: 0,
            probe_selected: false,
            probe_prev_clk: false,
            probe_cmd: 0,
            probe_bits: 0,
            probe_read_bit: -1,
            probe_level: false,
            probe_reads: 0,
            release_probe_miso: false,
            edges: Vec::new(),
            frames: 0,
            spi_bytes: [0; 4],
            keys_down: Vec::new(),
            matrix_low_mask: 0,
            sd: None,
            sd_cs_low: false,
        }
    }

    /// A key press/release: recorded for both the TCA8418 at I2C0 0x34 and the legacy GPIO matrix.
    pub fn push_key(&mut self, code: u8, down: bool) {
        if down {
            if !self.keys_down.contains(&code) {
                self.keys_down.push(code);
            }
        } else if let Some(pos) = self.keys_down.iter().position(|&c| c == code) {
            self.keys_down.swap_remove(pos);
        }
        self.tca.lock().unwrap().push_key(code, down);
    }

    /// Drive the matrix column lines for the row the firmware has selected on GPIO 8/9/11.
    fn apply_matrix_row(&mut self, cycle: VirtualCycle, enabled: u64, output: u64) {
        let row_mask = MATRIX_ROW_PINS.iter().fold(0u64, |m, &p| m | (1u64 << p));
        let mut low = 0u8;
        let mut row = 0xffu8;
        if enabled & row_mask == row_mask {
            row = (((output >> 8) & 3) | (((output >> 11) & 1) << 2)) as u8;
            for &code in &self.keys_down {
                if matrix_row_of(code) == Some(row) && code / 10 < 7 {
                    low |= 1 << (code / 10);
                }
            }
        }
        if std::env::var_os("ESP32SIM_MATRIX_LOG").is_some()
            && low != self.matrix_low_mask
        {
            eprintln!("[matrix] cycle={} enabled={:#x} output={:#x} row={} low={:#x} keys={:?}", cycle, enabled, output, row, low, self.keys_down);
        }
        if low != self.matrix_low_mask {
            let changed = low ^ self.matrix_low_mask;
            for (i, &pin) in MATRIX_COL_PINS.iter().enumerate() {
                if changed & (1 << i) != 0 {
                    self.edges.push(BoardEdge { cycle, pin, level: low & (1 << i) == 0 });
                }
            }
            self.matrix_low_mask = low;
        }
    }

    /// The 240 x 135 glass view of the controller GRAM. The firmware addresses the ST7789V2
    /// with M5GFX's panel offsets (40 / 53) inside the 240 x 320 RAM and MADCTL 0xff rotates
    /// it; DcsPanel already applied MADCTL MV/MX/MY to the RAM address, so with ML=1 / MH=1
    /// (the M5GFX configuration) the visible glass pixel (px, py) lives at RAM row
    /// (279 - px), column (186 - py).
    ///
    /// ML (0x10, line address order) and MH (0x04, display data latch order) select the
    /// panel's own scan direction; they do not change the write address like MV/MX/MY do,
    /// but they flip what the glass shows along the row / column axis. Other firmwares use
    /// e.g. MADCTL 0x6c (MY=0, ML=0 instead of both 1): the dropped MY mirrors the write
    /// address and the dropped ML mirrors the scan back, so both axes stay upright. Apply
    /// ML/MH here relative to that baseline so such firmwares show upright too.
    pub fn visible_frame(&self) -> Vec<u16> {
        let p = &self.panel;
        let mut out = vec![0u16; PANEL_W * PANEL_H];
        if p.cols != RAM_W || p.rows != RAM_H {
            let n = out.len().min(p.gram.len());
            out[..n].copy_from_slice(&p.gram[..n]);
            return out;
        }
        // The panel RAM word is handed to the host as sent (the Cardputer-Adv firmware's own
        // palette: orange lines/text). Do not apply the MADCTL BGR swap here: that produced the
        // wrong (blue) theme compared with the real firmware look.
        let flip_row = p.madctl & 0x10 == 0; // ML=0: scan the other way along the RAM rows
        let flip_col = p.madctl & 0x04 == 0; // MH=0: scan the other way along the RAM columns
        for py in 0..PANEL_H {
            let col = 186 - py;
            let col = if flip_col { RAM_W - 1 - col } else { col };
            for px in 0..PANEL_W {
                let row = 279 - px;
                let row = if flip_row { RAM_H - 1 - row } else { row };
                out[py * PANEL_W + px] = p.gram[row * RAM_W + col];
            }
        }
        out
    }

    fn probe_clock(&mut self, cycle: VirtualCycle, enabled: u64, output: u64, dc_high: bool, data_high: bool) {
        let cs_low_driven = (enabled & (1u64 << PIN_LCD_CS)) != 0 && (output & (1u64 << PIN_LCD_CS)) == 0;
        let clk_driven = (enabled & (1u64 << PIN_LCD_SCLK)) != 0;
        let clk_high = (output & (1u64 << PIN_LCD_SCLK)) != 0;
        if !cs_low_driven || !clk_driven {
            if self.probe_selected && self.probe_read_bit >= 0 && self.probe_level {
                self.probe_level = false;
                self.edges.push(BoardEdge { cycle, pin: PIN_LCD_MOSI, level: false });
            }
            if self.probe_selected && self.probe_read_bit >= 0 {
                self.release_probe_miso = true;
            }
            self.probe_selected = false;
            return;
        }
        if !self.probe_selected {
            self.probe_selected = true;
            self.probe_prev_clk = false;
            self.probe_bits = 0;
            self.probe_cmd = 0;
            self.probe_read_bit = -1;
        }
        if clk_high && !self.probe_prev_clk {
            if !dc_high {
                self.probe_cmd = (self.probe_cmd << 1) | u8::from(data_high);
                self.probe_bits = self.probe_bits.wrapping_add(1);
            } else if self.probe_bits == 8 && self.probe_cmd == 0x04 {
                if self.probe_read_bit < 0 {
                    self.probe_reads += 1;
                }
                self.probe_read_bit += 1;
                let idx = self.probe_read_bit as usize;
                if idx < PANEL_ID.len() * 8 {
                    let bit = (PANEL_ID[idx >> 3] & (0x80 >> (idx & 7))) != 0;
                    if bit != self.probe_level {
                        self.probe_level = bit;
                        self.edges.push(BoardEdge { cycle, pin: PIN_LCD_MOSI, level: bit });
                    }
                }
            }
        }
        self.probe_prev_clk = clk_high;
    }

    fn lcd_bytes(&mut self, data: &[u8]) {
        let before = self.panel.pixels_written;
        for &b in data {
            self.panel.byte(b);
        }
        if self.panel.pixels_written != before {
            self.frames += 1;
        }
    }

    /// A rising edge on the microSD chip select releases the card's transaction state.
    fn track_sd_cs(&mut self, changes: &[(u8, bool)]) {
        for &(pin, level) in changes {
            if pin == PIN_SD_CS {
                if self.sd_cs_low && level {
                    if let Some(sd) = &mut self.sd {
                        sd.deselect();
                    }
                }
                self.sd_cs_low = !level;
            }
        }
    }
}

impl BoardModel for CardputerAdv {
    fn name(&self) -> &'static str {
        "cardputer-adv"
    }

    fn gpio_changes(&mut self, changes: &[(u8, bool)]) {
        self.gpio_events += changes.len() as u64;
        self.track_sd_cs(changes);
        for &(pin, level) in changes {
            if pin == PIN_LCD_DC {
                self.panel.dc = level;
            }
        }
    }

    fn gpio_output_at(&mut self, cycle: VirtualCycle, changes: &[(u8, bool)], enabled: u64, output: u64) {
        self.track_sd_cs(changes);
        for &(pin, level) in changes {
            if pin == PIN_LCD_DC {
                self.panel.dc = level;
            }
        }
        self.gpio_events += changes.len() as u64;
        let dc_high = (output & (1u64 << PIN_LCD_DC)) != 0;
        let data_high = (output & (1u64 << PIN_LCD_MOSI)) != 0;
        self.probe_clock(cycle, enabled, output, dc_high, data_high);
        self.apply_matrix_row(cycle, enabled, output);
    }

    fn uses_spi_pins(&self) -> bool {
        true
    }

    fn spi_tx(&mut self, host: u8, data: &[u8]) {
        if (host as usize) < 4 { self.spi_bytes[host as usize] += data.len() as u64; }
        if host == 3 {
            self.lcd_bytes(data);
        } else if host == 2 {
            if let Some(sd) = &mut self.sd {
                for &b in data {
                    sd.byte(b);
                }
            }
        }
    }

    fn spi_transfer(&mut self, host: u8, tx: &[u8], rx_len: usize) -> Vec<u8> {
        if (host as usize) < 4 { self.spi_bytes[host as usize] += tx.len() as u64; }
        if host == 3 {
            self.lcd_bytes(tx);
            return vec![0xff; rx_len];
        }
        if host == 2 {
            if let Some(sd) = &mut self.sd {
                return sd.transfer(tx, rx_len);
            }
            return vec![0xff; rx_len];
        }
        vec![0xff; rx_len]
    }

    /// Route a pin-aware SPI transaction by chip select: the microSD socket listens on CS
    /// GPIO12, the ST7789V2 panel on CS GPIO37 (M5GFX drives it on SPI3). Other chips selects
    /// on the bus are unselected and read high.
    fn spi_transfer_pins(&mut self, host: u8, pins: esp_soc::board::SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> {
        if (host as usize) < 4 { self.spi_bytes[host as usize] += tx.len() as u64; }
        if pins.cs & (1u64 << PIN_SD_CS) != 0 {
            if let Some(sd) = &mut self.sd {
                return sd.transfer(tx, rx_len);
            }
            return vec![0xff; rx_len];
        }
        if pins.cs & (1u64 << PIN_LCD_CS) != 0 || host == 3 {
            self.lcd_bytes(tx);
            return vec![0xff; rx_len];
        }
        vec![0xff; rx_len]
    }

    fn attach_sd_store(&mut self, store: Box<dyn esp_periph::sdmmc::SdStore>) -> Result<String, String> {
        let card = esp_periph::sdspi::SdSpiCard::new(store)?;
        let blocks = card.blocks();
        self.sd = Some(card);
        Ok(format!(
            "SPI microSD on CS=GPIO12: {} blocks ({} MiB)",
            blocks,
            blocks * 512 / (1 << 20)
        ))
    }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        vec![
            (0, 0x18, Box::new(Reg8Device::new("es8311", &[(0xfd, 0x83), (0xfe, 0x11)]))),
            (0, 0x34, Box::new(Tca8418Dev::new(self.tca.clone()))),
            (0, 0x69, Box::new(Reg8Device::new("bmi270", &[(0x00, 0x24)]))),
        ]
    }

    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> {
        Some((PANEL_W as u32, PANEL_H as u32, self.visible_frame(), self.panel.pixels_written))
    }

    fn display_version(&self) -> u64 {
        self.panel.pixels_written
    }

    fn display_frames(&self) -> u64 {
        self.panel.frames
    }

    fn gram(&self) -> Option<(Vec<u16>, usize, usize)> {
        Some((self.panel.gram.clone(), self.panel.cols, self.panel.rows))
    }

    fn key_event(&mut self, code: u8, down: bool) -> bool {
        self.push_key(code, down);
        true
    }

    /// The LiPo battery (1750 mAh) feeds a 1:1 divider into GPIO10 / ADC1 channel 9; M5Unified
    /// reads the pad, doubles it (`_adc_ratio = 2.0`) and maps 3300..4150 mV to 0..100 %. Holding
    /// the pad at 2.10 V models a full 4.2 V battery, so M5Unified's Power reports 100 % instead
    /// of an empty pack.
    fn analog_inputs(&self) -> &'static [(u8, f32)] {
        &[(10, 2.10)]
    }

    fn input_levels(&self) -> Vec<(u8, bool)> {
        let irq = self.tca.lock().unwrap().irq_asserted();
        vec![
            (8, true),
            (9, true),
            (5, false),
            (6, false),
            (PIN_TCA_INT, !irq),
            (PIN_LCD_MOSI, self.probe_level),
        ]
        .into_iter()
        .chain(MATRIX_COL_PINS.iter().map(|&p| (p, self.matrix_low_mask & (1 << MATRIX_COL_PINS.iter().position(|&q| q == p).unwrap_or(0)) == 0)))
        .collect()
    }

    fn released_inputs(&mut self) -> Vec<u8> {
        if self.release_probe_miso {
            self.release_probe_miso = false;
            vec![PIN_LCD_MOSI]
        } else {
            Vec::new()
        }
    }

    fn take_edges(&mut self) -> Vec<BoardEdge> {
        std::mem::take(&mut self.edges)
    }

    fn named_pin(&self, name: &str) -> Option<u8> {
        match name {
            "g0" | "btn_g0" | "boot" => Some(0),
            "tca_int" | "kb_int" => Some(PIN_TCA_INT),
            _ => None,
        }
    }

    fn report(&self) -> String {
        let p = &self.panel;
        let tca = self.tca.lock().unwrap();
        format!(
            "[emu] cardputer-adv: lcd {} RAMWR, {} pixels, madctl={:#x} inverted={} on={} colmod={:#x}; probe reads {}; gpio events {}; tca reads {} writes {} fifo {}\n",
            p.frames, p.pixels_written, p.madctl, p.inverted, p.on, p.colmod,
            self.probe_reads, self.gpio_events,
            tca.reads, tca.writes, tca.fifo.len()
        ) + &format!("[emu] spi bytes per host: {:?}\n", self.spi_bytes)
            + &self.sd.as_ref().map_or_else(String::new, |sd| {
                format!(
                    "[sdspi] {} commands, {} blocks read, {} blocks written\n",
                    sd.commands,
                    sd.blocks_read(),
                    sd.blocks_written()
                )
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd(panel: &mut DcsPanel, c: u8, args: &[u8]) {
        panel.dc = false;
        panel.byte(c);
        panel.dc = true;
        for &b in args {
            panel.byte(b);
        }
    }

    /// The same M5GFX host frame (offsets 40/53, 240x135, x fastest) written with MADCTL 0xff
    /// (OnlineFM: MY=MX=MV=ML=1) and MADCTL 0x6c (MX=MV=MH|RGB only, MY=ML=0) must produce the
    /// same upright glass picture: 0x6c drops the write-side MY mirror but also flips ML scan.
    fn fill_host_frame(madctl: u8) -> Vec<u16> {
        let mut b = CardputerAdv::new();
        cmd(&mut b.panel, 0x36, &[madctl]);
        cmd(&mut b.panel, 0x2a, &[0x00, 0x28, 0x01, 0x17]); // 40..279
        cmd(&mut b.panel, 0x2b, &[0x00, 0x35, 0x00, 0xbb]); // 53..187
        cmd(&mut b.panel, 0x2c, &[]);
        for y in 0..135u16 {
            for x in 0..240u16 {
                // high byte tags the host x, low byte tags the host y (XOR 0x55 keeps it visible)
                b.panel.byte(x as u8);
                b.panel.byte((y as u8) ^ 0x55);
            }
        }
        b.visible_frame()
    }

    #[test]
    fn madctl_0x6c_and_0xff_show_the_same_upright_frame() {
        let a = fill_host_frame(0xff);
        let b = fill_host_frame(0x6c);
        assert_eq!(a, b);
        // And the picture is actually upright: glass (px, py) carries host pixel (px, py).
        for py in 0..135usize {
            for px in 0..240usize {
                let expect = u16::from_be_bytes([px as u8, (py as u8) ^ 0x55]);
                assert_eq!(a[py * 240 + px], expect, "pixel ({px},{py})");
            }
        }
    }
}
