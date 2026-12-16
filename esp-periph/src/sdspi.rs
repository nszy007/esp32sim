//! SD card in SPI mode behind a board's SPI socket (the Cardputer-Adv microSD wiring).
//!
//! Byte-oriented protocol state machine: commands (`0x40 | index`, 4-byte argument, CRC byte),
//! R1 / R2 / R3 / R6 / R7 responses, single and multiple block reads (`0xFE` data token) and
//! writes (`0xFE` / `0xFC` tokens, data response `0x05`, stop token `0xFD`), plus the register
//! commands common SD/Arduino drivers issue (`CMD8`, `CMD55/ACMD41`, `CMD58`, `CMD59`, `CMD9`,
//! `CMD10`, `CMD13`, `CMD16`, `CMD17/18/24/25`, `CMD12`, `CMD23`, `CMD6`, `ACMD13`, `ACMD51`,
//! `CMD32/33/38`).
//!
//! Storage is a [`SdStore`] (an image file or memory), read and written one 512-byte block at a
//! time on demand — the card never holds the image in RAM.
//!
//! Responses are queued so that the byte produced on a clock reflects state from *before* the
//! MOSI byte of that clock was consumed; a command's response begins on the clock after its
//! sixth byte (with one 0xFF filler byte, matching real cards and the usual 1-byte response
//! delay hosts tolerate).

use std::collections::VecDeque;

use crate::sdmmc::SdStore;

const BLOCK: usize = 512;
const OCR_VOLTAGE: u32 = 0x00ff_8000;
const OCR_CCS: u32 = 1 << 30;
const OCR_READY: u32 = 1 << 31;
/// CSD TRAN_SPEED: 25 MHz default, 50 MHz once high speed is selected.
const TRAN_SPEED_DS: u32 = 0x32;
const TRAN_SPEED_HS: u32 = 0x5a;
/// CSD CCC: classes 0, 2, 4, 5, 8 and 10 (same set as the native `SdCard`).
const CCC: u32 = 0x535;
const RCA: u16 = 0xe624;

fn set_bits(buf: &mut [u8], hi: u32, lo: u32, v: u32) {
    let total = buf.len() as u32 * 8;
    for (k, bit) in (lo..=hi).enumerate() {
        let byte = ((total - 1 - bit) / 8) as usize;
        if v >> k & 1 != 0 {
            buf[byte] |= 1 << (bit % 8);
        } else {
            buf[byte] &= !(1 << (bit % 8));
        }
    }
}

/// x^7 + x^3 + 1 (SD spec §4.5).
fn crc7(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in data {
        for i in (0..8).rev() {
            let bit = (b >> i) & 1 ^ (crc >> 6) & 1;
            crc = (crc << 1) & 0x7f;
            if bit != 0 {
                crc ^= 0x09;
            }
        }
    }
    crc
}

/// SD data CRC16 (CCITT, x^16 + x^12 + x^5 + 1), zero initial value.
fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

fn with_crc7(v: u128) -> u128 {
    let bytes = v.to_be_bytes();
    (v & !0xff) | (u128::from(crc7(&bytes[..15])) << 1) | 1
}

struct ReadStream {
    next_lba: u64,
    /// `None`: continue until CMD12 (CMD18); `Some(n)`: `n` blocks left to load.
    remaining: Option<u32>,
}

enum WriteState {
    WaitToken { lba: u64, multi: bool },
    Data { lba: u64, buf: Vec<u8>, crc_left: u8, multi: bool },
}

pub struct SdSpiCard {
    store: Box<dyn SdStore>,
    blocks: u64,
    idle: bool,
    initialized: bool,
    if_cond: bool,
    high_speed: bool,
    app_cmd: bool,
    block_count: Option<u32>,
    erase: (Option<u64>, Option<u64>),
    cmd: [u8; 6],
    cmd_len: u8,
    out: VecDeque<u8>,
    read: Option<ReadStream>,
    write: Option<WriteState>,
    written: u32,
    serial: u32,
    pub commands: u64,
    pub blocks_read: u64,
    pub blocks_written: u64,
}

impl SdSpiCard {
    /// A card backed by `store`; its size is rounded down to the 512 KiB CSD C_SIZE unit.
    pub fn new(store: Box<dyn SdStore>) -> Result<Self, String> {
        let units = store.len() / (512 << 10);
        if units == 0 {
            return Err(format!(
                "SD card image needs at least 512 KiB, this one has {} bytes",
                store.len()
            ));
        }
        if units > 1 << 22 {
            return Err("SD card image is limited to 2 TiB (CSD C_SIZE)".into());
        }
        let blocks = units * 1024;
        let serial = (blocks as u32).wrapping_mul(0x9e37_79b9) ^ 0x5d1c_0b17;
        Ok(SdSpiCard {
            store,
            blocks,
            idle: true,
            initialized: false,
            if_cond: false,
            high_speed: false,
            app_cmd: false,
            block_count: None,
            erase: (None, None),
            cmd: [0; 6],
            cmd_len: 0,
            out: VecDeque::new(),
            read: None,
            write: None,
            written: 0,
            serial,
            commands: 0,
            blocks_read: 0,
            blocks_written: 0,
        })
    }

    pub fn blocks(&self) -> u64 {
        self.blocks
    }

    pub fn blocks_read(&self) -> u64 {
        self.blocks_read
    }

    pub fn blocks_written(&self) -> u64 {
        self.blocks_written
    }

    /// CID (SD spec §5.2), same identity as the native `SdCard` defaults.
    fn cid(&self) -> u128 {
        let mut v = (u16::from_be_bytes(*b"ES") as u128) << 104;
        for (i, &ch) in b"SIMSD".iter().enumerate() {
            v |= (ch as u128) << (96 - 8 * i);
        }
        let date = ((2024u128 - 2000) << 4) | 1;
        v |= 0x10u128 << 56 | (self.serial as u128) << 24 | date << 8;
        with_crc7(v)
    }

    /// CSD version 2.0 (SD spec §5.3.3), same layout as the native `SdCard`.
    fn csd(&self) -> u128 {
        let c_size = (self.blocks / 1024 - 1) as u128;
        let speed = if self.high_speed { TRAN_SPEED_HS } else { TRAN_SPEED_DS } as u128;
        let v = 1u128 << 126
            | 0x0e << 112
            | speed << 96
            | (CCC as u128) << 84
            | 9 << 80
            | c_size << 48
            | 1 << 46
            | 0x7f << 39
            | 2 << 26
            | 9 << 22;
        with_crc7(v)
    }

    /// SCR (SD spec §5.6): structure 1.0, SD_SPEC 2, bus widths 1 and 4, CMD23 supported.
    fn scr(&self) -> [u8; 8] {
        [0x02, 0x35, 0x80, 0x02, 0, 0, 0, 0]
    }

    /// SD status (SD spec §4.10.2): 1-bit bus, class 10, AU 4 MiB.
    fn ssr(&self) -> Vec<u8> {
        let mut s = vec![0u8; 64];
        set_bits(&mut s, 511, 510, 0); // 1-bit bus width (D0)
        set_bits(&mut s, 447, 440, 0x04);
        set_bits(&mut s, 431, 428, 0x9);
        s
    }

    /// The 64-byte switch function status (SD spec §4.3.10): group 1 offers default and high
    /// speed, the others their default function only.
    fn switch_status(&mut self, arg: u32) -> Vec<u8> {
        let set = arg & (1 << 31) != 0;
        let supported = |g: u32, f: u32| f == 0 || (g == 1 && f == 1);
        let mut chosen = [0u32; 7];
        let mut ok = true;
        for g in 1..=6u32 {
            let f = arg >> (4 * (g - 1)) & 0xf;
            chosen[g as usize] = if f == 0xf {
                if g == 1 { self.high_speed as u32 } else { 0 }
            } else if supported(g, f) {
                f
            } else {
                ok = false;
                0xf
            };
        }
        if set && ok {
            self.high_speed = chosen[1] == 1;
        }
        let mut s = vec![0u8; 64];
        set_bits(&mut s, 511, 496, 100);
        for g in 1..=6u32 {
            let lo = 400 + 16 * (g - 1);
            set_bits(&mut s, lo + 15, lo, if g == 1 { 0x8003 } else { 0x8001 });
            let sel = 376 + 4 * (g - 1);
            set_bits(&mut s, sel + 3, sel, chosen[g as usize]);
        }
        set_bits(&mut s, 375, 368, 1);
        s
    }

    /// Chip select released: abandon a partial command or data phase, keep card state.
    pub fn deselect(&mut self) {
        // APP_CMD (a pending CMD55) survives chip-select high between two transactions,
        // as on silicon; only abort the byte framing and any data phase.
        self.cmd_len = 0;
        self.out.clear();
        self.read = None;
        self.write = None;
    }

    /// Clock `max(tx.len(), rx_len)` bytes full duplex; returns the MISO bytes the host latches.
    pub fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let mut rx = Vec::with_capacity(rx_len);
        let n = tx.len().max(rx_len);
        for i in 0..n {
            let mosi = tx.get(i).copied().unwrap_or(0xFF);
            let miso = self.byte(mosi);
            if i < rx_len {
                rx.push(miso);
            }
        }
        rx
    }

    /// One SPI clock: the outgoing byte reflects state before this MOSI byte is consumed.
    pub fn byte(&mut self, tx: u8) -> u8 {
        self.refill_read();
        let miso = self.out.pop_front().unwrap_or(0xFF);
        self.consume(tx);
        miso
    }

    fn r1(&self) -> u8 {
        if self.idle { 0x01 } else { 0x00 }
    }

    fn respond(&mut self, body: &[u8]) {
        // One response-delay byte (0xFF) before R1; see the module comment.
        self.out.push_back(0xFF);
        self.out.extend(body.iter().copied());
    }

    fn respond_data_block(&mut self, r1: u8, extra: &[u8], data: &[u8]) {
        self.out.push_back(0xFF);
        self.out.push_back(r1);
        self.out.extend(extra.iter().copied());
        self.out.push_back(0xFE);
        self.out.extend(data.iter().copied());
        let crc = crc16(data);
        self.out.push_back((crc >> 8) as u8);
        self.out.push_back(crc as u8);
    }

    /// If a read stream is active and the output queue is empty, queue its next block.
    fn refill_read(&mut self) {
        if !self.out.is_empty() {
            return;
        }
        let Some(rs) = self.read.as_ref() else { return };
        if rs.remaining == Some(0) {
            self.read = None;
            return;
        }
        let mut buf = [0u8; BLOCK];
        if self.store.read(rs.next_lba, &mut buf).is_err() {
            self.read = None;
            return;
        }
        self.blocks_read += 1;
        let crc = crc16(&buf);
        self.out.push_back(0xFE);
        self.out.extend(buf.iter().copied());
        self.out.push_back((crc >> 8) as u8);
        self.out.push_back(crc as u8);
        let next = rs.next_lba + 1;
        match rs.remaining {
            Some(1) => self.read = None,
            Some(n) => self.read = Some(ReadStream { next_lba: next, remaining: Some(n - 1) }),
            None => self.read = Some(ReadStream { next_lba: next, remaining: None }),
        }
    }

    fn consume(&mut self, tx: u8) {
        if self.cmd_len > 0 {
            self.cmd[self.cmd_len as usize] = tx;
            self.cmd_len += 1;
            if self.cmd_len == 6 {
                let c = self.cmd;
                self.cmd_len = 0;
                let arg = u32::from_be_bytes([c[1], c[2], c[3], c[4]]);
                self.exec(c[0] & 0x3f, arg);
            }
            return;
        }

        let writing_data = matches!(&self.write, Some(WriteState::Data { .. }));
        if !writing_data && (tx & 0xC0) == 0x40 {
            // Command start: abort any stream and pending response bytes.
            self.out.clear();
            self.read = None;
            if !matches!(&self.write, Some(WriteState::Data { .. })) {
                self.write = None;
            }
            self.cmd[0] = tx;
            self.cmd_len = 1;
            return;
        }

        let Some(state) = self.write.take() else { return };
        match state {
            WriteState::WaitToken { lba, multi } => {
                if tx == 0xFE || tx == 0xFC {
                    self.write = Some(WriteState::Data {
                        lba,
                        buf: Vec::with_capacity(BLOCK),
                        crc_left: 2,
                        multi,
                    });
                } else if tx == 0xFD {
                    // Stop transmission token ends a multi-block write.
                } else {
                    self.write = Some(WriteState::WaitToken { lba, multi });
                }
            }
            WriteState::Data { lba, mut buf, crc_left, multi } => {
                if buf.len() < BLOCK {
                    buf.push(tx);
                    self.write = Some(WriteState::Data { lba, buf, crc_left, multi });
                } else if crc_left > 1 {
                    self.write = Some(WriteState::Data { lba, buf, crc_left: crc_left - 1, multi });
                } else {
                    let mut block = [0u8; BLOCK];
                    block.copy_from_slice(&buf[..BLOCK]);
                    let ok = self.store.write(lba, &block).is_ok();
                    if ok {
                        self.blocks_written += 1;
                        self.written += 1;
                        self.out.push_back(0x05);
                    } else {
                        self.out.push_back(0x0D);
                    }
                    if multi {
                        self.write = Some(WriteState::WaitToken { lba: lba + 1, multi: true });
                    }
                }
            }
        }
    }

    fn exec(&mut self, cmd: u8, arg: u32) {
        self.commands += 1;
        let app = std::mem::take(&mut self.app_cmd);
        let r1 = self.r1();
        match (cmd, app) {
            (0, _) => {
                self.idle = true;
                self.initialized = false;
                self.if_cond = false;
                self.high_speed = false;
                self.app_cmd = false;
                self.block_count = None;
                self.erase = (None, None);
                self.read = None;
                self.write = None;
                self.out.clear();
                self.respond(&[0x01]);
            }
            (8, _) => {
                if self.idle {
                    self.if_cond = true;
                    self.respond(&[
                        0x01,
                        (arg >> 24) as u8,
                        (arg >> 16) as u8,
                        (arg >> 8) as u8,
                        arg as u8,
                    ]);
                } else {
                    self.respond(&[r1 | 0x04]);
                }
            }
            (55, _) => {
                self.app_cmd = true;
                self.respond(&[r1]);
            }
            (41, true) => {
                // ACMD41: the card leaves idle state and reports ready.
                self.idle = false;
                self.initialized = true;
                self.app_cmd = false;
                self.respond(&[0x00]);
            }
            (58, _) => {
                let ocr = OCR_READY | OCR_CCS | OCR_VOLTAGE;
                self.respond(&[
                    r1,
                    (ocr >> 24) as u8,
                    (ocr >> 16) as u8,
                    (ocr >> 8) as u8,
                    ocr as u8,
                ]);
            }
            (59, _) | (16, _) | (6, true) | (23, true) | (42, true) => {
                // CRC on/off (we accept either and always compute CRC16), SET_BLOCKLEN,
                // ACMD6 bus width, ACMD23 pre-erase count, ACMD42 card-detect clear.
                self.respond(&[r1]);
            }
            (13, false) => {
                // R2: R1 plus a second status byte.
                self.respond(&[r1, 0x00]);
            }
            (13, true) => {
                // ACMD13 SD status: extra status byte after R1, then a 64-byte block.
                let ssr = self.ssr();
                let mut body = vec![r1, 0x00, 0xFE];
                body.extend_from_slice(&ssr);
                let crc = crc16(&ssr);
                body.push((crc >> 8) as u8);
                body.push(crc as u8);
                self.respond(&body);
            }
            (51, true) => {
                let scr = self.scr();
                self.respond_data_block(r1, &[], &scr);
            }
            (6, false) => {
                let status = self.switch_status(arg);
                self.respond_data_block(r1, &[], &status);
            }
            (9, _) => {
                let csd = self.csd().to_be_bytes();
                self.respond_data_block(r1, &[], &csd);
            }
            (10, _) | (2, _) => {
                let cid = self.cid().to_be_bytes();
                self.respond_data_block(r1, &[], &cid);
            }
            (3, _) => {
                // R6: R1 plus the 16-bit relative card address (in a 4-byte response word).
                self.respond(&[r1, (RCA >> 8) as u8, RCA as u8, 0x00]);
            }
            (7, _) | (15, _) | (4, _) => {
                self.respond(&[r1]);
            }
            (12, _) => {
                self.read = None;
                self.write = None;
                self.out.clear();
                self.respond(&[r1]);
            }
            (17, _) | (18, _) => {
                let blocks = self.blocks;
                if self.idle || arg as u64 >= blocks {
                    self.respond(&[r1 | 0x04]);
                    return;
                }
                let remaining = if cmd == 17 { Some(1) } else { self.block_count.take() };
                self.read = Some(ReadStream {
                    next_lba: arg as u64,
                    remaining,
                });
                self.respond(&[r1]);
            }
            (23, false) => {
                self.block_count = if arg == 0 { None } else { Some(arg) };
                self.respond(&[r1]);
            }
            (24, _) | (25, _) => {
                let blocks = self.blocks;
                if self.idle || arg as u64 >= blocks {
                    self.respond(&[r1 | 0x04]);
                    return;
                }
                self.block_count.take();
                self.write = Some(WriteState::WaitToken {
                    lba: arg as u64,
                    multi: cmd == 25,
                });
                self.respond(&[r1]);
            }
            (32, _) | (33, _) => {
                if arg as u64 >= self.blocks {
                    self.respond(&[r1 | 0x04]);
                    return;
                }
                if cmd == 32 {
                    self.erase = (Some(arg as u64), None);
                } else {
                    self.erase.1 = Some(arg as u64);
                }
                self.respond(&[r1]);
            }
            (38, _) => {
                if let (Some(lo), Some(hi)) = self.erase {
                    if lo <= hi && self.store.erase(lo, hi).is_err() {
                        self.respond(&[r1 | 0x01]);
                        return;
                    }
                }
                self.respond(&[r1]);
            }
            _ => {
                self.respond(&[r1 | 0x04]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sdmmc::MemStore;

    fn ncr(s: &mut SdSpiCard) -> u8 {
        // SdFat discards one filler byte and then polls until bit 7 clears.
        assert_eq!(s.byte(0xFF), 0xFF);
        for _ in 0..16 {
            let b = s.byte(0xFF);
            if b & 0x80 == 0 {
                return b;
            }
        }
        0xFF
    }

    fn cmd(s: &mut SdSpiCard, idx: u8, arg: u32) -> u8 {
        let bytes = [0x40 | idx, (arg >> 24) as u8, (arg >> 16) as u8, (arg >> 8) as u8, arg as u8, 0x95];
        for &b in &bytes {
            assert_eq!(s.byte(b), 0xFF);
        }
        ncr(s)
    }

    fn open_card() -> SdSpiCard {
        let mut card = SdSpiCard::new(Box::new(MemStore(vec![0u8; 4 << 20]))).unwrap();
        assert_eq!(cmd(&mut card, 0, 0), 0x01);
        assert_eq!(cmd(&mut card, 59, 1), 0x01);
        // CMD8: R1 then 4-byte echo.
        let mut bytes = [0x48, 0, 0, 0x01, 0xAA, 0x87];
        for &b in &bytes { assert_eq!(card.byte(b), 0xFF); }
        assert_eq!(ncr(&mut card), 0x01);
        for (got, want) in [(card.byte(0xFF), 0x00), (card.byte(0xFF), 0x00), (card.byte(0xFF), 0x01), (card.byte(0xFF), 0xAA)] {
            assert_eq!(got, want);
        }
        // CMD55 + ACMD41.
        assert_eq!(cmd(&mut card, 55, 0), 0x01);
        assert_eq!(cmd(&mut card, 41, 1 << 30), 0x00);
        // CMD58: R1 + OCR (CCS = bit 30).
        bytes = [0x7A, 0, 0, 0, 0, 0x95];
        for &b in &bytes { assert_eq!(card.byte(b), 0xFF); }
        assert_eq!(ncr(&mut card), 0x00);
        let ocr = u32::from_be_bytes([card.byte(0xFF), card.byte(0xFF), card.byte(0xFF), card.byte(0xFF)]);
        assert_eq!(ocr >> 24, 0xC0, "power-up ready and CCS reported in OCR");
        card
    }

    #[test]
    fn init_cid_csd_and_block_read_use_tokens_and_crc16() {
        let mut card = open_card();
        // CMD10 CID: R1 then 0xFE + 16 bytes + CRC16.
        assert_eq!(cmd(&mut card, 10, 0), 0x00);
        let mut token = card.byte(0xFF);
        while token == 0xFF { token = card.byte(0xFF); }
        assert_eq!(token, 0xFE);
        let mut cid = [0u8; 16];
        for b in &mut cid { *b = card.byte(0xFF); }
        let crc = u16::from_be_bytes([card.byte(0xFF), card.byte(0xFF)]);
        assert_eq!(crc, crc16(&cid));

        // CMD17 reads the block written through the store.
        assert_eq!(cmd(&mut card, 17, 0), 0x00);
        let mut token = card.byte(0xFF);
        while token == 0xFF { token = card.byte(0xFF); }
        assert_eq!(token, 0xFE);
        let mut data = [0u8; 512];
        for b in &mut data { *b = card.byte(0xFF); }
        assert_eq!(crc16(&data), 0);
        assert_eq!(u16::from_be_bytes([card.byte(0xFF), card.byte(0xFF)]), 0);
    }

    #[test]
    fn write_single_and_multi_blocks_and_read_back() {
        let mut card = open_card();
        // CMD24 single write at block 3.
        assert_eq!(cmd(&mut card, 24, 3), 0x00);
        assert_eq!(card.byte(0xFE), 0xFF);
        let payload: Vec<u8> = (0..512).map(|i| (i * 3 + 1) as u8).collect();
        for &b in &payload { card.byte(b); }
        card.byte(0xAA); card.byte(0x55); // CRC16 (not checked)
        assert_eq!(card.byte(0xFF) & 0x1F, 0x05, "data response accepted");
        assert_eq!(card.byte(0xFF), 0xFF, "ready");

        // CMD18 multi-block read of the written block plus the next zero block, ended by CMD12.
        assert_eq!(cmd(&mut card, 18, 3), 0x00);
        let mut token = card.byte(0xFF);
        while token == 0xFF { token = card.byte(0xFF); }
        assert_eq!(token, 0xFE);
        for &want in &payload {
            assert_eq!(card.byte(0xFF), want);
        }
        assert_eq!(u16::from_be_bytes([card.byte(0xFF), card.byte(0xFF)]), crc16(&payload));
        // Finish reading the CRC with the first CMD12 clock (the card cannot see it yet).
        let stop = [0x4C, 0, 0, 0, 0, 0x01];
        let first = card.byte(stop[0]);
        let _ = first;
        for &b in &stop[1..] { assert_eq!(card.byte(b), 0xFF); }
        assert_eq!(ncr(&mut card), 0x00, "CMD12 accepted");

        // CMD25 multi write two blocks, then stop token 0xFD.
        assert_eq!(cmd(&mut card, 25, 10), 0x00);
        for n in 0..2 {
            assert_eq!(card.byte(0xFC), 0xFF);
            for i in 0..512 { card.byte((i + n * 7) as u8); }
            card.byte(0xFF); card.byte(0xFF);
            assert_eq!(card.byte(0xFF) & 0x1F, 0x05);
            assert_eq!(card.byte(0xFF), 0xFF);
        }
        assert_eq!(card.byte(0xFD), 0xFF);
        assert_eq!(card.blocks_written(), 3);
        // Read back block 11 (second multi-write block).
        assert_eq!(cmd(&mut card, 17, 11), 0x00);
        let mut token = card.byte(0xFF);
        while token == 0xFF { token = card.byte(0xFF); }
        assert_eq!(token, 0xFE);
        for i in 0..512 { assert_eq!(card.byte(0xFF), (i + 7) as u8); }
    }
}
