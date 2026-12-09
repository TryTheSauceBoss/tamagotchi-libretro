//! Tamagotchi Pix board peripherals that Capybara's Paradise model lacks.
//! Worked out by tracing the Pix firmware; written for tamagotchi-libretro (GPLv3).
use crate::emulator::mmu::ExtMmio;
use std::sync::{Arc, Mutex};

/// Host wall clock shared with the RTC chip: (unix seconds, utc offset seconds).
pub type Clock = Arc<Mutex<(i64, i64)>>;

const I2C_PAGE: u32 = 0x4001_1000;

// I2C controller CTRL bits
const C_RX_NACK: u32 = 1 << 1;
const C_RX_ACK: u32 = 1 << 2;
const C_STOP: u32 = 1 << 4;
const C_START: u32 = 1 << 5;
// STATUS bits
const S_RX: u32 = 1 << 0;
const S_ACK: u32 = 1 << 1;
const S_NACK: u32 = 1 << 2;
const S_START: u32 = 1 << 4;
const S_DONE: u32 = 1 << 5;

trait I2cDevice: Send {
    fn start(&mut self, read: bool);
    fn write(&mut self, byte: u8) -> bool;
    fn read(&mut self) -> u8;
}

/// NXP PCF8563 real-time clock (address 0x51).
struct Pcf8563 {
    regs: [u8; 16],
    ptr: u8,
    first: bool,
    clock: Clock,
    /// Seconds to add to host local time, set when the game writes the time.
    adjust: i64,
}

fn bcd(v: u32) -> u8 {
    (((v / 10) << 4) | (v % 10)) as u8
}
fn unbcd(v: u8) -> i64 {
    ((v >> 4) as i64) * 10 + (v & 0xF) as i64
}

/// Days since 1970-01-01 to (year, month, day).
fn civil(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (yoe + era * 400 + (m <= 2) as i64, m, d)
}
fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m as i64 + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

impl Pcf8563 {
    fn local_now(&self) -> i64 {
        let (now, tz) = *self.clock.lock().unwrap();
        now + tz + self.adjust
    }
    fn latch(&mut self) {
        let t = self.local_now();
        let days = t.div_euclid(86_400);
        let secs = t.rem_euclid(86_400) as u32;
        let (y, mo, d) = civil(days);
        self.regs[2] = bcd(secs % 60);
        self.regs[3] = bcd(secs / 60 % 60);
        self.regs[4] = bcd(secs / 3600);
        self.regs[5] = bcd(d);
        self.regs[6] = ((days + 4).rem_euclid(7)) as u8; // 1970-01-01 was a Thursday
        self.regs[7] = bcd(mo) | if y >= 2100 { 0x80 } else { 0 };
        self.regs[8] = bcd((y % 100) as u32);
    }
    fn commit(&mut self) {
        let s = unbcd(self.regs[2] & 0x7F);
        let mi = unbcd(self.regs[3] & 0x7F);
        let h = unbcd(self.regs[4] & 0x3F);
        let d = unbcd(self.regs[5] & 0x3F).max(1) as u32;
        let mo = unbcd(self.regs[7] & 0x1F).clamp(1, 12) as u32;
        let y = 2000 + unbcd(self.regs[8]) + if self.regs[7] & 0x80 != 0 { 100 } else { 0 };
        let wanted = days_from_civil(y, mo, d) * 86_400 + h * 3600 + mi * 60 + s;
        let (now, tz) = *self.clock.lock().unwrap();
        self.adjust = wanted - (now + tz);
    }
}

impl I2cDevice for Pcf8563 {
    fn start(&mut self, read: bool) {
        self.first = !read;
        self.latch();
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.ptr = byte & 0xF;
            self.first = false;
        } else {
            self.regs[self.ptr as usize] = byte;
            if (2..=8).contains(&self.ptr) {
                self.commit();
            }
            self.ptr = (self.ptr + 1) & 0xF;
        }
        true
    }
    fn read(&mut self) -> u8 {
        let v = self.regs[self.ptr as usize];
        self.ptr = (self.ptr + 1) & 0xF;
        v
    }
}

struct I2c {
    regs: [u32; 16],
    status: u32,
    addressed: bool,
    current: Option<usize>,
    devices: Vec<(u8, Box<dyn I2cDevice>)>,
    pub log: Vec<String>,
}

impl I2c {
    fn device(&mut self, addr7: u8) -> Option<usize> {
        self.devices.iter().position(|(a, _)| *a == addr7)
    }
}

/// LCD controller at 0x40050000: panel command port, LUTs, graphics memory.
struct Lcd {
    regs: Vec<u32>,  // 0x40050000..0x40058000 as words
    cycles: u64,
    pub panel_log: Vec<(bool, u8)>,
}

const LCD_BASE: u32 = 0x4005_0000;
const LCD_END: u32 = 0x4005_8000;
/// Panel TE (tearing effect) pulse: 60 Hz at 96 MHz, high for the first tenth.
const FRAME_CYCLES: u64 = 1_600_000;

impl Lcd {
    fn read(&mut self, addr: u32) -> u32 {
        let off = addr - LCD_BASE;
        if off >= 0x1000 {
            return self.regs[(off / 4) as usize]; // LUTs and graphics memory
        }
        // Control registers read back as idle (busy bits clear).
        if off == 0xB4 {
            let te = self.cycles % FRAME_CYCLES < FRAME_CYCLES / 10;
            return if te { 2 } else { 0 };
        }
        0
    }
    fn write(&mut self, addr: u32, val: u32) {
        let off = addr - LCD_BASE;
        if off == 0xC8 {
            // Panel data/command byte; 0xC0 holds the mode (5 = command, 7 = data).
            let data = self.regs[0xC0 / 4] & 2 != 0;
            if self.panel_log.len() < 100_000 {
                self.panel_log.push((data, val as u8));
            }
        }
        self.regs[(off / 4) as usize] = val;
    }
}

/// 32-bit timers used as PWM: 0x4000_3000 (backlight) and 0x4000_6000 (the
/// buzzer). Clock 12 MHz; MR3 (0x24) is the period, PWMCTRL (0x34) turns the
/// output on.
const TIMER_PAGES: [u32; 2] = [0x4000_3000, 0x4000_6000];
const BUZZER: usize = 1;
const TIMER_CLOCK: f32 = 12_000_000.0;

pub struct PixBoard {
    i2c: I2c,
    lcd: Lcd,
    timers: [[u32; 16]; 2],
}

impl PixBoard {
    /// Buzzer pitch in Hz, 0 when silent.
    pub fn tone_hz(&self) -> f32 {
        let t = &self.timers[BUZZER];
        let running = t[0] & 1 != 0 && t[0x34 / 4] != 0;
        let period = t[0x24 / 4];
        if !running || period == 0 {
            return 0.0;
        }
        let hz = TIMER_CLOCK / period as f32;
        if (20.0..=12_000.0).contains(&hz) { hz } else { 0.0 }
    }

    pub fn i2c_log(&self) -> &[String] {
        &self.i2c.log
    }

    pub fn lcd_regs(&self) -> &[u32] {
        &self.lcd.regs
    }

    fn lcd_u16(&self, addr: u32) -> u16 {
        let off = addr - LCD_BASE;
        let w = self.lcd.regs[(off / 4) as usize];
        (w >> ((off & 2) * 8)) as u16
    }

    /// Composes the 128x128 frame from the sprite table, palettes and the
    /// character RAM, the way the Pix display engine does (as far as known).
    ///
    /// Sprite entry (8 bytes at 0x4005_6800): w0 character number;
    /// w1 bits 0-9 X offset from the screen centre (sign in w3 bit 6);
    /// w2 bits 0-9 Y offset upward from the centre, bits 10-12 width code,
    /// bits 13-15 height code (size = 8 << code); w3 bits 0-1 colour depth
    /// (0: 2 bpp, 1: 4 bpp, 2: 8 bpp; 3 seen on highlighted text, drawn as
    /// 4 bpp), bits 8-11 palette, bit 15 visible.
    /// Pixels are packed LSB-first, rows of `width` pixels, and a sprite's
    /// data starts at character RAM + number * its size in bytes. Palettes
    /// (0x4005_4800) hold BGR555 colours, bit 15 = transparent.
    pub fn render(&self, char_ram: &dyn Fn(u32) -> u8, out: &mut [u16]) {
        let backdrop = 0xFFFFu16;
        out.iter_mut().for_each(|p| *p = backdrop);
        let char_base = self.lcd.regs[0x4C / 4];
        let (cx, cy) = (64i32, 64i32);
        for i in 0..256u32 {
            let e = 0x4005_6800 + i * 8;
            let (chr, w1, w2, w3) = (self.lcd_u16(e), self.lcd_u16(e + 2), self.lcd_u16(e + 4), self.lcd_u16(e + 6));
            if w3 & 0x8000 == 0 {
                continue;
            }
            let mut x = (w1 & 0x3FF) as i32;
            if w3 & 0x40 != 0 {
                x -= 1024;
            }
            let mut y = (w2 & 0x3FF) as i32;
            if y >= 512 {
                y -= 1024;
            }
            let w = 8i32 << ((w2 >> 10) & 7);
            let h = 8i32 << (w2 >> 13);
            let bpp = match w3 & 3 { 0 => 2, 2 => 8, _ => 4 };
            let pal = ((w3 >> 8) & 15) as u32;
            let bytes = (w * h * bpp / 8) as u32;
            let base = char_base.wrapping_add(chr as u32 * bytes);
            let sx = cx + x - w / 2;
            let sy = cy - y - h / 2;
            for yy in 0..h {
                let py = sy + yy;
                if !(0..128).contains(&py) {
                    continue;
                }
                for xx in 0..w {
                    let px = sx + xx;
                    if !(0..128).contains(&px) {
                        continue;
                    }
                    let bit = ((yy * w + xx) * bpp) as u32;
                    let byte = char_ram(base + bit / 8);
                    let v = (byte >> (bit % 8)) as u32 & ((1u32 << bpp) - 1);
                    let idx = if bpp < 8 { pal * 16 + v } else { pal * 256 + v };
                    let col = self.lcd_u16(0x4005_4800 + idx * 2);
                    if col & 0x8000 != 0 {
                        continue;
                    }
                    // BGR555 to RGB565
                    let r = (col & 31) as u16;
                    let g = ((col >> 5) & 31) as u16;
                    let b = ((col >> 10) & 31) as u16;
                    out[(py * 128 + px) as usize] = (r << 11) | (g << 6) | (g >> 4) | b;
                }
            }
        }
    }
    pub fn panel_log(&self) -> &[(bool, u8)] {
        &self.lcd.panel_log
    }
    pub fn new(clock: Clock) -> Self {
        let rtc = Pcf8563 { regs: [0; 16], ptr: 0, first: true, clock, adjust: 0 };
        Self {
            i2c: I2c {
                regs: [0; 16],
                status: 0,
                addressed: false,
                current: None,
                devices: vec![(0x51, Box::new(rtc))],
                log: Vec::new(),
            },
            lcd: Lcd { regs: vec![0; ((LCD_END - LCD_BASE) / 4) as usize], cycles: 0, panel_log: Vec::new() },
            timers: [[0; 16]; 2],
        }
    }
}

impl ExtMmio for PixBoard {
    fn claims(&self, page: u32) -> bool {
        page == I2C_PAGE || (LCD_BASE..LCD_END).contains(&page) || TIMER_PAGES.contains(&page)
    }

    fn tick(&mut self, cycles: u64) {
        self.lcd.cycles = cycles;
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn read(&mut self, addr: u32) -> u32 {
        if (LCD_BASE..LCD_END).contains(&addr) {
            return self.lcd.read(addr);
        }
        if let Some(t) = TIMER_PAGES.iter().position(|&p| p == addr & !0xFFF) {
            let off = (addr & 0xFFF) as usize;
            return if off < 0x40 { self.timers[t][off / 4] } else { 0 };
        }
        let i = &mut self.i2c;
        match addr & 0xFFF {
            0x04 => i.status,
            0x0C => i.regs[3],
            off if off < 0x40 => i.regs[(off / 4) as usize],
            _ => 0,
        }
    }

    fn write(&mut self, addr: u32, val: u32) {
        if (LCD_BASE..LCD_END).contains(&addr) {
            return self.lcd.write(addr, val);
        }
        if let Some(t) = TIMER_PAGES.iter().position(|&p| p == addr & !0xFFF) {
            let off = (addr & 0xFFF) as usize;
            if off < 0x40 {
                // 0x00 bit 1 resets the counter; 0x3C clears interrupts.
                self.timers[t][off / 4] = if off == 0 { val & !2 } else if off == 0x3C { 0 } else { val };
            }
            return;
        }
        let i = &mut self.i2c;
        let off = addr & 0xFFF;
        match off {
            0x00 => {
                if val & C_START != 0 {
                    i.addressed = false;
                    i.current = None;
                    i.status = S_START | S_DONE;
                }
                if val & (C_RX_ACK | C_RX_NACK) != 0 {
                    let byte = match i.current {
                        Some(d) => i.devices[d].1.read(),
                        None => 0xFF,
                    };
                    i.regs[3] = byte as u32;
                    i.status = S_DONE | S_RX;
                }
                if val & C_STOP != 0 {
                    i.current = None;
                    i.addressed = false;
                    i.status = S_DONE;
                }
                // Command bits are self-clearing.
                i.regs[0] = val & !(C_START | C_STOP | C_RX_ACK | C_RX_NACK);
            }
            0x08 => {
                let b = val as u8;
                if !i.addressed {
                    i.addressed = true;
                    i.current = i.device(b >> 1);
                    if let Some(d) = i.current {
                        i.devices[d].1.start(b & 1 != 0);
                        i.status = S_DONE | S_ACK;
                    } else {
                        i.log.push(format!("i2c: no device at {:#04x}", b >> 1));
                        i.status = S_DONE | S_NACK;
                    }
                } else {
                    let ack = match i.current {
                        Some(d) => i.devices[d].1.write(b),
                        None => false,
                    };
                    i.status = S_DONE | if ack { S_ACK } else { S_NACK };
                }
                i.regs[2] = val;
            }
            off if off < 0x40 => i.regs[(off / 4) as usize] = val,
            _ => {}
        }
    }
}
