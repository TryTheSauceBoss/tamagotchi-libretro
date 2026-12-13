//! Tamagotchi Paradise / My Lab backend for the Tamagotchi libretro core.
//!
//! The CPU and peripheral models are Capybara's (https://github.com/infinition/capybara),
//! vendored unmodified under `third_party/capybara`. This file is the small
//! runtime that the C side of the core drives: boot a raw 16 MiB flash dump,
//! run it against a cycle budget, feed buttons and the dial, return frames and
//! keep the game's own flash save.
extern crate alloc;
pub mod emulator;
pub mod pix;

use core::ffi::c_void;
use std::collections::VecDeque;
use std::slice;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;

use emulator::cpu::{Cpu, StepResult};
use emulator::mmu::MemoryBus;
use emulator::peripherals::gpio_port::{TE_DEMI_PERIODE, TE_PIN};
use emulator::peripherals::snsys::CYCLES_PAR_SECONDE;
use emulator::peripherals::{DisplayController, Peripherals};
use emulator::sonix::SonixImage;

const FLASH_SIZE: usize = 16 * 1024 * 1024;
const PAGE: usize = 0x1000;
const SAVE_MAGIC: &[u8; 8] = b"TAMAPDZ1";

/// Pins as the firmware numbers them: port in the high bits, pin in the low four.
const PIN_DIAL_BUTTON: u32 = 0x08;
const PIN_A: u32 = 0x09;
const PIN_C: u32 = 0x0A;
const PIN_B: u32 = 0x0B;
const PIN_ENC1: u32 = 0x20;
const PIN_ENC2: u32 = 0x21;

/// Game save pages and the low battery flag the dumps usually carry.
const SAVE_PAGES: [usize; 2] = [0xEFE000, 0xEFF000];
const LOW_BATTERY: u8 = 1 << 3;

/// Boot information the (unemulated) boot ROM leaves in the mailbox.
const BOOT_INFO_BLOCK: u32 = 0x2000_0000;
const BOOT_INFO_PTR: usize = 0xF60;
const BOOT_INFO_XIP_BASE: usize = 0x818;

/// Identifies the My Lab firmware by its cleartext XIP AES driver entry.
const MY_LAB_DRIVER: &[u8] = &[
    0x81, 0xb0, 0x49, 0xf2, 0x04, 0x00, 0xc4, 0xf2, 0x02, 0x00, 0x00, 0x68, 0x18, 0xb1, 0xff, 0xe7,
];

#[derive(Clone)]
pub struct Paradise {
    cpu: Cpu,
    bus: MemoryBus,
    periph: Peripherals,
    my_lab: bool,
    /// Tamagotchi Pix (different board, sprite display engine).
    pix: bool,
    pix_clock: Option<pix::Clock>,
    /// Buttons currently held (bit 0 A, 1 B, 2 C, 3 dial press).
    held: u8,
    /// Buttons that woke the console; ignored until released.
    suppress: u8,
    /// Pending quadrature phases for the dial, one applied per interval.
    dial: VecDeque<(bool, bool)>,
    dial_due: u64,
    /// Host wall clock (seconds) matching `periph.snsys.secondes`, for RTC catch-up.
    wall: Option<(u64, u32)>,
    halted: bool,
    shown_enabled: Option<bool>,
    // --- sound: the firmware's buzzer, rebuilt from its PWM timer or voice table ---
    entry_sp: u32,
    entry_pc: u32,
    sound_flag_offset: u32,
    voices: Vec<u32>,
    voices_searched_at: u64,
    was_playing: bool,
    stale_note: f32,
    stale_until: u64,
    note: f32,
    next_note_check: u64,
    phase: f32,
    sample_debt: f64,
    audio: Vec<i16>,
}

const AUDIO_RATE: f64 = 44_100.0;
const NOTE_CHECK_CYCLES: u64 = 96_000; // 1 ms
const SOUND_FLAG: u32 = 0x1801_4284;
const VOICE_CLOCK: u32 = 0x05B8_D800;
const VOICE_SIZE: u32 = 0x34;

impl Paradise {
    fn sleeping(&self) -> bool {
        self.periph.pmu.deep_sleep_active || self.periph.snsys.power_down_active()
    }

    fn reset(&mut self) {
        self.cpu.reset(&mut self.bus, &mut self.periph);
        self.periph.uart.reinitialiser();
        self.dial_due = 0;
    }

    /// A pin edge wakes the console from deep sleep, like on the toy.
    fn wake_by_pin(&mut self) -> bool {
        if !self.sleeping() {
            return false;
        }
        self.periph.snsys.declencher_reveil();
        self.periph.pmu.declencher_reveil_broche();
        self.periph.snsys.reveil_demande = false;
        self.reset();
        self.halted = false;
        true
    }

    fn pin(&self, id: u32) -> u32 {
        if self.pix {
            // Pix buttons: polled on GPIO port 2 (pins found by experiment).
            return match id {
                PIN_A => std::env::var("PIX_A").ok().and_then(|v| u32::from_str_radix(&v, 16).ok()).unwrap_or(0x20),
                PIN_B => std::env::var("PIX_B").ok().and_then(|v| u32::from_str_radix(&v, 16).ok()).unwrap_or(0x21),
                PIN_C => std::env::var("PIX_C").ok().and_then(|v| u32::from_str_radix(&v, 16).ok()).unwrap_or(0x22),
                _ => 0xFF,
            };
        }
        if !self.my_lab {
            return id;
        }
        match id {
            PIN_A => 0x1f,
            PIN_B => 0x1e,
            PIN_C => 0x1d,
            _ => id,
        }
    }

    fn set_pin(&mut self, id: u32, low: bool) {
        let id = self.pin(id);
        let port = match id >> 4 {
            0 => &mut self.periph.port0,
            1 => &mut self.periph.port1,
            2 => &mut self.periph.port2,
            _ => return,
        };
        // Pix buttons read high while pressed.
        let pull_low = if self.pix { !low } else { low };
        if pull_low {
            port.appuyer(id & 0xF);
        } else {
            port.relacher(id & 0xF);
        }
    }

    fn apply_buttons(&mut self) {
        for (bit, id) in [PIN_A, PIN_B, PIN_C, PIN_DIAL_BUTTON].into_iter().enumerate() {
            self.set_pin(id, self.held & (1 << bit) != 0);
        }
    }

    fn tick_dial(&mut self) {
        if self.cpu.cycles < self.dial_due {
            return;
        }
        if let Some((a, b)) = self.dial.pop_front() {
            self.set_pin(PIN_ENC1, !a);
            self.set_pin(PIN_ENC2, !b);
            // About 20 ms per phase, a gentle turn of the real wheel.
            self.dial_due = self.cpu.cycles + 1_920_000;
        }
    }

    fn checksum(&self, page: usize) -> u16 {
        let mut crc: u16 = 0;
        for i in 4..PAGE {
            crc ^= self.bus.flash.read_u8(page + i) as u16;
            for _ in 0..8 {
                crc = if crc & 1 != 0 { (crc >> 1) ^ 0xA001 } else { crc >> 1 };
            }
        }
        crc
    }

    /// Clears the low battery flag the dumps carry; without this the firmware
    /// shows its replace-the-battery screen and powers off.
    fn replace_battery(&mut self) {
        for page in SAVE_PAGES {
            let state = self.bus.flash.read_u8(page + 4);
            if state & LOW_BATTERY == 0 {
                continue;
            }
            self.bus.flash.write_u8(page + 4, state & !LOW_BATTERY);
            let sum = self.checksum(page);
            let not = !sum;
            for (i, b) in [sum as u8, (sum >> 8) as u8, not as u8, (not >> 8) as u8].into_iter().enumerate() {
                self.bus.flash.write_u8(page + i, b);
            }
        }
    }

    fn sram_u8(&self, a: u32) -> u8 {
        self.bus.sram.data.get(a.wrapping_sub(0x1800_0000) as usize).copied().unwrap_or(0)
    }
    fn sram_u32(&self, a: u32) -> u32 {
        let o = a.wrapping_sub(0x1800_0000) as usize;
        self.bus.sram.data.get(o..o + 4).map_or(0, |b| u32::from_le_bytes(b.try_into().unwrap()))
    }

    /// Programmed PWM, used whenever the firmware configured the buzzer timer.
    fn pwm_note(&self) -> Option<f32> {
        let custom_vectors = self.bus.pram.read_u32(0) != self.entry_sp || self.bus.pram.read_u32(4) != self.entry_pc;
        let r = &self.periph.timers.buzzer_regs;
        let pwm = r[0x24 / 4] > 0 && r[0x18 / 4] > 0 && r[0x18 / 4] < r[0x24 / 4];
        if pwm || custom_vectors || self.bus.pram.read_u32(0x140) == 0x444C4546 {
            Some(self.periph.timers.buzzer_frequency())
        } else {
            None
        }
    }

    fn find_voices(&mut self) {
        let d = &self.bus.sram.data;
        let mut c = Vec::new();
        let mut o = 0;
        while o + 16 <= d.len() {
            if u32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]) == VOICE_CLOCK {
                c.push(0x1800_0000 + o as u32);
            }
            o += 4;
        }
        let mut best: Vec<u32> = Vec::new();
        for &a in &c {
            let g: Vec<u32> = c.iter().copied().filter(|&b| (b.max(a) - b.min(a)) % VOICE_SIZE == 0).collect();
            if g.len() > best.len() {
                best = g;
            }
        }
        self.voices = best;
    }

    fn voice_note(&self) -> f32 {
        for &base in &self.voices {
            if self.sram_u32(base) != VOICE_CLOCK || self.sram_u8(base + 8) == 0 {
                continue;
            }
            let count = self.sram_u32(base + 4);
            if count == 0 || self.sram_u32(base + 0xC) == 0 {
                continue;
            }
            let hz = 750_000.0 / count as f32;
            if (20.0..=12_000.0).contains(&hz) {
                return hz;
            }
        }
        0.0
    }

    /// Current buzzer pitch in Hz, 0 for silence (follows Capybara's app logic).
    fn current_note(&mut self) -> f32 {
        if self.pix {
            return self.bus.ext_mmio.as_ref()
                .and_then(|e| e.as_any().downcast_ref::<pix::PixBoard>())
                .map_or(0.0, |b| b.tone_hz());
        }
        if let Some(n) = self.pwm_note() {
            self.was_playing = n > 0.0;
            self.stale_until = 0;
            return n;
        }
        let playing = self.sram_u8(SOUND_FLAG + self.sound_flag_offset) != 0;
        let now = self.cpu.cycles;
        if playing && (!self.was_playing || (self.voices.is_empty() && now.wrapping_sub(self.voices_searched_at) > 48_000_000)) {
            self.find_voices();
            self.voices_searched_at = now;
        }
        let first = playing && !self.was_playing;
        self.was_playing = playing;
        if !playing {
            return 0.0;
        }
        let n = self.voice_note();
        if first {
            // The voice table still holds the previous sound for a moment.
            self.stale_note = n;
            self.stale_until = now + 4_800_000;
        }
        if n > 0.0 && now < self.stale_until {
            if (n - self.stale_note).abs() < 0.5 {
                return 0.0;
            }
            self.stale_until = 0;
        }
        n
    }

    fn produce_audio(&mut self, cycles: u64) {
        self.sample_debt += cycles as f64 * AUDIO_RATE / CYCLES_PAR_SECONDE as f64;
        let n = self.sample_debt as usize;
        self.sample_debt -= n as f64;
        if self.audio.len() > 44_100 {
            return; // nobody is draining: do not grow without bound
        }
        for _ in 0..n {
            let v = if self.note > 0.0 {
                self.phase += self.note / AUDIO_RATE as f32;
                self.phase -= self.phase.floor();
                if self.phase < 0.5 { 0x1400 } else { -0x1400 }
            } else {
                0
            };
            self.audio.push(v);
        }
    }

    /// Runs until `cycles` more CPU cycles have elapsed (96 MHz), or stops early on a fault.
    fn run(&mut self, cycles: u64) {
        if self.halted {
            self.note = 0.0;
            self.produce_audio(cycles);
            // Deep sleep with no wake source yet: time still passes for the RTC.
            self.periph.snsys.tick(cycles.min(u32::MAX as u64) as u32);
            if self.periph.snsys.reveil_demande {
                self.periph.snsys.reveil_demande = false;
                if self.sleeping() {
                    self.periph.pmu.declencher_reveil_rtc();
                    self.reset();
                }
                self.halted = false;
            }
            return;
        }
        let target = self.cpu.cycles.wrapping_add(cycles);
        let mut guard: u64 = 0;
        while self.cpu.cycles < target {
            if self.periph.snsys.reveil_demande {
                self.periph.snsys.reveil_demande = false;
                if self.sleeping() {
                    self.periph.pmu.declencher_reveil_rtc();
                    self.reset();
                    // A reset restarts the cycle counter.
                    return;
                }
            }
            self.tick_dial();
            let before = self.cpu.cycles;
            if self.pix && before & 0x3FF < 8 {
                if let Some(e) = self.bus.ext_mmio.as_mut() { e.tick(before); }
            }
            match self.cpu.step(&mut self.bus, &mut self.periph) {
                StepResult::Ok(_) => {}
                _ => {
                    self.halted = true;
                    return;
                }
            }
            if self.cpu.cycles < before {
                self.next_note_check = 0;
                return; // counter restarted
            }
            if self.cpu.cycles >= self.next_note_check {
                let elapsed = if self.next_note_check == 0 { 0 } else { self.cpu.cycles - (self.next_note_check - NOTE_CHECK_CYCLES) };
                self.produce_audio(elapsed);
                self.note = self.current_note();
                self.next_note_check = self.cpu.cycles + NOTE_CHECK_CYCLES;
            }
            guard += 1;
            if guard > 60_000_000 {
                return;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// C ABI
// ---------------------------------------------------------------------------

/// 1 if this looks like a Sonix SNC73xx flash dump (Paradise / My Lab), else 0.
#[no_mangle]
pub unsafe extern "C" fn pdz_probe(data: *const u8, len: usize) -> i32 {
    if data.is_null() || len < 0x1000 {
        return 0;
    }
    SonixImage::is_sonix(slice::from_raw_parts(data, len)) as i32
}

/// Decrypts with `key` and checks that the boot code's vector table makes sense.
fn boots_with(buf: &[u8], key: Option<u32>) -> Option<SonixImage> {
    let image = SonixImage::load(buf, key).ok()?;
    if image.was_encrypted && !image.decrypted {
        return None;
    }
    let t = image.primary();
    let src = t.user_code.flash_offset();
    let end = (src + t.user_code.len as usize).min(image.flash.len());
    if src + 8 > end {
        return None;
    }
    let w = |o: usize| u32::from_le_bytes(image.flash[src + o..src + o + 4].try_into().unwrap());
    let (sp, pc) = (w(0), w(4));
    let reset = pc & !1;
    let ok = sp & 3 == 0
        && ((0x1800_0000..=0x1804_0000).contains(&sp) || (0x2000_0000..=0x2004_0000).contains(&sp))
        && pc & 1 != 0
        && reset >= 8
        && (reset as usize) < end - src;
    ok.then_some(image)
}

/// 1 if the dump boots with this key (or needs none).
#[no_mangle]
pub unsafe extern "C" fn pdz_key_works(data: *const u8, len: usize, key: u32) -> i32 {
    if data.is_null() {
        return 0;
    }
    boots_with(slice::from_raw_parts(data, len), Some(key)).is_some() as i32
}

/// 1 if the dump is encrypted and needs a device key.
#[no_mangle]
pub unsafe extern "C" fn pdz_needs_key(data: *const u8, len: usize) -> i32 {
    if data.is_null() {
        return 0;
    }
    match SonixImage::load(slice::from_raw_parts(data, len), None) {
        Ok(image) => (image.was_encrypted && !image.decrypted) as i32,
        Err(_) => 0,
    }
}

/// Opaque handle for a key search running on its own threads.
pub struct KeySearch {
    progress: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
    result: Arc<AtomicU64>, // bit 63 = finished, bit 62 = found, low 32 = key
    handle: Option<std::thread::JoinHandle<()>>,
}

/// Starts the brute-force search for the chip's device key. The dump is copied.
#[no_mangle]
pub unsafe extern "C" fn pdz_key_search_start(data: *const u8, len: usize, threads: u32) -> *mut KeySearch {
    if data.is_null() {
        return core::ptr::null_mut();
    }
    let dump = slice::from_raw_parts(data, len).to_vec();
    let progress = Arc::new(AtomicU64::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let result = Arc::new(AtomicU64::new(0));
    let (p, s, r) = (progress.clone(), stop.clone(), result.clone());
    let threads = threads.clamp(1, 64) as usize;
    let handle = std::thread::spawn(move || {
        let found = emulator::sonix::recherche_cle::chercher(&dump, threads, p, s);
        let v = match found {
            Some(k) => (1u64 << 63) | (1u64 << 62) | k as u64,
            None => 1u64 << 63,
        };
        r.store(v, Ordering::SeqCst);
    });
    Box::into_raw(Box::new(KeySearch { progress, stop, result, handle: Some(handle) }))
}

/// Returns 0 while running, 1 found (key written), -1 not found. `done` gets candidates tried.
#[no_mangle]
pub unsafe extern "C" fn pdz_key_search_poll(s: *mut KeySearch, key: *mut u32, done: *mut u64) -> i32 {
    let Some(s) = s.as_mut() else { return -1 };
    if !done.is_null() {
        *done = s.progress.load(Ordering::Relaxed);
    }
    let v = s.result.load(Ordering::SeqCst);
    if v & (1 << 63) == 0 {
        return 0;
    }
    if v & (1 << 62) != 0 {
        if !key.is_null() {
            *key = v as u32;
        }
        1
    } else {
        -1
    }
}

#[no_mangle]
pub unsafe extern "C" fn pdz_key_search_free(s: *mut KeySearch) {
    if s.is_null() {
        return;
    }
    let mut s = Box::from_raw(s);
    s.stop.store(true, Ordering::SeqCst);
    if let Some(h) = s.handle.take() {
        let _ = h.join();
    }
}

/// Boots a raw flash dump. Returns null if it cannot boot with this key.
#[no_mangle]
pub unsafe extern "C" fn pdz_create(data: *const u8, len: usize, key: u32, has_key: i32) -> *mut Paradise {
    if data.is_null() || len == 0 {
        return core::ptr::null_mut();
    }
    let buf = slice::from_raw_parts(data, len);
    let key = if has_key != 0 { Some(key) } else { None };
    let Some(image) = boots_with(buf, key) else { return core::ptr::null_mut() };
    let mut bus = MemoryBus::default();
    let mut periph = Peripherals::default();
    bus.pram.clear();
    bus.sram.data.fill(0);
    bus.flash.load_binary(0, &image.flash[..image.flash.len().min(FLASH_SIZE)]);

    let table = image.primary().clone();
    let src = table.user_code.flash_offset();
    let end = (src + table.user_code.len as usize).min(image.flash.len());
    if src >= end {
        return core::ptr::null_mut();
    }
    bus.pram.load(&image.flash[src..end]);
    // Boot info the firmware reads back from the mailbox.
    {
        let xip_base = if table.sram_code.addr != 0 {
            table.sram_code.addr
        } else {
            table.user_code.addr.wrapping_add(table.user_code.len)
        };
        let mb = &mut bus.sram.mailbox;
        let ptr_off = (BOOT_INFO_BLOCK & 0xFFF) as usize;
        if mb.len() >= BOOT_INFO_PTR + 4 && mb.len() >= ptr_off + BOOT_INFO_XIP_BASE + 4 {
            mb[BOOT_INFO_PTR..BOOT_INFO_PTR + 4].copy_from_slice(&BOOT_INFO_BLOCK.to_le_bytes());
            let f = ptr_off + BOOT_INFO_XIP_BASE;
            mb[f..f + 4].copy_from_slice(&xip_base.to_le_bytes());
        }
    }
    let sp = bus.pram.read_u32(0);
    let pc = bus.pram.read_u32(4);
    let reset = pc & !1;
    let bootable = sp & 3 == 0
        && ((0x1800_0000..=0x1804_0000).contains(&sp) || (0x2000_0000..=0x2004_0000).contains(&sp))
        && pc & 1 != 0
        && reset >= 8
        && (reset as usize) < end - src;
    if !bootable {
        return core::ptr::null_mut();
    }
    periph.fuses.device_key = key;
    // The boot ROM leaves the XIP window pointing at the code region; the Pix
    // calls into it before programming the register itself.
    periph.xip.base = if table.sram_code.addr != 0 { table.sram_code.addr } else { table.user_code.addr.wrapping_add(table.user_code.len) };
    bus.flash.figer_reference();

    let my_lab = bus.flash.data.get(0x11000..0x11000 + MY_LAB_DRIVER.len()) == Some(MY_LAB_DRIVER)
        && bus.flash.data.get(0x19D100..0x19D108) != Some(b"PXMLABP1");
    periph.port1.periodique = Some((if my_lab { 12 } else { TE_PIN }, TE_DEMI_PERIODE));
    periph.display = if my_lab { DisplayController::for_my_lab() } else { DisplayController::default() };

    if std::env::var_os("PDZ_MMIO_TRACE").is_some() {
        bus.mmio_trace.enabled = true;
    }
    let mut cpu = Cpu::default();
    cpu.reset(&mut bus, &mut periph);
    let mut m = Paradise {
        cpu,
        bus,
        periph,
        my_lab,
        pix: false,
        pix_clock: None,
        held: 0,
        suppress: 0,
        dial: VecDeque::new(),
        dial_due: 0,
        wall: None,
        halted: false,
        shown_enabled: None,
        entry_sp: sp,
        entry_pc: pc,
        sound_flag_offset: 0,
        voices: Vec::new(),
        voices_searched_at: 0,
        was_playing: false,
        stale_note: 0.0,
        stale_until: 0,
        note: 0.0,
        next_note_check: 0,
        phase: 0.0,
        sample_debt: 0.0,
        audio: Vec::new(),
    };
    if !image.was_encrypted && buf.starts_with(b"SNC7320") && len <= 8 << 20 {
        make_pix_board(&mut m);
    }
    m.replace_battery();
    m.reset();
    Box::into_raw(Box::new(m))
}

#[no_mangle]
pub unsafe extern "C" fn pdz_destroy(m: *mut Paradise) {
    if let Some(p) = m.as_ref() {
        if p.bus.mmio_trace.enabled {
            eprintln!("MMIO trace ({}):", if p.my_lab { "my lab" } else { "paradise" });
            for (a, st) in &p.bus.mmio_trace.unknown {
                eprintln!("  unknown {:08x} r{} w{} last {:x} pc {:08x}", a, st.reads, st.writes, st.last_write, st.first_pc);
            }
            for (a, st) in &p.bus.mmio_trace.off_map {
                eprintln!("  offmap {:08x} r{} w{} pc {:08x}", a, st.reads, st.writes, st.first_pc);
            }
        }
    }
    if !m.is_null() {
        drop(Box::from_raw(m));
    }
}

/// Jade Forest keeps its sound flag 8 bytes further (Capybara relies on the file name too).
#[no_mangle]
pub unsafe extern "C" fn pdz_set_jade_forest(m: *mut Paradise, jade: i32) {
    if let Some(m) = m.as_mut() {
        m.sound_flag_offset = if jade != 0 { 8 } else { 0 };
    }
}

/// Drains up to `max` mono samples at 44.1 kHz produced since the last call.
#[no_mangle]
pub unsafe extern "C" fn pdz_audio(m: *mut Paradise, out: *mut i16, max: usize) -> usize {
    let Some(m) = m.as_mut() else { return 0 };
    if out.is_null() {
        return 0;
    }
    let n = m.audio.len().min(max);
    core::ptr::copy_nonoverlapping(m.audio.as_ptr(), out, n);
    m.audio.drain(..n);
    // Keep latency bounded if the frontend runs slower than the console.
    if m.audio.len() > 4096 {
        let extra = m.audio.len() - 4096;
        m.audio.drain(..extra);
    }
    n
}

#[no_mangle]
pub unsafe extern "C" fn pdz_is_my_lab(m: *const Paradise) -> i32 {
    m.as_ref().map_or(0, |m| m.my_lab as i32)
}

/// Link port (the prongs): takes up to `capacity` bytes the console has
/// finished sending; returns how many were written to `out`.
#[no_mangle]
pub unsafe extern "C" fn pdz_link_take(m: *mut Paradise, out: *mut u8, capacity: usize) -> usize {
    let Some(m) = m.as_mut() else { return 0 };
    if out.is_null() || capacity == 0 {
        return 0;
    }
    let mut bytes = m.periph.uart.drain_hote();
    let n = bytes.len().min(capacity);
    core::ptr::copy_nonoverlapping(bytes.as_ptr(), out, n);
    if n < bytes.len() {
        let rest = bytes.split_off(n);
        m.periph.uart.remettre_sortie(&rest);
    }
    n
}

/// Link port (the prongs): bytes arriving from the other console.
#[no_mangle]
pub unsafe extern "C" fn pdz_link_give(m: *mut Paradise, data: *const u8, len: usize) {
    let Some(m) = m.as_mut() else { return };
    if data.is_null() || len == 0 {
        return;
    }
    m.periph.uart.inject_rx_bytes(core::slice::from_raw_parts(data, len));
}

/// Runs for `micros` microseconds of console time.
#[no_mangle]
pub unsafe extern "C" fn pdz_run(m: *mut Paradise, micros: u32) {
    let Some(m) = m.as_mut() else { return };
    m.run(micros as u64 * (CYCLES_PAR_SECONDE / 1_000_000));
}

/// In-memory copy of a running console (for test tools). Null for the Pix,
/// whose external peripheral can't be copied.
#[no_mangle]
pub unsafe extern "C" fn pdz_snapshot(m: *const Paradise) -> *mut Paradise {
    match m.as_ref() {
        Some(m) if !m.pix => Box::into_raw(Box::new(m.clone())),
        _ => core::ptr::null_mut(),
    }
}

/// Puts a console back to a snapshot taken with `pdz_snapshot`.
#[no_mangle]
pub unsafe extern "C" fn pdz_snapshot_load(m: *mut Paradise, snap: *const Paradise) {
    if let (Some(m), Some(snap)) = (m.as_mut(), snap.as_ref()) {
        *m = snap.clone();
    }
}

#[no_mangle]
pub unsafe extern "C" fn pdz_snapshot_free(snap: *mut Paradise) {
    if !snap.is_null() {
        drop(Box::from_raw(snap));
    }
}

/// Test hook: writes the console's flash as the emulator sees it.
#[no_mangle]
pub unsafe extern "C" fn pdz_debug_dump_flash(m: *const Paradise, path: *const core::ffi::c_char) -> i32 {
    let (Some(m), false) = (m.as_ref(), path.is_null()) else { return 0 };
    let p = core::ffi::CStr::from_ptr(path).to_string_lossy().into_owned();
    std::fs::write(p, &m.bus.flash.data).is_ok() as i32
}

/// Test hook: reads memory as the CPU sees it (XIP decryption included).
#[no_mangle]
pub unsafe extern "C" fn pdz_debug_read(m: *mut Paradise, addr: u32, out: *mut u8, len: usize) {
    let Some(m) = m.as_mut() else { return };
    for i in 0..len {
        *out.add(i) = m.bus.read_u8(addr.wrapping_add(i as u32), &mut m.periph, &m.cpu.nvic);
    }
}

struct PairPtr(*mut Paradise);
unsafe impl Send for PairPtr {}

/// Runs two linked consoles for the same time, side by side on two threads.
/// They share nothing; the caller passes the link bytes between calls.
#[no_mangle]
pub unsafe extern "C" fn pdz_run_pair(a: *mut Paradise, b: *mut Paradise, micros: u32) {
    if a.is_null() || b.is_null() || a == b {
        pdz_run(a, micros);
        pdz_run(b, micros);
        return;
    }
    let other = PairPtr(b);
    std::thread::scope(|s| {
        s.spawn(move || {
            let other = other;
            pdz_run(other.0, micros);
        });
        pdz_run(a, micros);
    });
}

/// Buttons: bit 0 A (left), 1 B (middle), 2 C (right), 3 dial press.
#[no_mangle]
pub unsafe extern "C" fn pdz_buttons(m: *mut Paradise, mask: u8) {
    let Some(m) = m.as_mut() else { return };
    let mask = mask & 15;
    m.suppress &= mask;
    let pressed = mask & !m.held & !m.suppress;
    if pressed != 0 && m.wake_by_pin() {
        // The press that woke the console is consumed, as on the toy.
        m.suppress |= mask;
    }
    m.held = mask & !m.suppress;
    m.apply_buttons();
}

/// Turns the dial by `delta` detents (positive = clockwise).
#[no_mangle]
pub unsafe extern "C" fn pdz_dial(m: *mut Paradise, delta: i32) {
    let Some(m) = m.as_mut() else { return };
    if delta == 0 {
        return;
    }
    if m.wake_by_pin() {
        return;
    }
    for _ in 0..delta.unsigned_abs().min(8) {
        if m.dial.len() > 64 {
            break;
        }
        for (a, b) in [(false, true), (false, false), (true, false), (true, true)] {
            m.dial.push_back(if delta > 0 { (a, b) } else { (b, a) });
        }
    }
}

/// Frame size (width in low 16 bits, height in high 16 bits).
#[no_mangle]
pub unsafe extern "C" fn pdz_frame_size(m: *const Paradise) -> u32 {
    let Some(m) = m.as_ref() else { return 0 };
    m.periph.display.width as u32 | ((m.periph.display.height as u32) << 16)
}

/// Copies the current RGB565 frame. Returns 1 if it changed since the last call.
#[no_mangle]
pub unsafe extern "C" fn pdz_frame(m: *mut Paradise, out: *mut u16, capacity: usize) -> i32 {
    let Some(m) = m.as_mut() else { return 0 };
    if out.is_null() {
        return 0;
    }
    if m.pix {
        if capacity < 128 * 128 {
            return 0;
        }
        let frame = slice::from_raw_parts_mut(out, 128 * 128);
        bringup::render_pix(m, frame);
        return 1;
    }
    let d = &mut m.periph.display;
    let n = d.width * d.height;
    if capacity < n {
        return 0;
    }
    if !d.dirty && m.shown_enabled == Some(d.is_enabled) {
        return 0;
    }
    let frame = slice::from_raw_parts_mut(out, n);
    if d.is_enabled {
        frame.copy_from_slice(&d.vram[..n]);
    } else {
        frame.fill(0);
    }
    d.dirty = false;
    m.shown_enabled = Some(d.is_enabled);
    1
}

/// 1 while the console is in deep sleep (screen off).
#[no_mangle]
pub unsafe extern "C" fn pdz_sleeping(m: *const Paradise) -> i32 {
    m.as_ref().map_or(0, |m| m.sleeping() as i32)
}

/// Keeps the battery-backed RTC moving with the host clock (Unix seconds).
/// The first call sets the baseline; later calls advance the RTC by the gap.
#[no_mangle]
pub unsafe extern "C" fn pdz_clock(m: *mut Paradise, now: u64) {
    let Some(m) = m.as_mut() else { return };
    let (host, rtc) = *m.wall.get_or_insert((now, m.periph.snsys.secondes));
    if now <= host {
        return;
    }
    let target = rtc.wrapping_add((now - host).min(u32::MAX as u64 / 2) as u32);
    let delta = target.wrapping_sub(m.periph.snsys.secondes);
    if delta > 1 && delta < 0x8000_0000 {
        // Only catch up gaps the emulation did not already cover (pauses, time away).
        if std::env::var_os("PDZ_CLOCKLOG").is_some() { eprintln!("PDZCLK catch-up {}s", delta - 1); }
        let mut cycles = (delta - 1) as u64 * CYCLES_PAR_SECONDE;
        while cycles > 0 {
            let n = cycles.min(u32::MAX as u64) as u32;
            m.periph.snsys.tick(n);
            cycles -= n as u64;
        }
    }
}

fn put(d: &mut Vec<u8>, v: u32) {
    d.extend_from_slice(&v.to_le_bytes());
}
fn word(d: &[u8], o: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(o..o + 4)?.try_into().ok()?))
}
fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

/// Serialises the game's own save: flash pages it changed, the RTC and the host
/// time it was written. Returns the size; writes only if `capacity` is enough.
#[no_mangle]
pub unsafe extern "C" fn pdz_save(m: *const Paradise, now: u64, out: *mut u8, capacity: usize) -> usize {
    let Some(m) = m.as_ref() else { return 0 };
    let mut d = Vec::new();
    d.extend_from_slice(SAVE_MAGIC);
    put(&mut d, 0); // crc placeholder
    d.extend_from_slice(&now.to_le_bytes());
    put(&mut d, m.periph.snsys.secondes);
    let regs = m.periph.snsys.registres();
    put(&mut d, regs.len() as u32);
    for (k, v) in &regs {
        put(&mut d, *k);
        put(&mut d, *v);
    }
    let pages: Vec<usize> = m.bus.flash.pages_salies.iter().copied().collect();
    put(&mut d, pages.len() as u32);
    for p in pages {
        let start = p * PAGE;
        if start + PAGE > m.bus.flash.data.len() {
            continue;
        }
        put(&mut d, p as u32);
        d.extend_from_slice(&m.bus.flash.data[start..start + PAGE]);
    }
    let crc = crc32(&d[12..]);
    d[8..12].copy_from_slice(&crc.to_le_bytes());
    if !out.is_null() && capacity >= d.len() {
        core::ptr::copy_nonoverlapping(d.as_ptr(), out, d.len());
    }
    d.len()
}

/// Restores a save made by `pdz_save`, then catches the RTC up to `now`.
#[no_mangle]
pub unsafe extern "C" fn pdz_restore(m: *mut Paradise, data: *const u8, len: usize, now: u64) -> i32 {
    let Some(m) = m.as_mut() else { return 0 };
    if data.is_null() || len < 28 {
        return 0;
    }
    let d = slice::from_raw_parts(data, len);
    if &d[..8] != SAVE_MAGIC || word(d, 8) != Some(crc32(&d[12..])) {
        return 0;
    }
    let Some(saved_at) = d.get(12..20).map(|b| u64::from_le_bytes(b.try_into().unwrap())) else { return 0 };
    let Some(rtc) = word(d, 20) else { return 0 };
    let Some(nregs) = word(d, 24) else { return 0 };
    let mut o = 28;
    let mut regs = Vec::new();
    for _ in 0..nregs.min(4096) {
        let (Some(k), Some(v)) = (word(d, o), word(d, o + 4)) else { return 0 };
        regs.push((k, v));
        o += 8;
    }
    let Some(npages) = word(d, o) else { return 0 };
    o += 4;
    let mut pages = Vec::new();
    for _ in 0..npages.min(4096) {
        let Some(p) = word(d, o) else { return 0 };
        let Some(bytes) = d.get(o + 4..o + 4 + PAGE) else { return 0 };
        pages.push((p as usize, bytes));
        o += 4 + PAGE;
    }
    // Validated: apply.
    m.bus.flash.revenir_a_la_reference();
    for (p, bytes) in pages {
        let start = p * PAGE;
        if start + PAGE <= m.bus.flash.data.len() {
            m.bus.flash.data[start..start + PAGE].copy_from_slice(bytes);
            m.bus.flash.pages_salies.insert(p);
        }
    }
    m.bus.flash.revision = m.bus.flash.revision.wrapping_add(1);
    m.periph.snsys.poser_registres(&regs);
    m.periph.snsys.secondes = rtc;
    m.periph.snsys.reveil_demande = false;
    m.replace_battery();
    m.reset();
    if now == 0 {
        // Time stood still while the core was closed: next clock call is the baseline.
        m.wall = None;
    } else {
        // Time away counts, as it would for the toy sitting on a shelf.
        m.wall = Some((saved_at, rtc));
        pdz_clock(m, now);
    }
    1
}

/// Flash revision counter: changes whenever the game writes its flash.
#[no_mangle]
pub unsafe extern "C" fn pdz_flash_revision(m: *const Paradise) -> u64 {
    m.as_ref().map_or(0, |m| m.bus.flash.revision)
}

#[no_mangle]
pub unsafe extern "C" fn pdz_reset(m: *mut Paradise) {
    if let Some(m) = m.as_mut() {
        m.reset();
        m.halted = false;
    }
}

#[allow(dead_code)]
fn _assert_ffi_safe(_: *mut c_void) {}

/// Debug summary for bring-up work.
pub fn pdz_debug(m: &Paradise) -> String {
    format!("pc={:#010x} lr={:#010x} halted={} sleeping={} cycles={} disp_en={} {}x{} trames={}",
        m.cpu.regs.pc, m.cpu.regs.lr, m.halted, m.sleeping(), m.cpu.cycles,
        m.periph.display.is_enabled, m.periph.display.width, m.periph.display.height, m.periph.display.trames)
}

/// Fits the Tamagotchi Pix board: 8 MB PSRAM, its peripherals, 1 ms tick on IRQ 4.
fn make_pix_board(m: &mut Paradise) {
    m.pix = true;
    m.bus.ext_ram = vec![0; 8 << 20];
    let clock: pix::Clock = std::sync::Arc::new(std::sync::Mutex::new((0i64, 0i64)));
    m.bus.ext_mmio = Some(Box::new(pix::PixBoard::new(clock.clone())));
    m.pix_clock = Some(clock);
    // The firmware's millisecond tick. Its real source is not identified yet.
    m.periph.tic.irq = 4;
    m.periph.tic.periode = CYCLES_PAR_SECONDE / 1000;
    m.periph.display.width = 128;
    m.periph.display.height = 128;
    // Buttons idle low.
    for pin in 0..3 {
        m.periph.port2.appuyer(pin);
    }
}

/// Sets the host time and UTC offset the Pix RTC chip reports.
#[no_mangle]
pub unsafe extern "C" fn pdz_set_wall(m: *mut Paradise, unix: i64, utc_offset: i32) {
    if let Some(c) = m.as_ref().and_then(|m| m.pix_clock.as_ref()) {
        *c.lock().unwrap() = (unix, utc_offset as i64);
    }
}

#[no_mangle]
pub unsafe extern "C" fn pdz_is_pix(m: *const Paradise) -> i32 {
    m.as_ref().map_or(0, |m| m.pix as i32)
}

/// Bring-up helpers for new Sonix models (used by examples, not by the core).
pub mod bringup {
    use super::*;
    use crate::emulator::cpu::Disassembler;

    /// Fits the Pix board: 8 MB PSRAM and the extra peripherals.
    pub fn make_pix(m: &mut Paradise) {
        if !m.pix {
            super::make_pix_board(m);
        }
    }

    pub fn render_pix(m: &mut Paradise, out: &mut [u16]) {
        let Some(board) = m.bus.ext_mmio.as_ref().and_then(|e| e.as_any().downcast_ref::<crate::pix::PixBoard>()) else { return };
        let sram = &m.bus.sram.data;
        let ext = &m.bus.ext_ram;
        let rd = |a: u32| -> u8 {
            if (0x1800_0000..0x1808_0000).contains(&a) { sram.get((a - 0x1800_0000) as usize).copied().unwrap_or(0) }
            else if a >= 0x3000_0000 { ext.get((a - 0x3000_0000) as usize).copied().unwrap_or(0) }
            else { 0 }
        };
        board.render(&rd, out);
    }

    pub fn pix_board(m: &mut Paradise) -> Option<&crate::pix::PixBoard> {
        m.bus.ext_mmio.as_ref().and_then(|e| e.as_any().downcast_ref::<crate::pix::PixBoard>())
    }

    pub fn machine(m: &mut Paradise) -> (&mut Cpu, &mut MemoryBus, &mut Peripherals) {
        (&mut m.cpu, &mut m.bus, &mut m.periph)
    }

    pub fn disasm(m: &mut Paradise, at: u32, n: usize) -> Vec<String> {
        let mut out = Vec::new();
        let mut pc = at;
        for _ in 0..n {
            let w1 = m.bus.read_u16(pc, &mut m.periph, &m.cpu.nvic);
            let w2 = m.bus.read_u16(pc + 2, &mut m.periph, &m.cpu.nvic);
            let i = Disassembler::disassemble(pc, &[w1, w2]);
            out.push(format!("{:08x}: {:<8} {}", pc, i.mnemonic, i.operands));
            pc += if i.is_32bit { 4 } else { 2 };
        }
        out
    }

    thread_local! { pub static WATCH: std::cell::Cell<Option<u32>> = std::cell::Cell::new(std::env::var("WATCH").ok().map(|v| u32::from_str_radix(&v, 16).unwrap())); }

    /// Steps until a fault or `max` instructions; returns (result text, last pcs).
    pub fn run_traced(m: &mut Paradise, max: u64) -> (String, Vec<u32>) {
        let mut ring = std::collections::VecDeque::new();
        m.bus.mmio_trace.enabled = true;
        let stop_at = std::env::var("STOPAT").ok().map(|v| u32::from_str_radix(&v, 16).unwrap());
        let mut calls: std::collections::VecDeque<(u32, u32)> = std::collections::VecDeque::new();
        let mut last_lr = 0;
        // PRESS="sec:mask,sec:mask" holds buttons for 0.1 s at those console seconds.
        let presses: Vec<(f64, u8)> = std::env::var("PRESS").ok().map(|v| v.split(',').filter_map(|kv| { let mut it = kv.split(':'); Some((it.next()?.parse().ok()?, it.next()?.parse().ok()?)) }).collect()).unwrap_or_default();
        let mut abs_cycles: u64 = 0;
        let mut last_c = m.cpu.cycles;
        for n in 0..max {
            if n & 0xFFF == 0 && !presses.is_empty() {
                let c = m.cpu.cycles; abs_cycles += c.saturating_sub(last_c); last_c = c;
                let t = abs_cycles as f64 / 96e6;
                let mut mask = 0u8;
                for &(s, k) in &presses { if t >= s && t < s + 0.1 { mask |= k; } }
                if mask != m.held { m.held = mask; m.apply_buttons(); }
                if let Some(stop) = std::env::var("STOPSEC").ok().and_then(|v| v.parse::<f64>().ok()) { if t >= stop { return (format!("STOPSEC at {:.2}s", t), ring.into()); } }
            }
            let pc = m.cpu.regs.pc;
            if m.cpu.regs.lr != last_lr { last_lr = m.cpu.regs.lr; calls.push_back((pc, last_lr)); if calls.len() > 40 { calls.pop_front(); } }
            if let Some(w) = WATCH.with(|w| w.get()) { if pc == w { let r = &m.cpu.regs; let (r0, r1, r2, r3, lr) = (r.r[0], r.r[1], r.r[2], r.r[3], r.lr); let r6 = r.r[6]; let r6m = [m.bus.read_u32(r6, &mut m.periph, &m.cpu.nvic), m.bus.read_u32(r6 + 4, &mut m.periph, &m.cpu.nvic)]; eprintln!("R6 {:x} [{:?}]", r6, r6m); let mut mem = String::new(); if std::env::var("WATCHMEM").is_ok() { for k in 0..20 { mem += &format!("{:02x}", m.bus.read_u8(r1 + k, &mut m.periph, &m.cpu.nvic)); } } eprintln!("WATCH {:x} r0={:x} r1={:x} r2={:x} r3={:x} lr={:x} [r1]={}", pc, r0, r1, r2, r3, lr, mem); } }
            if Some(pc) == stop_at {
                let c: Vec<String> = calls.iter().map(|(p, l)| format!("{:x}<-{:x}", p, l)).collect();
                return (format!("STOPAT {:#x} after {} instr lr={:#x}\ncalls: {}", pc, n, m.cpu.regs.lr, c.join(" ")), ring.into());
            }
            ring.push_back(pc);
            if ring.len() > 64 { ring.pop_front(); }
            if n & 255 == 0 { if let Some(e) = m.bus.ext_mmio.as_mut() { e.tick(m.cpu.cycles); } }
            match m.cpu.step(&mut m.bus, &mut m.periph) {
                StepResult::Ok(_) => {}
                StepResult::Undefined(op) => return (format!("UNDEFINED op {:#06x} at {:#010x} after {} instr", op, pc, n), ring.into()),
                StepResult::Halt => return (format!("HALT at {:#010x} after {} instr", pc, n), ring.into()),
                StepResult::Breakpoint => return (format!("BKPT at {:#010x}", pc), ring.into()),
            }
            if m.periph.snsys.reveil_demande && m.sleeping() {
                return (format!("SLEEP after {} instr", n), ring.into());
            }
        }
        (format!("still running after {} instr, pc={:#010x}", max, m.cpu.regs.pc), ring.into())
    }

    pub fn report_mmio(m: &Paradise) -> String {
        fn group(map: &std::collections::BTreeMap<u32, crate::emulator::mmu::MmioStat>) -> String {
            let mut s = String::new();
            let mut it = map.iter().peekable();
            while let Some((&a, st)) = it.next() {
                let (mut end, mut r, mut w, first) = (a, st.reads, st.writes, st.first_pc);
                let mut last = st.last_write;
                while let Some((&b, st2)) = it.peek() {
                    if b > end + 0x10 { break; }
                    end = b; r += st2.reads; w += st2.writes; last = st2.last_write; it.next();
                }
                s += &format!("  {:#010x}..{:#010x} r{} w{} last={:#x} first_pc={:#010x}\n", a, end, r, w, last, first);
            }
            s
        }
        format!("unknown MMIO:\n{}off-map:\n{}", group(&m.bus.mmio_trace.unknown), group(&m.bus.mmio_trace.off_map))
    }
}
