use std::time::Instant;
use tama_paradise::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let dump = std::fs::read(&a[1]).unwrap();
    let out = &a[2];
    let secs: u32 = a.get(3).map(|s| s.parse().unwrap()).unwrap_or(20);
    unsafe {
        println!("sonix={} needs_key={}", pdz_probe(dump.as_ptr(), dump.len()), pdz_needs_key(dump.as_ptr(), dump.len()));
        let keyfile = format!("{}.key", a[1]);
        let mut key = std::fs::read_to_string(&keyfile).ok().and_then(|s| u32::from_str_radix(s.trim(), 16).ok());
        if key.is_none() && pdz_needs_key(dump.as_ptr(), dump.len()) == 1 {
            let t = Instant::now();
            let s = pdz_key_search_start(dump.as_ptr(), dump.len(), std::thread::available_parallelism().unwrap().get() as u32);
            loop {
                let (mut k, mut d) = (0u32, 0u64);
                let r = pdz_key_search_poll(s, &mut k, &mut d);
                if r == 1 { key = Some(k); break; }
                if r == -1 { println!("no key"); break; }
                std::thread::sleep(std::time::Duration::from_millis(500));
            }
            pdz_key_search_free(s);
            println!("key {:08x?} in {:?}", key, t.elapsed());
            if let Some(k) = key { std::fs::write(&keyfile, format!("{:08x}", k)).unwrap(); }
        }
        let m = pdz_create(dump.as_ptr(), dump.len(), key.unwrap_or(0), key.is_some() as i32);
        assert!(!m.is_null(), "create failed");
        let sz = pdz_frame_size(m);
        let (w, h) = ((sz & 0xffff) as usize, (sz >> 16) as usize);
        println!("my_lab={} frame {}x{}", pdz_is_my_lab(m), w, h);
        let mut buf = vec![0u16; w * h];
        let t = Instant::now();
        for f in 0..(secs * 60) {
            // press B at 8s, C at 12s to poke menus
            let s = f / 60;
            let mask = if f % 60 < 6 && (s == 8 || s == 12 || s == 16) { if s == 12 { 4 } else { 2 } } else { 0 };
            pdz_buttons(m, mask);
            pdz_run(m, 16_667);
            pdz_frame(m, buf.as_mut_ptr(), buf.len());
            if f % 120 == 119 {
                let mut ppm = format!("P6 {} {} 255\n", w, h).into_bytes();
                for p in &buf { let p = *p as u32; ppm.extend_from_slice(&[((p >> 11) * 255 / 31) as u8, (((p >> 5) & 63) * 255 / 63) as u8, ((p & 31) * 255 / 31) as u8]); }
                std::fs::write(format!("{}_{:03}.ppm", out, f / 60 + 1), ppm).unwrap();
            }
        }
        println!("{}s emulated in {:?}, sleeping={}", secs, t.elapsed(), pdz_sleeping(m));
        let n = pdz_save(m, 0, std::ptr::null_mut(), 0);
        println!("save bytes {}", n);
        pdz_destroy(m);
    }
}
