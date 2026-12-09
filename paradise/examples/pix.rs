use tama_paradise::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let d = std::fs::read(&a[1]).unwrap();
    let max: u64 = a.get(2).map(|s| s.parse().unwrap()).unwrap_or(5_000_000);
    unsafe {
        let m = &mut *pdz_create(d.as_ptr(), d.len(), 0, 0);
        bringup::make_pix(m);
        if let Ok(f) = std::env::var("FORCE") { for kv in f.split(',') { let mut it = kv.split('='); let a = u32::from_str_radix(it.next().unwrap(), 16).unwrap(); let v = u32::from_str_radix(it.next().unwrap(), 16).unwrap(); bringup::machine(m).1.mmio_trace.forcees.insert(a, v); } }
        if std::env::var("LOGW").is_ok() { bringup::machine(m).1.mmio_trace.log_ecritures_seules = true; }
        if let Ok(pg) = std::env::var("LOGPAGE") { bringup::machine(m).1.mmio_trace.log_page = Some(u32::from_str_radix(&pg, 16).unwrap()); }
        let (res, ring) = bringup::run_traced(m, max);
        println!("{}", res);
        println!("{}", pdz_debug(m));
        { let (_, bus, per) = bringup::machine(m); println!("xip base={:#x} ctrl={:#x} mailbox818={:#x}", per.xip.base, per.xip.ctrl, u32::from_le_bytes(bus.sram.mailbox[0x818..0x81c].try_into().unwrap())); }
        { let c = &bringup::machine(m).0; println!("nvic csr={:#x} rvr={:#x} vtor={:#x} iser={:x?} ispr={:x?} pendsv={} primask={} basepri={:#x} control={} mode={:?}", c.nvic.syst_csr, c.nvic.syst_rvr, c.nvic.vtor, &c.nvic.iser[..2], &c.nvic.ispr[..2], c.nvic.pendsv_pending, c.regs.primask, c.regs.basepri, c.regs.control, c.regs.mode); }
        if let Ok(dv) = std::env::var("DUMP") { for spec in dv.split(',') { let mut it = spec.split(':'); let a = u32::from_str_radix(it.next().unwrap(), 16).unwrap(); let n: u32 = it.next().map(|x| x.parse().unwrap()).unwrap_or(8);
            let (c, b, p) = bringup::machine(m); let mut line = format!("DUMP {:08x}:", a); for i in 0..n { line += &format!(" {:08x}", b.read_u32(a + i * 4, p, &c.nvic)); } println!("{}", line); } }
        if let Ok(h) = std::env::var("HEAPWALK") { let mut a = u32::from_str_radix(&h, 16).unwrap(); let (c, b, p) = bringup::machine(m);
            for _ in 0..60 { let nx = b.read_u32(a, p, &c.nvic); let sz = b.read_u32(a + 8, p, &c.nvic); let tag = b.read_u32(a + 4, p, &c.nvic); println!("NODE {:08x} next={:08x} size={:x} prev={:x} gap_after={:x}", a, nx, sz, tag, nx.wrapping_sub(a + sz)); if nx == 0 || nx <= a { break; } a = nx; } }
        if let Some(b) = bringup::pix_board(m) {
            let log = b.panel_log();
            let cmds: Vec<String> = log.iter().filter(|(d, _)| !d).map(|(_, v)| format!("{:02x}", v)).collect();
            println!("PANEL {} bytes, {} commands: {}", log.len(), cmds.len(), cmds.iter().take(60).cloned().collect::<Vec<_>>().join(" "));
            for l in b.i2c_log().iter().take(20) { println!("I2C {}", l); }
            let r = b.lcd_regs();
            let mut s = String::from("LCDREGS");
            for i in 0..0x40 { if r[i] != 0 { s += &format!(" {:02x}={:x}", i * 4, r[i]); } }
            println!("{}", s);
        }
        if let Ok(all) = std::env::var("RAWDUMP") { for spec in all.split(',') { let mut it = spec.split(':'); let a = u32::from_str_radix(it.next().unwrap(), 16).unwrap(); let n: u32 = it.next().unwrap().parse().unwrap(); let f = it.next().unwrap();
            let (c, b, p) = bringup::machine(m); let mut v = Vec::with_capacity(n as usize); for i in 0..n { v.push(b.read_u8(a + i, p, &c.nvic)); } std::fs::write(f, v).unwrap(); } }
        let r = &bringup::machine(m).0.regs;
        println!("regs r0-r12 {:x?} sp={:#x} lr={:#x}", &r.r[..13], r.get_sp(), r.lr);
        println!("last pcs: {:x?}", &ring);
        let last = ring[ring.len() - 1];
        for l in bringup::disasm(m, last.saturating_sub(16) & !1, 14) { println!("  {}", l); }
        for at in a.iter().skip(3) {
            let at = u32::from_str_radix(at.trim_start_matches("0x"), 16).unwrap();
            println!("-- {:08x}", at);
            for l in bringup::disasm(m, at, 16) { println!("  {}", l); }
        }
        if std::env::var("ALL").is_ok() { for (a, st) in &bringup::machine(m).1.mmio_trace.all { if !(0x40050000..0x40060000).contains(a) { println!("ALL {:#010x} r{} w{} last={:#x}", a, st.reads, st.writes, st.last_write); } } }
        println!("{}", bringup::report_mmio(m));
        { let log = &bringup::machine(m).1.mmio_trace.log; let n = log.len();
          for e in log.iter().take(std::env::var("LOGN").ok().and_then(|v| v.parse().ok()).unwrap_or(80)) { println!("LOG pc={:08x} {} {:08x} = {:08x}", e.pc, if e.is_write {"W"} else {"R"}, e.addr, e.value); }
          if n > 80 { println!("... {} more; tail:", n - 80); for e in &log[n.saturating_sub(20)..] { println!("LOG pc={:08x} {} {:08x} = {:08x}", e.pc, if e.is_write {"W"} else {"R"}, e.addr, e.value); } } }
    }
}
