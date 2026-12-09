#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Nvic {
    pub iser: [u32; 8], // Interrupt Set-Enable
    pub icer: [u32; 8], // Interrupt Clear-Enable
    pub ispr: [u32; 8], // Interrupt Set-Pending
    pub icpr: [u32; 8], // Interrupt Clear-Pending
    pub syst_csr: u32,  // SysTick Control and Status
    pub syst_rvr: u32,  // SysTick Reload Value
    pub syst_cvr: u32,  // SysTick Current Value
    pub vtor: u32,      // Vector Table Offset Register
    #[serde(default)]
    pub aircr_prigroup: u32,
    #[serde(default)]
    pub reset_requested: bool,
    /// SysTick est l'exception 15, une exception systeme. Elle ne passe pas par
    /// les registres ISER du NVIC, qui ne gouvernent que les IRQ externes : son
    /// seul interrupteur est le bit TICKINT de SYST_CSR.
    pub systick_pending: bool,
    /// Vrai quand quelque chose a pu devenir en attente.
    ///
    /// Sans lui, le coeur parcourait les huit mots de drapeaux avant chaque
    /// instruction, alors qu'il n'y a presque jamais rien a prendre. Le drapeau
    /// se corrige tout seul : on le pose des qu'une interruption est demandee,
    /// et le coeur l'efface quand il regarde et ne trouve rien.
    #[serde(default = "vrai")]
    pub en_attente: bool,
    /// tamagotchi-libretro: PendSV (exception 14) and SVCall (11), used by the
    /// RTOS in the Tamagotchi Pix firmware.
    #[serde(default)]
    pub pendsv_pending: bool,
    #[serde(default)]
    pub svc_pending: bool,
    /// Interrupt priorities (IPR) and system handler priorities (SHPR1-3).
    #[serde(default = "prio_defaut")]
    pub ipr: alloc::vec::Vec<u8>,
    #[serde(default)]
    pub shpr: [u8; 12],
}

fn prio_defaut() -> alloc::vec::Vec<u8> {
    alloc::vec![0; 240]
}

impl Default for Nvic {
    fn default() -> Self {
        Self {
            iser: [0; 8],
            icer: [0; 8],
            ispr: [0; 8],
            icpr: [0; 8],
            syst_csr: 0,
            syst_rvr: 0,
            syst_cvr: 0,
            vtor: 0x0000_0000,
            aircr_prigroup: 0,
            reset_requested: false,
            systick_pending: false,
            en_attente: true,
            pendsv_pending: false,
            svc_pending: false,
            ipr: prio_defaut(),
            shpr: [0; 12],
        }
    }
}

impl Nvic {
    pub fn read_reg(&self, addr: u32) -> u32 {
        match addr {
            0xE000_E010 => self.syst_csr,
            0xE000_E014 => self.syst_rvr,
            0xE000_E018 => self.syst_cvr,
            0xE000_ED04 => ((self.pendsv_pending as u32) << 28) | ((self.systick_pending as u32) << 26),
            0xE000_E400..=0xE000_E4EF => {
                let i = (addr - 0xE000_E400) as usize;
                u32::from_le_bytes([self.ipr[i], self.ipr[i + 1], self.ipr[i + 2], self.ipr[i + 3]])
            }
            0xE000_ED18..=0xE000_ED23 => {
                let i = (addr - 0xE000_ED18) as usize;
                u32::from_le_bytes([self.shpr[i], self.shpr[i + 1], self.shpr[i + 2], self.shpr[i + 3]])
            }
            0xE000_ED08 => self.vtor,
            0xE000_ED0C => 0xFA05_0000 | self.aircr_prigroup,
            0xE000_E100..=0xE000_E11C => {
                let idx = ((addr - 0xE000_E100) / 4) as usize;
                self.iser[idx]
            }
            0xE000_E200..=0xE000_E21C => {
                let idx = ((addr - 0xE000_E200) / 4) as usize;
                self.ispr[idx]
            }
            _ => 0,
        }
    }

    pub fn write_reg(&mut self, addr: u32, val: u32) {
        self.en_attente = true;
        match addr {
            0xE000_E010 => self.syst_csr = val & 0x7,
            0xE000_E014 => self.syst_rvr = val & 0x00FF_FFFF,
            0xE000_E018 => self.syst_cvr = 0, // Write clears CVR
            0xE000_E400..=0xE000_E4EF => {
                let i = (addr - 0xE000_E400) as usize;
                self.ipr[i..i + 4].copy_from_slice(&val.to_le_bytes());
            }
            0xE000_ED18..=0xE000_ED23 => {
                let i = (addr - 0xE000_ED18) as usize;
                self.shpr[i..i + 4].copy_from_slice(&val.to_le_bytes());
            }
            0xE000_ED04 => {
                if val & (1 << 28) != 0 { self.pendsv_pending = true; }
                if val & (1 << 27) != 0 { self.pendsv_pending = false; }
                if val & (1 << 26) != 0 { self.systick_pending = true; }
                if val & (1 << 25) != 0 { self.systick_pending = false; }
            }
            0xE000_ED08 => self.vtor = val & 0xFFFF_FF80,
            0xE000_ED0C => {
                // AIRCR writes require VECTKEY; reads return VECTKEYSTAT.
                if val >> 16 == 0x05FA {
                    self.aircr_prigroup = val & 0x700;
                    self.reset_requested |= val & 4 != 0;
                }
            }
            0xE000_E100..=0xE000_E11C => {
                let idx = ((addr - 0xE000_E100) / 4) as usize;
                self.iser[idx] |= val;
            }
            0xE000_E180..=0xE000_E19C => {
                let idx = ((addr - 0xE000_E180) / 4) as usize;
                self.iser[idx] &= !val;
            }
            0xE000_E200..=0xE000_E21C => {
                let idx = ((addr - 0xE000_E200) / 4) as usize;
                self.ispr[idx] |= val;
            }
            0xE000_E280..=0xE000_E29C => {
                let idx = ((addr - 0xE000_E280) / 4) as usize;
                self.ispr[idx] &= !val;
            }
            _ => {}
        }
    }

    /// Numero d'exception du SysTick dans la table de vecteurs.
    pub const SYSTICK_EXCEPTION: u32 = 15;

    /// Priority of an exception number (system handlers 4-15, IRQs 16+).
    pub fn priority(&self, exception: u32) -> u8 {
        if exception >= 16 {
            self.ipr.get((exception - 16) as usize).copied().unwrap_or(0)
        } else if exception >= 4 {
            self.shpr[(exception - 4) as usize]
        } else {
            0
        }
    }

    /// Highest-priority pending, enabled IRQ that BASEPRI does not mask.
    pub fn best_pending_irq(&self, basepri: u32) -> Option<u32> {
        let mut best: Option<(u8, u32)> = None;
        for idx in 0..8 {
            let mut active = self.iser[idx] & self.ispr[idx];
            while active != 0 {
                let bit = active.trailing_zeros();
                active &= active - 1;
                let irq = idx as u32 * 32 + bit;
                if self.masked(irq + 16, basepri) {
                    continue;
                }
                let p = self.priority(irq + 16);
                if best.map_or(true, |(bp, _)| p < bp) {
                    best = Some((p, irq));
                }
            }
        }
        best.map(|(_, irq)| irq)
    }

    /// Anything at all waiting, masked or not.
    pub fn anything_pending(&self) -> bool {
        self.systick_pending || self.pendsv_pending
            || (0..8).any(|i| self.iser[i] & self.ispr[i] != 0)
    }

    /// True if BASEPRI masks this exception.
    pub fn masked(&self, exception: u32, basepri: u32) -> bool {
        basepri != 0 && self.priority(exception) as u32 >= basepri
    }
    pub const PENDSV_EXCEPTION: u32 = 14;
    pub const SVCALL_EXCEPTION: u32 = 11;

    pub fn tick_systick(&mut self, cycles: u32) -> bool {
        if (self.syst_csr & 1) == 0 {
            return false;
        }

        let mut trigger_irq = false;
        if self.syst_cvr <= cycles {
            self.syst_cvr = self.syst_rvr;
            self.syst_csr |= 1 << 16; // COUNTFLAG
            if (self.syst_csr & 2) != 0 {
                // TICKINT
                trigger_irq = true;
                self.systick_pending = true;
                self.en_attente = true;
            }
        } else {
            self.syst_cvr -= cycles;
        }

        trigger_irq
    }

    pub fn request_irq(&mut self, irq: u32) {
        self.en_attente = true;
        if irq < 240 {
            let idx = (irq / 32) as usize;
            let bit = irq % 32;
            self.ispr[idx] |= 1 << bit;
        }
    }

    pub fn get_highest_pending_irq(&self) -> Option<u32> {
        for idx in 0..8 {
            let active = self.iser[idx] & self.ispr[idx];
            if active != 0 {
                let bit = active.trailing_zeros();
                return Some((idx as u32) * 32 + bit);
            }
        }
        None
    }

    pub fn acknowledge_irq(&mut self, irq: u32) {
        if irq < 240 {
            let idx = (irq / 32) as usize;
            let bit = irq % 32;
            self.ispr[idx] &= !(1 << bit);
        }
    }
}

/// Valeur par defaut du drapeau d'attente pour les anciens instantanes : il
/// vaut mieux regarder une fois pour rien que manquer une interruption.
fn vrai() -> bool {
    true
}
