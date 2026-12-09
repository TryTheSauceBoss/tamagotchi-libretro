//! Capybara's instruction and peripheral models, used unmodified.
#[path = "../../../third_party/capybara/aes.rs"]
pub mod aes;
#[path = "../../../third_party/capybara/cpu/mod.rs"]
pub mod cpu;
#[path = "../../../third_party/capybara/mmu/mod.rs"]
pub mod mmu;
#[path = "../../../third_party/capybara/peripherals/mod.rs"]
pub mod peripherals;
#[path = "../../../third_party/capybara/sonix.rs"]
pub mod sonix;
/// Only the flash page size is used from Capybara's snapshot module.
pub mod etat {
    pub const PAGE_FLASH: usize = 0x1000;
}
