//! Minimal stand-in for the one egui type Capybara's display model mentions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Color32(pub [u8; 4]);
impl Color32 {
    pub const fn from_rgb(r: u8, g: u8, b: u8) -> Self { Self([r, g, b, 255]) }
}
