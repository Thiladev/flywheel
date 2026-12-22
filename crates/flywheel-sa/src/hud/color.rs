/// A colour with its opacity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Color {
    pub r: u8,
    pub g: u8,
    pub b: u8,
    pub a: u8,
}

const fn rgba(r: u8, g: u8, b: u8, a: u8) -> Color {
    Color { r, g, b, a }
}

impl Color {
    pub const DIAL: Color = rgba(10, 12, 16, 165);
    pub const TRACK: Color = rgba(90, 96, 108, 150);
    pub const FILL: Color = rgba(225, 232, 240, 255);
    pub const HIGH: Color = rgba(255, 170, 40, 255);
    pub const REDLINE: Color = rgba(205, 35, 35, 255);
    pub const REDLINE_DIM: Color = rgba(120, 30, 30, 200);
    pub const NEEDLE: Color = rgba(255, 80, 30, 255);
    pub const TEXT: Color = rgba(255, 255, 255, 255);
    pub const LABEL: Color = rgba(170, 178, 190, 255);
    pub const WARNING: Color = rgba(255, 200, 80, 255);
    pub const CLUTCH: Color = rgba(80, 160, 255, 255);
    pub const THROTTLE: Color = rgba(90, 210, 110, 255);
    pub const LIGHT_OFF: Color = rgba(45, 48, 55, 180);
    pub const LIGHT_GREEN: Color = rgba(70, 220, 90, 255);
    pub const LIGHT_AMBER: Color = rgba(255, 180, 30, 255);
    pub const LIGHT_RED: Color = rgba(240, 40, 40, 255);
}
