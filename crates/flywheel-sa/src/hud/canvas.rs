use super::Color;

/// A point on the screen, pixels from the top left.
pub type Point = (f32, f32);

/// Where text is, against the point it is given.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Align {
    Left,
    Centre,
    Right,
}

/// Which lettering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Font {
    /// Plain text.
    Plain,
    /// The big lettering of the game's money and numbers. Digits and capitals only.
    Digits,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TextStyle {
    /// Height of the letters, pixels.
    pub size: f32,
    pub color: Color,
    pub align: Align,
    pub font: Font,
}

/// What the HUD draws on.
pub trait Canvas {
    /// Fills a four-sided shape whose corners are given in order around it.
    fn quad(&mut self, corners: [Point; 4], color: Color);

    /// Writes text whose top is at `at`, and whose left, middle or right is there as the style's
    /// alignment says.
    fn text(&mut self, at: Point, text: &str, style: TextStyle);
}
