//! The HUD drawn with the game's own 2D drawing: polygons and its lettering.

use crate::{
    api::{self, font},
    hud::{Align, Canvas, Color, Font, Point, TextStyle},
};

/// The height of the game's letters for a glyph scale of 1, pixels.
const LETTER_HEIGHT: f32 = 18.0;
/// The glyph scale across, for a scale of 1 down, that keeps the letters' own proportions.
const ASPECT: f32 = 0.55;

/// Draws straight to the screen. Only while the game is drawing its 2D, as in `CHud::Draw`.
pub struct GameCanvas;

impl Canvas for GameCanvas {
    fn quad(&mut self, corners: [Point; 4], Color { r, g, b, a }: Color) {
        api::draw_quad(corners, [r, g, b, a]);
    }

    fn text(&mut self, (x, y): Point, text: &str, style: TextStyle) {
        let scale = style.size / LETTER_HEIGHT;
        let Color { r, g, b, a } = style.color;
        font::print(
            text,
            x,
            y,
            font::Style {
                scale: (scale * ASPECT, scale),
                color: [r, g, b, a],
                font: match style.font {
                    Font::Plain => font::SUBTITLES,
                    Font::Digits => font::PRICEDOWN,
                },
                align: match style.align {
                    Align::Left => font::Align::Left,
                    Align::Centre => font::Align::Centre,
                    Align::Right => font::Align::Right,
                },
            },
        );
    }
}
