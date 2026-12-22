use super::{Align, Canvas, Color, Font, Point, TextStyle, shapes::rect};

/// An upright bar that fills with a pedal, with its letter under it.
pub(crate) struct PedalBar {
    pub(crate) top_left: Point,
    pub(crate) size: (f32, f32),
    pub(crate) label: &'static str,
    pub(crate) color: Color,
    pub(crate) unit: f32,
}

impl PedalBar {
    pub(crate) fn draw(&self, canvas: &mut dyn Canvas, amount: f64) {
        let ((x, y), (width, height)) = (self.top_left, self.size);
        rect(canvas, (x, y), (width, height), Color::DIAL);
        let filled = height * amount.clamp(0.0, 1.0) as f32;
        if filled > 0.0 {
            rect(
                canvas,
                (x, y + height - filled),
                (width, filled),
                self.color,
            );
        }
        canvas.text(
            (x + width / 2.0, y + height + 2.0 * self.unit),
            self.label,
            TextStyle {
                size: 8.0 * self.unit,
                color: Color::LABEL,
                align: Align::Centre,
                font: Font::Plain,
            },
        );
    }
}
