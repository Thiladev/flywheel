use core::f32::consts::PI;

use super::{
    Align, Canvas, Color, Font, Point, TextStyle,
    dashboard::Boost,
    shapes::{polar, ring},
};

/// Like the tachometer: three quarters of a circle from the bottom left, clockwise.
const FROM: f32 = 0.75 * PI;
const SWEEP: f32 = 1.5 * PI;

/// The small dial of a turbo's pressure.
pub(crate) struct BoostGauge {
    pub(crate) centre: Point,
    pub(crate) radius: f32,
    pub(crate) unit: f32,
}

/// The pressure at the end of the dial: the next half bar past what the turbo makes.
pub(crate) fn dial_end(full_bar: f64) -> f64 {
    ((full_bar * 1.1 * 2.0).ceil() / 2.0).max(0.5)
}

impl BoostGauge {
    fn text(&self, canvas: &mut dyn Canvas, down: f32, text: &str, size: f32, color: Color) {
        canvas.text(
            (self.centre.0, self.centre.1 + down * self.unit),
            text,
            TextStyle {
                size: size * self.unit,
                color,
                align: Align::Centre,
                font: Font::Plain,
            },
        );
    }

    pub(crate) fn draw(&self, canvas: &mut dyn Canvas, boost: Boost) {
        let (centre, radius, unit) = (self.centre, self.radius, self.unit);
        let end = dial_end(boost.full_bar);
        let angle = |bar: f64| FROM + SWEEP * (bar / end).clamp(0.0, 1.0) as f32;
        let band = (radius - 5.0 * unit, radius - 1.5 * unit);
        let now = angle(boost.bar);

        ring(canvas, centre, (0.0, radius), (0.0, 2.0 * PI), Color::DIAL);
        ring(canvas, centre, band, (FROM, FROM + SWEEP), Color::TRACK);
        ring(canvas, centre, band, (FROM, now), Color::HIGH);
        // A mark every half bar.
        for n in 0..=(end * 2.0).round() as u32 {
            let at = angle(f64::from(n) / 2.0);
            ring(
                canvas,
                centre,
                (radius - 7.5 * unit, radius - 5.0 * unit),
                (at - 0.03, at + 0.03),
                Color::LABEL,
            );
        }
        canvas.quad(
            [
                polar(centre, radius * 0.55, now - 0.11),
                polar(centre, radius - 3.0 * unit, now - 0.025),
                polar(centre, radius - 3.0 * unit, now + 0.025),
                polar(centre, radius * 0.55, now + 0.11),
            ],
            Color::NEEDLE,
        );

        self.text(
            canvas,
            -8.0,
            &format!("{:.1}", boost.bar),
            11.0,
            Color::TEXT,
        );
        self.text(canvas, 4.0, "bar", 7.0, Color::LABEL);
        self.text(canvas, 14.0, "BOOST", 6.5, Color::LABEL);
    }
}
