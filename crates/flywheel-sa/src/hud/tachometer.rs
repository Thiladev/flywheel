use core::f32::consts::PI;

use super::{
    Align, Canvas, Color, Dashboard, Font, Point, TextStyle,
    shapes::{polar, ring},
};

/// The dial runs three quarters of a circle from the bottom left, clockwise.
const FROM: f32 = 0.75 * PI;
const SWEEP: f32 = 1.5 * PI;
/// From this share of the redline on, the rev band turns to the warning colour.
const HIGH: f64 = 0.8;

/// The round dial: the revs, and in the middle the gear and the speed.
pub(crate) struct Tachometer {
    pub(crate) centre: Point,
    pub(crate) radius: f32,
    pub(crate) unit: f32,
}

/// The revs at the end of the dial: the next thousand past the redline and a little more.
pub(crate) fn dial_end(redline_rpm: f64) -> f64 {
    ((redline_rpm * 1.08 / 1000.0).ceil() * 1000.0).max(1000.0)
}

impl Tachometer {
    fn text(&self, canvas: &mut dyn Canvas, down: f32, text: &str, style: (f32, Color, Font)) {
        let (size, color, font) = style;
        canvas.text(
            (self.centre.0, self.centre.1 + down * self.unit),
            text,
            TextStyle {
                size: size * self.unit,
                color,
                align: Align::Centre,
                font,
            },
        );
    }

    pub(crate) fn draw(&self, canvas: &mut dyn Canvas, dashboard: &Dashboard) {
        let (centre, radius, unit) = (self.centre, self.radius, self.unit);
        let end = dial_end(dashboard.redline_rpm);
        let angle = |rpm: f64| FROM + SWEEP * (rpm / end).clamp(0.0, 1.0) as f32;
        let band = (radius - 7.0 * unit, radius - 2.0 * unit);

        ring(canvas, centre, (0.0, radius), (0.0, 2.0 * PI), Color::DIAL);
        let redline = angle(dashboard.redline_rpm);
        ring(canvas, centre, band, (FROM, redline), Color::TRACK);
        ring(
            canvas,
            centre,
            band,
            (redline, FROM + SWEEP),
            Color::REDLINE_DIM,
        );
        // What the engine is turning, over the track.
        let now = angle(dashboard.rpm);
        let high = angle(HIGH * dashboard.redline_rpm);
        ring(canvas, centre, band, (FROM, now.min(high)), Color::FILL);
        ring(canvas, centre, band, (high, now.min(redline)), Color::HIGH);
        ring(canvas, centre, band, (redline, now), Color::REDLINE);

        // A mark every thousand, with its number, or every other one on a long dial.
        let thousands = (end / 1000.0).round() as u32;
        let every = if thousands > 9 { 2 } else { 1 };
        for n in 0..=thousands {
            let at = angle(f64::from(n) * 1000.0);
            ring(
                canvas,
                centre,
                (radius - 11.0 * unit, radius - 7.0 * unit),
                (at - 0.015, at + 0.015),
                Color::LABEL,
            );
            if n % every == 0 {
                let (x, y) = polar(centre, radius - 17.0 * unit, at);
                canvas.text(
                    (x, y - 4.0 * unit),
                    &n.to_string(),
                    TextStyle {
                        size: 8.0 * unit,
                        color: Color::LABEL,
                        align: Align::Centre,
                        font: Font::Plain,
                    },
                );
            }
        }

        // The needle, from just outside the figures in the middle.
        let tip = radius - 4.0 * unit;
        let root = radius * 0.5;
        canvas.quad(
            [
                polar(centre, root, now - 0.07),
                polar(centre, tip, now - 0.012),
                polar(centre, tip, now + 0.012),
                polar(centre, root, now + 0.07),
            ],
            Color::NEEDLE,
        );

        self.text(
            canvas,
            -24.0,
            &dashboard.gear,
            (28.0, Color::TEXT, Font::Digits),
        );
        let speed = format!("{:.0}", dashboard.speed.abs());
        self.text(canvas, 7.0, &speed, (15.0, Color::TEXT, Font::Digits));
        self.text(canvas, 23.0, "km/h", (8.0, Color::LABEL, Font::Plain));
        self.text(
            canvas,
            38.0,
            &dashboard.gearbox,
            (7.0, Color::LABEL, Font::Plain),
        );
    }
}
