use super::{Canvas, Color, Dashboard, Point, shapes::rect};

/// The share of the redline at which each light comes on.
const LIGHTS: [(f64, Color); 5] = [
    (0.76, Color::LIGHT_GREEN),
    (0.80, Color::LIGHT_GREEN),
    (0.84, Color::LIGHT_AMBER),
    (0.88, Color::LIGHT_AMBER),
    (0.92, Color::LIGHT_RED),
];
/// From here, and on the limiter, they all flash: change up.
const FLASH: f64 = 0.96;
/// Flashes a second.
const FLASH_RATE: f64 = 7.0;

/// The row of lights that says when to change up.
pub(crate) struct ShiftLights {
    pub(crate) centre: Point,
    pub(crate) unit: f32,
}

impl ShiftLights {
    pub(crate) fn draw(&self, canvas: &mut dyn Canvas, dashboard: &Dashboard, seconds: f64) {
        let share = dashboard.rpm / dashboard.redline_rpm.max(1.0);
        let flashing = dashboard.limiter || share >= FLASH;
        let lit = ((seconds * FLASH_RATE * 2.0) as u64).is_multiple_of(2);
        let (width, height, gap) = (12.0 * self.unit, 6.0 * self.unit, 4.0 * self.unit);
        let total = LIGHTS.len() as f32 * (width + gap) - gap;
        for (i, &(from, color)) in LIGHTS.iter().enumerate() {
            let color = if flashing {
                if lit {
                    Color::LIGHT_RED
                } else {
                    Color::LIGHT_OFF
                }
            } else if share >= from {
                color
            } else {
                Color::LIGHT_OFF
            };
            let x = self.centre.0 - total / 2.0 + i as f32 * (width + gap);
            rect(
                canvas,
                (x, self.centre.1 - height / 2.0),
                (width, height),
                color,
            );
        }
    }
}
