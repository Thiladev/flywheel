//! The HUD (phase 8): a tachometer with the gear and the speed, the clutch and throttle, shift
//! lights, a turbo's boost and messages. It draws on a [`Canvas`], which the plugin implements with the game's own
//! 2D drawing and the `hud_preview` example with SVG, so that it can be looked at without the
//! game.

mod boost_gauge;
mod canvas;
mod color;
mod corner;
mod dashboard;
mod pedal_bar;
mod settings;
mod shapes;
mod shift_lights;
mod tachometer;

pub use canvas::{Align, Canvas, Font, Point, TextStyle};
pub use color::Color;
pub use corner::Corner;
pub use dashboard::{Boost, Dashboard};
pub use settings::HudSettings;

use boost_gauge::BoostGauge;
use pedal_bar::PedalBar;
use shift_lights::ShiftLights;
use tachometer::Tachometer;

/// The game's screen height the sizes below are written for; a bigger screen scales them up.
const BASE_HEIGHT: f32 = 448.0;
/// The radius of the dial, and the room left to the edges of the screen.
const RADIUS: f32 = 54.0;
const MARGIN: f32 = 14.0;
/// The pedal bars beside the dial.
const BAR: (f32, f32) = (7.0, 76.0);
const BAR_GAP: f32 = 5.0;
/// The radius of the boost gauge, beyond the pedals.
const BOOST_RADIUS: f32 = 26.0;
/// The height of a line of message.
const MESSAGE_SIZE: f32 = 11.0;

/// Draws the HUD of `dashboard` on a screen of `screen` pixels. `seconds` is a running clock,
/// for what blinks.
pub fn draw(
    canvas: &mut dyn Canvas,
    settings: &HudSettings,
    dashboard: &Dashboard,
    screen: (f32, f32),
    seconds: f64,
) {
    let unit = screen.1 / BASE_HEIGHT * settings.scale;
    let radius = RADIUS * unit;
    let margin = MARGIN * unit;
    let corner = settings.position;
    // The dial sits in its corner, with room above it for the lights and the message.
    let centre_x = if corner.right() {
        screen.0 - margin - radius
    } else {
        margin + radius
    };
    let above = 30.0 * unit;
    let centre_y = if corner.bottom() {
        screen.1 - margin - radius
    } else {
        margin + above + radius
    };
    let centre = (centre_x, centre_y);

    Tachometer {
        centre,
        radius,
        unit,
    }
    .draw(canvas, dashboard);

    ShiftLights {
        centre: (centre_x, centre_y - radius - 9.0 * unit),
        unit,
    }
    .draw(canvas, dashboard, seconds);

    // The pedals are on the side of the dial away from the edge of the screen.
    let step = (BAR.0 + BAR_GAP) * unit;
    let first = if corner.right() {
        centre_x - radius - step
    } else {
        centre_x + radius + BAR_GAP * unit
    };
    let bar_top = centre_y + radius - (BAR.1 + 11.0) * unit;
    let mut pedals = vec![("T", Color::THROTTLE, dashboard.throttle)];
    if let Some(clutch) = dashboard.clutch {
        pedals.push(("C", Color::CLUTCH, clutch));
    }
    let pedal_count = pedals.len();
    for (i, (label, color, amount)) in pedals.into_iter().enumerate() {
        let away = i as f32 * step;
        let x = if corner.right() {
            first - away
        } else {
            first + away
        };
        PedalBar {
            top_left: (x, bar_top),
            size: (BAR.0 * unit, BAR.1 * unit),
            label,
            color,
            unit,
        }
        .draw(canvas, amount);
    }

    if let Some(boost) = dashboard.boost {
        // Past the last pedal, on the dial's bottom line.
        let gauge = BOOST_RADIUS * unit;
        let past = (pedal_count - 1) as f32 * step;
        let x = if corner.right() {
            first - past - BAR_GAP * unit - gauge
        } else {
            first + past + (BAR.0 + BAR_GAP) * unit + gauge
        };
        BoostGauge {
            centre: (x, centre_y + radius - gauge),
            radius: gauge,
            unit,
        }
        .draw(canvas, boost);
    }

    if let Some(message) = &dashboard.message {
        let (x, align) = if corner.right() {
            (screen.0 - margin, Align::Right)
        } else {
            (margin, Align::Left)
        };
        canvas.text(
            (x, centre_y - radius - (19.0 + MESSAGE_SIZE) * unit),
            message,
            TextStyle {
                size: MESSAGE_SIZE * unit,
                color: Color::WARNING,
                align,
                font: Font::Plain,
            },
        );
    }
}

#[cfg(test)]
mod tests;
