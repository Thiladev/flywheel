//! The driver's feet: how a pedal that a game reports as pressed or not (or as a raw axis) moves
//! like a pedal, and the stall assist that presses the clutch for a driver who has let the engine
//! die away at speed.
//!
//! A keyboard has two positions, and an engine that goes from idle to full throttle in one frame
//! is not how a foot works, so the pedals move at a finite speed.

use crate::drivetrain::Output;
use crate::gearbox::Gear;

/// The throttle moves this fast (full travel per second).
const THROTTLE_RISE: f64 = 4.0;
const THROTTLE_FALL: f64 = 10.0;
const CLUTCH_PRESS: f64 = 6.0;
/// Releasing is slow enough to spend about half a second in the bite zone.
const CLUTCH_RELEASE: f64 = 1.5;

/// The stall assist. A moving vehicle with a gear in and the engine running that lets the engine
/// fall below idle gets its clutch pressed, as a driver would, and held until the driver revs the
/// engine or presses the clutch. Dumping the clutch at a standstill still stalls, because the
/// assist only starts while moving.
const ASSIST_MIN_SPEED: f64 = 0.5;
/// The assist starts when the engine falls below this multiple of the idle speed...
const ASSIST_START: f64 = 0.95;
/// ...and ends when the engine is revved above this multiple of it, or the clutch pedal is
/// pressed this far.
const ASSIST_END: f64 = 1.3;
const ASSIST_END_PEDAL: f64 = 0.9;
/// How fast (per second) the assisted clutch opens and closes.
const ASSIST_OPEN_RATE: f64 = 10.0;
const ASSIST_CLOSE_RATE: f64 = 1.5;

/// What the driver's clutch does this frame: a button that is pressed or not, or an axis.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ClutchInput {
    /// The pedal is a button: pressed or not, and the pedal moves gradually.
    pub button: bool,
    /// The pedal is an axis, 0 released to 1 pressed. Used as it is, and wins over the button.
    pub axis: Option<f64>,
}

/// The throttle and clutch pedals, and the assist that helps the clutch.
#[derive(Clone, Copy, Debug, Default)]
pub struct Pedals {
    throttle: f64,
    clutch: f64,
    assist: f64,
    assisting: bool,
}

impl Pedals {
    /// Moves the throttle toward `demand` (0 to 1) for a frame of `dt` seconds.
    pub fn press_throttle(&mut self, demand: f64, dt: f64) {
        self.throttle = approach(
            self.throttle,
            demand.clamp(0.0, 1.0),
            THROTTLE_RISE,
            THROTTLE_FALL,
            dt,
        );
    }

    /// Moves the clutch pedal toward what the driver is doing for a frame of `dt` seconds.
    pub fn press_clutch(&mut self, input: ClutchInput, dt: f64) {
        self.clutch = match input.axis {
            Some(axis) if axis.is_finite() => axis.clamp(0.0, 1.0),
            _ => approach(
                self.clutch,
                if input.button { 1.0 } else { 0.0 },
                CLUTCH_PRESS,
                CLUTCH_RELEASE,
                dt,
            ),
        };
    }

    /// Presses the clutch for a moving engine that is about to stall, and lets it out again once
    /// the driver takes over. `last` is the previous frame's result and `speed` the vehicle's
    /// speed, m/s.
    pub fn update_assist(&mut self, last: Option<&Output>, speed: f64, idle_rpm: f64, dt: f64) {
        let Some(output) = last else {
            return;
        };
        let rpm = output.engine_rpm();
        let in_gear = matches!(output.target_gear, Gear::Forward(_) | Gear::Reverse);
        if !self.assisting {
            self.assisting = in_gear
                && output.engine_running
                && speed.abs() > ASSIST_MIN_SPEED
                && rpm < ASSIST_START * idle_rpm;
        } else if rpm > ASSIST_END * idle_rpm
            || self.clutch > ASSIST_END_PEDAL
            || !in_gear
            || !output.engine_running
        {
            self.assisting = false;
        }
        let target = if self.assisting { 1.0 } else { 0.0 };
        self.assist = approach(self.assist, target, ASSIST_OPEN_RATE, ASSIST_CLOSE_RATE, dt);
    }

    /// The throttle, 0 to 1.
    #[must_use]
    pub fn throttle(&self) -> f64 {
        self.throttle
    }

    /// The driver's clutch pedal, 0 released to 1 pressed, without the assist.
    #[must_use]
    pub fn clutch(&self) -> f64 {
        self.clutch
    }

    /// How far the assist presses the clutch, 0 to 1.
    #[must_use]
    pub fn assist(&self) -> f64 {
        self.assist
    }

    /// Whether the assist is holding the clutch down.
    #[must_use]
    pub fn assisting(&self) -> bool {
        self.assisting
    }

    /// The clutch the drivetrain sees: the driver's or the assist's, whichever is more pressed.
    #[must_use]
    pub fn clutch_command(&self) -> f64 {
        self.clutch.max(self.assist)
    }
}

/// Moves `value` toward `target` at `rise` per second going up and `fall` per second going down.
fn approach(value: f64, target: f64, rise: f64, fall: f64, dt: f64) -> f64 {
    if target > value {
        (value + rise * dt).min(target)
    } else {
        (value - fall * dt).max(target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivetrain::{Drivetrain, Input};

    const DT: f64 = 1.0 / 60.0;

    #[test]
    fn the_throttle_rises_and_falls_at_a_finite_speed() {
        let mut pedals = Pedals::default();
        pedals.press_throttle(1.0, DT);
        assert!((pedals.throttle() - THROTTLE_RISE * DT).abs() < 1e-12);
        for _ in 0..120 {
            pedals.press_throttle(1.0, DT);
        }
        assert_eq!(pedals.throttle(), 1.0);
        pedals.press_throttle(0.0, DT);
        assert!((pedals.throttle() - (1.0 - THROTTLE_FALL * DT)).abs() < 1e-12);
    }

    #[test]
    fn the_throttle_demand_is_kept_within_the_pedal() {
        let mut pedals = Pedals::default();
        for _ in 0..120 {
            pedals.press_throttle(7.0, DT);
        }
        assert_eq!(pedals.throttle(), 1.0);
        for _ in 0..120 {
            pedals.press_throttle(-3.0, DT);
        }
        assert_eq!(pedals.throttle(), 0.0);
    }

    #[test]
    fn a_clutch_button_moves_the_pedal_and_releases_slower_than_it_presses() {
        let mut pedals = Pedals::default();
        let pressed = ClutchInput {
            button: true,
            axis: None,
        };
        let released = ClutchInput::default();
        pedals.press_clutch(pressed, DT);
        assert!((pedals.clutch() - CLUTCH_PRESS * DT).abs() < 1e-12);
        for _ in 0..60 {
            pedals.press_clutch(pressed, DT);
        }
        assert_eq!(pedals.clutch(), 1.0);
        pedals.press_clutch(released, DT);
        assert!((pedals.clutch() - (1.0 - CLUTCH_RELEASE * DT)).abs() < 1e-12);
    }

    #[test]
    fn a_clutch_axis_is_used_as_it_is_and_wins_over_the_button() {
        let mut pedals = Pedals::default();
        pedals.press_clutch(
            ClutchInput {
                button: true,
                axis: Some(0.55),
            },
            DT,
        );
        assert_eq!(pedals.clutch(), 0.55);
        pedals.press_clutch(
            ClutchInput {
                button: false,
                axis: Some(2.0),
            },
            DT,
        );
        assert_eq!(pedals.clutch(), 1.0);
        // A broken axis falls back to the button.
        pedals.press_clutch(
            ClutchInput {
                button: false,
                axis: Some(f64::NAN),
            },
            DT,
        );
        assert!(pedals.clutch() < 1.0);
    }

    /// A drivetrain's output with the engine at `rpm` in `gear`.
    fn output(rpm: f64, gear: Gear, running: bool) -> Output {
        use crate::{DriveLayout, GearboxType, Vehicle, VehicleClass, VehicleSpec};
        let spec = VehicleSpec {
            class: VehicleClass::Car,
            diesel: false,
            mass: 1500.0,
            first_gear_acceleration: 10.0,
            gear_top_speeds: vec![15.0, 25.0, 35.0],
            layout: DriveLayout::Rear,
        };
        let mut drivetrain: Drivetrain = Vehicle::build(&spec, 10.0, GearboxType::MANUAL)
            .unwrap()
            .drivetrain;
        drivetrain.set_engine_speed(rpm * crate::units::RAD_S_PER_RPM);
        let mut out = drivetrain.step(0.0, &Input::default());
        out.target_gear = gear;
        out.engine_running = running;
        out
    }

    #[test]
    fn the_assist_presses_the_clutch_for_a_moving_engine_below_idle() {
        let mut pedals = Pedals::default();
        let low = output(300.0, Gear::Forward(3), true);
        pedals.update_assist(Some(&low), 10.0, 850.0, DT);
        assert!(pedals.assisting());
        assert!(pedals.assist() > 0.0);
        assert!(pedals.clutch_command() > pedals.clutch());
    }

    #[test]
    fn the_assist_leaves_a_standstill_neutral_and_a_healthy_engine_alone() {
        let low = output(300.0, Gear::Forward(3), true);
        let mut pedals = Pedals::default();
        pedals.update_assist(Some(&low), 0.1, 850.0, DT);
        assert!(!pedals.assisting(), "a standstill still stalls");
        pedals.update_assist(Some(&output(300.0, Gear::Neutral, true)), 10.0, 850.0, DT);
        assert!(!pedals.assisting(), "neutral");
        pedals.update_assist(
            Some(&output(300.0, Gear::Forward(3), false)),
            10.0,
            850.0,
            DT,
        );
        assert!(!pedals.assisting(), "a stopped engine");
        pedals.update_assist(
            Some(&output(2000.0, Gear::Forward(3), true)),
            10.0,
            850.0,
            DT,
        );
        assert!(!pedals.assisting(), "a healthy engine");
        pedals.update_assist(None, 10.0, 850.0, DT);
        assert!(!pedals.assisting(), "nothing yet");
    }

    #[test]
    fn the_assist_lets_go_once_the_engine_is_revved() {
        let mut pedals = Pedals::default();
        pedals.update_assist(
            Some(&output(300.0, Gear::Forward(3), true)),
            10.0,
            850.0,
            DT,
        );
        assert!(pedals.assisting());
        // Between the two thresholds it holds on.
        pedals.update_assist(
            Some(&output(900.0, Gear::Forward(3), true)),
            10.0,
            850.0,
            DT,
        );
        assert!(pedals.assisting());
        pedals.update_assist(
            Some(&output(1300.0, Gear::Forward(3), true)),
            10.0,
            850.0,
            DT,
        );
        assert!(!pedals.assisting());
    }

    #[test]
    fn the_assist_lets_go_when_the_driver_presses_the_clutch() {
        let mut pedals = Pedals::default();
        pedals.update_assist(
            Some(&output(300.0, Gear::Forward(3), true)),
            10.0,
            850.0,
            DT,
        );
        pedals.press_clutch(
            ClutchInput {
                button: false,
                axis: Some(0.95),
            },
            DT,
        );
        pedals.update_assist(
            Some(&output(300.0, Gear::Forward(3), true)),
            10.0,
            850.0,
            DT,
        );
        assert!(!pedals.assisting());
    }
}
