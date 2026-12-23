//! A hydraulic-era automatic: a torque converter and a box that picks the gear, with a lever that
//! has reverse, neutral, drive and the 3, 2 and 1 positions.
//!
//! What the numbers are based on (see `docs/implementation-plan.md`, phase 6): the shift schedule
//! of a 1990s four-speed goes by road speed against throttle, with separate up and down lines.
//! At minimum throttle it upshifts early (service-manual figures for a 700R4 put 1-2 at 11-13 mph,
//! which on that box is an engine at about 1500 rpm), at full throttle near the redline, and on a
//! lift-off it only downshifts when the engine would fall to about idle (4-3 coast-down at
//! 37-48 mph, 2-1 at 10-12 mph). It had no brake input. Engine braking was the driver's job, by
//! moving the lever to 3, 2 or 1, and those positions held the gear.

use super::join_gear;
use super::{
    Built, DriverInput, Fitting, GearboxModel, JOIN_STANDSTILL, LeverControl, ManualPattern, Wants,
};
use crate::Intake;
use crate::coupling::TorqueConverter;
use crate::curve::Curve;
use crate::error::ConfigError;
use crate::gearbox::{
    Gear, GearRatios, HydraulicAutomaticGearbox, HydraulicAutomaticSpec, LockupSpec, ShiftRequest,
};

/// A change of range takes about this long, in seconds.
const SHIFT_TIME: f64 = 0.3;
/// The share of the pedal the engine keeps through a shift (ignition retard / throttle closing).
const SHIFT_THROTTLE: f64 = 0.2;
/// The converter holds the engine near this share of the redline with the vehicle still and the
/// pedal down, and carries this share of the peak torque there (the proportions of the reference
/// automatic of the scenario tests).
const CONVERTER_STALL_RPM_SHARE: f64 = 0.41;
const CONVERTER_STALL_TORQUE_SHARE: f64 = 0.97;
/// The converter's lock-up clutch (a later addition to these boxes, from the 1980s) holds this
/// share of the engine's peak torque, so it holds the engine at full throttle in the top gear and
/// slips only if asked for more.
const LOCKUP_CAPACITY_SHARE: f64 = 1.1;
/// It is applied from this gear up (or the top gear, for a box with fewer), above this share of
/// the redline at the input shaft, with the pedal under the apply pedal, and let go over the
/// release pedal below the top gear. These are estimates, not measurements: the point is that it
/// stays open for a launch and a kickdown, and closed while cruising.
const LOCKUP_MIN_GEAR: u8 = 3;
const LOCKUP_MIN_RPM_SHARE: f64 = 0.25;
const LOCKUP_APPLY_PEDAL: f64 = 0.6;
const LOCKUP_RELEASE_PEDAL: f64 = 0.8;
const LOCKUP_APPLY_TIME: f64 = 0.5;
const LOCKUP_RELEASE_TIME: f64 = 0.15;
const LOCKUP_SETTLE_TIME: f64 = 1.0;
/// The speed of the gearbox's input shaft, as shares of the redline, at which it shifts up with
/// the pedal up and with it flat down. Light-throttle shifts come at about 1500 rpm on a
/// 6000 rpm engine; full-throttle ones near the redline.
const UPSHIFT_SHARES: (f64, f64) = (0.27, 0.88);
/// The same for down: with the pedal up, about idle (a lift-off only downshifts once the engine
/// would drop to idle); flat down, a kickdown whenever the engine would be under about half the
/// redline. The box pulls these under what the biggest ratio step allows, so it can never hunt.
const DOWNSHIFT_SHARES: (f64, f64) = (0.15, 0.55);
/// How the pedal moves the shift speeds: raised to this power, so light-throttle driving stays
/// near the minimum-throttle schedule. The one measurement I found has a 19 % pedal still
/// shifting 1-2 at the minimum-throttle speed (12 mph) where a flat-out launch shifts at 37 mph,
/// which a power of about 2 reproduces.
const PEDAL_EXPONENT: f64 = 2.0;
/// What the downshift speed must stay under, relative to the upshift speed over the biggest
/// ratio step (the gearbox itself insists on 5 %).
const HUNTING_MARGIN: f64 = 1.08;
/// A gear must have this much torque in hand over the road load before the box shifts up to it.
const LOAD_MARGIN: f64 = 1.25;
const MIN_SHIFT_INTERVAL: f64 = 0.8;
/// The pedals change the direction only below this speed, m/s.
const STANDSTILL: f64 = 1.0;

pub struct HydraulicAutomatic;

/// Where the selector is: reverse, neutral, or a range (the top one is drive).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Position {
    Reverse,
    Neutral,
    Range(u8),
}

impl Position {
    fn of(gear: Gear, range: Option<u8>, top: u8) -> Self {
        match gear {
            Gear::Reverse => Self::Reverse,
            Gear::Neutral => Self::Neutral,
            Gear::Forward(_) => Self::Range(range.unwrap_or(top).clamp(1, top)),
        }
    }

    /// The request that puts the selector here.
    fn request(self) -> ShiftRequest {
        ShiftRequest::Gear(match self {
            Self::Reverse => Gear::Reverse,
            Self::Neutral => Gear::Neutral,
            Self::Range(range) => Gear::Forward(range),
        })
    }
}

impl GearboxModel for HydraulicAutomatic {
    fn id(&self) -> &'static str {
        "hydraulic_automatic"
    }

    /// A torque converter and an automatic box, in drive: the gear the speed asks for when
    /// rolling, first when stopped, reverse when rolling backwards.
    fn build(&self, fitting: &Fitting) -> Result<Built, ConfigError> {
        let converter = TorqueConverter::from_stall(
            CONVERTER_STALL_TORQUE_SHARE * fitting.peak_torque,
            CONVERTER_STALL_RPM_SHARE * fitting.redline_rpm,
        )?
        .with_lockup(LOCKUP_CAPACITY_SHARE * fitting.peak_torque)?;
        let gear = if fitting.speed < -JOIN_STANDSTILL {
            Gear::Reverse
        } else {
            match join_gear(
                fitting.ratios,
                fitting.speed,
                fitting.wheel_radius,
                fitting.redline_rpm,
            ) {
                Gear::Neutral => Gear::Forward(1),
                other => other,
            }
        };
        let spec = schedule(
            fitting.ratios,
            fitting.redline_rpm,
            fitting.torque_curve.clone(),
            fitting.intake,
        );
        let gearbox =
            HydraulicAutomaticGearbox::new(fitting.ratios.clone(), spec)?.in_gear(gear)?;
        Ok(Built {
            coupling: Box::new(converter),
            gearbox: Box::new(gearbox),
            gear,
        })
    }

    fn has_clutch_pedal(&self) -> bool {
        false
    }

    fn picks_direction_from_pedals(&self) -> bool {
        true
    }

    /// The lever. Up and down move along the ranges (down from drive is 3, then 2, then 1; up
    /// goes back), a gear number selects that range, neutral and reverse go there. With nothing
    /// pressed the pedals choose the direction at a standstill: reverse when the reverse pedal
    /// is down, drive when the accelerator is down after reverse.
    fn request(&self, driver: &DriverInput) -> ShiftRequest {
        let top = driver.forward_gears.max(1);
        let current = Position::of(driver.gear, driver.range, top);
        let wanted = match driver.requested {
            ShiftRequest::Up => match current {
                Position::Reverse => Position::Neutral,
                Position::Neutral => Position::Range(top),
                Position::Range(range) => Position::Range((range + 1).min(top)),
            },
            ShiftRequest::Down => match current {
                Position::Reverse | Position::Neutral => Position::Reverse,
                Position::Range(range) => Position::Range(range.saturating_sub(1).max(1)),
            },
            ShiftRequest::Gear(Gear::Forward(range)) => Position::Range(range.clamp(1, top)),
            ShiftRequest::Gear(Gear::Neutral) => Position::Neutral,
            ShiftRequest::Gear(Gear::Reverse) => Position::Reverse,
            ShiftRequest::None => match driver.wants {
                Wants::Reverse
                    if matches!(current, Position::Range(_)) && driver.speed.abs() < STANDSTILL =>
                {
                    Position::Reverse
                }
                Wants::Forward if current == Position::Reverse && driver.speed > -STANDSTILL => {
                    Position::Range(top)
                }
                _ => return ShiftRequest::None,
            },
        };
        // Already there: nothing to ask, and nothing to be refused.
        if wanted == current {
            ShiftRequest::None
        } else {
            wanted.request()
        }
    }

    fn gear_label(&self, gear: Gear, range: Option<u8>, forward_gears: u8) -> String {
        match (gear, Position::of(gear, range, forward_gears.max(1))) {
            (Gear::Reverse, _) => "R".to_owned(),
            (Gear::Neutral, _) => "N".to_owned(),
            (Gear::Forward(gear), Position::Range(range)) if range >= forward_gears => {
                format!("D{gear}")
            }
            (Gear::Forward(gear), Position::Range(range)) => format!("{range} (gear {gear})"),
            (Gear::Forward(_), _) => "N".to_owned(),
        }
    }

    fn refusal(&self, _pattern: &dyn ManualPattern, _clutch: f64) -> &'static str {
        "Stop before changing direction"
    }

    fn controls(&self) -> &'static [(&'static str, &'static [LeverControl])] {
        &[
            ("Range", &[LeverControl::GearUp, LeverControl::GearDown]),
            ("Neutral", &[LeverControl::Neutral]),
            ("Reverse", &[LeverControl::Reverse]),
            ("Range number", &[LeverControl::GearNumber]),
            ("Start", &[LeverControl::Starter]),
        ]
    }
}

/// The shift schedule for these ratios and this engine.
fn schedule(
    ratios: &GearRatios,
    redline_rpm: f64,
    engine_torque: Curve,
    intake: &'static dyn Intake,
) -> HydraulicAutomaticSpec {
    let upshift_rpm = (
        UPSHIFT_SHARES.0 * redline_rpm,
        UPSHIFT_SHARES.1 * redline_rpm,
    );
    // The box refuses a schedule that would shift up and straight back down for the biggest step
    // between two gears, so the downshift speeds are pulled under what that step allows.
    let largest_step = (1..ratios.forward_gears())
        .map(|g| ratios.total(Gear::Forward(g)) / ratios.total(Gear::Forward(g + 1)))
        .fold(1.0, f64::max);
    let down = |share: f64, up: f64| (share * redline_rpm).min(up / largest_step / HUNTING_MARGIN);
    HydraulicAutomaticSpec {
        upshift_rpm,
        downshift_rpm: (
            down(DOWNSHIFT_SHARES.0, upshift_rpm.0),
            down(DOWNSHIFT_SHARES.1, upshift_rpm.1),
        ),
        engine_torque,
        intake,
        redline_rpm,
        pedal_exponent: PEDAL_EXPONENT,
        upshift_load_margin: LOAD_MARGIN,
        min_shift_interval: MIN_SHIFT_INTERVAL,
        shift_time: SHIFT_TIME,
        shift_throttle: SHIFT_THROTTLE,
        lockup: Some(LockupSpec {
            min_gear: LOCKUP_MIN_GEAR.min(ratios.forward_gears()),
            min_input_rpm: LOCKUP_MIN_RPM_SHARE * redline_rpm,
            release_pedal: LOCKUP_RELEASE_PEDAL,
            apply_pedal: LOCKUP_APPLY_PEDAL,
            apply_time: LOCKUP_APPLY_TIME,
            release_time: LOCKUP_RELEASE_TIME,
            settle_time: LOCKUP_SETTLE_TIME,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ThrottledIntake;
    use crate::models::HPattern;

    fn driver(requested: ShiftRequest, gear: Gear, range: Option<u8>) -> DriverInput {
        DriverInput {
            requested,
            gear,
            range,
            forward_gears: 4,
            wants: Wants::Nothing,
            speed: 0.0,
        }
    }

    fn ask(driver: &DriverInput) -> ShiftRequest {
        HydraulicAutomatic.request(driver)
    }

    #[test]
    fn up_and_down_walk_the_lever_and_stop_at_the_ends() {
        let up = |gear, range| ask(&driver(ShiftRequest::Up, gear, range));
        let down = |gear, range| ask(&driver(ShiftRequest::Down, gear, range));
        let range = |n| ShiftRequest::Gear(Gear::Forward(n));
        assert_eq!(up(Gear::Reverse, None), ShiftRequest::Gear(Gear::Neutral));
        assert_eq!(up(Gear::Neutral, None), range(4));
        assert_eq!(up(Gear::Forward(2), Some(2)), range(3));
        assert_eq!(up(Gear::Forward(4), Some(4)), ShiftRequest::None);
        assert_eq!(down(Gear::Forward(4), Some(4)), range(3));
        assert_eq!(down(Gear::Forward(2), Some(2)), range(1));
        assert_eq!(down(Gear::Forward(1), Some(1)), ShiftRequest::None);
        assert_eq!(down(Gear::Neutral, None), ShiftRequest::Gear(Gear::Reverse));
        assert_eq!(down(Gear::Reverse, None), ShiftRequest::None);
    }

    #[test]
    fn the_range_is_what_counts_not_the_gear_the_schedule_is_in() {
        // In third gear in drive, asking for drive again is nothing to ask.
        let request = ShiftRequest::Gear(Gear::Forward(4));
        assert_eq!(
            ask(&driver(request, Gear::Forward(3), Some(4))),
            ShiftRequest::None
        );
        // In range 2, asking for drive is.
        assert_eq!(ask(&driver(request, Gear::Forward(2), Some(2))), request);
        // A gear number above the top is drive.
        assert_eq!(
            ask(&driver(
                ShiftRequest::Gear(Gear::Forward(6)),
                Gear::Forward(1),
                Some(2)
            )),
            request
        );
    }

    #[test]
    fn the_pedals_choose_the_direction_only_when_nearly_stopped() {
        let with = |gear, range, wants, speed| DriverInput {
            wants,
            speed,
            ..driver(ShiftRequest::None, gear, range)
        };
        let reverse = ShiftRequest::Gear(Gear::Reverse);
        let drive = ShiftRequest::Gear(Gear::Forward(4));
        assert_eq!(
            ask(&with(Gear::Forward(1), Some(4), Wants::Reverse, 0.3)),
            reverse
        );
        // Rolling forward, the reverse pedal is the brake, not reverse.
        assert_eq!(
            ask(&with(Gear::Forward(2), Some(4), Wants::Reverse, 5.0)),
            ShiftRequest::None
        );
        assert_eq!(ask(&with(Gear::Reverse, None, Wants::Forward, -0.3)), drive);
        // Rolling back fast, the accelerator is the brake.
        assert_eq!(
            ask(&with(Gear::Reverse, None, Wants::Forward, -4.0)),
            ShiftRequest::None
        );
        // Neutral stays where the driver put it, whatever the pedals say.
        for wants in [Wants::Forward, Wants::Reverse] {
            assert_eq!(
                ask(&with(Gear::Neutral, None, wants, 0.0)),
                ShiftRequest::None
            );
        }
        assert_eq!(
            ask(&with(Gear::Forward(1), Some(4), Wants::Nothing, 0.0)),
            ShiftRequest::None
        );
    }

    #[test]
    fn the_lever_is_marked_by_range_and_gear() {
        let label = |gear, range| HydraulicAutomatic.gear_label(gear, range, 4);
        assert_eq!(label(Gear::Reverse, None), "R");
        assert_eq!(label(Gear::Neutral, None), "N");
        assert_eq!(label(Gear::Forward(3), Some(4)), "D3");
        assert_eq!(label(Gear::Forward(2), None), "D2");
        assert_eq!(label(Gear::Forward(2), Some(2)), "2 (gear 2)");
        assert_eq!(label(Gear::Forward(1), Some(1)), "1 (gear 1)");
    }

    #[test]
    fn the_shift_schedule_is_in_the_shape_the_research_gives() {
        let ratios = GearRatios::new([3.1, 1.8, 1.3, 1.0], 3.0, 3.5, 0.92).unwrap();
        let curve = Curve::new([(1000.0, 100.0), (4000.0, 150.0), (6500.0, 120.0)]).unwrap();
        let spec = schedule(&ratios, 6500.0, curve, &ThrottledIntake);
        // Light-throttle upshift at about 1500-1900 rpm, flat-out near the redline.
        assert!((1500.0..1900.0).contains(&spec.upshift_rpm.0), "{spec:?}");
        assert!(spec.upshift_rpm.1 > 0.8 * 6500.0, "{spec:?}");
        // A lift-off downshift near idle speed (well under the light-throttle upshift).
        assert!(spec.downshift_rpm.0 < 1100.0, "{spec:?}");
        assert!(spec.downshift_rpm.0 < spec.upshift_rpm.0);
        // The box accepts it: it can never hunt.
        assert!(HydraulicAutomaticGearbox::new(ratios, spec).is_ok());
    }

    #[test]
    fn it_builds_in_drive_or_reverse_with_a_converter() {
        let ratios = GearRatios::new([3.5, 2.0, 1.4, 1.0], 3.2, 4.0, 0.95).unwrap();
        let build = |speed| {
            HydraulicAutomatic
                .build(&Fitting {
                    ratios: &ratios,
                    speed,
                    wheel_radius: 0.33,
                    redline_rpm: 6500.0,
                    peak_torque: 200.0,
                    torque_curve: Curve::constant(150.0),
                    intake: &ThrottledIntake,
                    pattern: &HPattern,
                })
                .unwrap()
        };
        let stopped = build(0.0);
        // A converter that the gearbox can lock, which no pedal and no direct drive does.
        assert!(stopped.coupling.lockable() && !stopped.coupling.always_locked());
        assert_eq!(stopped.coupling.holding_torque(1.0, 0.0), 0.0);
        assert_eq!(stopped.gear, Gear::Forward(1));
        assert_eq!(build(-6.0).gear, Gear::Reverse);
        assert!(matches!(build(30.0).gear, Gear::Forward(g) if g >= 2));
    }
}
