//! A manual gearbox: a clutch pedal and a gear lever. How the lever works (an H-pattern, a
//! sequential) is a [`ManualPattern`], which the vehicle brings along.

use super::{Built, DriverInput, Fitting, GearboxModel, LeverControl, join_gear};
use crate::coupling::Clutch;
use crate::error::ConfigError;
use crate::gearbox::{Gear, GearRatios, Gearbox, ShiftRequest};

/// How the lever of a manual gearbox works: which gearbox it makes, and what is said when it
/// refuses a gear. One type for each ([`HPattern`](super::HPattern),
/// [`Sequential`](super::Sequential)).
pub trait ManualPattern: Sync {
    /// A short name, for logs and tests.
    fn id(&self) -> &'static str;

    /// The gearbox, with the vehicle's ratios, in `gear`.
    ///
    /// # Errors
    /// When the ratios cannot make a gearbox of this kind, or it has no such gear.
    fn gearbox(&self, ratios: GearRatios, gear: Gear) -> Result<Box<dyn Gearbox>, ConfigError>;

    /// What is said when the gearbox refuses a gear. `clutch` is the pedal, 0 to 1.
    fn refusal(&self, clutch: f64) -> &'static str;
}

/// The clutch carries this many times the engine's peak torque.
const CLUTCH_CAPACITY_SHARE: f64 = 1.8;

pub struct Manual;

impl GearboxModel for Manual {
    fn id(&self) -> &'static str {
        "manual"
    }

    /// A clutch and a manual box, joined in the gear that suits the speed (neutral when nearly
    /// stopped).
    fn build(&self, fitting: &Fitting) -> Result<Built, ConfigError> {
        let gear = join_gear(
            fitting.ratios,
            fitting.speed,
            fitting.wheel_radius,
            fitting.redline_rpm,
        );
        let clutch = Clutch::new(CLUTCH_CAPACITY_SHARE * fitting.peak_torque)?;
        let gearbox = fitting.pattern.gearbox(fitting.ratios.clone(), gear)?;
        Ok(Built {
            coupling: Box::new(clutch),
            gearbox,
            gear,
        })
    }

    fn has_clutch_pedal(&self) -> bool {
        true
    }

    fn picks_direction_from_pedals(&self) -> bool {
        false
    }

    /// The driver's own request, as it is.
    fn request(&self, driver: &DriverInput) -> ShiftRequest {
        driver.requested
    }

    fn gear_label(&self, gear: Gear, _range: Option<u8>, _forward_gears: u8) -> String {
        match gear {
            Gear::Reverse => "R".to_owned(),
            Gear::Neutral => "N".to_owned(),
            Gear::Forward(n) => n.to_string(),
        }
    }

    fn refusal(&self, pattern: &dyn ManualPattern, clutch: f64) -> &'static str {
        pattern.refusal(clutch)
    }

    fn controls(&self) -> &'static [(&'static str, &'static [LeverControl])] {
        &[
            ("Clutch", &[LeverControl::Clutch]),
            ("Gear", &[LeverControl::GearUp, LeverControl::GearDown]),
            ("Neutral", &[LeverControl::Neutral]),
            ("Reverse", &[LeverControl::Reverse]),
            ("Start", &[LeverControl::Starter]),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curve::Curve;
    use crate::models::{HPattern, Sequential};

    #[test]
    fn the_drivers_request_goes_through_untouched() {
        for request in [
            ShiftRequest::None,
            ShiftRequest::Up,
            ShiftRequest::Down,
            ShiftRequest::Gear(Gear::Forward(3)),
        ] {
            let driver = DriverInput {
                requested: request,
                gear: Gear::Neutral,
                range: None,
                forward_gears: 5,
                wants: super::super::Wants::Reverse,
                speed: 0.0,
            };
            assert_eq!(Manual.request(&driver), request);
        }
    }

    #[test]
    fn gears_are_marked_plainly() {
        assert_eq!(Manual.gear_label(Gear::Forward(3), None, 5), "3");
        assert_eq!(Manual.gear_label(Gear::Reverse, None, 5), "R");
        assert_eq!(Manual.gear_label(Gear::Neutral, None, 5), "N");
    }

    #[test]
    fn it_builds_either_pattern_with_a_clutch() {
        let ratios = GearRatios::new([3.5, 2.0, 1.4, 1.0], 3.2, 4.0, 0.95).unwrap();
        for pattern in [&HPattern as &dyn ManualPattern, &Sequential] {
            let built = Manual
                .build(&Fitting {
                    ratios: &ratios,
                    speed: 0.0,
                    wheel_radius: 0.33,
                    redline_rpm: 6500.0,
                    peak_torque: 200.0,
                    torque_curve: Curve::constant(150.0),
                    intake: &crate::ThrottledIntake,
                    pattern,
                })
                .unwrap();
            assert!(built.coupling.lockable() && !built.coupling.always_locked());
            assert_eq!(built.gear, Gear::Neutral);
        }
    }
}
