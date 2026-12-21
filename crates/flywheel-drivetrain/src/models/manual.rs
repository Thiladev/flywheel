//! A manual gearbox: a clutch pedal and a gear lever (an H-pattern or sequential).

use super::{Built, DriverInput, Fitting, GearboxModel, LeverControl, join_gear};
use crate::coupling::{Clutch, Coupling};
use crate::error::ConfigError;
use crate::gearbox::{CLUTCH_REQUIRED, Gear, ManualGearbox, ManualKind, ShiftRequest};

const H_PATTERN_SHIFT_TIME: f64 = 0.2;
const SEQUENTIAL_SHIFT_TIME: f64 = 0.12;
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
        let gearbox = match fitting.manual {
            ManualKind::HPattern => {
                ManualGearbox::h_pattern(fitting.ratios.clone(), H_PATTERN_SHIFT_TIME)
            }
            ManualKind::Sequential => {
                ManualGearbox::sequential(fitting.ratios.clone(), SEQUENTIAL_SHIFT_TIME)
            }
        }?
        .in_gear(gear)?;
        Ok(Built {
            coupling: Coupling::Clutch(clutch),
            gearbox: Box::new(gearbox),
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

    fn refusal(&self, manual: ManualKind, clutch: f64) -> &'static str {
        if manual == ManualKind::HPattern && clutch < CLUTCH_REQUIRED {
            "Gear not selected: hold the clutch"
        } else {
            "Gear not available"
        }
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
    use crate::gearbox::GearRatios;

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
    fn a_refused_gear_blames_the_clutch_only_on_an_h_pattern_that_was_not_pressed() {
        assert_eq!(
            Manual.refusal(ManualKind::HPattern, 0.2),
            "Gear not selected: hold the clutch"
        );
        assert_eq!(
            Manual.refusal(ManualKind::HPattern, 1.0),
            "Gear not available"
        );
        assert_eq!(
            Manual.refusal(ManualKind::Sequential, 0.0),
            "Gear not available"
        );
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
        for manual in [ManualKind::HPattern, ManualKind::Sequential] {
            let built = Manual
                .build(&Fitting {
                    ratios: &ratios,
                    speed: 0.0,
                    wheel_radius: 0.33,
                    redline_rpm: 6500.0,
                    peak_torque: 200.0,
                    torque_curve: Curve::constant(150.0),
                    manual,
                })
                .unwrap();
            assert!(matches!(built.coupling, Coupling::Clutch(_)));
            assert_eq!(built.gear, Gear::Neutral);
        }
    }
}
