//! The lever of an H-pattern manual gearbox: any gear straight from the gate, with the clutch down.

use super::ManualPattern;
use crate::error::ConfigError;
use crate::gearbox::{CLUTCH_REQUIRED, Gear, GearRatios, Gearbox, HPatternGearbox};

const SHIFT_TIME: f64 = 0.2;

pub struct HPattern;

impl ManualPattern for HPattern {
    fn id(&self) -> &'static str {
        "h_pattern"
    }

    fn gearbox(&self, ratios: GearRatios, gear: Gear) -> Result<Box<dyn Gearbox>, ConfigError> {
        Ok(Box::new(
            HPatternGearbox::new(ratios, SHIFT_TIME)?.in_gear(gear)?,
        ))
    }

    fn refusal(&self, clutch: f64) -> &'static str {
        if clutch < CLUTCH_REQUIRED {
            "Gear not selected: hold the clutch"
        } else {
            "Gear not available"
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_refused_gear_blames_the_clutch_only_when_it_was_not_pressed() {
        assert_eq!(HPattern.refusal(0.2), "Gear not selected: hold the clutch");
        assert_eq!(HPattern.refusal(1.0), "Gear not available");
    }
}
