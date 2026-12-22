//! The lever of a sequential manual gearbox: up and down, one gear at a time, no clutch needed.

use super::ManualPattern;
use crate::error::ConfigError;
use crate::gearbox::{Gear, GearRatios, Gearbox, SequentialGearbox};

const SHIFT_TIME: f64 = 0.12;

pub struct Sequential;

impl ManualPattern for Sequential {
    fn id(&self) -> &'static str {
        "sequential"
    }

    fn gearbox(&self, ratios: GearRatios, gear: Gear) -> Result<Box<dyn Gearbox>, ConfigError> {
        Ok(Box::new(
            SequentialGearbox::new(ratios, SHIFT_TIME)?.in_gear(gear)?,
        ))
    }

    fn refusal(&self, _clutch: f64) -> &'static str {
        "Gear not available"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_refused_gear_never_blames_the_clutch() {
        assert_eq!(Sequential.refusal(0.0), "Gear not available");
    }
}
