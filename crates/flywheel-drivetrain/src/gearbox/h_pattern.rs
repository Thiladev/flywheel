//! An H-pattern manual gearbox: any gear can be picked straight from the lever, through neutral,
//! and the clutch pedal has to be down to do it.

use super::selector::Selector;
use super::{Gear, GearRatios, Gearbox, GearboxInput, ShiftOutcome, ShiftRequest};
use crate::error::{ConfigError, ensure};

/// The clutch pedal position above which an H-pattern gearbox accepts a gear.
pub(crate) const CLUTCH_REQUIRED: f64 = 0.7;

/// An H-pattern gearbox. A shift takes `shift_time` seconds, during which the box is in neutral
/// and no torque is transmitted.
#[derive(Debug, Clone)]
pub struct HPatternGearbox {
    selector: Selector,
}

impl HPatternGearbox {
    /// A gearbox in neutral.
    ///
    /// # Errors
    /// When `shift_time` is negative.
    pub fn new(ratios: GearRatios, shift_time: f64) -> Result<Self, ConfigError> {
        ensure(
            shift_time.is_finite() && shift_time >= 0.0,
            "shift time must not be negative",
        )?;
        Ok(Self {
            selector: Selector::new(ratios, shift_time),
        })
    }

    /// Starts in `gear` instead of neutral.
    ///
    /// # Errors
    /// When the gearbox has no such gear.
    pub fn in_gear(mut self, gear: Gear) -> Result<Self, ConfigError> {
        ensure(
            self.selector.ratios.has(gear),
            "the gearbox has no such gear",
        )?;
        self.selector.current = gear;
        Ok(self)
    }
}

impl Gearbox for HPatternGearbox {
    fn gear(&self) -> Gear {
        self.selector.current
    }

    fn target(&self) -> Gear {
        self.selector.target()
    }

    fn ratio(&self) -> f64 {
        self.selector.ratios.total(self.selector.current)
    }

    fn efficiency(&self) -> f64 {
        self.selector.ratios.efficiency()
    }

    fn update(&mut self, dt: f64, input: &GearboxInput) -> ShiftOutcome {
        self.selector.tick(dt);
        let target = match input.shift {
            ShiftRequest::None => return ShiftOutcome::None,
            ShiftRequest::Gear(gear) => Some(gear),
            ShiftRequest::Up => self.selector.adjacent(1),
            ShiftRequest::Down => self.selector.adjacent(-1),
        };
        let Some(target) = target else {
            return ShiftOutcome::Rejected;
        };
        if input.clutch < CLUTCH_REQUIRED && target != self.selector.current {
            return ShiftOutcome::Rejected;
        }
        self.selector.begin(target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gearbox::testing::{input, ratios};

    #[test]
    fn h_pattern_goes_to_any_gear_through_neutral() {
        let mut gearbox = HPatternGearbox::new(ratios(), 0.2).unwrap();
        let outcome = gearbox.update(0.001, &input(ShiftRequest::Gear(Gear::Forward(3)), 1.0));
        assert_eq!(outcome, ShiftOutcome::Started);
        assert_eq!(gearbox.gear(), Gear::Neutral);
        assert_eq!(gearbox.target(), Gear::Forward(3));
        assert!(gearbox.shifting());
        assert_eq!(gearbox.ratio(), 0.0);

        gearbox.update(0.1, &input(ShiftRequest::None, 1.0));
        assert_eq!(gearbox.gear(), Gear::Neutral);
        gearbox.update(0.15, &input(ShiftRequest::None, 1.0));
        assert_eq!(gearbox.gear(), Gear::Forward(3));
        assert!(!gearbox.shifting());
        assert_eq!(gearbox.ratio(), 1.4 * 4.0);
    }

    #[test]
    fn h_pattern_needs_the_clutch() {
        let mut gearbox = HPatternGearbox::new(ratios(), 0.2).unwrap();
        let outcome = gearbox.update(0.001, &input(ShiftRequest::Gear(Gear::Forward(1)), 0.3));
        assert_eq!(outcome, ShiftOutcome::Rejected);
        assert_eq!(gearbox.gear(), Gear::Neutral);
        assert!(!gearbox.shifting());
    }

    #[test]
    fn a_shift_in_progress_rejects_the_next_one() {
        let mut gearbox = HPatternGearbox::new(ratios(), 0.2).unwrap();
        gearbox.update(0.001, &input(ShiftRequest::Gear(Gear::Forward(1)), 1.0));
        let outcome = gearbox.update(0.001, &input(ShiftRequest::Gear(Gear::Forward(2)), 1.0));
        assert_eq!(outcome, ShiftOutcome::Rejected);
        assert_eq!(gearbox.target(), Gear::Forward(1));
    }
}
