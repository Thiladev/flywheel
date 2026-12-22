//! A sequential gearbox (a motorbike's, or a dog box): one gear up or down at a time, no direct
//! selection, and no clutch pedal needed.

use super::selector::Selector;
use super::{Gear, GearRatios, Gearbox, GearboxInput, ShiftOutcome, ShiftRequest};
use crate::error::{ConfigError, ensure};

/// A sequential gearbox. A shift takes `shift_time` seconds, during which the box is in neutral
/// and no torque is transmitted.
#[derive(Debug, Clone)]
pub struct SequentialGearbox {
    selector: Selector,
}

impl SequentialGearbox {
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

impl Gearbox for SequentialGearbox {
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
            // No lever gate to pick a gear from: only up and down.
            ShiftRequest::Gear(_) => return ShiftOutcome::Rejected,
            ShiftRequest::Up => self.selector.adjacent(1),
            ShiftRequest::Down => self.selector.adjacent(-1),
        };
        match target {
            Some(target) => self.selector.begin(target),
            None => ShiftOutcome::Rejected,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gearbox::testing::{input, ratios};

    #[test]
    fn up_and_down_walk_reverse_neutral_one_two() {
        let mut gearbox = SequentialGearbox::new(ratios(), 0.0)
            .unwrap()
            .in_gear(Gear::Forward(2))
            .unwrap();
        let mut seen = Vec::new();
        for _ in 0..3 {
            gearbox.update(0.001, &input(ShiftRequest::Down, 0.0));
            seen.push(gearbox.gear());
        }
        assert_eq!(seen, [Gear::Forward(1), Gear::Neutral, Gear::Reverse]);
        // Nothing below reverse.
        assert_eq!(
            gearbox.update(0.001, &input(ShiftRequest::Down, 0.0)),
            ShiftOutcome::Rejected
        );
        for _ in 0..6 {
            gearbox.update(0.001, &input(ShiftRequest::Up, 0.0));
        }
        assert_eq!(gearbox.gear(), Gear::Forward(4));
        assert_eq!(
            gearbox.update(0.001, &input(ShiftRequest::Up, 0.0)),
            ShiftOutcome::Rejected
        );
    }

    #[test]
    fn sequential_ignores_direct_selection_and_needs_no_clutch() {
        let mut gearbox = SequentialGearbox::new(ratios(), 0.0).unwrap();
        assert_eq!(
            gearbox.update(0.001, &input(ShiftRequest::Gear(Gear::Forward(3)), 1.0)),
            ShiftOutcome::Rejected
        );
        assert_eq!(
            gearbox.update(0.001, &input(ShiftRequest::Up, 0.0)),
            ShiftOutcome::Started
        );
        assert_eq!(gearbox.gear(), Gear::Forward(1));
    }
}
