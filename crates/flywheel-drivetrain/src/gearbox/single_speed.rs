//! A single-speed reduction.

use super::selector::Selector;
use super::{Gear, GearRatios, Gearbox, GearboxInput, ShiftOutcome, ShiftRequest};
use crate::error::{ConfigError, ensure};

/// A single-speed reduction, as in most electric cars: reverse, neutral and drive, no shifting.
#[derive(Debug, Clone)]
pub struct SingleSpeedGearbox {
    selector: Selector,
}

impl SingleSpeedGearbox {
    /// A single-speed gearbox, in neutral.
    ///
    /// # Errors
    /// When `ratios` has more than one forward gear.
    pub fn new(ratios: GearRatios) -> Result<Self, ConfigError> {
        ensure(
            ratios.forward_gears() == 1,
            "a single-speed gearbox has exactly one forward gear",
        )?;
        Ok(Self {
            selector: Selector::new(ratios, 0.0),
        })
    }
}

impl Gearbox for SingleSpeedGearbox {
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
        match input.shift {
            ShiftRequest::None => ShiftOutcome::None,
            ShiftRequest::Gear(range) => self.selector.select_range(range, input.wheel_speed),
            ShiftRequest::Up | ShiftRequest::Down => ShiftOutcome::Rejected,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gearbox::testing::ratios;

    #[test]
    fn single_speed_has_range_selection_only() {
        let one = GearRatios::new([9.0], 9.0, 1.0, 0.97).unwrap();
        assert!(SingleSpeedGearbox::new(ratios()).is_err());
        let mut gearbox = SingleSpeedGearbox::new(one).unwrap();
        let request = |shift| GearboxInput {
            shift,
            ..GearboxInput::default()
        };
        assert_eq!(gearbox.ratio(), 0.0);
        gearbox.update(0.01, &request(ShiftRequest::Gear(Gear::Forward(1))));
        assert_eq!(gearbox.ratio(), 9.0);
        gearbox.update(0.01, &request(ShiftRequest::Up));
        assert_eq!(gearbox.gear(), Gear::Forward(1));
        gearbox.update(0.01, &request(ShiftRequest::Gear(Gear::Reverse)));
        assert_eq!(gearbox.ratio(), -9.0);
    }
}
