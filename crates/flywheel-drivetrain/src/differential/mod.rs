//! Differentials: how the two sides of an axle, or the two axles of an all-wheel drive, share one
//! input. Each kind is its own type in its own file, and differs only in how much torque it can
//! move from the side that is running ahead to the one that is behind: [`OpenDifferential`] none,
//! [`LimitedSlipDifferential`] some, [`LockedDifferential`] whatever it takes.

mod layout;
mod limited_slip;
mod locked;
mod open;

use core::fmt;

pub use layout::DriveLayout;
pub use limited_slip::LimitedSlipDifferential;
pub use locked::LockedDifferential;
pub use open::OpenDifferential;

/// Something a differential turns: a wheel, or a whole axle.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Rotor {
    /// rad/s, forward positive.
    pub speed: f64,
    /// kg·m².
    pub inertia: f64,
    /// What acts on it besides the drivetrain (its tyre, its brake), N·m, forward positive.
    pub torque: f64,
}

/// One kind of differential.
pub trait Differential: Sync {
    /// The name used in vehicle files.
    fn id(&self) -> &'static str;

    /// The most torque it can move from one side to the other, N·m, with `input` N·m going in.
    fn holding(&self, input: f64) -> f64;
}

/// A handle on one of the kinds: cheap to copy and compare, and the way a setting names one.
#[derive(Clone, Copy)]
pub struct DifferentialType(&'static dyn Differential);

impl DifferentialType {
    pub const OPEN: Self = Self(&OpenDifferential);
    pub const LIMITED_SLIP: Self = Self(&LimitedSlipDifferential::ROAD);
    pub const LOCKED: Self = Self(&LockedDifferential);
    const ALL: [Self; 3] = [Self::OPEN, Self::LIMITED_SLIP, Self::LOCKED];

    /// The kind called `id`.
    #[must_use]
    pub fn by_id(id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|kind| kind.id() == id)
    }

    #[must_use]
    pub fn id(self) -> &'static str {
        self.0.id()
    }

    /// The torque, N·m, it moves from `first` to `second` over a step of `h` seconds, when
    /// `input` goes in and `share` of it goes to `first`: what would bring both to one speed, as
    /// far as this kind can.
    pub(crate) fn transfer(
        self,
        input: f64,
        share: f64,
        first: Rotor,
        second: Rotor,
        h: f64,
    ) -> f64 {
        let free = (first.speed - second.speed) / h
            + (share * input + first.torque) / first.inertia
            - ((1.0 - share) * input + second.torque) / second.inertia;
        let needed = free / (1.0 / first.inertia + 1.0 / second.inertia);
        let holding = self.0.holding(input);
        needed.clamp(-holding, holding)
    }
}

impl Default for DifferentialType {
    fn default() -> Self {
        Self::OPEN
    }
}

impl PartialEq for DifferentialType {
    fn eq(&self, other: &Self) -> bool {
        self.id() == other.id()
    }
}

impl Eq for DifferentialType {}

impl fmt::Debug for DifferentialType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.id())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The speeds of two equal wheels after half a second of 800 N·m through `kind`, the first
    /// with `loads.0` N·m against it and the second with `loads.1`.
    fn speeds(kind: DifferentialType, loads: (f64, f64)) -> (f64, f64) {
        let h = 0.001;
        let wheel = |torque| Rotor {
            speed: 0.0,
            inertia: 2.0,
            torque,
        };
        let (mut left, mut right) = (wheel(-loads.0), wheel(-loads.1));
        for _ in 0..500 {
            let moved = kind.transfer(800.0, 0.5, left, right, h);
            left.speed += h * (400.0 - moved + left.torque) / left.inertia;
            right.speed += h * (400.0 + moved + right.torque) / right.inertia;
        }
        (left.speed, right.speed)
    }

    #[test]
    fn an_open_one_spins_the_unloaded_wheel_and_the_others_drive_both() {
        // One wheel on ice, holding 20 N·m, the other on the road, holding 600.
        let loads = (20.0, 600.0);
        let (ice, road) = speeds(DifferentialType::OPEN, loads);
        assert!(ice > 90.0 && road < -40.0, "{ice} {road}");
        let (ice, road) = speeds(DifferentialType::LOCKED, loads);
        assert!((ice - road).abs() < 1e-9 && ice > 0.0, "{ice} {road}");
        let limited = speeds(DifferentialType::LIMITED_SLIP, loads);
        assert!(limited.0 < 90.0 && limited.1 > -40.0, "{limited:?}");
        assert!(limited.0 > limited.1, "{limited:?}");
    }

    #[test]
    fn evenly_loaded_wheels_get_the_same_from_any_kind() {
        for kind in DifferentialType::ALL {
            let (left, right) = speeds(kind, (100.0, 100.0));
            assert!((left - 75.0).abs() < 1e-9 && (right - 75.0).abs() < 1e-9);
        }
    }

    #[test]
    fn the_kinds_are_found_by_name() {
        for kind in DifferentialType::ALL {
            assert_eq!(DifferentialType::by_id(kind.id()), Some(kind));
        }
        assert_eq!(DifferentialType::by_id("welded"), None);
        assert_eq!(DifferentialType::default(), DifferentialType::OPEN);
    }
}
