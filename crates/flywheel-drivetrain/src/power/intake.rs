use core::fmt::Debug;

use super::Exhaust;

/// How the pedal becomes torque: how full the engine gets with air (or fuel), and how soon.
pub trait Intake: Debug + Send + Sync {
    /// Its name, as data files write it. No two have the same one.
    fn id(&self) -> &'static str;

    /// The share of the way from closed-throttle to full-throttle torque that the pedal at
    /// `pedal` (0 to 1) gives, with the engine at `speed_share` of its redline.
    fn fill(&self, pedal: f64, speed_share: f64) -> f64;

    /// The time constant with which that follows the pedal at `rpm`, s. 0 follows at once.
    fn lag(&self, rpm: f64) -> f64;

    /// What the engine sends a turbine, with its intake `open` that share of the way and burning
    /// fuel for `fuel` of its full torque.
    fn exhaust(&self, open: f64, fuel: f64) -> Exhaust;

    /// The size of turbine an engine like this is given when its data names none: kg/s of flow
    /// for each litre behind it. See `Turbo::turbine`.
    fn turbine_per_litre(&self) -> f64;
}

impl PartialEq for dyn Intake {
    fn eq(&self, other: &Self) -> bool {
        self.id() == other.id()
    }
}
