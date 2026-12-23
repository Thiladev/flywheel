use core::fmt::Debug;

/// How the pedal becomes torque: how full the engine gets with air (or fuel), and how soon.
pub trait Intake: Debug + Send + Sync {
    /// Its name, as data files write it. No two have the same one.
    fn id(&self) -> &'static str;

    /// The share of the way from closed-throttle to full-throttle torque that the pedal at
    /// `pedal` (0 to 1) gives, with the engine at `speed_share` of its redline.
    fn fill(&self, pedal: f64, speed_share: f64) -> f64;

    /// The time constant with which that follows the pedal at `rpm`, s. 0 follows at once.
    fn lag(&self, rpm: f64) -> f64;
}

impl PartialEq for dyn Intake {
    fn eq(&self, other: &Self) -> bool {
        self.id() == other.id()
    }
}
