use core::fmt::Debug;

use super::gas_core::GasCore;

/// What lets the boost out when the throttle snaps shut.
pub(crate) trait ReliefValve: Debug + Send + Sync {
    /// The throttle has shut on a boosted engine.
    fn open(&self, _core: &mut GasCore) {}

    /// Its sound for a step while open, from a band of noise.
    fn sound(&self, _core: &mut GasCore, _noise: f64) -> f64 {
        0.0
    }
}
