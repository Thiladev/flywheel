//! The locked differential, or a spool: both sides turn as one, whatever it takes.

use super::Differential;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LockedDifferential;

impl Differential for LockedDifferential {
    fn id(&self) -> &'static str {
        "locked"
    }

    fn holding(&self, _input: f64) -> f64 {
        f64::INFINITY
    }
}
