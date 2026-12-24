//! The open differential: both sides always get the torque in the same proportion, so the one
//! with the least grip sets what either can do.

use super::Differential;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpenDifferential;

impl Differential for OpenDifferential {
    fn id(&self) -> &'static str {
        "open"
    }

    fn holding(&self, _input: f64) -> f64 {
        0.0
    }
}
