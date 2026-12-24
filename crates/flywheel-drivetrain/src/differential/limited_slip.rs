//! The limited slip differential: clutch plates between the sides, pressed together harder the
//! more torque goes through, let one run ahead of the other only so far.

use super::Differential;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LimitedSlipDifferential {
    /// What the plates hold with nothing going through, N·m.
    pub preload: f64,
    /// What they hold on top, per N·m going in.
    pub ramp: f64,
}

impl LimitedSlipDifferential {
    /// A road car's: with 2000 N·m going in, the side with grip can get about twice what the
    /// other does.
    pub const ROAD: Self = Self {
        preload: 80.0,
        ramp: 0.2,
    };
}

impl Differential for LimitedSlipDifferential {
    fn id(&self) -> &'static str {
        "limited_slip"
    }

    fn holding(&self, input: f64) -> f64 {
        self.preload + self.ramp * input.abs()
    }
}
