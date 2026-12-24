//! What turns each wheel: its own inertia, its brake, and whatever drives it.

/// One wheel as it goes into a frame. Its speed is what comes out of the last one.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Wheel {
    /// rad/s, forwards positive.
    pub speed: f64,
    /// Rolling radius, m.
    pub radius: f64,
    /// kg m².
    pub inertia: f64,
    /// The most torque its brake holds it back with, N m.
    pub brake: f64,
    /// It does not turn: the handbrake.
    pub locked: bool,
}

/// A wheel as the drive sees it for one sub-step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Spinner {
    /// rad/s.
    pub speed: f64,
    /// kg m², the wheel's own and what stands for its tyre giving way.
    pub inertia: f64,
    /// What the tyre and the brake put on it, N m, forwards positive.
    pub torque: f64,
}

/// What drives the wheels: a drivetrain, stepped along with them.
pub trait WheelDrive {
    /// The torque on each wheel for a sub-step of `h` seconds, N m, forwards positive.
    fn torques(&mut self, h: f64, wheels: &[Spinner; 4]) -> [f64; 4];
}

/// The same torque on each wheel whatever it does.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Steady(pub [f64; 4]);

impl WheelDrive for Steady {
    fn torques(&mut self, _h: f64, _wheels: &[Spinner; 4]) -> [f64; 4] {
        self.0
    }
}
