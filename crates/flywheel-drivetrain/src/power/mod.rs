//! Power sources: what turns throttle into torque at the shaft that feeds the clutch.

mod combustion;
mod electric;
mod fuel_metered;
mod intake;
mod throttled_intake;
mod turbo;

pub use combustion::{Engine, EngineSpec};
pub use electric::{ElectricMotor, MotorSpec};
pub use fuel_metered::FuelMetered;
pub use intake::Intake;
pub use throttled_intake::ThrottledIntake;
pub use turbo::{Exhaust, Turbo};

/// What the driver asks of a power source for one sub-step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PowerInput {
    /// Throttle pedal, 0 to 1.
    pub throttle: f64,
    /// The starter button is held. Ignored by sources that have no starter.
    pub starter: bool,
    /// How much of what the source makes is going into the driveline, 0 (a free engine: neutral,
    /// the clutch pedal down) to 1 (all of it). A turbo only builds boost under load.
    pub load: f64,
}

/// A combustion engine or an electric motor, as the drivetrain sees it: a spinning inertia that
/// produces a net torque.
///
/// `Send` so a drivetrain can sit in a static behind a mutex.
pub trait PowerSource: Send {
    /// Shaft speed, rad/s.
    fn speed(&self) -> f64;

    /// Sets the shaft speed, rad/s. Sources that cannot spin backwards clamp it at zero.
    fn set_speed(&mut self, speed: f64);

    /// Rotational inertia of the shaft and everything bolted to it, kg·m².
    fn inertia(&self) -> f64;

    /// False while a combustion engine is stalled or not started. Electric motors are always running.
    fn running(&self) -> bool;

    /// True when the shaft can turn backwards (an electric motor). A combustion engine cannot.
    fn can_reverse(&self) -> bool {
        false
    }

    /// True while a rev limiter is cutting the throttle.
    fn limiter_active(&self) -> bool {
        false
    }

    /// The turbo's boost, 0 (none, or no turbo) to 1 (full).
    fn boost(&self) -> f64 {
        0.0
    }

    /// The turbo's shaft speed, rpm; 0 without one.
    fn turbo_rpm(&self) -> f64 {
        0.0
    }

    /// The turbo's shaft speed as a share of the one that makes full boost, for its whistle.
    fn turbo_speed(&self) -> f64 {
        0.0
    }

    /// The torque that holds a stopped shaft against being turned, N·m: it opposes the motion
    /// and never drives it, like a brake. Only a source that is not turning itself over has any,
    /// and nothing does while the `starter` is at work.
    fn holding_torque(&self, _starter: bool) -> f64 {
        0.0
    }

    /// Starts instantly, at idle. For tests and for spawning into a running car.
    fn ignite(&mut self);

    /// Net torque on the shaft for this sub-step, N·m (positive speeds it up): the engine's own
    /// torque, its friction and the starter. Also advances the source's internal controllers
    /// (idle, rev limiter, starter) by `dt`.
    fn torque(&mut self, input: &PowerInput, dt: f64) -> f64;

    /// Called after the shaft speed was integrated, to apply what depends on the new speed
    /// (stalling).
    fn settle(&mut self, _dt: f64) {}
}
