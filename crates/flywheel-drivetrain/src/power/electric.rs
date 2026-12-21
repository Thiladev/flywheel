use super::{PowerInput, PowerSource};
use crate::error::{ConfigError, ensure, positive};
use crate::units::rpm_to_rad_s;

/// Parameters of an electric traction motor. All torques are at the motor shaft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorSpec {
    /// Torque available from standstill up to the base speed, N·m.
    pub peak_torque: f64,
    /// Above this speed the motor is power-limited: torque falls as `1 / speed`, RPM.
    pub base_rpm: f64,
    /// The motor stops producing torque at this speed, RPM.
    pub max_rpm: f64,
    /// Rotor inertia, kg·m².
    pub inertia: f64,
    /// Regenerative braking torque with the throttle released, N·m.
    pub regen_torque: f64,
    /// Regeneration fades out below this speed, so the car does not creep backwards at a stop, RPM.
    pub regen_fade_rpm: f64,
}

/// An electric motor: flat torque up to a base speed, then constant power, regenerative braking
/// off the throttle, no idle and no stalling.
#[derive(Debug, Clone)]
pub struct ElectricMotor {
    spec: MotorSpec,
    speed: f64,
}

impl ElectricMotor {
    /// Builds a motor at rest.
    ///
    /// # Errors
    /// When the specification is inconsistent.
    pub fn new(spec: MotorSpec) -> Result<Self, ConfigError> {
        ensure(positive(spec.peak_torque), "peak torque must be positive")?;
        ensure(positive(spec.base_rpm), "base speed must be positive")?;
        ensure(
            positive(spec.max_rpm) && spec.max_rpm > spec.base_rpm,
            "maximum speed must be above the base speed",
        )?;
        ensure(positive(spec.inertia), "motor inertia must be positive")?;
        ensure(
            spec.regen_torque.is_finite() && spec.regen_torque >= 0.0,
            "regeneration torque must not be negative",
        )?;
        ensure(
            positive(spec.regen_fade_rpm),
            "regeneration fade speed must be positive",
        )?;
        Ok(Self { spec, speed: 0.0 })
    }

    /// The specification this motor was built from.
    #[must_use]
    pub fn spec(&self) -> &MotorSpec {
        &self.spec
    }

    /// The most torque the motor can produce at `speed` (rad/s, either sign), N·m.
    #[must_use]
    pub fn available_torque(&self, speed: f64) -> f64 {
        let speed = speed.abs();
        let base = rpm_to_rad_s(self.spec.base_rpm);
        let max = rpm_to_rad_s(self.spec.max_rpm);
        let limited = if speed <= base {
            self.spec.peak_torque
        } else {
            self.spec.peak_torque * base / speed
        };
        // A linear fade over the last 5 % of the speed range, so there is no hard step.
        let fade = ((max - speed) / (0.05 * max)).clamp(0.0, 1.0);
        limited * fade
    }
}

impl PowerSource for ElectricMotor {
    fn speed(&self) -> f64 {
        self.speed
    }

    fn set_speed(&mut self, speed: f64) {
        self.speed = if speed.is_finite() { speed } else { 0.0 };
    }

    fn inertia(&self) -> f64 {
        self.spec.inertia
    }

    fn running(&self) -> bool {
        true
    }

    fn can_reverse(&self) -> bool {
        true
    }

    fn ignite(&mut self) {}

    fn torque(&mut self, input: &PowerInput, _dt: f64) -> f64 {
        let throttle = input.throttle.clamp(0.0, 1.0);
        let available = self.available_torque(self.speed);
        let drive = throttle * available;

        let fade = (self.speed.abs() / rpm_to_rad_s(self.spec.regen_fade_rpm)).min(1.0);
        let regen = self.spec.regen_torque.min(available) * (1.0 - throttle) * fade;

        drive - regen * self.speed.signum()
    }
}
