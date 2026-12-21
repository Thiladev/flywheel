use super::{PowerInput, PowerSource};
use crate::curve::Curve;
use crate::error::{ConfigError, ensure, positive};
use crate::units::{rad_s_to_rpm, rpm_to_rad_s};

/// Below this shaft speed (rad/s, about 50 rpm) friction fades out, so a stopped engine does not
/// get pushed backwards by it.
const FRICTION_FADE_SPEED: f64 = 5.0;

/// Parameters of a combustion engine. All torques are at the crankshaft.
#[derive(Debug, Clone)]
pub struct EngineSpec {
    /// Net torque at full throttle against RPM, N·m. It already includes the engine's friction.
    pub torque_curve: Curve,
    /// Crankshaft, flywheel and clutch-side rotating inertia, kg·m².
    pub inertia: f64,
    /// Closed-throttle drag at zero RPM (friction and pumping losses), N·m.
    pub friction_base: f64,
    /// How much that drag grows per 1000 RPM, N·m. This is the engine braking.
    pub friction_per_krpm: f64,
    /// Target idle speed, RPM.
    pub idle_rpm: f64,
    /// Idle controller gain: throttle added per unit of fractional RPM error (1.0 adds 10 % throttle
    /// for each 10 % below idle).
    pub idle_gain: f64,
    /// The most throttle the idle controller may open, 0 to 1.
    pub idle_max_throttle: f64,
    /// Rev limiter: fuel is cut at this speed, RPM.
    pub limiter_rpm: f64,
    /// Fuel returns once the speed has dropped this far below the limiter, RPM.
    pub limiter_hysteresis_rpm: f64,
    /// The engine stalls when it runs slower than this, RPM.
    pub stall_rpm: f64,
    /// Starter motor torque at standstill, N·m.
    pub starter_torque: f64,
    /// The speed the starter spins the engine to, RPM.
    pub cranking_rpm: f64,
    /// How long the starter must crank before the engine fires, seconds.
    pub start_delay: f64,
}

/// A combustion engine: torque curve, flywheel inertia, internal friction and engine braking, an
/// idle controller, a rev limiter, stalling and a starter.
#[derive(Debug, Clone)]
pub struct Engine {
    spec: EngineSpec,
    speed: f64,
    running: bool,
    limiter_cut: bool,
    crank_time: f64,
    /// Throttle that exactly balances friction at idle speed (the idle controller's feed-forward).
    idle_hold: f64,
}

impl Engine {
    /// Builds an engine that is stopped.
    ///
    /// # Errors
    /// When the specification is inconsistent.
    pub fn new(spec: EngineSpec) -> Result<Self, ConfigError> {
        ensure(positive(spec.inertia), "engine inertia must be positive")?;
        ensure(
            spec.friction_base.is_finite()
                && spec.friction_base >= 0.0
                && spec.friction_per_krpm.is_finite()
                && spec.friction_per_krpm >= 0.0,
            "engine friction must not be negative",
        )?;
        ensure(positive(spec.stall_rpm), "stall speed must be positive")?;
        ensure(
            positive(spec.idle_rpm) && spec.idle_rpm > spec.stall_rpm,
            "idle speed must be above the stall speed",
        )?;
        ensure(
            positive(spec.limiter_rpm) && spec.limiter_rpm > spec.idle_rpm,
            "the rev limiter must be above idle",
        )?;
        ensure(
            spec.limiter_hysteresis_rpm.is_finite()
                && spec.limiter_hysteresis_rpm >= 0.0
                && spec.limiter_hysteresis_rpm < spec.limiter_rpm - spec.idle_rpm,
            "the limiter hysteresis must be between zero and the gap from idle to the limiter",
        )?;
        ensure(
            spec.idle_gain.is_finite() && spec.idle_gain >= 0.0,
            "idle gain must not be negative",
        )?;
        ensure(
            spec.idle_max_throttle > 0.0 && spec.idle_max_throttle <= 1.0,
            "idle throttle limit must be in (0, 1]",
        )?;
        ensure(
            positive(spec.starter_torque),
            "starter torque must be positive",
        )?;
        ensure(
            positive(spec.cranking_rpm),
            "cranking speed must be positive",
        )?;
        ensure(
            spec.start_delay.is_finite() && spec.start_delay >= 0.0,
            "start delay must not be negative",
        )?;

        let mut engine = Self {
            spec,
            speed: 0.0,
            running: false,
            limiter_cut: false,
            crank_time: 0.0,
            idle_hold: 0.0,
        };
        let idle_speed = rpm_to_rad_s(engine.spec.idle_rpm);
        let closed = engine.closed_torque(idle_speed);
        let open = engine.spec.torque_curve.eval(engine.spec.idle_rpm);
        ensure(open > closed, "the engine makes no net torque at idle")?;
        engine.idle_hold = (-closed / (open - closed)).clamp(0.0, 1.0);
        ensure(
            engine.idle_hold <= engine.spec.idle_max_throttle,
            "the idle controller cannot open the throttle enough to hold idle",
        )?;
        Ok(engine)
    }

    /// The specification this engine was built from.
    #[must_use]
    pub fn spec(&self) -> &EngineSpec {
        &self.spec
    }

    /// Torque with the throttle closed (negative: friction and engine braking), N·m.
    fn closed_torque(&self, speed: f64) -> f64 {
        let rpm = rad_s_to_rpm(speed);
        -(self.spec.friction_base + self.spec.friction_per_krpm * rpm / 1000.0)
            * (speed / FRICTION_FADE_SPEED).clamp(0.0, 1.0)
    }

    fn fire(&mut self) {
        self.running = true;
        self.crank_time = 0.0;
        self.speed = self.speed.max(1.2 * rpm_to_rad_s(self.spec.stall_rpm));
    }
}

impl PowerSource for Engine {
    fn speed(&self) -> f64 {
        self.speed
    }

    fn set_speed(&mut self, speed: f64) {
        self.speed = if speed.is_finite() {
            speed.max(0.0)
        } else {
            0.0
        };
    }

    fn inertia(&self) -> f64 {
        self.spec.inertia
    }

    fn running(&self) -> bool {
        self.running
    }

    fn limiter_active(&self) -> bool {
        self.limiter_cut
    }

    fn ignite(&mut self) {
        self.running = true;
        self.crank_time = 0.0;
        self.speed = self.speed.max(rpm_to_rad_s(self.spec.idle_rpm));
    }

    fn torque(&mut self, input: &PowerInput, dt: f64) -> f64 {
        let closed = self.closed_torque(self.speed);

        if !self.running {
            let mut torque = closed;
            if input.starter {
                let cranking = rpm_to_rad_s(self.spec.cranking_rpm);
                torque += self.spec.starter_torque * (1.0 - self.speed / cranking).clamp(0.0, 1.0);
                if self.speed >= 0.5 * cranking {
                    self.crank_time += dt;
                }
                if self.crank_time >= self.spec.start_delay {
                    self.fire();
                }
            } else {
                self.crank_time = 0.0;
            }
            return torque;
        }

        let rpm = rad_s_to_rpm(self.speed);
        if rpm >= self.spec.limiter_rpm {
            self.limiter_cut = true;
        } else if rpm <= self.spec.limiter_rpm - self.spec.limiter_hysteresis_rpm {
            self.limiter_cut = false;
        }

        let idle_speed = rpm_to_rad_s(self.spec.idle_rpm);
        let idle_throttle = (self.idle_hold
            + self.spec.idle_gain * (idle_speed - self.speed) / idle_speed)
            .clamp(0.0, self.spec.idle_max_throttle);
        let throttle = if self.limiter_cut {
            0.0
        } else {
            input.throttle.clamp(0.0, 1.0).max(idle_throttle)
        };

        let open = self.spec.torque_curve.eval(rpm);
        closed + throttle * (open - closed)
    }

    fn settle(&mut self, _dt: f64) {
        if self.running && rad_s_to_rpm(self.speed) < self.spec.stall_rpm {
            self.running = false;
            self.limiter_cut = false;
        }
    }
}
