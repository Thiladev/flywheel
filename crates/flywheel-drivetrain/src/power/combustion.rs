use super::turbo::Turbocharger;
use super::{Intake, PowerInput, PowerSource, Turbo};
use crate::curve::Curve;
use crate::error::{ConfigError, ensure, positive};
use crate::units::{rad_s_to_rpm, rpm_to_rad_s};

/// Below this shaft speed (rad/s, about 50 rpm) friction fades out, so a stopped engine does not
/// get pushed backwards by it.
const FRICTION_FADE_SPEED: f64 = 5.0;
/// Below this shaft speed (rad/s, about 190 rpm) a stopped engine's next compression is enough
/// to bring it to rest; faster, it carries over from one to the next, and what they cost on
/// average is in the friction.
const CATCH_SPEED: f64 = 20.0;

/// Parameters of a combustion engine. All torques are at the crankshaft.
#[derive(Debug, Clone)]
pub struct EngineSpec {
    /// Net torque at full throttle against RPM, N·m. It already includes the engine's friction.
    /// With a turbo, the torque at full boost.
    pub torque_curve: Curve,
    /// A turbocharger, if the engine has one.
    pub turbo: Option<Turbo>,
    /// How the pedal becomes torque.
    pub intake: &'static dyn Intake,
    /// Crankshaft, flywheel and clutch-side rotating inertia, kg·m².
    pub inertia: f64,
    /// Closed-throttle drag at zero RPM (friction and pumping losses), N·m.
    pub friction_base: f64,
    /// How much that drag grows per 1000 RPM, N·m. This is the engine braking.
    pub friction_per_krpm: f64,
    /// The torque it takes to push a stopped engine over a compression, N·m. It is what holds a
    /// car parked in gear.
    pub compression_torque: f64,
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
    /// Turbo boost, 0 (none) to 1 (full).
    boost: f64,
    /// The turbocharger's shaft and pressure, on an engine that has one.
    turbocharger: Turbocharger,
    /// Throttle that exactly balances friction at idle speed (the idle controller's feed-forward).
    idle_hold: f64,
    /// How full the engine is with what the driver asks for, 0 to 1: it lags the pedal.
    filled: f64,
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
        ensure(
            spec.compression_torque.is_finite() && spec.compression_torque >= 0.0,
            "compression torque must not be negative",
        )?;
        if let Some(turbo) = &spec.turbo {
            turbo.check()?;
        }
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
            boost: 0.0,
            turbocharger: Turbocharger::default(),
            idle_hold: 0.0,
            filled: 0.0,
        };
        let idle_speed = rpm_to_rad_s(engine.spec.idle_rpm);
        let closed = engine.closed_torque(idle_speed);
        let open = engine.open_torque(engine.spec.idle_rpm, 0.0);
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

    /// Full-throttle torque at `rpm` with the turbo at `boost`, N·m.
    fn open_torque(&self, rpm: f64, boost: f64) -> f64 {
        let boosted = self.spec.torque_curve.eval(rpm);
        match &self.spec.turbo {
            Some(turbo) => {
                let unboosted = turbo.unboosted.eval(rpm);
                unboosted + boost * (boosted - unboosted)
            }
            None => boosted,
        }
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

    fn boost(&self) -> f64 {
        self.boost
    }

    fn turbo_rpm(&self) -> f64 {
        let turbo = self.spec.turbo.as_ref();
        turbo.map_or(0.0, |turbo| self.turbocharger.rpm(turbo))
    }

    fn turbo_speed(&self) -> f64 {
        let turbo = self.spec.turbo.as_ref();
        turbo.map_or(0.0, |turbo| self.turbocharger.speed_share(turbo))
    }

    fn ignite(&mut self) {
        self.running = true;
        self.crank_time = 0.0;
        self.speed = self.speed.max(rpm_to_rad_s(self.spec.idle_rpm));
    }

    fn torque(&mut self, input: &PowerInput, dt: f64) -> f64 {
        let closed = self.closed_torque(self.speed);

        if !self.running {
            self.boost = 0.0;
            self.turbocharger = Turbocharger::default();
            self.filled = 0.0;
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
        // What the driver asks for gets there through the intake; the idle controller works on
        // what is there.
        let asked = self
            .spec
            .intake
            .fill(input.throttle.clamp(0.0, 1.0), rpm / self.spec.limiter_rpm);
        let lag = self.spec.intake.lag(rpm);
        if lag > 0.0 {
            self.filled += (asked - self.filled) * (1.0 - (-dt / lag).exp());
        } else {
            self.filled = asked;
        }
        // The limiter cuts the fuel, not the air.
        let open_share = self.filled.max(idle_throttle);
        let throttle = if self.limiter_cut { 0.0 } else { open_share };

        if let Some(turbo) = &self.spec.turbo {
            let exhaust = self.spec.intake.exhaust(open_share, throttle);
            self.turbocharger.step(turbo, rpm, exhaust, input.load, dt);
            self.boost = self.turbocharger.boost(turbo);
        }
        let open = self.open_torque(rpm, self.boost);
        closed + throttle * (open - closed)
    }

    fn holding_torque(&self, starter: bool) -> f64 {
        if self.running || starter || self.speed >= CATCH_SPEED {
            0.0
        } else {
            self.spec.compression_torque
        }
    }

    fn settle(&mut self, _dt: f64) {
        if self.running && rad_s_to_rpm(self.speed) < self.spec.stall_rpm {
            self.running = false;
            self.limiter_cut = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::power::{FuelMetered, ThrottledIntake};

    fn spec(turbo: bool) -> EngineSpec {
        EngineSpec {
            intake: &FuelMetered,
            torque_curve: Curve::new([
                (1000.0, 200.0),
                (3000.0, 340.0),
                (5000.0, 360.0),
                (7000.0, 300.0),
            ])
            .unwrap(),
            turbo: turbo.then(|| Turbo {
                unboosted: Curve::new([
                    (1000.0, 120.0),
                    (3000.0, 170.0),
                    (5000.0, 180.0),
                    (7000.0, 150.0),
                ])
                .unwrap(),
                boost_bar: 0.9,
                wheel: 0.042,
                turbine: 0.135,
                count: 1,
                litres: 2.0,
            }),
            inertia: 0.15,
            friction_base: 15.0,
            friction_per_krpm: 5.0,
            compression_torque: 100.0,
            idle_rpm: 850.0,
            idle_gain: 2.0,
            idle_max_throttle: 0.45,
            limiter_rpm: 7200.0,
            limiter_hysteresis_rpm: 150.0,
            stall_rpm: 400.0,
            starter_torque: 150.0,
            cranking_rpm: 250.0,
            start_delay: 0.4,
        }
    }

    /// An engine held at `rpm` (as a loaded car would hold it), with `throttle` for `seconds`.
    fn hold(engine: &mut Engine, rpm: f64, throttle: f64, seconds: f64) -> f64 {
        hold_loaded(engine, rpm, throttle, 1.0, seconds)
    }

    /// The same with the engine carrying `load` of what it makes into the driveline.
    fn hold_loaded(engine: &mut Engine, rpm: f64, throttle: f64, load: f64, seconds: f64) -> f64 {
        let dt = 1.0 / 240.0;
        let mut torque = 0.0;
        for _ in 0..(seconds / dt) as usize {
            engine.set_speed(rpm_to_rad_s(rpm));
            torque = engine.torque(
                &PowerInput {
                    throttle,
                    starter: false,
                    load,
                },
                dt,
            );
        }
        torque
    }

    fn running(turbo: bool) -> Engine {
        let mut engine = Engine::new(spec(turbo)).unwrap();
        engine.ignite();
        engine
    }

    #[test]
    fn an_engine_without_a_turbo_has_no_boost() {
        let mut engine = running(false);
        hold(&mut engine, 4000.0, 1.0, 3.0);
        assert_eq!(engine.boost(), 0.0);
    }

    /// The turbo engine with a throttle plate, so that a lift-off blows it off.
    fn throttled_turbo() -> Engine {
        let mut spec = spec(true);
        spec.intake = &ThrottledIntake;
        let mut engine = Engine::new(spec).unwrap();
        engine.ignite();
        engine
    }

    /// The seconds at full throttle and load until half boost at `rpm`, with `turbo` changed.
    fn seconds_to_half(rpm: f64, change: impl FnOnce(&mut Turbo)) -> f64 {
        let mut spec = spec(true);
        change(spec.turbo.as_mut().unwrap());
        let mut engine = Engine::new(spec).unwrap();
        engine.ignite();
        let mut t = 0.0;
        while engine.boost() < 0.5 && t < 20.0 {
            hold(&mut engine, rpm, 1.0, 1.0 / 60.0);
            t += 1.0 / 60.0;
        }
        t
    }

    #[test]
    fn boost_builds_over_time_and_is_full_only_at_speed() {
        let mut engine = running(true);
        hold(&mut engine, 4000.0, 1.0, 0.1);
        assert!(engine.boost() < 0.3, "{}", engine.boost());
        hold(&mut engine, 5000.0, 1.0, 5.0);
        assert!(engine.boost() > 0.99, "{}", engine.boost());
        let mut slow = running(true);
        hold(&mut slow, 1500.0, 1.0, 5.0);
        assert!(slow.boost() < 0.2, "{}", slow.boost());
    }

    #[test]
    fn the_torque_lags_the_pedal_and_arrives_with_the_boost() {
        let mut engine = running(true);
        let first = hold(&mut engine, 4500.0, 1.0, 0.05);
        let later = hold(&mut engine, 4500.0, 1.0, 4.0);
        // The same speed and a full pedal: the boosted torque is nearly twice the first.
        assert!(later > 1.5 * first, "{first} then {later}");
        let curve = spec(true).torque_curve.eval(4500.0);
        assert!(
            ((later + 20.0) / curve - 1.0).abs() < 0.1,
            "{later} vs {curve}"
        );
    }

    #[test]
    fn it_spools_slower_at_low_speed() {
        let slow = seconds_to_half(3000.0, |_| {});
        let fast = seconds_to_half(6000.0, |_| {});
        assert!(fast < slow, "{fast} s at 6000 rpm, {slow} s at 3000");
        // Down low the exhaust never gets it halfway.
        assert!(seconds_to_half(1500.0, |_| {}) >= 20.0);
    }

    #[test]
    fn a_bigger_turbo_comes_later() {
        let small = seconds_to_half(4000.0, |_| {});
        let heavier = seconds_to_half(4000.0, |turbo| turbo.wheel = 0.06);
        let roomier = seconds_to_half(4000.0, |turbo| turbo.turbine = 0.19);
        assert!(heavier > 1.5 * small, "{small} then {heavier}");
        assert!(roomier > 1.5 * small, "{small} then {roomier}");
    }

    #[test]
    fn two_small_turbos_come_sooner_than_one_of_the_same_wheel() {
        let one = seconds_to_half(3500.0, |turbo| turbo.turbine = 0.1);
        let two = seconds_to_half(3500.0, |turbo| {
            turbo.turbine = 0.05;
            turbo.count = 2;
            turbo.wheel = 0.03;
        });
        assert!(two < one, "{two} against {one}");
    }

    #[test]
    fn a_lift_off_blows_the_pressure_off_and_the_shaft_keeps_turning() {
        let mut engine = throttled_turbo();
        hold(&mut engine, 5000.0, 1.0, 4.0);
        let spinning = engine.turbo_rpm();
        hold(&mut engine, 5000.0, 0.0, 0.4);
        assert!(engine.boost() < 0.1, "{}", engine.boost());
        assert!(
            engine.turbo_rpm() > 0.6 * spinning,
            "{}",
            engine.turbo_rpm()
        );
        // So the pressure is back sooner than it first came.
        hold(&mut engine, 5000.0, 1.0, 0.2);
        let again = engine.boost();
        let mut fresh = throttled_turbo();
        hold(&mut fresh, 5000.0, 1.0, 0.2);
        assert!(again > 1.5 * fresh.boost(), "{again} {}", fresh.boost());
    }

    #[test]
    fn a_part_throttle_gives_less_boost() {
        let mut engine = running(true);
        hold(&mut engine, 4000.0, 0.3, 5.0);
        let part = engine.boost();
        hold(&mut engine, 4000.0, 1.0, 5.0);
        assert!(part < 0.7 * engine.boost(), "{part} {}", engine.boost());
    }

    #[test]
    fn a_throttled_engine_takes_a_moment_to_answer_the_pedal() {
        let mut spec = spec(false);
        spec.intake = &ThrottledIntake;
        let mut engine = Engine::new(spec).unwrap();
        engine.ignite();
        hold(&mut engine, 1500.0, 0.0, 1.0);
        let first = hold(&mut engine, 1500.0, 1.0, 1.0 / 240.0);
        let later = hold(&mut engine, 1500.0, 1.0, 0.5);
        assert!(first < 0.2 * later, "{first} then {later}");
    }

    #[test]
    fn a_stopped_engine_has_no_boost() {
        let mut engine = running(true);
        hold(&mut engine, 5000.0, 1.0, 4.0);
        engine.set_speed(0.0);
        engine.settle(0.01);
        hold(&mut engine, 0.0, 1.0, 0.01);
        assert_eq!(engine.boost(), 0.0);
    }

    #[test]
    fn a_turbo_that_cannot_work_is_refused() {
        let breakages: [fn(&mut Turbo); 5] = [
            |t| t.boost_bar = 0.0,
            |t| t.wheel = 0.0,
            |t| t.turbine = -1.0,
            |t| t.litres = f64::NAN,
            |t| t.count = 0,
        ];
        for breakage in breakages {
            let mut bad = spec(true);
            breakage(bad.turbo.as_mut().unwrap());
            assert!(Engine::new(bad).is_err());
        }
    }

    #[test]
    fn the_boost_grows_with_the_load_and_a_free_engine_makes_little() {
        let boost_at = |load: f64| {
            let mut engine = running(true);
            hold_loaded(&mut engine, 4500.0, 1.0, load, 8.0);
            engine.boost()
        };
        let (free, half, full) = (boost_at(0.0), boost_at(0.4), boost_at(1.0));
        assert!(free < 0.25, "{free}");
        assert!(free < half && half < full, "{free} {half} {full}");
        assert!(full > 0.99, "{full}");
    }

    #[test]
    fn a_load_that_goes_away_lets_the_boost_fall() {
        let mut engine = running(true);
        hold_loaded(&mut engine, 4000.0, 1.0, 1.0, 5.0);
        assert!(engine.boost() > 0.99);
        // The clutch goes down for a shift with the pedal still held.
        hold_loaded(&mut engine, 4000.0, 1.0, 0.0, 1.5);
        assert!(engine.boost() < 0.5, "{}", engine.boost());
    }

    #[test]
    fn only_a_stopped_engine_that_is_nearly_still_holds_against_being_turned() {
        let mut engine = Engine::new(spec(false)).unwrap();
        assert_eq!(engine.holding_torque(false), 100.0);
        // The starter is there to get it over the compression.
        assert_eq!(engine.holding_torque(true), 0.0);
        engine.set_speed(CATCH_SPEED);
        assert_eq!(engine.holding_torque(false), 0.0);
        engine.ignite();
        engine.set_speed(0.0);
        assert_eq!(engine.holding_torque(false), 0.0);
    }
}
