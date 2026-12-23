//! What joins the engine to the gearbox: a friction clutch, a torque converter, or nothing.

use crate::curve::Curve;
use crate::error::{ConfigError, ensure, positive};
use crate::units::rpm_to_rad_s;

/// The slip speed (rad/s) over which a friction clutch ramps from no torque to full capacity.
/// Below it the clutch is treated as holding.
const CLUTCH_SLIP_SPEED: f64 = 4.0;

/// A dry friction clutch. The pedal sets how much torque it can carry; when the torque needed to
/// keep both sides at the same speed exceeds that, it slips.
#[derive(Debug, Clone, PartialEq)]
pub struct Clutch {
    max_torque: f64,
    engagement: Curve,
}

impl Clutch {
    /// A clutch that can carry up to `max_torque` N·m, with the default pedal feel: fully engaged
    /// over the first fifth of the pedal travel, a bite zone, and fully released from 70 % down.
    ///
    /// # Errors
    /// When `max_torque` is not positive.
    pub fn new(max_torque: f64) -> Result<Self, ConfigError> {
        let engagement = Curve::new([(0.0, 1.0), (0.2, 1.0), (0.45, 0.5), (0.7, 0.0), (1.0, 0.0)])?;
        Self::with_engagement(max_torque, engagement)
    }

    /// A clutch with its own pedal curve: pedal position (0 released, 1 fully pressed) to the
    /// fraction of `max_torque` it can carry (0 to 1).
    ///
    /// # Errors
    /// When `max_torque` is not positive or the curve leaves 0 to 1.
    pub fn with_engagement(max_torque: f64, engagement: Curve) -> Result<Self, ConfigError> {
        ensure(
            positive(max_torque),
            "clutch torque capacity must be positive",
        )?;
        ensure(
            engagement
                .points()
                .iter()
                .all(|&(_, y)| (0.0..=1.0).contains(&y)),
            "clutch engagement must stay between 0 and 1",
        )?;
        Ok(Self {
            max_torque,
            engagement,
        })
    }

    /// The torque the clutch can carry with the pedal at `pedal` (0 released, 1 pressed), N·m.
    #[must_use]
    pub fn capacity(&self, pedal: f64) -> f64 {
        self.max_torque * self.engagement.eval(pedal.clamp(0.0, 1.0))
    }
}

/// A fluid coupling between the engine and an automatic gearbox. The torque it carries grows with
/// the square of the speed difference of the two sides, so it creeps at idle and transmits a lot
/// when the engine revs. It can have a lock-up clutch, which the gearbox applies to join the two
/// sides in the upper gears; without one it never locks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorqueConverter {
    k: f64,
    lockup_capacity: f64,
}

impl TorqueConverter {
    /// A converter by its stall behaviour: with the output held still it carries `stall_torque` N·m
    /// when the engine turns at `stall_rpm`.
    ///
    /// # Errors
    /// When either value is not positive.
    pub fn from_stall(stall_torque: f64, stall_rpm: f64) -> Result<Self, ConfigError> {
        ensure(positive(stall_torque), "stall torque must be positive")?;
        ensure(positive(stall_rpm), "stall speed must be positive")?;
        let stall_speed = rpm_to_rad_s(stall_rpm);
        Ok(Self {
            k: stall_torque / (stall_speed * stall_speed),
            lockup_capacity: 0.0,
        })
    }

    /// The same converter with a lock-up clutch that can carry up to `capacity` N·m when fully
    /// applied. Past that torque the clutch slips.
    ///
    /// # Errors
    /// When `capacity` is not positive.
    pub fn with_lockup(self, capacity: f64) -> Result<Self, ConfigError> {
        ensure(positive(capacity), "lock-up capacity must be positive")?;
        Ok(Self {
            lockup_capacity: capacity,
            ..self
        })
    }

    /// Torque from the engine side to the gearbox side, N·m, for the two shaft speeds (rad/s).
    #[must_use]
    pub fn torque(&self, engine_speed: f64, output_speed: f64) -> f64 {
        self.k * (engine_speed * engine_speed.abs() - output_speed * output_speed.abs())
    }
}

/// What a coupling sees of the engine and the vehicle in one sub-step.
#[derive(Clone, Copy, Debug)]
pub struct Driveline {
    /// Engine speed, rad/s.
    pub engine_speed: f64,
    /// Speed of the gearbox's input shaft, rad/s.
    pub input_speed: f64,
    /// Torque the engine makes, N·m.
    pub engine_torque: f64,
    pub engine_inertia: f64,
    pub vehicle_inertia: f64,
    /// Overall ratio from the engine to the wheels.
    pub ratio: f64,
    /// Torque the world puts on the driven wheels besides the drivetrain, N·m.
    pub external: f64,
    pub efficiency: f64,
}

/// What joins the engine to the gearbox. The drivetrain asks it how much torque it can hold
/// (to decide whether the two sides can be locked together) and what it carries while they slip;
/// nothing else in the crate needs to know which kind it is.
pub trait Coupling: Send {
    /// True when the two sides can be locked together at all.
    fn lockable(&self) -> bool;

    /// The most torque the coupling can hold when locked, N·m. `pedal` is the clutch pedal (0
    /// released, 1 pressed) and `lockup` how far the gearbox has applied a lock-up clutch (0 to 1).
    fn holding_torque(&self, pedal: f64, lockup: f64) -> f64;

    /// The slip speed that counts as "holding", rad/s.
    fn slip_speed(&self) -> f64 {
        CLUTCH_SLIP_SPEED
    }

    /// True when the coupling is fixed to the gearbox, so the power source turns whichever way the
    /// wheels do and has to be able to.
    fn needs_reversible_source(&self) -> bool {
        false
    }

    /// True when the two sides are always locked while a gear is engaged.
    fn always_locked(&self) -> bool {
        false
    }

    /// Whether torque through it winds the driveline up and rings, with the clutch `pedal` and
    /// the `lockup` where they are. A fluid between the two soaks that up, and nothing held winds
    /// nothing.
    fn winds_up(&self, _pedal: f64, _lockup: f64) -> bool {
        false
    }

    /// The torque the coupling carries from the engine to the gearbox while it is not locked, N·m.
    fn slipping_torque(&self, driveline: &Driveline, pedal: f64, lockup: f64, h: f64) -> f64;
}

/// A boxed coupling is a coupling, so a drivetrain can be built from whichever kind a gearbox
/// model chose.
impl Coupling for Box<dyn Coupling> {
    fn lockable(&self) -> bool {
        (**self).lockable()
    }

    fn holding_torque(&self, pedal: f64, lockup: f64) -> f64 {
        (**self).holding_torque(pedal, lockup)
    }

    fn slip_speed(&self) -> f64 {
        (**self).slip_speed()
    }

    fn needs_reversible_source(&self) -> bool {
        (**self).needs_reversible_source()
    }

    fn always_locked(&self) -> bool {
        (**self).always_locked()
    }

    fn winds_up(&self, pedal: f64, lockup: f64) -> bool {
        (**self).winds_up(pedal, lockup)
    }

    fn slipping_torque(&self, driveline: &Driveline, pedal: f64, lockup: f64, h: f64) -> f64 {
        (**self).slipping_torque(driveline, pedal, lockup, h)
    }
}

/// A friction clutch worked by the clutch pedal (manual and sequential gearboxes).
impl Coupling for Clutch {
    fn lockable(&self) -> bool {
        true
    }

    fn holding_torque(&self, pedal: f64, _lockup: f64) -> f64 {
        self.capacity(pedal)
    }

    fn winds_up(&self, pedal: f64, _lockup: f64) -> bool {
        self.capacity(pedal) > 0.0
    }

    fn slipping_torque(&self, driveline: &Driveline, pedal: f64, _lockup: f64, h: f64) -> f64 {
        slipping_clutch_torque(driveline, self.capacity(pedal), CLUTCH_SLIP_SPEED, h)
    }
}

/// A torque converter (automatic gearboxes). The clutch pedal means nothing to it.
impl Coupling for TorqueConverter {
    fn lockable(&self) -> bool {
        self.lockup_capacity > 0.0
    }

    fn holding_torque(&self, _pedal: f64, lockup: f64) -> f64 {
        self.lockup_capacity * lockup.clamp(0.0, 1.0)
    }

    fn winds_up(&self, _pedal: f64, lockup: f64) -> bool {
        lockup >= 1.0
    }

    fn slipping_torque(&self, driveline: &Driveline, _pedal: f64, lockup: f64, h: f64) -> f64 {
        // The fluid carries its torque whatever the lock-up clutch does. The clutch, when it is
        // applied, slips in parallel with it, so it sees the engine and the vehicle with the
        // fluid's torque already acting on them.
        let fluid = self.torque(driveline.engine_speed, driveline.input_speed);
        let capacity = self.holding_torque(0.0, lockup);
        if capacity <= 0.0 {
            return fluid;
        }
        let direction = if fluid >= 0.0 {
            driveline.efficiency
        } else {
            1.0 / driveline.efficiency
        };
        let with_fluid = Driveline {
            engine_torque: driveline.engine_torque - fluid,
            external: driveline.external + direction * driveline.ratio * fluid,
            ..*driveline
        };
        fluid + slipping_clutch_torque(&with_fluid, capacity, CLUTCH_SLIP_SPEED, h)
    }
}

/// Fixed to the gearbox, for an electric motor with a single-speed reduction. Needs a power
/// source that can turn backwards.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DirectCoupling;

impl Coupling for DirectCoupling {
    fn lockable(&self) -> bool {
        true
    }

    fn holding_torque(&self, _pedal: f64, _lockup: f64) -> f64 {
        f64::INFINITY
    }

    fn needs_reversible_source(&self) -> bool {
        true
    }

    fn always_locked(&self) -> bool {
        true
    }

    /// Always locked while a gear is engaged: nothing slips.
    fn slipping_torque(&self, _driveline: &Driveline, _pedal: f64, _lockup: f64, _h: f64) -> f64 {
        0.0
    }
}

/// Torque of a slipping friction clutch: `capacity * clamp(slip / slip_speed, -1, 1)`, solved
/// implicitly for the slip at the end of the step. An explicit step is unstable for a strong
/// clutch on a light engine; this one is not.
fn slipping_clutch_torque(c: &Driveline, capacity: f64, slip_speed: f64, h: f64) -> f64 {
    // d(slip)/dt = a - b * clutch_torque
    let a = c.engine_torque / c.engine_inertia - c.ratio * c.external / c.vehicle_inertia;
    let free = (c.engine_speed - c.input_speed) + h * a;
    let e = if free >= 0.0 {
        c.efficiency
    } else {
        1.0 / c.efficiency
    };
    let b = 1.0 / c.engine_inertia + e * c.ratio * c.ratio / c.vehicle_inertia;
    let unsaturated = free / (1.0 + h * b * capacity / slip_speed);
    if unsaturated.abs() <= slip_speed {
        capacity * unsaturated / slip_speed
    } else {
        capacity * unsaturated.signum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_converter_locks_only_with_a_lockup_clutch_and_as_far_as_it_is_applied() {
        let plain = TorqueConverter::from_stall(180.0, 2000.0).unwrap();
        assert!(!plain.lockable());
        assert_eq!(plain.holding_torque(0.0, 1.0), 0.0);
        let locking = plain.with_lockup(200.0).unwrap();
        let coupling = locking;
        assert!(coupling.lockable());
        assert_eq!(coupling.holding_torque(1.0, 0.0), 0.0);
        assert_eq!(coupling.holding_torque(1.0, 0.5), 100.0);
        // The clutch pedal means nothing to a converter, and a bad level is clamped.
        assert_eq!(coupling.holding_torque(0.0, 3.0), 200.0);
        assert!(plain.with_lockup(0.0).is_err());
    }

    fn driveline(engine_speed: f64, input_speed: f64) -> Driveline {
        Driveline {
            engine_speed,
            input_speed,
            engine_torque: 150.0,
            engine_inertia: 0.2,
            vehicle_inertia: 30.0,
            ratio: 4.0,
            external: 0.0,
            efficiency: 0.95,
        }
    }

    #[test]
    fn a_converter_with_its_lockup_applied_carries_more_than_the_fluid_alone() {
        let plain = TorqueConverter::from_stall(180.0, 2000.0).unwrap();
        let (engine, input) = (400.0, 380.0);
        let fluid = plain.torque(engine, input);
        let open = plain;
        let locking = plain.with_lockup(300.0).unwrap();
        let line = driveline(engine, input);
        // With the clutch not applied it is the fluid, whatever the pedal.
        assert_eq!(open.slipping_torque(&line, 0.0, 1.0, 0.001), fluid);
        assert_eq!(locking.slipping_torque(&line, 0.0, 0.0, 0.001), fluid);
        // Applied, the clutch adds its torque, up to its capacity, and never reverses it.
        let applied = locking.slipping_torque(&line, 0.0, 1.0, 0.001);
        assert!(
            applied > fluid && applied <= fluid + 300.0,
            "{fluid} {applied}"
        );
        let half = locking.slipping_torque(&line, 0.0, 0.5, 0.001);
        assert!(fluid < half && half < applied, "{fluid} {half} {applied}");
    }

    #[test]
    fn a_direct_coupling_never_slips_and_a_clutch_follows_the_pedal() {
        let line = driveline(400.0, 300.0);
        assert_eq!(DirectCoupling.slipping_torque(&line, 0.0, 0.0, 0.001), 0.0);
        assert!(DirectCoupling.always_locked() && DirectCoupling.needs_reversible_source());
        let clutch = Clutch::new(250.0).unwrap();
        assert!(!clutch.always_locked() && !clutch.needs_reversible_source());
        let engaged = clutch.slipping_torque(&line, 0.0, 0.0, 0.001);
        let released = clutch.slipping_torque(&line, 1.0, 0.0, 0.001);
        assert!((engaged - 250.0).abs() < 1e-9, "{engaged}");
        assert_eq!(released, 0.0);
    }

    #[test]
    fn clutch_capacity_follows_the_pedal() {
        let clutch = Clutch::new(300.0).unwrap();
        assert_eq!(clutch.capacity(0.0), 300.0);
        assert_eq!(clutch.capacity(0.2), 300.0);
        assert!(clutch.capacity(0.45) > 100.0 && clutch.capacity(0.45) < 200.0);
        assert_eq!(clutch.capacity(0.7), 0.0);
        assert_eq!(clutch.capacity(1.0), 0.0);
        // The pedal is clamped, so a bad input cannot give more than the maximum.
        assert_eq!(clutch.capacity(-3.0), 300.0);
    }

    #[test]
    fn clutch_capacity_never_rises_as_the_pedal_goes_down() {
        let clutch = Clutch::new(300.0).unwrap();
        let mut last = f64::INFINITY;
        for i in 0..=100 {
            let capacity = clutch.capacity(f64::from(i) / 100.0);
            assert!(capacity <= last);
            last = capacity;
        }
    }

    #[test]
    fn converter_carries_stall_torque_and_none_when_matched() {
        let converter = TorqueConverter::from_stall(180.0, 2000.0).unwrap();
        let stall = rpm_to_rad_s(2000.0);
        assert!((converter.torque(stall, 0.0) - 180.0).abs() < 1e-9);
        assert_eq!(converter.torque(stall, stall), 0.0);
        // Driven faster than the engine, it brakes the engine.
        assert!(converter.torque(stall, 1.2 * stall) < 0.0);
    }

    #[test]
    fn rejects_bad_clutches() {
        assert!(Clutch::new(0.0).is_err());
        let too_high = Curve::new([(0.0, 1.5)]).unwrap();
        assert!(Clutch::with_engagement(100.0, too_high).is_err());
        assert!(TorqueConverter::from_stall(-1.0, 2000.0).is_err());
    }
}
