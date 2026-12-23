//! A hydraulic automatic gearbox: a shift schedule on the speed of the input shaft against the
//! pedal, a load check, a range lever, and a lock-up clutch for the torque converter.

use super::selector::Selector;
use super::{Gear, GearRatios, Gearbox, GearboxInput, ShiftOutcome, ShiftRequest};
use crate::Intake;
use crate::curve::Curve;
use crate::error::{ConfigError, ensure, positive};
use crate::units::rad_s_to_rpm;

/// After an upshift the input shaft must still turn this much faster than the downshift speed for
/// the same pedal, or the box would shift straight back down. Checked when the box is built.
const SHIFT_HYSTERESIS: f64 = 1.05;

/// An automatic only downshifts for load when the throttle pedal is at least this far down: the
/// driver is asking for power and the engine cannot deliver it in this gear.
const LUGGING_PEDAL: f64 = 0.5;

/// Below this pedal position the driver asks nothing of the engine (coasting), so an upshift is not
/// held back for lack of torque.
const POWER_DEMAND_PEDAL: f64 = 0.1;

/// Parameters of an automatic gearbox's shift schedule.
///
/// The schedule is a map of the speed of the gearbox's input shaft (the turbine, so converter slip
/// does not move it) against the throttle pedal. On top of that sits a load check: the box only
/// shifts up into a gear in which the engine, at the pedal position the driver is holding, can still
/// pull the road load, and shifts down when it cannot pull it in the current gear.
#[derive(Debug, Clone, PartialEq)]
pub struct HydraulicAutomaticSpec {
    /// Input shaft speed above which the box shifts up, RPM, as `(closed throttle, full throttle)`
    /// with the pedal interpolating in between.
    pub upshift_rpm: (f64, f64),
    /// Input shaft speed below which the box shifts down, RPM, same layout. Must stay under the
    /// upshift speed divided by the largest ratio step, with 5 % to spare, or the box would hunt:
    /// [`HydraulicAutomaticGearbox::new`] checks it.
    pub downshift_rpm: (f64, f64),
    /// The engine's full-throttle torque against RPM, N·m. What the load check judges against
    /// (scaled by the pedal).
    pub engine_torque: Curve,
    /// How that engine's pedal becomes torque.
    pub intake: &'static dyn Intake,
    /// The speed the intake counts the engine's share of, rpm.
    pub redline_rpm: f64,
    /// How much torque a gear must have in hand, relative to the road load, before the box shifts
    /// up into it (at least 1). With 1.25 the engine in the higher gear must make 25 % more than
    /// is needed to hold speed. The box shifts down when the current gear falls below 1.0, and the
    /// gap between the two stops it hunting.
    pub upshift_load_margin: f64,
    /// How the pedal moves the shift speeds between their closed- and full-throttle values: the
    /// pedal is raised to this power first. 1 is a straight line. Real schedules stay near their
    /// light-throttle values until the pedal is well down, which is a number above 1.
    pub pedal_exponent: f64,
    /// The least time between two shifts, seconds.
    pub min_shift_interval: f64,
    /// How long a shift takes, seconds. Zero for an instant shift.
    pub shift_time: f64,
    /// The share of the pedal the engine is given while a shift is under way, 0 to 1. A real box
    /// retards the ignition or closes the throttle through a shift, so the engine does not run up
    /// against its limiter while nothing holds it back. 1 leaves the pedal alone.
    pub shift_throttle: f64,
    /// When the converter's lock-up clutch is applied. `None` for a box that never applies it.
    pub lockup: Option<LockupSpec>,
}

/// When an automatic applies the lock-up clutch of its torque converter: in the upper gears, above
/// a minimum speed, with the pedal not far down, and a moment after a shift. It lets go again when
/// the pedal goes well down (so a kickdown gets the converter's slip back), when the road speed
/// drops too low for the engine, and at every shift. In the top gear the pedal does not release
/// it: the engine is not accelerating hard there, and slip would only waste its power.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LockupSpec {
    /// The lowest gear in which the clutch is applied.
    pub min_gear: u8,
    /// The speed of the input shaft below which it is open, RPM.
    pub min_input_rpm: f64,
    /// The pedal above which an applied clutch lets go (below the top gear), 0 to 1.
    pub release_pedal: f64,
    /// The pedal that must be undercut before an open clutch is applied again, 0 to 1. Below
    /// `release_pedal`, so the clutch does not flutter at one pedal position.
    pub apply_pedal: f64,
    /// Time to apply the clutch fully, seconds.
    pub apply_time: f64,
    /// Time to let go fully, seconds. Shorter than `apply_time`.
    pub release_time: f64,
    /// How long after a shift before the clutch is applied, seconds.
    pub settle_time: f64,
}

/// A shift between two forward gears that is under way: the old gear's clutch lets go while the
/// new one's takes hold.
#[derive(Debug, Clone, Copy)]
struct Handover {
    from: Gear,
    to: Gear,
    /// Seconds left.
    remaining: f64,
}

/// A hydraulic automatic gearbox (to be used with a [`TorqueConverter`](crate::TorqueConverter)):
/// you select reverse, neutral or drive, and it picks the forward gear from the throttle pedal, the
/// speed of its input shaft and the load on the road wheels.
///
/// It changes gear by swapping clutches, not by opening one, so a shift between two forward gears
/// keeps the drive connected: the gear stays the old one, the ratio moves smoothly to the new one's
/// over `shift_time`, and the converter takes up the difference in speed. Only a change of range
/// (reverse, neutral, drive) opens the drive.
#[derive(Debug, Clone)]
pub struct HydraulicAutomaticGearbox {
    selector: Selector,
    /// The shift between forward gears under way, if any.
    handover: Option<Handover>,
    spec: HydraulicAutomaticSpec,
    since_shift: f64,
    /// The range selected: the highest gear the box may use. The top gear is "drive"; the lower
    /// ones are the 3, 2 and 1 positions that hold a gear for engine braking.
    limit: u8,
    /// How far the lock-up clutch is applied, 0 to 1, and whether it is being asked to apply.
    lock: f64,
    lock_wanted: bool,
}

impl HydraulicAutomaticGearbox {
    /// An automatic gearbox, in neutral.
    ///
    /// # Errors
    /// When the shift schedule is inconsistent.
    pub fn new(ratios: GearRatios, spec: HydraulicAutomaticSpec) -> Result<Self, ConfigError> {
        let valid_pair = |(low, high): (f64, f64)| positive(low) && positive(high);
        ensure(
            valid_pair(spec.upshift_rpm) && valid_pair(spec.downshift_rpm),
            "shift speeds must be positive",
        )?;
        ensure(
            spec.upshift_rpm.0 > spec.downshift_rpm.0 && spec.upshift_rpm.1 > spec.downshift_rpm.1,
            "the upshift speed must be above the downshift speed",
        )?;
        // The speed lines are straight between closed and full throttle, so checking the two ends
        // covers every pedal position.
        let largest_step = (1..ratios.forward_gears())
            .map(|gear| ratios.total(Gear::Forward(gear)) / ratios.total(Gear::Forward(gear + 1)))
            .fold(1.0, f64::max);
        ensure(
            spec.upshift_rpm.0 / largest_step >= spec.downshift_rpm.0 * SHIFT_HYSTERESIS
                && spec.upshift_rpm.1 / largest_step >= spec.downshift_rpm.1 * SHIFT_HYSTERESIS,
            "the downshift speed is too close to the upshift speed for the largest ratio step: the box would hunt",
        )?;
        ensure(
            spec.pedal_exponent.is_finite() && spec.pedal_exponent >= 1.0,
            "the pedal exponent must be at least 1",
        )?;
        ensure(
            spec.upshift_load_margin.is_finite() && spec.upshift_load_margin >= 1.0,
            "the upshift load margin must be at least 1",
        )?;
        ensure(
            spec.min_shift_interval.is_finite() && spec.min_shift_interval >= 0.0,
            "the minimum shift interval must not be negative",
        )?;
        ensure(
            spec.shift_time.is_finite() && spec.shift_time >= 0.0,
            "shift time must not be negative",
        )?;
        ensure(
            (0.0..=1.0).contains(&spec.shift_throttle),
            "the throttle kept through a shift must be within 0 to 1",
        )?;
        if let Some(lockup) = &spec.lockup {
            ensure(
                lockup.min_gear >= 1 && positive(lockup.min_input_rpm),
                "the lock-up needs a gear of 1 or more and a positive speed",
            )?;
            ensure(
                lockup.apply_pedal > 0.0
                    && lockup.apply_pedal < lockup.release_pedal
                    && lockup.release_pedal <= 1.0,
                "the lock-up must apply at a lighter pedal than it releases at, within 0 to 1",
            )?;
            ensure(
                positive(lockup.apply_time) && positive(lockup.release_time),
                "the lock-up times must be positive",
            )?;
            ensure(
                lockup.settle_time.is_finite() && lockup.settle_time >= 0.0,
                "the lock-up settle time must not be negative",
            )?;
        }
        Ok(Self {
            limit: ratios.forward_gears(),
            selector: Selector::new(ratios, spec.shift_time),
            handover: None,
            spec,
            since_shift: 0.0,
            lock: 0.0,
            lock_wanted: false,
        })
    }

    /// Starts in `gear` (reverse, neutral or a forward gear) instead of neutral.
    ///
    /// # Errors
    /// When the gearbox has no such gear.
    pub fn in_gear(mut self, gear: Gear) -> Result<Self, ConfigError> {
        ensure(
            self.selector.ratios.has(gear),
            "the gearbox has no such gear",
        )?;
        self.selector.current = gear;
        Ok(self)
    }

    /// A shift speed for the pedal: between the closed- and full-throttle values, along the
    /// pedal shaped by the exponent.
    fn threshold(&self, pair: (f64, f64), pedal: f64) -> f64 {
        let shaped = pedal.clamp(0.0, 1.0).powf(self.spec.pedal_exponent);
        pair.0 + (pair.1 - pair.0) * shaped
    }

    /// Whether any shift is under way, handover or through neutral.
    fn in_shift(&self) -> bool {
        self.handover.is_some() || self.selector.pending.is_some()
    }

    /// Starts a shift to `target`: a handover between two forward gears, otherwise through
    /// neutral.
    fn begin_shift(&mut self, target: Gear) -> ShiftOutcome {
        if self.handover.is_some() {
            return ShiftOutcome::Rejected;
        }
        let from = self.selector.current;
        let between_forward =
            matches!(from, Gear::Forward(_)) && matches!(target, Gear::Forward(_));
        if !between_forward
            || self.spec.shift_time <= 0.0
            || target == from
            || !self.selector.ratios.has(target)
        {
            return self.selector.begin(target);
        }
        self.handover = Some(Handover {
            from,
            to: target,
            remaining: self.spec.shift_time,
        });
        ShiftOutcome::Started
    }

    /// Moves a handover on, and completes it.
    fn step_handover(&mut self, dt: f64) {
        if let Some(handover) = &mut self.handover {
            handover.remaining -= dt;
            if handover.remaining <= 0.0 {
                self.selector.current = handover.to;
                self.handover = None;
            }
        }
    }

    /// Moves the lock-up clutch toward what the schedule wants.
    fn step_lockup(&mut self, dt: f64, input: &GearboxInput) {
        let Some(spec) = self.spec.lockup else {
            return;
        };
        let ratios = &self.selector.ratios;
        let wanted = match self.selector.current {
            Gear::Forward(gear) if !self.in_shift() => {
                let rpm = rad_s_to_rpm(ratios.total(Gear::Forward(gear)) * input.wheel_speed);
                let pedal = input.throttle.clamp(0.0, 1.0);
                // Hysteresis: it takes a lighter pedal to apply the clutch than to keep it.
                let pedal_limit = if self.lock_wanted {
                    spec.release_pedal
                } else {
                    spec.apply_pedal
                };
                gear >= spec.min_gear
                    && self.since_shift >= spec.settle_time
                    && rpm >= spec.min_input_rpm
                    && (gear == ratios.forward_gears() || pedal <= pedal_limit)
            }
            _ => false,
        };
        self.lock_wanted = wanted;
        let step = if wanted {
            dt / spec.apply_time
        } else {
            -dt / spec.release_time
        };
        self.lock = (self.lock + step).clamp(0.0, 1.0);
    }
}

impl Gearbox for HydraulicAutomaticGearbox {
    fn gear(&self) -> Gear {
        self.selector.current
    }

    fn target(&self) -> Gear {
        self.handover
            .map_or_else(|| self.selector.target(), |handover| handover.to)
    }

    fn ratio(&self) -> f64 {
        let ratios = &self.selector.ratios;
        match self.handover {
            // Along a smooth curve, so the torque on the wheels has no step in it.
            Some(handover) => {
                let done = (1.0 - handover.remaining / self.spec.shift_time).clamp(0.0, 1.0);
                let blend = done * done * (3.0 - 2.0 * done);
                let (old, new) = (ratios.total(handover.from), ratios.total(handover.to));
                old + (new - old) * blend
            }
            None => ratios.total(self.selector.current),
        }
    }

    fn efficiency(&self) -> f64 {
        self.selector.ratios.efficiency()
    }

    fn range_limit(&self) -> Option<u8> {
        Some(self.limit)
    }

    fn lockup(&self) -> f64 {
        self.lock
    }

    fn throttle_limit(&self) -> f64 {
        // Only an upshift takes torque off: the engine has to lose speed, and the box eases the
        // load on the clutches by retarding it. A downshift under power keeps all of it.
        match (self.selector.current, self.target()) {
            (Gear::Forward(from), Gear::Forward(to)) if to > from => self.spec.shift_throttle,
            _ => 1.0,
        }
    }

    fn update(&mut self, dt: f64, input: &GearboxInput) -> ShiftOutcome {
        self.selector.tick(dt);
        self.step_handover(dt);
        self.since_shift += dt;
        self.step_lockup(dt, input);

        match input.shift {
            ShiftRequest::None => {}
            ShiftRequest::Gear(Gear::Forward(range)) => {
                // A forward gear asked of an automatic is a range: the highest gear it may use.
                let limit = range.clamp(1, self.selector.ratios.forward_gears());
                let changed = limit != self.limit;
                self.limit = limit;
                return if matches!(self.selector.current, Gear::Forward(_)) {
                    // Already in a forward gear: the schedule below follows the new range.
                    if changed {
                        ShiftOutcome::Started
                    } else {
                        ShiftOutcome::None
                    }
                } else {
                    let outcome = self
                        .selector
                        .select_range(Gear::Forward(1), input.wheel_speed);
                    if outcome == ShiftOutcome::Started {
                        self.since_shift = 0.0;
                    }
                    outcome
                };
            }
            ShiftRequest::Gear(_) if self.handover.is_some() => return ShiftOutcome::Rejected,
            ShiftRequest::Gear(range) => {
                let outcome = self.selector.select_range(range, input.wheel_speed);
                if outcome == ShiftOutcome::Started {
                    self.since_shift = 0.0;
                }
                return outcome;
            }
            ShiftRequest::Up | ShiftRequest::Down => return ShiftOutcome::Rejected,
        }

        let Gear::Forward(gear) = self.selector.current else {
            return ShiftOutcome::None;
        };
        if self.in_shift() {
            return ShiftOutcome::None;
        }
        let ratios = &self.selector.ratios;
        let rpm_now = rad_s_to_rpm(ratios.total(Gear::Forward(gear)) * input.wheel_speed.abs());

        // Above the range selected: go down a gear, as soon as the engine would not be over-revved
        // by it, whatever the throttle says. That is the engine braking of the 3, 2 and 1
        // positions. If the lower gear would over-rev the engine the box waits for the car to
        // slow down, as a hydraulic box that holds the gear off until the speed is safe.
        if gear > self.limit {
            let lower = gear - 1;
            let rpm_lower =
                rpm_now * ratios.total(Gear::Forward(lower)) / ratios.total(Gear::Forward(gear));
            if rpm_lower > self.spec.upshift_rpm.1 {
                return ShiftOutcome::None;
            }
            self.since_shift = 0.0;
            return self.begin_shift(Gear::Forward(lower));
        }
        if self.since_shift < self.spec.min_shift_interval {
            return ShiftOutcome::None;
        }

        let pedal = input.throttle.clamp(0.0, 1.0);
        let ratios = &self.selector.ratios;
        let ratio = ratios.total(Gear::Forward(gear));
        // The input shaft turns at the wheel speed times the ratio, whatever the converter does.
        let rpm = rad_s_to_rpm(ratio * input.wheel_speed.abs());
        let rpm_in = |other: u8| rpm * ratios.total(Gear::Forward(other)) / ratio;
        // What the engine puts on the wheels in gear `other` with the shaft at `rpm` and the pedal
        // where it is now.
        let delivered = |other: u8, rpm: f64| {
            self.spec.intake.fill(pedal, rpm / self.spec.redline_rpm)
                * self.spec.engine_torque.eval(rpm)
                * ratios.total(Gear::Forward(other))
                * ratios.efficiency()
        };
        let load = input.road_load.max(0.0);

        // Up when the schedule says so, unless the driver wants power and the next gear could not
        // pull the road with some to spare.
        let up = gear < self.limit
            && rpm > self.threshold(self.spec.upshift_rpm, pedal)
            && (pedal < POWER_DEMAND_PEDAL
                || delivered(gear + 1, rpm_in(gear + 1)) >= load * self.spec.upshift_load_margin);
        let down = gear > 1 && {
            let by_speed = rpm < self.threshold(self.spec.downshift_rpm, pedal);
            // Pedal well down, the road is slowing the car in this gear, and the lower gear would
            // do better without over-revving: lugging.
            let by_load = pedal >= LUGGING_PEDAL
                && delivered(gear, rpm) < load
                && delivered(gear - 1, rpm_in(gear - 1)) > delivered(gear, rpm)
                && rpm_in(gear - 1) <= self.spec.upshift_rpm.1;
            by_speed || by_load
        };

        let target = if up {
            Gear::Forward(gear + 1)
        } else if down {
            Gear::Forward(gear - 1)
        } else {
            return ShiftOutcome::None;
        };
        self.since_shift = 0.0;
        self.begin_shift(target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FuelMetered;
    use crate::gearbox::HPatternGearbox;
    use crate::gearbox::testing::{input, ratios};

    /// An automatic in `gear`, rolling at the speed where its input shaft turns at `rpm`.
    fn automatic_at(gear: u8, rpm: f64) -> (HydraulicAutomaticGearbox, GearboxInput) {
        let gearbox = automatic().in_gear(Gear::Forward(gear)).unwrap();
        let input = at_rpm(&gearbox, rpm, 0.0, 0.0);
        (gearbox, input)
    }

    #[test]
    fn the_range_limits_the_gear_the_schedule_can_reach() {
        let (mut gearbox, mut input) = automatic_at(2, 6500.0);
        assert_eq!(gearbox.range_limit(), Some(4));
        // Range 2: the box will not go above second however fast it spins.
        input.shift = ShiftRequest::Gear(Gear::Forward(2));
        gearbox.update(0.001, &input);
        assert_eq!(gearbox.range_limit(), Some(2));
        input.shift = ShiftRequest::None;
        input.throttle = 1.0;
        for _ in 0..3000 {
            gearbox.update(0.001, &input);
        }
        assert_eq!(gearbox.gear(), Gear::Forward(2));
        // Back to drive: it goes up again.
        input.shift = ShiftRequest::Gear(Gear::Forward(4));
        gearbox.update(0.001, &input);
        input.shift = ShiftRequest::None;
        for _ in 0..3000 {
            gearbox.update(0.001, &input);
        }
        assert!(matches!(gearbox.gear(), Gear::Forward(3 | 4)));
    }

    #[test]
    fn a_lower_range_downshifts_at_once_for_engine_braking_when_it_is_safe() {
        // Coasting in fourth at a speed where third is fine.
        let (mut gearbox, mut input) = automatic_at(4, 2500.0);
        input.shift = ShiftRequest::Gear(Gear::Forward(3));
        gearbox.update(0.001, &input);
        input.shift = ShiftRequest::None;
        gearbox.update(0.001, &input);
        assert_eq!(gearbox.target(), Gear::Forward(3));
        // Selecting 1 at that speed goes down a gear at a time, only as far as is safe: the
        // engine would be over-revved in first.
        gearbox.update(1.0, &input);
        input.shift = ShiftRequest::Gear(Gear::Forward(1));
        gearbox.update(0.001, &input);
        input.shift = ShiftRequest::None;
        for _ in 0..3000 {
            gearbox.update(0.001, &input);
        }
        let held = gearbox.gear();
        assert!(
            matches!(held, Gear::Forward(g) if g >= 2),
            "went to {held:?} at a speed that over-revs first gear"
        );
        // Slow down enough and it goes down the rest of the way.
        let slow = at_rpm(&gearbox, 1200.0, 0.0, 0.0);
        for _ in 0..8000 {
            gearbox.update(0.001, &slow);
        }
        assert_eq!(gearbox.gear(), Gear::Forward(1));
    }

    #[test]
    fn selecting_a_range_from_neutral_engages_first_and_keeps_the_range() {
        let mut gearbox = automatic();
        let mut input = input(ShiftRequest::Gear(Gear::Forward(2)), 0.0);
        assert_eq!(gearbox.update(0.001, &input), ShiftOutcome::Started);
        input.shift = ShiftRequest::None;
        gearbox.update(0.001, &input);
        assert_eq!(gearbox.target(), Gear::Forward(1));
        assert_eq!(gearbox.range_limit(), Some(2));
    }

    #[test]
    fn other_gearboxes_have_no_range() {
        let manual = HPatternGearbox::new(ratios(), 0.1).unwrap();
        assert_eq!(manual.range_limit(), None);
        assert_eq!(automatic().range_limit(), Some(4));
    }

    #[test]
    fn a_pedal_exponent_keeps_the_light_throttle_schedule_near_its_minimum() {
        // Upshift speeds of 2000 (closed) to 6000 (flat out), with a quarter of the pedal.
        let shifts_at = |exponent: f64| {
            let mut gearbox = HydraulicAutomaticGearbox::new(
                ratios(),
                HydraulicAutomaticSpec {
                    upshift_rpm: (2000.0, 6000.0),
                    downshift_rpm: (900.0, 2500.0),
                    pedal_exponent: exponent,
                    intake: &FuelMetered,
                    redline_rpm: 6500.0,
                    engine_torque: Curve::constant(150.0),
                    upshift_load_margin: 1.0,
                    min_shift_interval: 0.0,
                    shift_time: 0.0,
                    shift_throttle: 1.0,
                    lockup: None,
                },
            )
            .unwrap()
            .in_gear(Gear::Forward(1))
            .unwrap();
            // Raise the shaft speed until the box shifts.
            (2000..7000)
                .step_by(50)
                .find(|&rpm| {
                    let input = at_rpm(&gearbox, f64::from(rpm), 0.25, 0.0);
                    gearbox.update(0.001, &input) == ShiftOutcome::Started
                })
                .map(f64::from)
                .unwrap()
        };
        let straight = shifts_at(1.0);
        let shaped = shifts_at(2.0);
        // A quarter of the way up the line is 3000; a quarter squared is a sixteenth: 2250.
        assert!((straight - 3000.0).abs() <= 50.0, "{straight}");
        assert!((shaped - 2250.0).abs() <= 50.0, "{shaped}");
    }

    #[test]
    fn a_pedal_exponent_under_one_is_refused() {
        let spec = |pedal_exponent| HydraulicAutomaticSpec {
            upshift_rpm: (2200.0, 6000.0),
            downshift_rpm: (1000.0, 3000.0),
            pedal_exponent,
            intake: &FuelMetered,
            redline_rpm: 6500.0,
            engine_torque: Curve::constant(150.0),
            upshift_load_margin: 1.25,
            min_shift_interval: 0.5,
            shift_time: 0.0,
            shift_throttle: 1.0,
            lockup: None,
        };
        assert!(HydraulicAutomaticGearbox::new(ratios(), spec(1.0)).is_ok());
        assert!(HydraulicAutomaticGearbox::new(ratios(), spec(0.5)).is_err());
        assert!(HydraulicAutomaticGearbox::new(ratios(), spec(f64::NAN)).is_err());
    }

    #[test]
    fn a_boxed_gearbox_behaves_like_the_gearbox_inside() {
        let mut boxed: Box<dyn Gearbox> = Box::new(automatic().in_gear(Gear::Forward(2)).unwrap());
        assert_eq!(boxed.gear(), Gear::Forward(2));
        assert!(!boxed.shifting());
        assert!(boxed.ratio() > 0.0 && boxed.efficiency() > 0.0);
        let mut plain = automatic().in_gear(Gear::Forward(2)).unwrap();
        let input = GearboxInput {
            shift: ShiftRequest::Gear(Gear::Neutral),
            ..at_rpm(&plain, 2000.0, 0.0, 0.0)
        };
        assert_eq!(boxed.update(0.01, &input), plain.update(0.01, &input));
        assert_eq!(boxed.target(), plain.target());
    }

    #[test]
    fn an_automatic_can_start_in_a_gear() {
        let gearbox = automatic().in_gear(Gear::Forward(2)).unwrap();
        assert_eq!(gearbox.gear(), Gear::Forward(2));
        assert!(automatic().in_gear(Gear::Forward(9)).is_err());
    }

    fn automatic() -> HydraulicAutomaticGearbox {
        HydraulicAutomaticGearbox::new(
            ratios(),
            HydraulicAutomaticSpec {
                upshift_rpm: (2200.0, 6000.0),
                downshift_rpm: (1000.0, 3000.0),
                intake: &FuelMetered,
                redline_rpm: 6500.0,
                engine_torque: Curve::new([
                    (0.0, 100.0),
                    (2000.0, 150.0),
                    (4000.0, 190.0),
                    (7000.0, 150.0),
                ])
                .unwrap(),
                upshift_load_margin: 1.25,
                pedal_exponent: 1.0,
                min_shift_interval: 0.5,
                shift_time: 0.0,
                shift_throttle: 1.0,
                lockup: None,
            },
        )
        .unwrap()
    }

    /// Input with the gearbox's input shaft turning at `rpm` in the box's current gear.
    fn at_rpm(
        gearbox: &HydraulicAutomaticGearbox,
        rpm: f64,
        throttle: f64,
        road_load: f64,
    ) -> GearboxInput {
        let ratio = gearbox.ratio();
        GearboxInput {
            throttle,
            wheel_speed: if ratio == 0.0 {
                0.0
            } else {
                crate::units::rpm_to_rad_s(rpm) / ratio
            },
            road_load,
            ..GearboxInput::default()
        }
    }

    fn lockup_spec() -> LockupSpec {
        LockupSpec {
            min_gear: 3,
            min_input_rpm: 1500.0,
            release_pedal: 0.8,
            apply_pedal: 0.6,
            apply_time: 0.5,
            release_time: 0.1,
            settle_time: 0.5,
        }
    }

    /// An automatic with a lock-up clutch, in `gear`.
    fn locking(gear: u8) -> HydraulicAutomaticGearbox {
        let mut spec = HydraulicAutomaticSpec {
            upshift_rpm: (2200.0, 6000.0),
            downshift_rpm: (1000.0, 3000.0),
            intake: &FuelMetered,
            redline_rpm: 6500.0,
            engine_torque: Curve::constant(150.0),
            upshift_load_margin: 1.25,
            pedal_exponent: 1.0,
            min_shift_interval: 0.5,
            shift_time: 0.0,
            shift_throttle: 1.0,
            lockup: Some(lockup_spec()),
        };
        spec.lockup = Some(lockup_spec());
        HydraulicAutomaticGearbox::new(ratios(), spec)
            .unwrap()
            .in_gear(Gear::Forward(gear))
            .unwrap()
    }

    /// Holds the input shaft at `rpm` with the pedal at `pedal` for `seconds`.
    fn hold(gearbox: &mut HydraulicAutomaticGearbox, rpm: f64, pedal: f64, seconds: f64) {
        for _ in 0..(seconds / 0.001).round() as usize {
            let input = at_rpm(gearbox, rpm, pedal, 0.0);
            gearbox.update(0.001, &input);
        }
    }

    #[test]
    fn a_box_with_no_lockup_never_applies_it() {
        let mut gearbox = automatic().in_gear(Gear::Forward(4)).unwrap();
        hold(&mut gearbox, 3500.0, 0.3, 3.0);
        assert_eq!(gearbox.lockup(), 0.0);
    }

    #[test]
    fn the_clutch_applies_gradually_after_the_settle_time_in_a_high_gear() {
        let mut gearbox = locking(4);
        hold(&mut gearbox, 3500.0, 0.3, 0.4);
        assert_eq!(gearbox.lockup(), 0.0, "applied before the settle time");
        hold(&mut gearbox, 3500.0, 0.3, 0.35);
        let part = gearbox.lockup();
        assert!(0.0 < part && part < 1.0, "{part}");
        hold(&mut gearbox, 3500.0, 0.3, 1.0);
        assert_eq!(gearbox.lockup(), 1.0);
    }

    #[test]
    fn the_clutch_stays_open_below_its_gear_and_its_speed() {
        let mut low_gear = locking(2);
        hold(&mut low_gear, 2000.0, 0.3, 3.0);
        assert_eq!(low_gear.lockup(), 0.0);
        let mut slow = locking(4);
        hold(&mut slow, 1400.0, 0.3, 3.0);
        assert_eq!(slow.lockup(), 0.0);
    }

    #[test]
    fn a_heavy_pedal_lets_go_below_the_top_gear_but_not_in_it() {
        let mut third = locking(3);
        hold(&mut third, 3000.0, 0.3, 2.0);
        assert_eq!(third.lockup(), 1.0);
        hold(&mut third, 3000.0, 0.95, 0.2);
        assert_eq!(third.lockup(), 0.0, "still applied at a flat pedal");

        let mut top = locking(4);
        hold(&mut top, 3500.0, 0.3, 2.0);
        assert_eq!(top.lockup(), 1.0);
        hold(&mut top, 3500.0, 0.95, 1.0);
        assert_eq!(top.lockup(), 1.0, "let go in the top gear");
    }

    #[test]
    fn the_pedal_needs_to_come_back_further_to_apply_than_to_keep_the_clutch() {
        let mut gearbox = locking(3);
        hold(&mut gearbox, 3000.0, 0.3, 2.0);
        // Between the apply and release pedals an applied clutch stays applied...
        hold(&mut gearbox, 3000.0, 0.7, 1.0);
        assert_eq!(gearbox.lockup(), 1.0);
        // ...and an open one stays open.
        hold(&mut gearbox, 3000.0, 0.95, 0.3);
        assert_eq!(gearbox.lockup(), 0.0);
        hold(&mut gearbox, 3000.0, 0.7, 2.0);
        assert_eq!(gearbox.lockup(), 0.0);
        hold(&mut gearbox, 3000.0, 0.3, 2.0);
        assert_eq!(gearbox.lockup(), 1.0);
    }

    #[test]
    fn the_clutch_lets_go_for_a_shift_and_waits_before_it_comes_back() {
        let mut gearbox = locking(4);
        hold(&mut gearbox, 3500.0, 0.3, 2.0);
        assert_eq!(gearbox.lockup(), 1.0);
        // The range selector asks for third: the box shifts down at once (instant shifts here).
        let mut input = at_rpm(&gearbox, 3500.0, 0.3, 0.0);
        input.shift = ShiftRequest::Gear(Gear::Forward(3));
        gearbox.update(0.001, &input);
        hold(&mut gearbox, 3000.0, 0.3, 0.15);
        assert_eq!(gearbox.lockup(), 0.0);
        hold(&mut gearbox, 3000.0, 0.3, 2.0);
        assert_eq!(gearbox.lockup(), 1.0);
    }

    #[test]
    fn a_bad_lockup_schedule_is_refused() {
        let build = |change: &dyn Fn(&mut LockupSpec)| {
            let mut lockup = lockup_spec();
            change(&mut lockup);
            HydraulicAutomaticGearbox::new(
                ratios(),
                HydraulicAutomaticSpec {
                    upshift_rpm: (2200.0, 6000.0),
                    downshift_rpm: (1000.0, 3000.0),
                    intake: &FuelMetered,
                    redline_rpm: 6500.0,
                    engine_torque: Curve::constant(150.0),
                    upshift_load_margin: 1.25,
                    pedal_exponent: 1.0,
                    min_shift_interval: 0.5,
                    shift_time: 0.0,
                    shift_throttle: 1.0,
                    lockup: Some(lockup),
                },
            )
        };
        assert!(build(&|_| {}).is_ok());
        assert!(build(&|l| l.min_gear = 0).is_err());
        assert!(build(&|l| l.min_input_rpm = 0.0).is_err());
        assert!(build(&|l| l.apply_pedal = 0.9).is_err());
        assert!(build(&|l| l.release_pedal = 1.2).is_err());
        assert!(build(&|l| l.apply_time = 0.0).is_err());
        assert!(build(&|l| l.release_time = -1.0).is_err());
        assert!(build(&|l| l.settle_time = -0.1).is_err());
    }

    fn select_drive(gearbox: &mut HydraulicAutomaticGearbox) {
        let select = GearboxInput {
            shift: ShiftRequest::Gear(Gear::Forward(u8::MAX)),
            ..GearboxInput::default()
        };
        gearbox.update(0.6, &select);
        assert_eq!(gearbox.gear(), Gear::Forward(1));
    }

    #[test]
    fn automatic_selects_drive_into_first() {
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
    }

    #[test]
    fn automatic_shifts_up_later_with_more_throttle() {
        let mut light = automatic();
        select_drive(&mut light);
        light.update(0.6, &at_rpm(&light, 2500.0, 0.0, 0.0));
        assert_eq!(light.gear(), Gear::Forward(2));

        let mut hard = automatic();
        select_drive(&mut hard);
        hard.update(0.6, &at_rpm(&hard, 2500.0, 1.0, 0.0));
        assert_eq!(hard.gear(), Gear::Forward(1));
        hard.update(0.6, &at_rpm(&hard, 6100.0, 1.0, 0.0));
        assert_eq!(hard.gear(), Gear::Forward(2));
    }

    #[test]
    fn automatic_goes_by_the_input_shaft_not_the_engine() {
        // A converter lets the engine run far above the input shaft. That must not cause an upshift.
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
        let input = GearboxInput {
            engine_speed: crate::units::rpm_to_rad_s(6500.0),
            ..at_rpm(&gearbox, 1500.0, 1.0, 0.0)
        };
        gearbox.update(0.6, &input);
        assert_eq!(gearbox.gear(), Gear::Forward(1));
    }

    #[test]
    fn automatic_waits_between_shifts_and_shifts_down_when_slow() {
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
        gearbox.update(0.6, &at_rpm(&gearbox, 2500.0, 0.0, 0.0));
        assert_eq!(gearbox.gear(), Gear::Forward(2));
        // Too soon for another shift, even though the speed asks for one.
        gearbox.update(0.1, &at_rpm(&gearbox, 900.0, 0.0, 0.0));
        assert_eq!(gearbox.gear(), Gear::Forward(2));
        gearbox.update(0.6, &at_rpm(&gearbox, 900.0, 0.0, 0.0));
        assert_eq!(gearbox.gear(), Gear::Forward(1));
    }

    #[test]
    fn automatic_holds_a_gear_that_the_engine_could_not_pull_in() {
        // In first at 5700 rpm with the pedal at 0.9: past the upshift speed (2200 + 0.9 * 3800 =
        // 5620). Second gear would put the shaft at 3257 rpm, where the engine makes 175 N·m, or
        // 0.9 * 175 * 8 * 0.95 = 1197 N·m at the wheels. With the 1.25 margin it can carry loads
        // up to 957 N·m.
        let mut flat = automatic();
        select_drive(&mut flat);
        flat.update(0.6, &at_rpm(&flat, 5700.0, 0.9, 100.0));
        assert_eq!(flat.gear(), Gear::Forward(2));

        let mut hill = automatic();
        select_drive(&mut hill);
        hill.update(0.6, &at_rpm(&hill, 5700.0, 0.9, 1000.0));
        assert_eq!(hill.gear(), Gear::Forward(1));
        // A lighter road lets it go.
        hill.update(0.6, &at_rpm(&hill, 5700.0, 0.9, 900.0));
        assert_eq!(hill.gear(), Gear::Forward(2));
    }

    #[test]
    fn automatic_judges_the_load_at_the_pedal_the_driver_is_holding() {
        // The same road and speed. At 0.9 the next gear can pull it, at 0.6 the pedal is not far
        // enough down for that gear to, and the box waits.
        let upshift_with_pedal = |pedal: f64| {
            let mut gearbox = automatic();
            select_drive(&mut gearbox);
            // 2200 + pedal * 3800 is the upshift speed, so go just past it.
            let rpm = 2200.0 + pedal * 3800.0 + 100.0;
            gearbox.update(0.6, &at_rpm(&gearbox, rpm, pedal, 700.0));
            gearbox.gear()
        };
        assert_eq!(upshift_with_pedal(0.9), Gear::Forward(2));
        assert_eq!(upshift_with_pedal(0.6), Gear::Forward(1));
    }

    #[test]
    fn automatic_upshifts_when_coasting_whatever_the_load() {
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
        gearbox.update(0.6, &at_rpm(&gearbox, 2500.0, 0.0, 3000.0));
        assert_eq!(gearbox.gear(), Gear::Forward(2));
    }

    #[test]
    fn automatic_shifts_down_when_the_engine_cannot_pull_the_load() {
        // In second at 2600 rpm with the pedal half down. That is above the downshift speed for
        // this pedal (2250 rpm), so speed alone would keep second. The engine makes about 162 N·m
        // there, 162 * 2.0 * 4.0 * 0.95 = 1231 N·m at the wheels, and the road takes 1500.
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
        gearbox.update(0.6, &at_rpm(&gearbox, 2500.0, 0.0, 0.0));
        assert_eq!(gearbox.gear(), Gear::Forward(2));
        // Plenty of speed for second, but no power to climb in it.
        gearbox.update(0.6, &at_rpm(&gearbox, 2600.0, 0.5, 1500.0));
        assert_eq!(gearbox.gear(), Gear::Forward(1));
    }

    #[test]
    fn automatic_does_not_downshift_for_load_with_the_pedal_up() {
        // Going downhill or braking shows up as a large load too. It must not drop a gear by itself.
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
        gearbox.update(0.6, &at_rpm(&gearbox, 2500.0, 0.0, 0.0));
        assert_eq!(gearbox.gear(), Gear::Forward(2));
        // 1800 rpm is between the downshift (1000) and upshift (2200) speeds for a closed pedal.
        gearbox.update(0.6, &at_rpm(&gearbox, 1800.0, 0.0, 3000.0));
        assert_eq!(gearbox.gear(), Gear::Forward(2));
    }

    #[test]
    fn automatic_will_not_change_direction_while_moving() {
        let mut gearbox = automatic();
        select_drive(&mut gearbox);
        let moving = GearboxInput {
            shift: ShiftRequest::Gear(Gear::Reverse),
            wheel_speed: 30.0,
            ..GearboxInput::default()
        };
        assert_eq!(gearbox.update(0.01, &moving), ShiftOutcome::Rejected);
        assert_eq!(gearbox.gear(), Gear::Forward(1));
        let stopped = GearboxInput {
            wheel_speed: 0.5,
            ..moving
        };
        assert_eq!(gearbox.update(0.01, &stopped), ShiftOutcome::Started);
        assert_eq!(gearbox.gear(), Gear::Reverse);
    }

    #[test]
    fn automatic_rejects_a_bad_schedule() {
        let good = HydraulicAutomaticSpec {
            upshift_rpm: (2200.0, 6000.0),
            downshift_rpm: (1000.0, 3000.0),
            intake: &FuelMetered,
            redline_rpm: 6500.0,
            engine_torque: Curve::constant(150.0),
            upshift_load_margin: 1.25,
            pedal_exponent: 1.0,
            min_shift_interval: 0.5,
            shift_time: 0.0,
            shift_throttle: 1.0,
            lockup: None,
        };
        assert!(HydraulicAutomaticGearbox::new(ratios(), good.clone()).is_ok());
        let hunting = HydraulicAutomaticSpec {
            upshift_rpm: (2000.0, 6000.0),
            downshift_rpm: (2500.0, 3500.0),
            ..good.clone()
        };
        assert!(HydraulicAutomaticGearbox::new(ratios(), hunting).is_err());
        // Upshifting from 6000 rpm through a 1.75 ratio step lands at 3430 rpm, under the 3600 rpm
        // downshift speed plus its 5 % allowance: it would shift up and straight back down.
        let steep = HydraulicAutomaticSpec {
            downshift_rpm: (1000.0, 3600.0),
            ..good.clone()
        };
        assert!(HydraulicAutomaticGearbox::new(ratios(), steep).is_err());
        let margin = HydraulicAutomaticSpec {
            upshift_load_margin: 0.8,
            ..good
        };
        assert!(HydraulicAutomaticGearbox::new(ratios(), margin).is_err());
    }

    /// An automatic whose shifts take a third of a second, in second gear.
    fn slow_shifting() -> HydraulicAutomaticGearbox {
        let mut spec = automatic().spec.clone();
        spec.shift_time = 0.3;
        spec.min_shift_interval = 0.0;
        HydraulicAutomaticGearbox::new(ratios(), spec)
            .unwrap()
            .in_gear(Gear::Forward(2))
            .unwrap()
    }

    #[test]
    fn a_shift_between_forward_gears_keeps_the_old_gear_and_blends_the_ratio() {
        let mut gearbox = slow_shifting();
        let (old, new) = (
            ratios().total(Gear::Forward(2)),
            ratios().total(Gear::Forward(3)),
        );
        let mut input = at_rpm(&gearbox, 6500.0, 1.0, 0.0);
        assert_eq!(gearbox.update(0.001, &input), ShiftOutcome::Started);
        assert!(gearbox.shifting());
        assert_eq!(gearbox.gear(), Gear::Forward(2), "still in the old gear");
        assert_eq!(gearbox.target(), Gear::Forward(3));
        for _ in 0..100 {
            input.wheel_speed = 100.0;
            gearbox.update(0.001, &input);
            let ratio = gearbox.ratio();
            assert!(ratio > 0.0 && ratio <= old && ratio >= new, "{ratio}");
        }
        for _ in 0..300 {
            gearbox.update(0.001, &input);
        }
        assert!(!gearbox.shifting());
        assert_eq!(gearbox.gear(), Gear::Forward(3));
        assert_eq!(gearbox.ratio(), new);
    }

    #[test]
    fn the_ratio_moves_without_a_step_through_a_handover() {
        let mut gearbox = slow_shifting();
        let input = at_rpm(&gearbox, 6500.0, 1.0, 0.0);
        assert_eq!(gearbox.update(0.001, &input), ShiftOutcome::Started);
        let mut last = gearbox.ratio();
        let step_limit =
            (ratios().total(Gear::Forward(2)) - ratios().total(Gear::Forward(3))) / 50.0;
        for _ in 0..350 {
            gearbox.update(0.001, &input);
            let ratio = gearbox.ratio();
            assert!((ratio - last).abs() < step_limit, "{last} to {ratio}");
            last = ratio;
        }
    }

    #[test]
    fn a_change_of_range_still_goes_through_neutral() {
        let mut gearbox = slow_shifting();
        let mut input = at_rpm(&gearbox, 1000.0, 0.0, 0.0);
        input.wheel_speed = 0.0;
        input.shift = ShiftRequest::Gear(Gear::Neutral);
        assert_eq!(gearbox.update(0.001, &input), ShiftOutcome::Started);
        assert_eq!(gearbox.gear(), Gear::Neutral);
        assert_eq!(gearbox.ratio(), 0.0);
    }

    #[test]
    fn no_other_shift_starts_while_a_handover_is_under_way() {
        let mut gearbox = slow_shifting();
        let mut input = at_rpm(&gearbox, 6500.0, 1.0, 0.0);
        assert_eq!(gearbox.update(0.001, &input), ShiftOutcome::Started);
        input.wheel_speed = 0.0;
        input.shift = ShiftRequest::Gear(Gear::Neutral);
        assert_eq!(gearbox.update(0.001, &input), ShiftOutcome::Rejected);
        assert_eq!(gearbox.gear(), Gear::Forward(2));
    }

    #[test]
    fn only_an_upshift_takes_the_throttle_off() {
        let mut spec = automatic().spec.clone();
        spec.shift_time = 0.3;
        spec.min_shift_interval = 0.0;
        spec.shift_throttle = 0.2;
        let mut gearbox = HydraulicAutomaticGearbox::new(ratios(), spec)
            .unwrap()
            .in_gear(Gear::Forward(2))
            .unwrap();
        assert_eq!(gearbox.throttle_limit(), 1.0);
        let up = at_rpm(&gearbox, 6500.0, 1.0, 0.0);
        gearbox.update(0.001, &up);
        assert_eq!(gearbox.target(), Gear::Forward(3));
        assert_eq!(gearbox.throttle_limit(), 0.2);
        for _ in 0..400 {
            gearbox.update(0.001, &up);
        }
        assert_eq!(gearbox.throttle_limit(), 1.0);
        // A kickdown, with the lower gear well within the engine's range, keeps all the pedal.
        let mut gearbox = HydraulicAutomaticGearbox::new(ratios(), gearbox.spec.clone())
            .unwrap()
            .in_gear(Gear::Forward(3))
            .unwrap();
        let down = at_rpm(&gearbox, 800.0, 1.0, 0.0);
        gearbox.update(0.001, &down);
        assert_eq!(gearbox.target(), Gear::Forward(2));
        assert_eq!(gearbox.throttle_limit(), 1.0);
    }
}
