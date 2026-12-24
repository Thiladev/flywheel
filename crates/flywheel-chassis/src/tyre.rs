//! Tyres: grip that grows with load but less than in proportion, a force that builds with the
//! slip, sideways as the slip angle and along as the wheel turns faster or slower than the road
//! goes by, falls off past its peak, and is one grip shared between the two.
//!
//! Each wheel has a speed of its own, stepped with the body at 1 kHz. A tyre at walking pace is
//! far stiffer than a wheel is heavy, so the wheel's step is taken implicitly: the force it ends
//! with is the one that goes with the speed it ends with.

use crate::{Body, Spinner, Vec3, Wheel, WheelDrive};

/// The longest sub-step, s.
const SUB_STEP: f64 = 0.001;
/// The slip angle of most sideways grip, rad.
pub const PEAK_SLIP: f64 = 8.0 * std::f64::consts::PI / 180.0;
/// The slip of most grip along the wheel: how much faster or slower than the road it turns, as
/// a share of the speed.
pub const PEAK_SLIP_RATIO: f64 = 0.10;
/// How much the friction coefficient falls as the load rises, as a power of the load.
const LOAD_SENSITIVITY: f64 = 0.15;
/// The friction coefficient stays between these shares of the one at the static load.
const LOAD_RANGE: (f64, f64) = (0.7, 1.2);
/// Below this speed along the wheel, m/s, the slip angle is measured as if at it.
const SLOW: f64 = 1.0;
/// Nearly stopped, below this speed, m/s, the tyre holds sideways with all it has, as rubber
/// that is not moving does. A force that only grew with the slip would let a car stopped across
/// a slope creep down it.
const AT_REST: f64 = 0.5;
/// Past this many peak slips, and this sideways speed, m/s, the tyre is skidding.
const SKIDDING: (f64, f64) = (1.5, 1.0);
/// The same along the wheel: it is spinning, or sliding under the brake.
const SPINNING: (f64, f64) = (2.0, 1.0);

/// The share of its peak force a tyre gives at `slip`, in peak slips. `sliding` is the share
/// left when sliding freely.
#[must_use]
pub fn curve(slip: f64, sliding: f64) -> f64 {
    let slip = slip.abs();
    if slip <= 1.0 {
        2.0 * slip / (1.0 + slip * slip)
    } else {
        let left = 1.0 - (slip.min(4.0) - 1.0) / 3.0;
        sliding + (1.0 - sliding) * left * left
    }
}

/// One wheel on the ground for a frame.
#[derive(Debug, Clone, Copy)]
pub struct Tyre {
    /// From the centre of mass to where the wheel touches.
    pub arm: Vec3,
    /// The way the wheel points, along the surface, of length 1.
    pub forward: Vec3,
    /// To the wheel's left, along the surface, of length 1.
    pub left: Vec3,
    /// How the surface itself moves there, m/s.
    pub ground_velocity: Vec3,
    /// The push into the surface, N.
    pub load: f64,
    /// The load the wheel carries at rest, N.
    pub static_load: f64,
    /// The friction coefficient at that load.
    pub grip: f64,
    /// The share of the peak force left when sliding.
    pub sliding: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum WheelState {
    #[default]
    Rolling,
    /// The wheel turns much faster than the road goes by.
    Spinning,
    /// Sliding sideways past the grip.
    Skidding,
    /// The wheel is stopped, or turns much slower than the road goes by.
    Locked,
}

/// What a frame did.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Stepped {
    pub states: [WheelState; 4],
    /// The mean force each tyre pushed the car with along the way it points, N.
    pub forward_force: [f64; 4],
    /// The mean torque each brake held its wheel back with, N m, as a positive number.
    pub brake_torque: [f64; 4],
}

/// How the body gives way at a tyre: the change of speed there, m/s per N s, along a direction,
/// shared between the wheels on the ground.
type Give<'a> = &'a dyn Fn(Vec3) -> f64;

/// What a tyre does in one sub-step, before its wheel has moved.
#[derive(Clone, Copy, Default)]
struct Grip {
    /// Along the way the wheel points, N, forwards positive on the car.
    along: f64,
    /// To the wheel's left, N.
    side: f64,
    /// How much `along` grows per m/s the tread gains on the road, N s/m.
    stiffness: f64,
    /// The force still follows the wheel: it is short of the peak.
    follows: bool,
    state: WheelState,
}

impl Tyre {
    /// The most force the tyre can give, N.
    #[must_use]
    pub fn peak(&self) -> f64 {
        // Written so that a NaN load or grip gives nothing.
        if !(self.load > 0.0 && self.grip > 0.0 && self.static_load > 0.0) {
            return 0.0;
        }
        let share = (self.load / self.static_load)
            .powf(-LOAD_SENSITIVITY)
            .clamp(LOAD_RANGE.0, LOAD_RANGE.1);
        self.grip * share * self.load
    }

    /// The force of a tyre whose contact moves at `velocity` against the surface, under `wheel`.
    /// `give` and `h` say what force would stop a motion within the sub-step, which neither a
    /// held wheel nor sideways grip goes past.
    fn force(&self, velocity: Vec3, wheel: &Wheel, give: Give, h: f64) -> Grip {
        let peak = self.peak();
        let along = velocity.dot(self.forward);
        let aside = velocity.dot(self.left);
        let sliding = self.sliding.clamp(0.0, 1.0);
        let tread = wheel.speed * wheel.radius;
        // Coming to rest, what grip there is is all there for the taking, as rubber that is
        // not moving holds.
        let rest = (1.0 - velocity.length().max(tread.abs()) / AT_REST).clamp(0.0, 1.0);

        // A wheel that its brake holds still is a block dragged over the road.
        if wheel.locked || (wheel.speed == 0.0 && wheel.brake > 0.0) {
            let sliding_velocity = self.forward * along + self.left * aside;
            let state = if wheel.locked || sliding_velocity.length() > SPINNING.1 {
                WheelState::Locked
            } else {
                WheelState::Rolling
            };
            let Some(direction) = sliding_velocity.normalized() else {
                return Grip {
                    state,
                    ..Grip::default()
                };
            };
            let most = (sliding + (1.0 - sliding) * rest) * peak;
            let length = most.min(sliding_velocity.length() / (give(direction) * h));
            let force = -direction * length;
            return Grip {
                along: force.dot(self.forward),
                side: force.dot(self.left),
                state,
                ..Grip::default()
            };
        }

        let gain = tread - along;
        let reference = along.abs().max(SLOW);
        let slip_along = gain / reference / PEAK_SLIP_RATIO;
        let slip_aside = aside / reference / PEAK_SLIP.tan();
        let slip = slip_along.hypot(slip_aside);
        // The curve's share of the peak, per peak slip.
        let rate = if slip > 1e-9 {
            curve(slip, sliding) / slip
        } else {
            2.0
        };

        // Sideways: the curve's share, raised to all of it as the contact comes to rest.
        let share = rate * slip_aside.abs();
        let side = ((share + (1.0 - share) * rest) * peak).min(aside.abs() / (give(self.left) * h));

        // Along: the curve, and near rest whatever keeps the tread with the road.
        let curved = rate * peak / (reference * PEAK_SLIP_RATIO);
        let stick = rest / (h * (give(self.forward) + wheel.radius * wheel.radius / wheel.inertia));
        let stiffness = curved.max(stick);
        let force = (stiffness * gain).clamp(-peak, peak);
        let follows = (slip <= 1.0 || stick > curved) && force.abs() < peak;

        let state = if slip_along.abs() > SPINNING.0 && gain.abs() > SPINNING.1 {
            if tread.abs() > along.abs() {
                WheelState::Spinning
            } else {
                WheelState::Locked
            }
        } else if slip_aside.abs() > SKIDDING.0 && aside.abs() > SKIDDING.1 {
            WheelState::Skidding
        } else {
            WheelState::Rolling
        };

        let (force, side) = within(peak, force, -aside.signum() * side);
        Grip {
            along: force,
            side,
            // What the implicit step leans on: never less than what it takes to reach the force.
            stiffness: if gain.abs() > 1e-9 {
                (force / gain).abs()
            } else {
                stiffness
            },
            follows,
            state,
        }
    }
}

/// Asked for more than it has, the tyre gives both ways in proportion.
fn within(peak: f64, along: f64, side: f64) -> (f64, f64) {
    let asked = along.hypot(side);
    let share = if asked > peak { peak / asked } else { 1.0 };
    (along * share, side * share)
}

/// A wheel's speed after `h` seconds with `torque` on it: a brake slows it, down to stopped and
/// no further.
fn turned(wheel: &Wheel, inertia: f64, torque: f64, h: f64) -> f64 {
    if wheel.locked {
        return 0.0;
    }
    let free = wheel.speed + h * torque / inertia;
    let braked = h * wheel.brake.max(0.0) / inertia;
    if free.abs() <= braked {
        0.0
    } else {
        free - braked * free.signum()
    }
}

/// Carry `body` and the `wheels` over `dt` seconds under the tyres' forces and `drive`, holding
/// the tyres' loads and the way the wheels point. A wheel without a tyre is off the ground.
/// Returns `None`, leaving the body and the wheels as they were, if the result would not be
/// finite.
pub fn step_tyres(
    body: &mut Body,
    tyres: &[Option<Tyre>; 4],
    wheels: &mut [Wheel; 4],
    drive: &mut dyn WheelDrive,
    dt: f64,
) -> Option<Stepped> {
    if !(dt > 0.0 && dt < 1.0) {
        return None;
    }
    let usable = wheels
        .iter()
        .all(|w| w.speed.is_finite() && w.radius > 0.0 && w.inertia > 0.0);
    if !usable {
        return None;
    }
    // At most a thousand, by the line above.
    let steps = (dt / SUB_STEP).ceil();
    let h = dt / steps;
    let mut result = *body;
    let mut turning = *wheels;
    let mut stepped = Stepped::default();
    let grounded = tyres.iter().flatten().count().max(1) as f64;
    // What drove each wheel a sub-step ago, to judge how hard its brake has to hold.
    let mut driven = [0.0; 4];

    for _ in 0..steps as u32 {
        let grips: [Option<Grip>; 4] = std::array::from_fn(|i| {
            let tyre = tyres[i]?;
            let velocity = result.velocity_at(tyre.arm) - tyre.ground_velocity;
            // Each wheel on the ground stops its share of the motion.
            let give = |direction: Vec3| {
                let turn = tyre.arm.cross(direction);
                (1.0 / result.mass + turn.dot(result.turn(turn))) * grounded
            };
            Some(tyre.force(velocity, &turning[i], &give, h))
        });
        let spinners: [Spinner; 4] = std::array::from_fn(|i| {
            let wheel = turning[i];
            let grip = grips[i].unwrap_or_default();
            let inertia = wheel.inertia + h * wheel.radius * wheel.radius * grip.stiffness;
            let road = -grip.along * wheel.radius;
            // What the brake has to give to stop the wheel, as far as it goes.
            let hold = if wheel.locked {
                f64::INFINITY
            } else {
                wheel.brake.max(0.0)
            };
            let stop = -(wheel.speed * inertia / h + driven[i] + road);
            Spinner {
                speed: wheel.speed,
                inertia,
                torque: road + stop.clamp(-hold, hold),
            }
        });
        driven = drive.torques(h, &spinners);
        for i in 0..4 {
            let wheel = turning[i];
            let grip = grips[i].unwrap_or_default();
            let inertia = spinners[i].inertia;
            let push = driven[i] - grip.along * wheel.radius;
            let speed = turned(&wheel, inertia, push, h);
            // The torque the brake took to get there.
            if wheel.locked || wheel.brake > 0.0 {
                stepped.brake_torque[i] += (push - (speed - wheel.speed) * inertia / h).abs();
            }
            turning[i].speed = speed;

            let (Some(tyre), Some(grip)) = (tyres[i], grips[i]) else {
                stepped.states[i] = WheelState::Rolling;
                continue;
            };
            let gained = if grip.follows {
                grip.stiffness * wheel.radius * (speed - wheel.speed)
            } else {
                0.0
            };
            let (along, side) = within(tyre.peak(), grip.along + gained, grip.side);
            let force = tyre.forward * along + tyre.left * side;
            result.apply_impulse(force * h, tyre.arm);
            stepped.forward_force[i] += along;
            stepped.states[i] = grip.state;
        }
    }

    let count = steps;
    stepped.forward_force = stepped.forward_force.map(|sum| sum / count);
    stepped.brake_torque = stepped.brake_torque.map(|sum| sum / count);
    let finite = result.velocity.is_finite()
        && result.angular_velocity.is_finite()
        && turning.iter().all(|w| w.speed.is_finite());
    finite.then(|| {
        *body = result;
        *wheels = turning;
        stepped
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Steady;
    use crate::body::tests::level;

    const RADIUS: f64 = 0.33;
    /// A brake torque that no tyre here can hold out against.
    const HARD: f64 = 3e4;

    /// A wheel of a car heading along y, at the right of and ahead of its centre.
    fn tyre(x: f64, y: f64) -> Tyre {
        Tyre {
            arm: Vec3::new(x, y, -0.5),
            forward: Vec3::new(0.0, 1.0, 0.0),
            left: Vec3::new(-1.0, 0.0, 0.0),
            ground_velocity: Vec3::ZERO,
            load: 5000.0,
            static_load: 5000.0,
            grip: 0.8,
            sliding: 0.8,
        }
    }

    fn four(change: impl Fn(usize, &mut Tyre)) -> [Option<Tyre>; 4] {
        let at = [(-0.75, 1.35), (-0.75, -1.35), (0.75, 1.35), (0.75, -1.35)];
        std::array::from_fn(|i| {
            let mut tyre = tyre(at[i].0, at[i].1);
            change(i, &mut tyre);
            Some(tyre)
        })
    }

    /// At the centre of mass's height, so that nothing rolls or pitches: there are no springs
    /// here.
    fn flat() -> [Option<Tyre>; 4] {
        four(|_, tyre| tyre.arm.z = 0.0)
    }

    /// Four wheels rolling at `speed` m/s.
    fn wheels(speed: f64) -> [Wheel; 4] {
        [Wheel {
            speed: speed / RADIUS,
            radius: RADIUS,
            inertia: 1.2,
            brake: 0.0,
            locked: false,
        }; 4]
    }

    fn moving(x: f64, y: f64) -> Body {
        let mut body = level();
        body.velocity = Vec3::new(x, y, 0.0);
        body
    }

    /// The force of a tyre under a wheel whose tread moves at `tread` m/s, the contact at `x`, `y`.
    fn force(tread: f64, x: f64, y: f64, brake: f64, locked: bool) -> Grip {
        let wheel = Wheel {
            brake,
            locked,
            ..wheels(tread)[0]
        };
        tyre(0.0, 0.0).force(Vec3::new(x, y, 0.0), &wheel, &|_| 0.001, 0.001)
    }

    /// A frame with roll and pitch held still, which the springs would see to.
    fn frame(
        body: &mut Body,
        tyres: &[Option<Tyre>; 4],
        wheels: &mut [Wheel; 4],
        torques: [f64; 4],
        dt: f64,
    ) -> Stepped {
        let stepped = step_tyres(body, tyres, wheels, &mut Steady(torques), dt).unwrap();
        body.angular_velocity.x = 0.0;
        body.angular_velocity.y = 0.0;
        stepped
    }

    fn rear(torque: f64) -> [f64; 4] {
        [0.0, torque, 0.0, torque]
    }

    #[test]
    fn the_curve_peaks_at_one_and_settles_at_the_sliding_share() {
        assert_eq!(curve(0.0, 0.8), 0.0);
        assert!((curve(1.0, 0.8) - 1.0).abs() < 1e-12);
        assert_eq!(curve(4.0, 0.8), 0.8);
        assert_eq!(curve(100.0, 0.8), 0.8);
        let mut last = 0.0;
        for i in 0..=600 {
            let slip = f64::from(i) * 0.01;
            let share = curve(slip, 0.8);
            assert!((share - last).abs() < 0.025 && share <= 1.0, "{slip}");
            last = share;
        }
    }

    #[test]
    fn a_loaded_tyre_grips_more_but_not_in_proportion() {
        let peak = |load| {
            Tyre {
                load,
                ..tyre(0.0, 0.0)
            }
            .peak()
        };
        assert!((peak(5000.0) - 4000.0).abs() < 1e-9);
        assert!(peak(10_000.0) > 1.5 * peak(5000.0) && peak(10_000.0) < 2.0 * peak(5000.0));
        for load in [0.0, -1.0, f64::NAN] {
            assert_eq!(peak(load), 0.0);
        }
    }

    #[test]
    fn the_force_stays_within_the_grip_and_against_the_slip() {
        for (brake, locked) in [(0.0, false), (HARD, false), (0.0, true)] {
            for tread in [0.0, 8.0, 40.0, -20.0] {
                for (x, y) in [(3.0, 20.0), (-8.0, 1.0), (0.5, -15.0), (10.0, 0.0)] {
                    let held = locked || (tread == 0.0 && brake > 0.0);
                    let grip = force(tread, x, y, brake, locked);
                    let case = format!("tread {tread} at {x}, {y}: {} {}", grip.along, grip.side);
                    assert!(grip.along.hypot(grip.side) <= 4000.0 + 1e-6, "{case}");
                    // The car's left is -x.
                    assert!(grip.side * x >= -1e-9, "{case}");
                    let gain = if held { -y } else { tread - y };
                    assert!(grip.along * gain >= -1e-9, "{case}");
                }
            }
        }
    }

    #[test]
    fn a_wheel_spinning_or_stopped_has_little_grip_left_to_steer_with() {
        let side = |tread, brake| force(tread, 2.0, 20.0, brake, false).side.abs();
        let rolling = side(20.0, 0.0);
        assert!(rolling > 3000.0, "{rolling}");
        assert!(side(30.0, 0.0) < 0.4 * rolling, "{}", side(30.0, 0.0));
        assert!(side(0.0, HARD) < 0.4 * rolling, "{}", side(0.0, HARD));
    }

    #[test]
    fn the_states_follow_the_slip() {
        let state = |tread, x| force(tread, x, 20.0, 0.0, false).state;
        assert_eq!(state(20.0, 1.0), WheelState::Rolling);
        assert_eq!(state(20.0, 10.0), WheelState::Skidding);
        assert_eq!(state(30.0, 0.0), WheelState::Spinning);
        assert_eq!(state(10.0, 0.0), WheelState::Locked);
        // Stopped by the brake with the car at rest, nothing is sliding.
        assert_eq!(force(0.0, 0.0, 0.0, HARD, false).state, WheelState::Rolling);
        assert_eq!(force(0.0, 0.0, 0.0, 0.0, true).state, WheelState::Locked);
    }

    #[test]
    fn a_free_wheel_takes_the_speed_of_the_road() {
        for fps in [30.0, 60.0] {
            let mut body = moving(0.0, 20.0);
            let mut turning = wheels(0.0);
            for _ in 0..fps as u32 {
                frame(&mut body, &flat(), &mut turning, [0.0; 4], 1.0 / fps);
            }
            for wheel in turning {
                let tread = wheel.speed * RADIUS;
                assert!((tread - body.velocity.y).abs() < 0.01, "{tread}");
            }
            // What it took to spin them up came out of the car: each weighs 11 kg at its rim.
            assert!(
                (body.velocity.y - 19.16).abs() < 0.05,
                "{}",
                body.velocity.y
            );
        }
    }

    #[test]
    fn a_wheel_in_the_air_spins_up_and_its_brake_stops_it_without_turning_it_back() {
        let mut body = level();
        let mut turning = wheels(0.0);
        frame(&mut body, &[None; 4], &mut turning, rear(12.0), 0.1);
        assert!((turning[1].speed - 1.0).abs() < 1e-9 && turning[0].speed == 0.0);
        for wheel in &mut turning {
            wheel.brake = 100.0;
        }
        frame(&mut body, &[None; 4], &mut turning, [0.0; 4], 0.1);
        assert!(turning.iter().all(|w| w.speed == 0.0));
        assert_eq!(body.velocity, Vec3::ZERO);
    }

    #[test]
    fn too_much_torque_spins_the_wheels_and_pulls_away_slower() {
        let launched = |torque: f64, fps: f64| {
            let mut body = level();
            let mut turning = wheels(0.0);
            let mut spun = false;
            for _ in 0..(2.0 * fps) as u32 {
                let stepped = frame(&mut body, &flat(), &mut turning, rear(torque), 1.0 / fps);
                spun |= stepped.states[1] == WheelState::Spinning;
            }
            (body.velocity.y, spun)
        };
        // A rear tyre here holds 4000 N, 1320 N m at its radius.
        let (held, spun) = launched(1200.0, 60.0);
        assert!(!spun);
        let (spinning, spun) = launched(2500.0, 60.0);
        assert!(spun);
        assert!(
            spinning < held && spinning > 0.7 * held,
            "{spinning} {held}"
        );
        for torque in [1200.0, 2500.0] {
            let (slow, fast) = (launched(torque, 30.0).0, launched(torque, 60.0).0);
            assert!((slow - fast).abs() < 0.03 * fast, "{torque}: {slow} {fast}");
        }
    }

    #[test]
    fn locked_wheels_stop_later_than_wheels_braked_short_of_it() {
        let stop = |brake: f64| {
            let mut body = moving(0.0, 30.0);
            let mut turning = wheels(30.0);
            for wheel in &mut turning {
                wheel.brake = brake;
            }
            let (mut distance, mut locked) = (0.0, false);
            while body.velocity.y > 0.1 && distance < 500.0 {
                let stepped = frame(&mut body, &flat(), &mut turning, [0.0; 4], 1.0 / 60.0);
                distance += body.velocity.y / 60.0;
                locked |= stepped.states[0] == WheelState::Locked;
            }
            (distance, locked)
        };
        let (threshold, locked) = stop(1250.0);
        assert!(!locked);
        let (skidding, locked) = stop(HARD);
        assert!(locked);
        // 16 m/s² of peak grip, and 0.8 of it sliding.
        assert!((28.0..33.0).contains(&threshold), "{threshold}");
        assert!(skidding > 1.1 * threshold, "{skidding} {threshold}");
    }

    #[test]
    fn sideways_motion_and_braking_stop_without_overshooting() {
        for fps in [30.0, 60.0] {
            let mut body = moving(0.3, 1.0);
            body.angular_velocity.z = 0.2;
            let mut turning = wheels(1.0);
            for wheel in &mut turning {
                wheel.brake = HARD;
            }
            let tyres = four(|_, _| {});
            for _ in 0..fps as u32 {
                frame(&mut body, &tyres, &mut turning, [0.0; 4], 1.0 / fps);
            }
            assert!(body.velocity.length() < 1e-3, "{:?}", body.velocity);
            assert!(body.angular_velocity.z.abs() < 1e-3);
        }
    }

    #[test]
    fn the_engines_braking_adds_to_the_brake() {
        // Slowing from 20 m/s for a second, the rear wheels also held back by the engine.
        let lost = |engine: f64| {
            let mut body = moving(0.0, 20.0);
            let mut turning = wheels(20.0);
            for wheel in &mut turning {
                wheel.brake = 330.0;
            }
            for _ in 0..30 {
                frame(&mut body, &flat(), &mut turning, rear(-engine), 1.0 / 30.0);
            }
            20.0 - body.velocity.y
        };
        let share = lost(165.0) / lost(0.0);
        assert!((share - 1.25).abs() < 0.02, "{share}");
    }

    #[test]
    fn the_brake_holds_the_car_against_the_engine_up_to_its_strength() {
        // From rest, the rear wheels driven against 330 N m of brake at every wheel.
        let speed = |engine: f64| {
            let mut body = level();
            let mut turning = wheels(0.0);
            for wheel in &mut turning {
                wheel.brake = 330.0;
            }
            for _ in 0..30 {
                frame(&mut body, &flat(), &mut turning, rear(engine), 1.0 / 30.0);
            }
            body.velocity.y
        };
        assert!(speed(200.0).abs() < 1e-3, "{}", speed(200.0));
        assert!(speed(-200.0).abs() < 1e-3, "{}", speed(-200.0));
        // Two rear wheels against four brakes, and the rear brakes among them.
        assert!(speed(860.0) > 0.5, "{}", speed(860.0));
    }

    #[test]
    fn stopped_across_a_slope_it_does_not_creep_and_along_one_it_rolls() {
        for fps in [30.0, 60.0, 144.0] {
            let dt = 1.0 / fps;
            let mut body = level();
            let mut turning = wheels(0.0);
            // Across the slope: 2 m/s² to the side for a minute, pedals and handbrake released.
            let mut drift = 0.0;
            for _ in 0..(60.0 * fps) as u32 {
                body.velocity.x += 2.0 * dt;
                frame(&mut body, &flat(), &mut turning, [0.0; 4], dt);
                drift += body.velocity.x * dt;
            }
            assert!(drift.abs() < 0.005, "{fps} fps: {drift} m");
            // Along it, nothing but a brake holds a wheel that is free to turn.
            for _ in 0..fps as u32 {
                body.velocity.y -= 2.0 * dt;
                frame(&mut body, &flat(), &mut turning, [0.0; 4], dt);
            }
            assert!(body.velocity.y < -1.8, "{fps} fps: {:?}", body.velocity);
        }
    }

    #[test]
    fn a_parked_car_holds_on_a_slope() {
        let mut body = level();
        let mut turning = wheels(0.0);
        turning[1].locked = true;
        turning[3].locked = true;
        // Sideways and along, 3 m/s² of slope each frame.
        for _ in 0..300 {
            body.velocity += Vec3::new(3.0, -3.0, 0.0) * (1.0 / 30.0);
            frame(&mut body, &flat(), &mut turning, [0.0; 4], 1.0 / 30.0);
        }
        assert!(body.velocity.length() < 0.01, "{:?}", body.velocity);
    }

    #[test]
    fn steering_left_turns_left() {
        let mut body = moving(0.0, 20.0);
        let (sin, cos) = 0.05_f64.sin_cos();
        let tyres = four(|i, tyre| {
            if i % 2 == 0 {
                tyre.forward = Vec3::new(-sin, cos, 0.0);
                tyre.left = Vec3::new(-cos, -sin, 0.0);
            }
        });
        frame(&mut body, &tyres, &mut wheels(20.0), [0.0; 4], 1.0 / 30.0);
        assert!(body.angular_velocity.z > 0.0 && body.velocity.x < 0.0);
    }

    #[test]
    fn nonsense_leaves_finite_results_or_the_body_alone() {
        let mut body = moving(5.0, 5.0);
        let tyres = four(|_, tyre| tyre.load = f64::INFINITY);
        let mut turning = wheels(5.0);
        let torques = &mut Steady([f64::NAN; 4]);
        step_tyres(&mut body, &tyres, &mut turning, torques, 0.03);
        assert!(body.velocity.is_finite() && turning.iter().all(|w| w.speed.is_finite()));
        let mut broken = moving(f64::NAN, 0.0);
        let none = &mut Steady::default();
        assert!(step_tyres(&mut broken, &flat(), &mut wheels(0.0), none, 0.03).is_none());
        for dt in [0.0, f64::NAN, 5.0] {
            assert!(step_tyres(&mut level(), &[None; 4], &mut wheels(0.0), none, dt).is_none());
        }
    }
}
