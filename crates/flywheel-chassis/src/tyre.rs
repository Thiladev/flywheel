//! Tyres: grip that grows with load but less than in proportion, a sideways force that builds
//! with the slip angle and falls off past its peak, and one grip shared between that and
//! driving or braking.

use crate::{Body, Vec3};

/// The longest sub-step, s.
const SUB_STEP: f64 = 0.001;
/// The slip angle of most sideways grip, rad.
pub const PEAK_SLIP: f64 = 8.0 * std::f64::consts::PI / 180.0;
/// How much the friction coefficient falls as the load rises, as a power of the load.
const LOAD_SENSITIVITY: f64 = 0.15;
/// The friction coefficient stays between these shares of the one at the static load.
const LOAD_RANGE: (f64, f64) = (0.7, 1.2);
/// Below this speed along the wheel, m/s, the slip angle is measured as if at it.
const SLOW: f64 = 1.0;
/// Past this many peak slips, and this sideways speed, m/s, the tyre is skidding.
const SKIDDING: (f64, f64) = (1.5, 1.0);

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
    /// The engine's force, N, forwards positive.
    pub drive: f64,
    /// The most the brake can hold back, N. Nothing is driven while it brakes.
    pub brake: f64,
    /// The wheel does not turn: the handbrake.
    pub locked: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum WheelState {
    #[default]
    Rolling,
    /// The engine asks for more than the tyre has.
    Spinning,
    /// Sliding sideways past the grip.
    Skidding,
    /// The brake asks for more than the tyre has, or the handbrake is on.
    Locked,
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

    /// The force on the car, and the wheel's state, when the contact moves at `velocity`
    /// against the surface. `holding` gives the force along a direction that would stop that
    /// motion within the sub-step: neither brake nor sideways grip gives more.
    fn force(&self, velocity: Vec3, holding: impl Fn(Vec3) -> f64) -> (Vec3, WheelState) {
        let peak = self.peak();
        let along = velocity.dot(self.forward);
        let aside = velocity.dot(self.left);
        let sliding = self.sliding.clamp(0.0, 1.0);

        if self.locked {
            let sliding_velocity = self.forward * along + self.left * aside;
            let Some(direction) = sliding_velocity.normalized() else {
                return (Vec3::ZERO, WheelState::Locked);
            };
            let force = (sliding * peak).min(holding(direction) * sliding_velocity.length());
            return (-direction * force, WheelState::Locked);
        }

        let mut state = WheelState::Rolling;
        let length = if self.brake > 0.0 {
            if self.brake > peak {
                state = WheelState::Locked;
            }
            let stop = holding(self.forward) * along.abs();
            -along.signum() * self.brake.min(peak).min(stop)
        } else if self.drive.abs() > peak {
            state = WheelState::Spinning;
            self.drive.signum() * sliding * peak
        } else {
            self.drive
        };
        let length = if length.is_finite() { length } else { 0.0 };

        let slip = aside.abs().atan2(along.abs().max(SLOW)).tan() / PEAK_SLIP.tan();
        let side = (curve(slip, sliding) * peak).min(holding(self.left) * aside.abs());
        if state == WheelState::Rolling && slip > SKIDDING.0 && aside.abs() > SKIDDING.1 {
            state = WheelState::Skidding;
        }
        // Asked for more than it has, the tyre gives both ways in proportion. A throttle and a
        // brake that are keys ask for everything at once, and this keeps grip to steer with.
        let asked = length.hypot(side);
        let share = if asked > peak { peak / asked } else { 1.0 };
        let force = self.forward * length - self.left * (aside.signum() * side);
        (force * share, state)
    }
}

/// Carry `body` over `dt` seconds under its tyres' forces, holding their loads and the way the
/// wheels point. Returns each wheel's state, or `None`, leaving the body as it was, if the
/// result would not be finite.
pub fn step_tyres(body: &mut Body, tyres: &[Option<Tyre>; 4], dt: f64) -> Option<[WheelState; 4]> {
    if !(dt > 0.0 && dt < 1.0) {
        return None;
    }
    // At most a thousand, by the line above.
    let steps = (dt / SUB_STEP).ceil();
    let h = dt / steps;
    let mut result = *body;
    let mut states = [WheelState::Rolling; 4];
    let grounded = tyres.iter().flatten().count().max(1) as f64;

    for _ in 0..steps as u32 {
        let forces: [Option<(Vec3, WheelState)>; 4] = std::array::from_fn(|i| {
            let tyre = tyres[i]?;
            let velocity = result.velocity_at(tyre.arm) - tyre.ground_velocity;
            // Each wheel on the ground stops its share of the motion.
            let holding = |direction: Vec3| {
                let turning = tyre.arm.cross(direction);
                let give = 1.0 / result.mass + turning.dot(result.turn(turning));
                1.0 / (give * h * grounded)
            };
            Some(tyre.force(velocity, holding))
        });
        for i in 0..4 {
            if let (Some(tyre), Some((force, state))) = (tyres[i], forces[i]) {
                result.apply_impulse(force * h, tyre.arm);
                states[i] = state;
            }
        }
    }

    let finite = result.velocity.is_finite() && result.angular_velocity.is_finite();
    finite.then(|| {
        *body = result;
        states
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::tests::level;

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
            drive: 0.0,
            brake: 0.0,
            locked: false,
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

    fn moving(x: f64, y: f64) -> Body {
        let mut body = level();
        body.velocity = Vec3::new(x, y, 0.0);
        body
    }

    const FREE: fn(Vec3) -> f64 = |_| f64::INFINITY;

    /// A frame with roll and pitch held still, which the springs would see to.
    fn frame(body: &mut Body, tyres: &[Option<Tyre>; 4], dt: f64) {
        step_tyres(body, tyres, dt).unwrap();
        body.angular_velocity.x = 0.0;
        body.angular_velocity.y = 0.0;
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
        for (drive, brake, locked) in [
            (0.0, 0.0, false),
            (9e4, 0.0, false),
            (-2000.0, 0.0, false),
            (0.0, 9e4, false),
            (0.0, 0.0, true),
        ] {
            for (x, y) in [(3.0, 20.0), (-8.0, 1.0), (0.5, -15.0), (10.0, 0.0)] {
                let tyre = Tyre {
                    drive,
                    brake,
                    locked,
                    ..tyre(0.0, 0.0)
                };
                let (force, _) = tyre.force(Vec3::new(x, y, 0.0), FREE);
                assert!(force.length() <= tyre.peak() + 1e-9, "{force:?}");
                assert!(force.x * x <= 0.0, "sideways {force:?} at {x}, {y}");
                if brake > 0.0 || locked {
                    assert!(force.y * y <= 1e-9, "along {force:?} at {x}, {y}");
                }
            }
        }
    }

    #[test]
    fn full_throttle_and_full_brake_leave_some_grip_to_steer_with() {
        for (drive, brake, state) in [
            (9e4, 0.0, WheelState::Spinning),
            (0.0, 9e4, WheelState::Locked),
        ] {
            let tyre = Tyre {
                drive,
                brake,
                ..tyre(0.0, 0.0)
            };
            let (force, now) = tyre.force(Vec3::new(3.0, 20.0, 0.0), FREE);
            assert_eq!(now, state);
            assert!(force.x < -0.35 * tyre.peak(), "{force:?}");
        }
    }

    #[test]
    fn the_states_follow_the_slip() {
        let state = |x| tyre(0.0, 0.0).force(Vec3::new(x, 20.0, 0.0), FREE).1;
        assert_eq!(state(1.0), WheelState::Rolling);
        assert_eq!(state(10.0), WheelState::Skidding);
    }

    #[test]
    fn sideways_motion_and_braking_stop_without_overshooting() {
        for (dt, frames) in [(1.0 / 30.0, 30), (1.0 / 60.0, 60)] {
            let mut body = moving(0.3, 1.0);
            body.angular_velocity.z = 0.2;
            let tyres = four(|_, tyre| tyre.brake = 9e4);
            for _ in 0..frames {
                frame(&mut body, &tyres, dt);
            }
            assert!(body.velocity.length() < 1e-3, "{:?}", body.velocity);
            assert!(body.angular_velocity.z.abs() < 1e-3);
        }
    }

    #[test]
    fn a_parked_car_holds_on_a_slope() {
        let mut body = level();
        // At the centre of mass's height, so that nothing rolls: there are no springs here.
        let tyres = four(|i, tyre| {
            tyre.locked = i % 2 == 1;
            tyre.arm.z = 0.0;
        });
        // Sideways and along, 3 m/s² of slope each frame.
        for _ in 0..300 {
            body.velocity += Vec3::new(3.0, -3.0, 0.0) * (1.0 / 30.0);
            frame(&mut body, &tyres, 1.0 / 30.0);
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
        step_tyres(&mut body, &tyres, 1.0 / 30.0).unwrap();
        assert!(body.angular_velocity.z > 0.0 && body.velocity.x < 0.0);
    }

    #[test]
    fn nonsense_leaves_finite_results_or_the_body_alone() {
        let mut body = moving(5.0, 5.0);
        let tyres = four(|_, tyre| {
            tyre.load = f64::INFINITY;
            tyre.drive = f64::NAN;
        });
        step_tyres(&mut body, &tyres, 0.03);
        assert!(body.velocity.is_finite());
        let mut broken = moving(f64::NAN, 0.0);
        assert!(step_tyres(&mut broken, &four(|_, _| {}), 0.03).is_none());
        for dt in [0.0, f64::NAN, 5.0] {
            assert!(step_tyres(&mut level(), &[None; 4], dt).is_none());
        }
    }
}
