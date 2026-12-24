//! The four corners acting on the body for one frame, in small steps.

use crate::{Body, Damper, Spring, Vec3};

/// The longest sub-step, s.
const SUB_STEP: f64 = 0.001;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Corner {
    pub spring: Spring,
    pub damper: Damper,
}

/// A wheel touching something.
#[derive(Debug, Clone, Copy)]
pub struct Contact {
    /// From the centre of mass to where the wheel touches.
    pub arm: Vec3,
    /// Of length 1, out of the surface, towards the car.
    pub normal: Vec3,
    /// How the surface itself moves there, m/s.
    pub ground_velocity: Vec3,
    /// From full extension, m.
    pub compression: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Suspension {
    pub corners: [Corner; 4],
    /// Each axle's extra roll stiffness, as a share of its springs' own.
    pub anti_roll: f64,
}

/// Which wheels share an axle: left, right.
const AXLES: [(usize, usize); 2] = [(0, 2), (1, 3)];

impl Suspension {
    /// Carry `body` over `dt` seconds under gravity and its springs, holding the arms and
    /// normals of the contacts as they are. Returns each wheel's mean push, N, or `None`, leaving
    /// the body as it was, if the result would not be finite.
    pub fn step(
        &self,
        body: &mut Body,
        contacts: &[Option<Contact>; 4],
        gravity: f64,
        dt: f64,
    ) -> Option<[f64; 4]> {
        if !(dt > 0.0 && dt < 1.0) {
            return None;
        }
        // At most a thousand, by the line above.
        let steps = (dt / SUB_STEP).ceil();
        let h = dt / steps;
        let mut result = *body;
        let mut compression = contacts.map(|contact| contact.map_or(0.0, |c| c.compression));
        let mut pushed = [0.0; 4];

        for _ in 0..steps as u32 {
            let closing: [f64; 4] = std::array::from_fn(|i| {
                contacts[i].map_or(0.0, |contact| {
                    (contact.ground_velocity - result.velocity_at(contact.arm)).dot(contact.normal)
                })
            });
            let mut force: [f64; 4] = std::array::from_fn(|i| {
                if contacts[i].is_none() || compression[i] <= 0.0 {
                    return 0.0;
                }
                let corner = &self.corners[i];
                corner.spring.force(compression[i]) + corner.damper.force(closing[i])
            });
            for (left, right) in AXLES {
                let rate =
                    (self.corners[left].spring.rate() + self.corners[right].spring.rate()) / 2.0;
                let bar = self.anti_roll * rate * (compression[left] - compression[right]);
                if contacts[left].is_some() {
                    force[left] += bar;
                }
                if contacts[right].is_some() {
                    force[right] -= bar;
                }
            }
            result.velocity.z -= gravity * h;
            for i in 0..4 {
                let Some(contact) = contacts[i] else {
                    continue;
                };
                // A wheel can only push.
                let push = force[i].max(0.0);
                pushed[i] += push * h;
                result.apply_impulse(contact.normal * (push * h), contact.arm);
                compression[i] += closing[i] * h;
            }
        }

        let finite = result.velocity.is_finite() && result.angular_velocity.is_finite();
        finite.then(|| {
            *body = result;
            pushed.map(|impulse| impulse / dt)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::tests::level;

    fn suspension(anti_roll: f64) -> Suspension {
        let spring = Spring::new(5000.0, 0.1, 0.5, 1.3, 20.0);
        let corner = Corner {
            spring,
            damper: Damper::new(&spring, 20.0, 0.25, 0.4),
        };
        Suspension {
            corners: [corner; 4],
            anti_roll,
        }
    }

    fn contacts(compression: [f64; 4]) -> [Option<Contact>; 4] {
        let at = [(-0.75, 1.35), (-0.75, -1.35), (0.75, 1.35), (0.75, -1.35)];
        std::array::from_fn(|i| {
            Some(Contact {
                arm: Vec3::new(at[i].0, at[i].1, -0.5),
                normal: Vec3::UP,
                ground_velocity: Vec3::ZERO,
                compression: compression[i],
            })
        })
    }

    #[test]
    fn at_rest_the_springs_cancel_gravity() {
        let mut body = level();
        let loads = suspension(0.0)
            .step(&mut body, &contacts([0.1; 4]), 20.0, 1.0 / 30.0)
            .unwrap();
        assert!(body.velocity.length() < 1e-9 && body.angular_velocity.length() < 1e-9);
        assert!(loads.iter().all(|load| (load - 5000.0).abs() < 1e-6));
    }

    #[test]
    fn with_no_wheel_on_the_ground_it_only_falls() {
        let mut body = level();
        let loads = suspension(1.0)
            .step(&mut body, &[None; 4], 20.0, 0.05)
            .unwrap();
        assert!((body.velocity.z + 1.0).abs() < 1e-9);
        assert_eq!(loads, [0.0; 4]);
    }

    #[test]
    fn left_and_right_are_mirror_images() {
        for anti_roll in [0.0, 1.0] {
            let mut leaning_right = level();
            let mut leaning_left = level();
            let suspension = suspension(anti_roll);
            let a = suspension
                .step(
                    &mut leaning_right,
                    &contacts([0.08, 0.09, 0.12, 0.13]),
                    20.0,
                    0.03,
                )
                .unwrap();
            let b = suspension
                .step(
                    &mut leaning_left,
                    &contacts([0.12, 0.13, 0.08, 0.09]),
                    20.0,
                    0.03,
                )
                .unwrap();
            for (left, right) in [(0, 2), (1, 3)] {
                assert!((a[left] - b[right]).abs() < 1e-6, "{a:?} {b:?}");
            }
            let (right, left) = (
                leaning_right.angular_velocity,
                leaning_left.angular_velocity,
            );
            assert!((right.y + left.y).abs() < 1e-9 && (right.x - left.x).abs() < 1e-9);
            // The more compressed side is pushed up.
            assert!(right.y < 0.0);
        }
    }

    #[test]
    fn an_anti_roll_bar_resists_roll_more() {
        let roll = |anti_roll| {
            let mut body = level();
            suspension(anti_roll)
                .step(&mut body, &contacts([0.08, 0.08, 0.12, 0.12]), 20.0, 0.01)
                .unwrap();
            body.angular_velocity.y.abs()
        };
        assert!(roll(1.0) > 1.5 * roll(0.0));
    }

    #[test]
    fn nonsense_leaves_finite_results_or_the_body_alone() {
        let suspension = suspension(0.5);
        let mut body = level();
        for compression in [f64::NAN, 1e300, -1e300, f64::INFINITY] {
            let mut moving = level();
            moving.velocity = Vec3::new(1e30, -1e30, 1e30);
            for body in [&mut body, &mut moving] {
                suspension.step(body, &contacts([compression; 4]), 20.0, 0.05);
                assert!(body.velocity.is_finite() && body.angular_velocity.is_finite());
            }
        }
        let mut broken = level();
        broken.velocity.x = f64::NAN;
        assert!(
            suspension
                .step(&mut broken, &contacts([0.1; 4]), 20.0, 0.03)
                .is_none()
        );
        assert!(broken.velocity.x.is_nan() && broken.velocity.z == 0.0);
        for dt in [0.0, -1.0, f64::NAN, 1e9] {
            assert!(
                suspension
                    .step(&mut level(), &[None; 4], 20.0, dt)
                    .is_none()
            );
        }
    }
}
