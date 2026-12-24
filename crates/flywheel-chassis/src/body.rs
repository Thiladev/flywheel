//! The car's body: a mass with its own inertia about each of its axes.

use crate::Vec3;

/// The car's axes in the world, each of length 1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axes {
    pub right: Vec3,
    pub forward: Vec3,
    pub up: Vec3,
}

/// Moments of inertia about the car's axes, kg m².
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Inertia {
    /// About `right`.
    pub pitch: f64,
    /// About `forward`.
    pub roll: f64,
    /// About `up`.
    pub yaw: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    pub mass: f64,
    pub inertia: Inertia,
    pub axes: Axes,
    /// Of the centre of mass, m/s.
    pub velocity: Vec3,
    /// rad/s, about the world's axes.
    pub angular_velocity: Vec3,
}

impl Body {
    /// The velocity of the point of the body at `arm` from the centre of mass.
    #[must_use]
    pub fn velocity_at(&self, arm: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(arm)
    }

    /// An impulse, N s, at `arm` from the centre of mass.
    pub fn apply_impulse(&mut self, impulse: Vec3, arm: Vec3) {
        self.velocity += impulse * (1.0 / self.mass);
        self.angular_velocity += self.turn(arm.cross(impulse));
    }

    /// The change of angular velocity an angular impulse gives.
    #[must_use]
    pub fn turn(&self, angular_impulse: Vec3) -> Vec3 {
        let Axes { right, forward, up } = self.axes;
        right * (angular_impulse.dot(right) / self.inertia.pitch)
            + forward * (angular_impulse.dot(forward) / self.inertia.roll)
            + up * (angular_impulse.dot(up) / self.inertia.yaw)
    }

    /// The change of angular velocity from a force along the ground that changed the velocity by
    /// `delta_velocity`, for a simulation that applied the force itself but got pitch and roll
    /// wrong. The force acts below the centre of mass by the part of `arm` along the car's up
    /// axis. Yaw is kept from `delta_angular`, what that simulation did.
    #[must_use]
    pub fn ground_force_turn(&self, delta_velocity: Vec3, delta_angular: Vec3, arm: Vec3) -> Vec3 {
        let Axes { right, forward, up } = self.axes;
        let height = up * arm.dot(up);
        let impulse = height.cross(delta_velocity * self.mass);
        right * (impulse.dot(right) / self.inertia.pitch)
            + forward * (impulse.dot(forward) / self.inertia.roll)
            + up * delta_angular.dot(up)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A level car of 1000 kg heading along y.
    pub(crate) fn level() -> Body {
        Body {
            mass: 1000.0,
            inertia: Inertia {
                pitch: 2000.0,
                roll: 500.0,
                yaw: 2500.0,
            },
            axes: Axes {
                right: Vec3::new(1.0, 0.0, 0.0),
                forward: Vec3::new(0.0, 1.0, 0.0),
                up: Vec3::UP,
            },
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        }
    }

    #[test]
    fn an_impulse_moves_and_turns() {
        let mut body = level();
        // Upwards at the right side: up, and the right side rises.
        body.apply_impulse(Vec3::new(0.0, 0.0, 1000.0), Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(body.velocity, Vec3::new(0.0, 0.0, 1.0));
        assert_eq!(body.angular_velocity, Vec3::new(0.0, -2.0, 0.0));
        assert!(body.velocity_at(Vec3::new(1.0, 0.0, 0.0)).z > 1.0);
    }

    #[test]
    fn braking_pitches_the_nose_down_and_yaw_is_kept() {
        let body = level();
        // Slowed by 1 m/s at the ground, half a metre below the centre of mass.
        let turn = body.ground_force_turn(
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(9.0, 9.0, 0.3),
            Vec3::new(0.2, 1.3, -0.5),
        );
        // About `right`, negative is nose down.
        assert!((turn.x + 0.25).abs() < 1e-12, "{turn:?}");
        assert_eq!((turn.y, turn.z), (0.0, 0.3));
    }

    #[test]
    fn cornering_left_leans_right() {
        let turn = level().ground_force_turn(
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, -0.5),
        );
        // About `forward`, positive is right side down.
        assert!((turn.y - 1.0).abs() < 1e-12, "{turn:?}");
    }
}
