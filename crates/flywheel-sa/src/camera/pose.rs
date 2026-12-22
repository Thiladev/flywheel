use flywheel_camera::Nudge;

type Vector = [f32; 3];

fn dot(a: Vector, b: Vector) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `a * x + b * y`.
fn mix(a: Vector, x: f32, b: Vector, y: f32) -> Vector {
    core::array::from_fn(|i| a[i] * x + b[i] * y)
}

/// How far ahead the raised camera keeps looking at the same point, m: it tips down so that
/// what was there stays put, and the car drops lower on the screen.
const LOOK_AHEAD: f32 = 15.0;

/// `v` turned by `angle` radians about `axis` (of length 1).
fn turn(v: Vector, axis: Vector, angle: f32) -> Vector {
    let (sin, cos) = angle.sin_cos();
    let along = dot(axis, v) * (1.0 - cos);
    let across = [
        axis[1] * v[2] - axis[2] * v[1],
        axis[2] * v[0] - axis[0] * v[2],
        axis[0] * v[1] - axis[1] * v[0],
    ];
    core::array::from_fn(|i| v[i] * cos + across[i] * sin + axis[i] * along)
}

/// Where the camera is and which way it faces (z is up in the world).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub right: Vector,
    pub forward: Vector,
    pub up: Vector,
    pub position: Vector,
}

impl Pose {
    /// This placement swung by `angle` about `axis`, around the point `pivot`: whatever is at
    /// the pivot stays where it was on the screen.
    #[must_use]
    fn swung(self, pivot: Vector, axis: Vector, angle: f32) -> Self {
        let from_pivot = mix(self.position, 1.0, pivot, -1.0);
        Self {
            right: turn(self.right, axis, angle),
            forward: turn(self.forward, axis, angle),
            up: turn(self.up, axis, angle),
            position: mix(pivot, 1.0, turn(from_pivot, axis, angle), 1.0),
        }
    }

    /// This placement moved by `nudge`, for a car at `car` heading along `heading` (of length 1).
    #[must_use]
    pub fn nudged(self, car: Vector, heading: Vector, nudge: &Nudge) -> Self {
        // Left behind the car, whichever way the camera looks, and raised.
        let mut position = mix(self.position, 1.0, heading, -nudge.back as f32);
        position[2] += nudge.lift as f32;
        // Further off is away from the car, also for a view that looks back at it.
        let off = [position[0] - car[0], position[1] - car[1], 0.0];
        let length = off[0].hypot(off[1]).max(1e-3);
        position = mix(position, 1.0, off, nudge.away as f32 / length);

        // The nod is the body's: a view looking backwards tips the other way, one looking
        // sideways not at all.
        let flat = self.forward[0].hypot(self.forward[1]).max(1e-6);
        let ahead = [self.forward[0] / flat, self.forward[1] / flat, 0.0];
        let nod = nudge.nod as f32 * dot(ahead, heading).clamp(-1.0, 1.0);
        let pitch = nod + (nudge.lift as f32).atan2(LOOK_AHEAD);
        let (sin, cos) = pitch.sin_cos();
        let nodded = Self {
            right: self.right,
            forward: mix(self.forward, cos, self.up, -sin),
            up: mix(self.up, cos, self.forward, sin),
            position,
        };

        nodded
            .swung(car, nodded.right, nudge.tremor_pitch as f32)
            .swung(car, nodded.up, nudge.tremor_yaw as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Looking north, level.
    const LEVEL: Pose = Pose {
        right: [1.0, 0.0, 0.0],
        forward: [0.0, 1.0, 0.0],
        up: [0.0, 0.0, 1.0],
        position: [10.0, 20.0, 30.0],
    };
    const NORTH: Vector = [0.0, 1.0, 0.0];
    /// Ahead of the camera and below it.
    const CAR: Vector = [10.0, 26.0, 28.0];

    #[test]
    fn no_nudge_changes_nothing() {
        assert_eq!(LEVEL.nudged(CAR, NORTH, &Nudge::default()), LEVEL);
    }

    #[test]
    fn back_is_behind_the_car_even_when_looking_backwards() {
        let nudge = Nudge {
            back: 0.5,
            ..Nudge::default()
        };
        assert_eq!(
            LEVEL.nudged(CAR, NORTH, &nudge).position,
            [10.0, 19.5, 30.0]
        );
        let backwards = Pose {
            forward: [0.0, -1.0, 0.0],
            ..LEVEL
        };
        assert_eq!(
            backwards.nudged(CAR, NORTH, &nudge).position,
            [10.0, 19.5, 30.0]
        );
    }

    #[test]
    fn a_nod_tips_down_ahead_and_up_behind_and_keeps_the_axes_square() {
        let nudge = Nudge {
            nod: 0.1,
            tremor_yaw: 0.05,
            ..Nudge::default()
        };
        let pose = LEVEL.nudged(CAR, NORTH, &nudge);
        assert!(pose.forward[2] < -0.09, "{pose:?}");
        for (a, b) in [
            (pose.forward, pose.up),
            (pose.forward, pose.right),
            (pose.up, pose.right),
        ] {
            assert!(dot(a, b).abs() < 1e-6, "{pose:?}");
        }
        let backwards = Pose {
            forward: [0.0, -1.0, 0.0],
            ..LEVEL
        };
        assert!(backwards.nudged(CAR, NORTH, &nudge).forward[2] > 0.09);
    }

    #[test]
    fn a_raised_camera_looks_down_at_the_same_point_ahead() {
        let nudge = Nudge {
            lift: 1.2,
            ..Nudge::default()
        };
        for forward in [[0.0, 1.0, 0.0], [0.0, -1.0, 0.0]] {
            let level = Pose { forward, ..LEVEL };
            let raised = level.nudged(CAR, NORTH, &nudge);
            assert_eq!(raised.position[2], 31.2);
            // Down both ahead and behind, to what was 15 m away.
            let at = mix(raised.position, 1.0, raised.forward, 15.0);
            assert!((at[2] - 30.0).abs() < 0.1, "{at:?}");
        }
    }

    #[test]
    fn further_off_is_away_from_the_car_on_either_side_of_it() {
        let nudge = Nudge {
            away: 1.0,
            ..Nudge::default()
        };
        // Behind the car (which is at y = 26), and ahead of it looking back.
        assert_eq!(
            LEVEL.nudged(CAR, NORTH, &nudge).position,
            [10.0, 19.0, 30.0]
        );
        let ahead = Pose {
            position: [10.0, 32.0, 30.0],
            forward: [0.0, -1.0, 0.0],
            ..LEVEL
        };
        assert_eq!(
            ahead.nudged(CAR, NORTH, &nudge).position,
            [10.0, 33.0, 30.0]
        );
    }

    #[test]
    fn the_tremble_shakes_the_world_and_holds_the_car_still() {
        let nudge = Nudge {
            tremor_pitch: 0.02,
            tremor_yaw: -0.01,
            ..Nudge::default()
        };
        // Where the car is, as the camera sees it.
        let seen = |pose: Pose| {
            let to_car = mix(CAR, 1.0, pose.position, -1.0);
            [pose.right, pose.forward, pose.up].map(|axis| dot(to_car, axis))
        };
        let shaken = LEVEL.nudged(CAR, NORTH, &nudge);
        assert!((shaken.forward[2] - LEVEL.forward[2]).abs() > 0.015);
        for (a, b) in seen(shaken).into_iter().zip(seen(LEVEL)) {
            assert!((a - b).abs() < 1e-4, "{a} {b}");
        }
    }
}
