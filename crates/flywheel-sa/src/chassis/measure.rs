//! The measurements of the player's car: what the hooks see each frame, turned into a log line
//! every few frames.
//!
//! Signs in a line: steering, lateral acceleration and yaw are positive to the left, forward
//! acceleration forwards, pitch nose up, and roll with the right side down.

/// A line is written every this many frames.
const EVERY: u32 = 5;
/// The game's speeds are metres per 1/50 s, and its time step is in 1/50 s.
const PER_SECOND: f32 = 50.0;

/// The arguments the game gave `ProcessCarWheelPair` for one axle.
#[derive(Debug, Clone, Copy)]
pub struct WheelCall {
    /// After the stock steering limiter; below -100 for an axle that does not steer.
    pub steer: f32,
    pub traction: f32,
    pub acceleration: f32,
    pub brake: f32,
}

/// The player's car as `ProcessSuspension` finds it, and what the wheels were then asked.
#[derive(Debug, Clone, Copy, Default)]
pub struct Frame {
    pub time_step: f32,
    /// World axes, z up, game units.
    pub velocity: [f32; 3],
    pub turn_speed: [f32; 3],
    /// The car's axes in the world.
    pub right: [f32; 3],
    pub forward: [f32; 3],
    pub up: [f32; 3],
    /// `m_fSteerAngle` before the stock limiter, radians.
    pub steer: f32,
    /// Each wheel's compression from fully extended, metres.
    pub compression: [f32; 4],
    /// Each wheel's mean push this frame, N, when the physics ran the suspension.
    pub loads: Option<[f64; 4]>,
    pub front: Option<WheelCall>,
    pub rear: Option<WheelCall>,
}

/// Where the last line was written, to average the acceleration from.
#[derive(Debug, Clone, Copy)]
struct Mark {
    velocity: [f32; 3],
    seconds: f32,
    frames: u32,
}

/// Turns the frames of one car into log lines.
#[derive(Debug, Default)]
pub struct Recorder {
    car: usize,
    number: u32,
    open: Option<Frame>,
    mark: Option<Mark>,
}

impl Recorder {
    pub const fn new() -> Self {
        Self {
            car: 0,
            number: 0,
            open: None,
            mark: None,
        }
    }

    /// A new frame of `car`, numbered `number` by the game. `wheel_states` are the car's as the
    /// new frame starts, which is what the previous one ended with: that one is complete now,
    /// and gets a line if one is due.
    pub fn frame(
        &mut self,
        car: usize,
        number: u32,
        frame: Frame,
        wheel_states: [i32; 4],
    ) -> Option<String> {
        let follows = car == self.car && number.wrapping_sub(self.number) == 1;
        self.car = car;
        self.number = number;
        let last = self.open.replace(frame);
        if !follows {
            self.mark = None;
            return None;
        }
        self.close(last?, wheel_states)
    }

    /// The wheel pair call of the frame that is open.
    pub fn wheel_call(&mut self, car: usize, front: bool, call: WheelCall) {
        if car != self.car {
            return;
        }
        if let Some(open) = &mut self.open {
            if front {
                open.front = Some(call);
            } else {
                open.rear = Some(call);
            }
        }
    }

    /// The pushes of the physics' suspension in the frame that is open.
    pub fn loads(&mut self, car: usize, loads: [f64; 4]) {
        if car == self.car
            && let Some(open) = &mut self.open
        {
            open.loads = Some(loads);
        }
    }

    fn close(&mut self, frame: Frame, wheel_states: [i32; 4]) -> Option<String> {
        let Some(mark) = &mut self.mark else {
            self.mark = Some(Mark {
                velocity: frame.velocity,
                seconds: 0.0,
                frames: 0,
            });
            return None;
        };
        mark.seconds += frame.time_step / PER_SECOND;
        mark.frames += 1;
        if mark.frames < EVERY || mark.seconds <= 0.0 {
            return None;
        }
        let acceleration: [f32; 3] = std::array::from_fn(|i| {
            (frame.velocity[i] - mark.velocity[i]) * PER_SECOND / mark.seconds
        });
        *mark = Mark {
            velocity: frame.velocity,
            seconds: 0.0,
            frames: 0,
        };
        Some(line(&frame, acceleration, wheel_states))
    }
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Roll and pitch, radians.
fn attitude(frame: &Frame) -> (f32, f32) {
    let roll = (-frame.right[2]).atan2(frame.up[2]);
    let pitch = frame.forward[2].atan2(frame.forward[0].hypot(frame.forward[1]));
    (roll, pitch)
}

fn line(frame: &Frame, acceleration: [f32; 3], wheel_states: [i32; 4]) -> String {
    let (roll, pitch) = attitude(frame);
    let speed = dot(frame.velocity, frame.velocity).sqrt() * PER_SECOND;
    let limited = frame.front.filter(|call| call.steer > -100.0).map_or_else(
        || "-".to_owned(),
        |call| format!("{:.1}", call.steer.to_degrees()),
    );
    let [a, b, c, d] = frame.compression;
    let [s, t, u, v] = wheel_states;
    let loads = frame.loads.map_or_else(
        || "stock".to_owned(),
        |[a, b, c, d]| format!("{a:.0} {b:.0} {c:.0} {d:.0} N"),
    );
    let call = |call: Option<WheelCall>| {
        call.map_or_else(
            || "-".to_owned(),
            |c| {
                format!(
                    "t {:.4} a {:.5} b {:.5}",
                    c.traction, c.acceleration, c.brake
                )
            },
        )
    };
    // How far the car's way is from where it points: positive sliding to its left.
    let slide = (0.0 - dot(frame.velocity, frame.right)).atan2(dot(frame.velocity, frame.forward));
    format!(
        "chassis {:.1} km/h, slide {:.1} deg, steer {:.1}>{limited} deg, accel lat {:.1} fwd {:.1} m/s2, roll {:.1} pitch {:.1} deg, yaw {:.1} deg/s, x {a:.3} {b:.3} {c:.3} {d:.3} m, springs {loads}, wheels {s}{t}{u}{v}, front {}, rear {}",
        speed * 3.6,
        if speed > 1.0 { slide.to_degrees() } else { 0.0 },
        frame.steer.to_degrees(),
        -dot(acceleration, frame.right),
        dot(acceleration, frame.forward),
        roll.to_degrees(),
        pitch.to_degrees(),
        (dot(frame.turn_speed, frame.up) * PER_SECOND).to_degrees(),
        call(frame.front),
        call(frame.rear),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A level car heading along y, at 30 fps.
    fn level(speed: f32) -> Frame {
        Frame {
            time_step: 50.0 / 30.0,
            velocity: [0.0, speed / PER_SECOND, 0.0],
            right: [1.0, 0.0, 0.0],
            forward: [0.0, 1.0, 0.0],
            up: [0.0, 0.0, 1.0],
            ..Frame::default()
        }
    }

    #[test]
    fn a_line_every_five_frames_with_the_mean_acceleration() {
        let mut recorder = Recorder::new();
        let mut lines = Vec::new();
        // Braking at 6 m/s².
        for number in 0..20 {
            let frame = level(20.0 - 6.0 * number as f32 / 30.0);
            lines.extend(recorder.frame(1, number, frame, [0; 4]));
        }
        assert_eq!(lines.len(), 3, "{lines:?}");
        assert!(lines[0].starts_with("chassis "), "{}", lines[0]);
        assert!(
            lines.iter().all(|line| line.contains("fwd -6.0 m/s2")),
            "{lines:?}"
        );
    }

    #[test]
    fn a_new_car_or_a_gap_starts_again() {
        let mut recorder = Recorder::new();
        for number in 0..4 {
            assert_eq!(recorder.frame(1, number, level(10.0), [0; 4]), None);
        }
        // Another car, then a gap in the frames: neither writes a line out of the old ones.
        for (car, number) in [(2, 4), (2, 5), (2, 6), (2, 40), (2, 41), (2, 42)] {
            assert_eq!(recorder.frame(car, number, level(90.0), [0; 4]), None);
        }
    }

    #[test]
    fn a_line_carries_the_wheel_calls_and_states_of_its_frame() {
        let mut recorder = Recorder::new();
        let call = |steer, brake| WheelCall {
            steer,
            traction: 0.5,
            acceleration: 0.001,
            brake,
        };
        let mut line = None;
        for number in 0..8 {
            let mut frame = level(10.0);
            frame.steer = 0.2;
            frame.compression = [0.1, 0.11, 0.12, 0.13];
            line = line.or(recorder.frame(1, number, frame, [0, 1, 2, 3]));
            recorder.loads(1, [1.0, 2.0, 3.0, 4.0]);
            recorder.wheel_call(1, true, call(0.1, 0.02));
            recorder.wheel_call(1, false, call(-999.0, 0.03));
            // Another car's call is not ours.
            recorder.wheel_call(2, true, call(1.0, 9.0));
        }
        let line = line.unwrap();
        assert!(line.contains("slide 0.0 deg, steer 11.5>5.7 deg"), "{line}");
        assert!(line.contains("x 0.100 0.110 0.120 0.130 m"), "{line}");
        assert!(line.contains("springs 1 2 3 4 N"), "{line}");
        assert!(line.contains("wheels 0123"), "{line}");
        assert!(
            line.contains("front t 0.5000 a 0.00100 b 0.02000"),
            "{line}"
        );
        assert!(line.contains("rear t 0.5000 a 0.00100 b 0.03000"), "{line}");
    }

    #[test]
    fn roll_and_pitch_have_their_signs() {
        let angle = 0.1_f32;
        let (sin, cos) = angle.sin_cos();
        let mut frame = level(0.0);
        // Right side down.
        frame.right = [cos, 0.0, -sin];
        frame.up = [sin, 0.0, cos];
        let (roll, pitch) = attitude(&frame);
        assert!((roll - angle).abs() < 1e-6 && pitch.abs() < 1e-6);

        // Nose up.
        let mut frame = level(0.0);
        frame.forward = [0.0, cos, sin];
        frame.up = [0.0, -sin, cos];
        let (roll, pitch) = attitude(&frame);
        assert!((pitch - angle).abs() < 1e-6 && roll.abs() < 1e-6);
    }
}
