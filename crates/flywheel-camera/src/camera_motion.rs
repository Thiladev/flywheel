use flywheel_drivetrain::Gear;

use crate::{CameraTuning, Cues, Nudge, noise::jitter, spring::Spring};

/// The most acceleration that is believed, m/s2: a crash is far beyond what a neck follows.
const MOST_ACCELERATION: f64 = 15.0;
/// How quickly the felt acceleration follows the measured one, s. Smooths out bumps.
const FEEL_TIME: f64 = 0.07;
/// The body gets used to a steady push: how quickly, s, and the share of it that stays. The
/// rest is felt only while the acceleration changes.
const SETTLE_TIME: f64 = 1.2;
const HOLD: f64 = 0.4;
/// A frame longer than this is a pause or a load, not motion.
const LONGEST_FRAME: f64 = 0.25;
/// Metres of camera travel for each m/s2, and how far forward and back it may go.
const BACK_PER_ACCELERATION: f64 = 0.135;
const BACK_LIMITS: (f64, f64) = (-0.7, 0.9);
/// Radians of dip for each m/s2 of braking, and the most up and down.
const NOD_PER_ACCELERATION: f64 = 0.0028;
const NOD_LIMITS: (f64, f64) = (-0.025, 0.035);
/// A shift counts above this speed, m/s.
const SHIFT_SPEED: f64 = 2.0;
/// The view widens between these speeds, m/s, and the tremble grows between the others.
const WIDEN: (f64, f64) = (5.0, 50.0);
/// The speed, m/s, by which the camera is at its furthest, and how quickly it gets to the
/// distance of the speed, s: a crash must not snap it in.
const FURTHEST: f64 = 50.0;
const DISTANCE_TIME: f64 = 0.5;
const TREMBLE: (f64, f64) = (17.0, 55.0);
/// The extra widening under hard acceleration, as a share of the widening at full speed, and the
/// acceleration that gives all of it.
const PUNCH: (f64, f64) = (0.2, 6.0);
/// How quickly the field of view moves, s.
const WIDEN_TIME: f64 = 0.25;
/// How quickly the camera rises to its height, s, so that it does not jump on getting in.
const LIFT_TIME: f64 = 0.35;
/// How quickly the shake of a stall or a start dies out, s.
const JOLT_TIME: f64 = 0.18;
/// The tremble on the limiter, and at a stall, against that at full speed.
const LIMITER_TREMBLE: f64 = 0.6;
const JOLT_TREMBLE: f64 = 3.0;
/// The tremble at full speed and strength 1, radians: mostly up and down, as a road gives it.
const TREMOR_PITCH: f64 = 0.0028;
const TREMOR_YAW: f64 = 0.0009;

/// The camera's motion for one car. Feed it every frame.
#[derive(Clone, Debug)]
pub struct CameraMotion {
    last: Option<(f64, Cues)>,
    /// The measured acceleration without its bumps, m/s2.
    felt: f64,
    /// The acceleration the body has got used to, m/s2.
    usual: f64,
    back: Spring,
    nod: Spring,
    fov: f64,
    away: f64,
    lift: f64,
    jolt: f64,
    clock: f64,
    nudge: Nudge,
}

impl Default for CameraMotion {
    fn default() -> Self {
        Self {
            last: None,
            felt: 0.0,
            usual: 0.0,
            back: Spring::new(9.0, 0.55),
            nod: Spring::new(13.0, 0.45),
            fov: 0.0,
            away: 0.0,
            lift: 0.0,
            jolt: 0.0,
            clock: 0.0,
            nudge: Nudge::default(),
        }
    }
}

/// 0 below `from`, 1 above `to`, and a smooth climb between.
fn ramp(value: f64, (from, to): (f64, f64)) -> f64 {
    let t = ((value - from) / (to - from)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// 0 below `from`, 1 above `to`, climbing fastest at the start: town speeds should already be
/// felt.
fn rise(value: f64, (from, to): (f64, f64)) -> f64 {
    let t = ((value - from) / (to - from)).clamp(0.0, 1.0);
    t * (2.0 - t)
}

impl CameraMotion {
    /// Forgets everything: another car, another view, a cutscene.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Moves on by `dt` seconds. `speed` is the car's speed along its heading, m/s, negative in
    /// reverse. A `dt` of 0 (paused) holds the camera where it was.
    pub fn advance(&mut self, speed: f64, cues: Cues, dt: f64, tuning: &CameraTuning) -> Nudge {
        if dt > LONGEST_FRAME {
            self.reset();
        }
        if dt <= 0.0 || !speed.is_finite() {
            return self.nudge;
        }
        let (last_speed, last) = self.last.unwrap_or((speed, cues));
        self.last = Some((speed, cues));
        self.clock += dt;

        let measured = ((speed - last_speed) / dt).clamp(-MOST_ACCELERATION, MOST_ACCELERATION);
        self.felt += (measured - self.felt) * (1.0 - (-dt / FEEL_TIME).exp());
        self.usual += (self.felt - self.usual) * (1.0 - (-dt / SETTLE_TIME).exp());
        let push =
            (self.felt - (1.0 - HOLD) * self.usual).clamp(self.felt.min(0.0), self.felt.max(0.0));
        self.jolt *= (-dt / JOLT_TIME).exp();
        self.feel_events(last, cues, speed);

        let back = self.back.advance(
            (push * BACK_PER_ACCELERATION).clamp(BACK_LIMITS.0, BACK_LIMITS.1),
            dt,
        );
        let nod = self.nod.advance(
            (-push * NOD_PER_ACCELERATION).clamp(NOD_LIMITS.0, NOD_LIMITS.1),
            dt,
        );
        let widen = rise(speed.abs(), WIDEN) + PUNCH.0 * (self.felt / PUNCH.1).clamp(0.0, 1.0);
        self.fov += (widen - self.fov) * (1.0 - (-dt / WIDEN_TIME).exp());

        let away = (speed.abs() / FURTHEST).min(1.0) * tuning.distance;
        self.away += (away - self.away) * (1.0 - (-dt / DISTANCE_TIME).exp());
        self.lift += (tuning.height - self.lift) * (1.0 - (-dt / LIFT_TIME).exp());
        let limiter = if cues.limiter { LIMITER_TREMBLE } else { 0.0 };
        let tremble = ramp(speed.abs(), TREMBLE) + JOLT_TREMBLE * self.jolt + limiter;
        let tremble = tremble * tuning.shake;
        self.nudge = Nudge {
            back: back * tuning.motion,
            nod: nod * tuning.motion,
            tremor_pitch: TREMOR_PITCH * tremble * jitter(self.clock, 1),
            tremor_yaw: TREMOR_YAW * tremble * jitter(self.clock, 2),
            away: self.away,
            lift: self.lift,
            fov: self.fov * tuning.fov,
        };
        self.nudge
    }

    /// The knocks of the drivetrain: a shift, the engine stopping or starting.
    fn feel_events(&mut self, last: Cues, cues: Cues, speed: f64) {
        let shifted = matches!(
            (last.gear, cues.gear),
            (Gear::Forward(from), Gear::Forward(to)) if from != to
        );
        if shifted && speed.abs() > SHIFT_SPEED {
            // The push stops for a moment: the body goes forward.
            self.back.kick(-0.7);
            self.nod.kick(0.18);
        }
        if last.engine_running && !cues.engine_running {
            self.back.kick(-0.6);
            self.nod.kick(0.3);
            self.jolt = 1.0;
        } else if !last.engine_running && cues.engine_running {
            self.jolt = 0.8;
        }
    }
}

#[cfg(test)]
mod tests;
