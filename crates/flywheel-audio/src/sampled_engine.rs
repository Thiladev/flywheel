//! An engine sound made from recordings, the way the game itself makes it.
//!
//! The recordings are four short sounds of one engine: an idle loop, a cruise loop, a recording
//! of the engine pulling hard, and a one-shot of it lifting off. None of them is at a known engine
//! speed, so they are not tied to an rpm. They are used the way the game uses them: each is
//! played faster or slower as the engine speed goes up and down (a small range, around its own
//! pitch), and the loudness of each follows the engine speed and the load, so that idle gives way
//! to cruising and cruising to pulling as the revs and the throttle go up.
//!
//! All the numbers that decide what is heard when are constants below, so that they can be
//! changed by ear.

use crate::{EngineState, EngineVoice, LoopPlayer, OneShot, Recording, SpecError};

/// The weights and the speed of the loops are worked out every this many samples.
const BLOCK: usize = 64;
/// How fast the revs and the load the sound follows catch up with the ones it is given, s.
const RPM_FOLLOW_TIME: f64 = 0.03;
const LOAD_FOLLOW_TIME: f64 = 0.06;
/// How fast the loudness of each loop and the overall level follow, s.
const GAIN_FOLLOW_TIME: f64 = 0.05;

// How fast each loop plays against its recording, as the revs go from idle (0) to the redline
// (1). The game does the same with its own factors: 0.85 to about 1.5 for idle, 0.68 to 1 for
// cruising, 0.925 to 1.4 for pulling.
const IDLE_RATE: (f64, f64) = (0.85, 1.5);
/// The revs (0 to 1) at which the idle loop reaches the fast end of its range.
const IDLE_TOP_REVS: f64 = 0.25;
const CRUISE_RATE: (f64, f64) = (0.68, 1.2);
const ACCEL_RATE: (f64, f64) = (0.9, 1.5);
/// The revs (0 to 1) where the pulling recording starts to be heard and where it is full.
const ACCEL_REVS: (f64, f64) = (0.2, 0.45);
/// The revs where the idle loop is at full and where it has gone.
const IDLE_REVS: (f64, f64) = (0.05, 0.3);
/// The revs where the cruise loop comes in, fully.
const CRUISE_REVS: (f64, f64) = (0.08, 0.28);
/// How much of the pulling loop is heard with the throttle shut, and how much of the cruise loop
/// with it wide open and of the idle loop.
const ACCEL_AT_NO_LOAD: f64 = 0.12;
const CRUISE_AT_FULL_LOAD: f64 = 0.15;
const IDLE_AT_FULL_LOAD: f64 = 0.4;

// Lifting off: the one-shot plays when the load falls from high to nearly nothing at speed.
const LIFT_FROM_LOAD: f64 = 0.6;
const LIFT_TO_LOAD: f64 = 0.15;
const LIFT_MIN_REVS: f64 = 0.3;
/// How long the memory of a high load lasts, s.
const LIFT_MEMORY: f64 = 0.4;
const LIFT_GAIN: f64 = 0.8;
const LIFT_RATE: (f64, f64) = (0.9, 1.3);

/// The rev limiter cuts the sound at this rate, Hz, and leaves this much of it.
const LIMITER_RATE: f64 = 14.0;
const LIMITER_LEFT: f64 = 0.12;

/// The four recordings of an engine and the revs they are played over.
#[derive(Clone, Debug)]
pub struct SamplerSpec {
    pub idle: Recording,
    pub cruise: Recording,
    pub accel: Recording,
    pub lift_off: Recording,
    pub idle_rpm: f64,
    pub redline_rpm: f64,
}

/// How loud each loop is, from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Weights {
    idle: f64,
    cruise: f64,
    accel: f64,
}

/// An engine sound from recordings. Like [`crate::EngineSound`], it is told what the engine is
/// doing and fills buffers.
#[derive(Clone, Debug)]
pub struct SampledEngine {
    sample_rate: f64,
    idle_rpm: f64,
    redline_rpm: f64,
    idle: LoopPlayer,
    cruise: LoopPlayer,
    accel: LoopPlayer,
    lift_off: OneShot,
    rpm: f64,
    load: f64,
    level: f64,
    weights: Weights,
    /// The highest load lately, falling away: what a lift-off is measured against.
    recent_load: f64,
    lift_playing: bool,
    limiter_phase: f64,
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// 0 below `from`, 1 above `to`, and smooth in between.
fn ramp(from: f64, to: f64, value: f64) -> f64 {
    let t = ((value - from) / (to - from)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The share of a change a filter with time constant `time` makes in `dt`.
fn follow(dt: f64, time: f64) -> f64 {
    1.0 - (-dt / time).exp()
}

impl SampledEngine {
    /// An engine sound played at `sample_rate` Hz.
    ///
    /// # Errors
    /// When the sample rate or the revs are out of range.
    pub fn new(sample_rate: f64, spec: SamplerSpec) -> Result<Self, SpecError> {
        if !(8000.0..=192_000.0).contains(&sample_rate) {
            return Err(SpecError("the sample rate must be between 8 and 192 kHz"));
        }
        if !(spec.idle_rpm > 0.0 && spec.redline_rpm > spec.idle_rpm) {
            return Err(SpecError("the redline must be above the idle"));
        }
        Ok(Self {
            sample_rate,
            idle_rpm: spec.idle_rpm,
            redline_rpm: spec.redline_rpm,
            idle: LoopPlayer::new(spec.idle),
            cruise: LoopPlayer::new(spec.cruise),
            accel: LoopPlayer::new(spec.accel),
            lift_off: OneShot {
                recording: spec.lift_off,
                position: None,
            },
            rpm: spec.idle_rpm,
            load: 0.0,
            level: 0.0,
            weights: Weights::default(),
            recent_load: 0.0,
            lift_playing: false,
            limiter_phase: 0.0,
        })
    }

    /// The sample rate it plays at, Hz.
    #[must_use]
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }

    /// How loud each loop should be, for revs 0 (idle) to 1 (redline) and a load of 0 to 1.
    fn target_weights(revs: f64, load: f64) -> Weights {
        let idle =
            (1.0 - ramp(IDLE_REVS.0, IDLE_REVS.1, revs)) * lerp(1.0, IDLE_AT_FULL_LOAD, load);
        let cruise =
            ramp(CRUISE_REVS.0, CRUISE_REVS.1, revs) * lerp(1.0, CRUISE_AT_FULL_LOAD, load);
        let accel = ramp(ACCEL_REVS.0, ACCEL_REVS.1, revs) * lerp(ACCEL_AT_NO_LOAD, 1.0, load);
        // Equal power: the mix is as loud when it is two loops as when it is one.
        let power = (idle * idle + cruise * cruise + accel * accel).sqrt();
        if power < 1e-6 {
            return Weights::default();
        }
        Weights {
            idle: idle / power,
            cruise: cruise / power,
            accel: accel / power,
        }
    }

    /// Fills `out` with the next samples of the sound for `state`.
    pub fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        let mut done = 0;
        while done < out.len() {
            let n = BLOCK.min(out.len() - done);
            self.block(state, &mut out[done..done + n]);
            done += n;
        }
    }

    fn block(&mut self, state: &EngineState, out: &mut [f32]) {
        let dt = out.len() as f64 / self.sample_rate;
        self.rpm += (state.rpm - self.rpm) * follow(dt, RPM_FOLLOW_TIME);
        let load = if state.load.is_finite() {
            state.load.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.load += (load - self.load) * follow(dt, LOAD_FOLLOW_TIME);
        let revs =
            ((self.rpm - self.idle_rpm) / (self.redline_rpm - self.idle_rpm)).clamp(0.0, 1.2);

        // Lifting off at speed plays the one-shot, once for each time the throttle is let go.
        self.recent_load = (self.recent_load - dt / LIFT_MEMORY).max(self.load);
        let lifted = self.recent_load > LIFT_FROM_LOAD && self.load < LIFT_TO_LOAD;
        if lifted && revs > LIFT_MIN_REVS && state.running && !self.lift_playing {
            self.lift_off.start();
            self.lift_playing = true;
        }
        if self.load > LIFT_TO_LOAD {
            self.lift_playing = false;
        }
        if lifted && !self.lift_playing {
            self.recent_load = self.load;
        }

        // The loops: each at its own speed, and as loud as the revs and the load say.
        let target = Self::target_weights(revs, self.load);
        let gain = follow(dt, GAIN_FOLLOW_TIME);
        let w = &mut self.weights;
        w.idle += (target.idle - w.idle) * gain;
        w.cruise += (target.cruise - w.cruise) * gain;
        w.accel += (target.accel - w.accel) * gain;
        let weights = *w;
        let level_target = if state.running {
            state.level.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let level_start = self.level;
        self.level += (level_target - self.level) * gain;
        let level_end = self.level;

        let to_output = |recording: &Recording| recording.sample_rate / self.sample_rate;
        let idle_step = lerp(IDLE_RATE.0, IDLE_RATE.1, (revs / IDLE_TOP_REVS).min(1.0))
            * to_output(&self.idle.recording);
        let cruise_step =
            lerp(CRUISE_RATE.0, CRUISE_RATE.1, revs.min(1.0)) * to_output(&self.cruise.recording);
        let accel_step = lerp(
            ACCEL_RATE.0,
            ACCEL_RATE.1,
            ((revs - ACCEL_REVS.0) / (1.0 - ACCEL_REVS.0)).clamp(0.0, 1.0),
        ) * to_output(&self.accel.recording);
        let lift_step =
            lerp(LIFT_RATE.0, LIFT_RATE.1, revs.min(1.0)) * to_output(&self.lift_off.recording);

        let count = out.len() as f64;
        for (i, slot) in out.iter_mut().enumerate() {
            let level = lerp(level_start, level_end, (i as f64 + 1.0) / count);
            let gate = if state.limiter {
                self.limiter_phase = (self.limiter_phase + LIMITER_RATE / self.sample_rate).fract();
                if self.limiter_phase < 0.5 {
                    1.0
                } else {
                    LIMITER_LEFT
                }
            } else {
                1.0
            };
            let mut sample = f64::from(self.idle.next(idle_step)) * weights.idle
                + f64::from(self.cruise.next(cruise_step)) * weights.cruise * gate
                + f64::from(self.accel.next(accel_step)) * weights.accel * gate;
            sample += f64::from(self.lift_off.next(lift_step)) * LIFT_GAIN;
            *slot = (sample * level).tanh() as f32;
        }
    }
}

impl EngineVoice for SampledEngine {
    fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        SampledEngine::render(self, state, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recording::tests::tone;

    const RATE: f64 = 44_100.0;

    fn spec() -> SamplerSpec {
        SamplerSpec {
            idle: tone(100.0, 1.0),
            cruise: tone(150.0, 1.0),
            accel: tone(200.0, 1.0),
            lift_off: tone(120.0, 0.5),
            idle_rpm: 800.0,
            redline_rpm: 6800.0,
        }
    }

    fn state(rpm: f64, load: f64) -> EngineState {
        EngineState {
            rpm,
            load,
            running: true,
            limiter: false,
            starter: false,
            gear: 0,
            speed: 0.0,
            level: 1.0,
        }
    }

    fn render(engine: &mut SampledEngine, state: &EngineState, seconds: f64) -> Vec<f32> {
        let mut out = vec![0.0; (seconds * RATE) as usize];
        engine.render(state, &mut out);
        out
    }

    /// The frequency of a tone from its zero crossings, Hz.
    fn frequency(samples: &[f32]) -> f64 {
        let crossings = samples
            .windows(2)
            .filter(|pair| pair[0] <= 0.0 && pair[1] > 0.0)
            .count();
        crossings as f64 / (samples.len() as f64 / RATE)
    }

    fn rms(samples: &[f32]) -> f64 {
        (samples.iter().map(|s| f64::from(*s).powi(2)).sum::<f64>() / samples.len() as f64).sqrt()
    }

    #[test]
    fn idle_is_the_idle_loop_and_pulling_is_the_pulling_loop() {
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(800.0, 0.0), 1.0);
        let idle = frequency(&render(&mut engine, &state(800.0, 0.0), 1.0));
        // The idle loop of 100 Hz, played at 0.85.
        assert!((idle - 85.0).abs() < 4.0, "{idle} Hz");
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(6800.0, 1.0), 1.0);
        let pulling = frequency(&render(&mut engine, &state(6800.0, 1.0), 1.0));
        // The pulling loop of 200 Hz, played at 1.5.
        assert!((pulling - 300.0).abs() < 12.0, "{pulling} Hz");
    }

    #[test]
    fn the_pitch_follows_the_revs() {
        let pitch_at = |rpm: f64| {
            let mut engine = SampledEngine::new(RATE, spec()).unwrap();
            render(&mut engine, &state(rpm, 1.0), 1.0);
            frequency(&render(&mut engine, &state(rpm, 1.0), 1.0))
        };
        let (low, mid, high) = (pitch_at(3000.0), pitch_at(4500.0), pitch_at(6800.0));
        assert!(low < mid && mid < high, "{low} {mid} {high}");
    }

    #[test]
    fn the_sound_is_steady_and_not_louder_in_a_crossfade() {
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(800.0, 0.0), 0.5);
        let mut levels = Vec::new();
        let mut rpm = 800.0;
        while rpm < 6800.0 {
            levels.push(rms(&render(&mut engine, &state(rpm, 0.7), 0.1)));
            rpm += 150.0;
        }
        let (lo, hi) = levels
            .iter()
            .fold((f64::MAX, 0.0f64), |(lo, hi), &l| (lo.min(l), hi.max(l)));
        assert!(lo > 0.3 * hi, "from {lo} to {hi}");
    }

    #[test]
    fn a_stalled_engine_is_silent() {
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(3000.0, 0.5), 0.5);
        let stalled = EngineState {
            running: false,
            ..state(3000.0, 0.5)
        };
        render(&mut engine, &stalled, 0.5);
        assert!(rms(&render(&mut engine, &stalled, 0.2)) < 1e-3);
    }

    #[test]
    fn lifting_off_at_speed_plays_the_lift_off_once() {
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(5000.0, 1.0), 1.0);
        engine.lift_off.position = None;
        render(&mut engine, &state(5000.0, 0.0), 0.3);
        assert!(engine.lift_playing);
        // Staying off the throttle does not play it again.
        render(&mut engine, &state(5000.0, 0.0), 1.0);
        assert!(engine.lift_off.position.is_none());
        render(&mut engine, &state(5000.0, 0.0), 0.5);
        assert!(engine.lift_off.position.is_none());
        // Lifting off at idle plays nothing.
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(800.0, 1.0), 0.5);
        render(&mut engine, &state(800.0, 0.0), 0.5);
        assert!(!engine.lift_playing);
    }

    #[test]
    fn the_rev_limiter_stutters_the_sound() {
        let mut engine = SampledEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(6800.0, 1.0), 0.5);
        let limited = EngineState {
            limiter: true,
            ..state(6800.0, 1.0)
        };
        let out = render(&mut engine, &limited, 1.0);
        let blocks: Vec<f64> = out.chunks(441).map(rms).collect();
        let (lo, hi) = blocks
            .iter()
            .fold((f64::MAX, 0.0f64), |(lo, hi), &l| (lo.min(l), hi.max(l)));
        assert!(lo < 0.5 * hi, "from {lo} to {hi}");
    }

    #[test]
    fn a_bad_configuration_is_refused() {
        assert!(SampledEngine::new(100.0, spec()).is_err());
        let mut bad = spec();
        bad.redline_rpm = bad.idle_rpm;
        assert!(SampledEngine::new(RATE, bad).is_err());
    }
}
