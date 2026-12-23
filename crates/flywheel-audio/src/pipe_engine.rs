//! An engine sound made by simulating the sound in the engine's pipes.
//!
//! Each cylinder is a source of pressure that goes up when its fuel burns, and it breathes through
//! an exhaust pipe and an intake pipe whose ends are valves that open and close with the crank.
//! The pressure waves travel down the pipes, are reflected at their ends, and meet in a collector,
//! a straight exhaust pipe and a muffler. The pipes have fixed lengths, so their resonances stay
//! where they are while the firing frequency follows the revs, and the reflections make the sound
//! rich and a little irregular, as an exhaust note is, which a sum of exact harmonics is not.
//!
//! The structure is that of the paper "Physically informed car engine sound synthesis for
//! virtual and augmented environments" (Baldan, Delle Monache, Rocchesso and others), as
//! `DasEtwas/enginesound` (MIT licence) implements it, and the numbers of the pipes are that
//! program's default engine's.

use flywheel_drivetrain::EngineLayout;

use crate::{
    EngineSoundSpec, EngineState, EngineVoice, Noise, OnePole, PipeTuning, SpecError, WaveGuide,
    pipe_cylinder::{PipeCylinder, intake_valve},
};

/// How loud each of the three parts is in the mix.
const INTAKE_VOLUME: f32 = 0.324_935_97;
const VIBRATION_VOLUME: f32 = 0.036_345_694;
const EXHAUST_VOLUME: f32 = 0.638_718_37;
/// The master level, so that the sound is about as loud as the synthesizer's.
const MASTER: f32 = 0.9;
/// The revs at which the pipes are as long as the model's: an engine that revs lower is a bigger
/// one with longer pipes, which sounds deeper, and the other way round.
const ORDINARY_REDLINE: f64 = 6500.0;
const PIPE_LENGTHS: (f64, f64) = (0.65, 1.7);
const INTAKE_NOISE: f32 = 0.181_124_72;
/// Filters, Hz.
const INTAKE_NOISE_CUTOFF: f64 = 10_937.0;
const VIBRATION_CUTOFF: f64 = 92.0;
const FLUCTUATION_CUTOFF: f64 = 57.0;
/// What the crank's speed wanders by, as a share of a turn.
const CRANK_FLUCTUATION: f32 = 0.331_309_14;
/// Valve timing, in turns of the cycle.
const INTAKE_VALVE_SHIFT: f32 = -0.042_887_926;
const EXHAUST_VALVE_SHIFT: f32 = -0.003_512_829_5;
/// The straight exhaust pipe and the muffler's elements, in seconds of sound.
const STRAIGHT_PIPE: (f32, f32, f32) = (0.006_125, 0.061_727_524, 0.001_650_214_2);
const MUFFLER: [f32; 4] = [0.000_145_833_33, 0.000_187_5, 0.000_208_333_34, 0.000_25];
const MUFFLER_REFLECTION: f32 = -0.142_081_26;
/// The sound is made at the audio rate, and the hum below this is taken out, Hz.
const DC_CUTOFF: f64 = 0.5;

/// How fast the revs, the throttle and the level follow what they are given, s.
const RPM_FOLLOW_TIME: f64 = 0.03;
const LOAD_FOLLOW_TIME: f64 = 0.05;
const LEVEL_FOLLOW_TIME: f64 = 0.04;
/// With the throttle shut, the fuel burns as if the throttle were this open.
const IDLE_FUEL: f32 = 0.3;
/// The rev limiter cuts the fuel at this rate, Hz, and leaves this much of it.
const LIMITER_RATE: f64 = 14.0;
const LIMITER_FUEL_LEFT: f32 = 0.05;
/// A cranking or stalled engine is this much as loud.
const STALLED_LEVEL: f64 = 0.3;

fn follow(sample_rate: f64, time: f64) -> f64 {
    1.0 - (-1.0 / (time * sample_rate)).exp()
}

/// The pipe model engine sound.
#[derive(Clone, Debug)]
pub struct PipeEngine {
    sample_rate: f64,
    tuning: PipeTuning,
    cylinders: Vec<PipeCylinder>,
    straight_pipe: WaveGuide,
    muffler: Vec<WaveGuide>,
    intake_noise: Noise,
    intake_noise_filter: OnePole,
    vibration_filter: OnePole,
    crank_noise: Noise,
    crank_noise_filter: OnePole,
    dc_filter: OnePole,
    exhaust_collector: f32,
    /// The crank, in turns of the 4-stroke cycle (two turns of the crankshaft).
    crank: f64,
    rpm: f64,
    load: f64,
    level: f64,
    running: f64,
    limiter_phase: f64,
}

impl PipeEngine {
    /// An engine sound played at `sample_rate` Hz, with the default roughness.
    ///
    /// # Errors
    /// When the sample rate or the engine is out of range.
    pub fn new(
        sample_rate: f64,
        spec: EngineSoundSpec,
        layout: &dyn EngineLayout,
    ) -> Result<Self, SpecError> {
        Self::with_tuning(sample_rate, spec, layout, PipeTuning::default())
    }

    /// The same, with the roughness `tuning` says.
    ///
    /// # Errors
    /// When the sample rate or the engine is out of range.
    pub fn with_tuning(
        sample_rate: f64,
        spec: EngineSoundSpec,
        layout: &dyn EngineLayout,
        tuning: PipeTuning,
    ) -> Result<Self, SpecError> {
        if !(8000.0..=192_000.0).contains(&sample_rate) {
            return Err(SpecError("the sample rate must be between 8 and 192 kHz"));
        }
        if !(1..=12).contains(&spec.cylinders) {
            return Err(SpecError("an engine has 1 to 12 cylinders"));
        }
        if !(spec.idle_rpm > 0.0 && spec.redline_rpm > spec.idle_rpm) {
            return Err(SpecError("the redline must be above the idle speed"));
        }
        let size = (ORDINARY_REDLINE / spec.redline_rpm)
            .sqrt()
            .clamp(PIPE_LENGTHS.0, PIPE_LENGTHS.1) as f32;
        let length = size * layout.pipe_length();
        let samples = |seconds: f32| (f64::from(seconds) * sample_rate) as usize;
        Ok(Self {
            sample_rate,
            tuning,
            cylinders: layout
                .firings(spec.cylinders)
                .into_iter()
                .enumerate()
                .map(|(n, firing)| {
                    PipeCylinder::new(n, firing, tuning.unevenness, length, sample_rate)
                })
                .collect(),
            straight_pipe: WaveGuide::new(
                samples(STRAIGHT_PIPE.0 * length),
                STRAIGHT_PIPE.1,
                STRAIGHT_PIPE.2,
            ),
            muffler: MUFFLER
                .iter()
                .map(|&seconds| WaveGuide::new(samples(seconds), 0.0, MUFFLER_REFLECTION))
                .collect(),
            intake_noise: Noise::new(0x9E37_79B9_7F4A_7C15),
            intake_noise_filter: OnePole::new(sample_rate, INTAKE_NOISE_CUTOFF),
            vibration_filter: OnePole::new(sample_rate, VIBRATION_CUTOFF),
            crank_noise: Noise::new(0xD1B5_4A32_D192_ED03),
            crank_noise_filter: OnePole::new(sample_rate, FLUCTUATION_CUTOFF),
            dc_filter: OnePole::new(sample_rate, DC_CUTOFF),
            exhaust_collector: 0.0,
            crank: 0.0,
            rpm: spec.idle_rpm,
            load: 0.0,
            level: 0.0,
            running: 0.0,
            limiter_phase: 0.0,
        })
    }

    /// One sample of the engine, with `fuel` the share of it that burns, 0 to 1.
    fn sample(&mut self, fuel: f32) -> f32 {
        let intake_noise = self.intake_noise_filter.next(self.intake_noise.next())
            * INTAKE_NOISE
            * self.tuning.intake_hiss
            * fuel.max(0.2);
        let count = self.cylinders.len() as f32;
        let last_exhaust_collector = self.exhaust_collector / count;
        self.exhaust_collector = 0.0;
        let mut intake_collector = 0.0;
        let mut vibration = 0.0;

        let wander = self.crank_noise_filter.next(self.crank_noise.next());
        let crank = self.crank as f32 + CRANK_FLUCTUATION * self.tuning.crank_wander * wander;
        for cylinder in &mut self.cylinders {
            let out = cylinder.pop(
                crank,
                last_exhaust_collector,
                INTAKE_VALVE_SHIFT,
                EXHAUST_VALVE_SHIFT,
                fuel,
            );
            intake_collector += out.intake;
            self.exhaust_collector += out.exhaust;
            vibration += out.vibration;
        }

        let straight = self.straight_pipe.pop();
        let mut muffler_first = 0.0;
        let mut muffler_second = 0.0;
        for element in &mut self.muffler {
            let popped = element.pop();
            muffler_first += popped.first;
            muffler_second += popped.second;
        }

        for cylinder in &mut self.cylinders {
            let valve = intake_valve((self.crank as f32 + cylinder.crank_offset).rem_euclid(1.0));
            cylinder.push(intake_collector / count + intake_noise * valve);
        }
        self.straight_pipe
            .push(self.exhaust_collector, muffler_first);
        self.exhaust_collector += straight.first;
        let elements = self.muffler.len() as f32;
        for element in &mut self.muffler {
            element.push(straight.second / elements, 0.0);
        }

        let vibration = self.vibration_filter.next(vibration);
        intake_collector * INTAKE_VOLUME
            + vibration * VIBRATION_VOLUME
            + muffler_second * EXHAUST_VOLUME
    }
}

impl EngineVoice for PipeEngine {
    fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        let rpm_follow = follow(self.sample_rate, RPM_FOLLOW_TIME);
        let load_follow = follow(self.sample_rate, LOAD_FOLLOW_TIME);
        let level_follow = follow(self.sample_rate, LEVEL_FOLLOW_TIME);
        let rpm_target = if state.rpm.is_finite() {
            state.rpm.clamp(0.0, 20_000.0)
        } else {
            0.0
        };
        let load_target = if state.load.is_finite() {
            state.load.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let running_target = if state.running { 1.0 } else { 0.0 };
        let level_target = state.level.clamp(0.0, 1.0);
        for slot in out {
            self.rpm += (rpm_target - self.rpm) * rpm_follow;
            self.load += (load_target - self.load) * load_follow;
            self.running += (running_target - self.running) * level_follow;
            self.level += (level_target - self.level) * level_follow;
            // A turn of the cycle is two turns of the crankshaft.
            self.crank = (self.crank + self.rpm / (120.0 * self.sample_rate)).fract();

            let mut fuel = (IDLE_FUEL + (1.0 - IDLE_FUEL) * self.load as f32) * self.running as f32;
            if state.limiter {
                self.limiter_phase = (self.limiter_phase + LIMITER_RATE / self.sample_rate).fract();
                if self.limiter_phase >= 0.5 {
                    fuel *= LIMITER_FUEL_LEFT;
                }
            }
            let mixed = self.sample(fuel) * MASTER;
            let clean = mixed - self.dc_filter.next(mixed);
            let loudness = self.level * (STALLED_LEVEL + (1.0 - STALLED_LEVEL) * self.running);
            *slot = (f64::from(clean) * loudness).tanh() as f32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use flywheel_drivetrain::{FlatLayout, FlatPlaneVLayout, InlineLayout, VLayout};

    const RATE: f64 = 44_100.0;

    fn spec(cylinders: u32) -> EngineSoundSpec {
        EngineSoundSpec {
            cylinders,
            idle_rpm: 800.0,
            redline_rpm: 6500.0,
        }
    }

    fn engine(cylinders: u32) -> PipeEngine {
        PipeEngine::new(RATE, spec(cylinders), &InlineLayout).unwrap()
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

    fn render(engine: &mut PipeEngine, state: &EngineState, seconds: f64) -> Vec<f32> {
        let mut out = vec![0.0; (seconds * RATE) as usize];
        engine.render(state, &mut out);
        out
    }

    fn rms(samples: &[f32]) -> f64 {
        (samples.iter().map(|s| f64::from(*s).powi(2)).sum::<f64>() / samples.len() as f64).sqrt()
    }

    /// The strength of the sound at `hz`.
    fn strength(samples: &[f32], hz: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (n, &sample) in samples.iter().enumerate() {
            let phase = core::f64::consts::TAU * hz * n as f64 / RATE;
            re += f64::from(sample) * phase.cos();
            im += f64::from(sample) * phase.sin();
        }
        (re * re + im * im).sqrt() / samples.len() as f64
    }

    #[test]
    fn it_is_audible_and_stays_in_range() {
        let mut engine = engine(8);
        render(&mut engine, &state(3000.0, 0.7), 0.5);
        let out = render(&mut engine, &state(3000.0, 0.7), 1.0);
        assert!(out.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
        let level = rms(&out);
        assert!((0.02..0.9).contains(&level), "{level}");
    }

    #[test]
    fn the_firing_frequency_follows_the_revs() {
        let mut engine = engine(4);
        for rpm in [1500.0, 3000.0, 4500.0] {
            render(&mut engine, &state(rpm, 0.8), 0.7);
            let out = render(&mut engine, &state(rpm, 0.8), 1.0);
            // Four cylinders fire twice a turn: rpm / 30 times a second.
            let firing = rpm / 30.0;
            let at = strength(&out, firing);
            let between = strength(&out, firing * 0.71);
            assert!(at > 1.5 * between, "{rpm} rpm: {at} against {between}");
        }
    }

    #[test]
    fn a_stalled_engine_is_much_quieter() {
        let mut engine = engine(6);
        render(&mut engine, &state(3000.0, 0.8), 0.5);
        let running = rms(&render(&mut engine, &state(3000.0, 0.8), 0.3));
        let stalled = EngineState {
            running: false,
            ..state(3000.0, 0.8)
        };
        render(&mut engine, &stalled, 0.5);
        let quiet = rms(&render(&mut engine, &stalled, 0.3));
        assert!(quiet < 0.6 * running, "{quiet} against {running}");
    }

    #[test]
    fn the_limiter_cuts_the_sound_in_bursts() {
        let mut engine = engine(8);
        render(&mut engine, &state(6500.0, 1.0), 0.5);
        let limited = EngineState {
            limiter: true,
            ..state(6500.0, 1.0)
        };
        let out = render(&mut engine, &limited, 1.0);
        let blocks: Vec<f64> = out.chunks(441).map(rms).collect();
        let (lo, hi) = blocks
            .iter()
            .fold((f64::MAX, 0.0f64), |(lo, hi), &l| (lo.min(l), hi.max(l)));
        assert!(lo < 0.6 * hi, "from {lo} to {hi}");
    }

    /// How much of the sound is at whole multiples of the engine's cycle, 0 to 1: a perfectly
    /// regular engine has all of it there.
    fn regularity(samples: &[f32], rpm: f64) -> f64 {
        let cycle = rpm / 120.0;
        let harmonics: f64 = (1..200)
            .map(|k| 2.0 * strength(samples, cycle * f64::from(k)).powi(2))
            .sum();
        harmonics / rms(samples).powi(2)
    }

    #[test]
    fn a_smoother_tuning_is_more_regular() {
        let measure = |tuning| {
            let mut engine = PipeEngine::with_tuning(RATE, spec(8), &InlineLayout, tuning).unwrap();
            render(&mut engine, &state(2400.0, 0.5), 0.7);
            regularity(&render(&mut engine, &state(2400.0, 0.5), 2.0), 2400.0)
        };
        let rough = measure(PipeTuning {
            crank_wander: 1.0,
            intake_hiss: 1.0,
            unevenness: 1.0,
        });
        let smooth = measure(PipeTuning::default());
        assert!(smooth > rough + 0.05, "{smooth} against {rough}");
    }

    /// How much of the sound is away from the firing frequency and its multiples: what makes
    /// one arrangement sound unlike another with the same number of cylinders.
    fn lumpiness(layout: &dyn EngineLayout, cylinders: u32) -> f64 {
        let rpm = 2400.0;
        let mut engine = PipeEngine::new(RATE, spec(cylinders), layout).unwrap();
        render(&mut engine, &state(rpm, 0.7), 0.7);
        let out = render(&mut engine, &state(rpm, 0.7), 2.0);
        let cycle = rpm / 120.0;
        let all: f64 = (1..200)
            .map(|k| strength(&out, cycle * f64::from(k)).powi(2))
            .sum();
        let off: f64 = (1..200)
            .filter(|k| k % cylinders != 0)
            .map(|k| strength(&out, cycle * f64::from(k)).powi(2))
            .sum();
        off / all
    }

    #[test]
    fn the_layouts_sound_unlike_each_other() {
        let cross = lumpiness(&VLayout, 8);
        let flat_plane = lumpiness(&FlatPlaneVLayout, 8);
        assert!(cross > 1.2 * flat_plane, "{cross} against {flat_plane}");
        let boxer = lumpiness(&FlatLayout, 4);
        let straight = lumpiness(&InlineLayout, 4);
        assert!(boxer > 1.2 * straight, "{boxer} against {straight}");
    }

    #[test]
    fn it_is_the_same_every_time() {
        let a = render(&mut engine(4), &state(2500.0, 0.5), 0.3);
        let b = render(&mut engine(4), &state(2500.0, 0.5), 0.3);
        assert_eq!(a, b);
    }

    #[test]
    fn a_bad_configuration_is_refused() {
        let spec = EngineSoundSpec {
            cylinders: 4,
            idle_rpm: 800.0,
            redline_rpm: 6500.0,
        };
        let refused = |rate, spec| PipeEngine::new(rate, spec, &InlineLayout).is_err();
        assert!(refused(100.0, spec));
        assert!(refused(
            RATE,
            EngineSoundSpec {
                cylinders: 0,
                ..spec
            }
        ));
        assert!(refused(
            RATE,
            EngineSoundSpec {
                cylinders: 13,
                ..spec
            }
        ));
        assert!(refused(
            RATE,
            EngineSoundSpec {
                redline_rpm: 500.0,
                ..spec
            }
        ));
    }
}
