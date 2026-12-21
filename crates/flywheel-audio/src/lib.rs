//! A synthesized internal combustion engine sound for the simulated revs.
//!
//! The engine is built the way it makes noise: a cylinder fires every half turn of the crankshaft
//! divided by the number of cylinders, each firing is a pulse, and the exhaust shapes the pulses
//! with resonances that stay at fixed frequencies whatever the revs. So the pitch follows the
//! revs while the body of the sound does not, which is what makes it sound like an engine and
//! not like a recording played faster. The sound is a sum of harmonics of the crankshaft
//! frequency, plus intake noise, with a little irregularity so that it is not a perfect tone.
//!
//! The crate knows nothing about any game. A game gives it the engine's state and a buffer to
//! fill, from whatever thread plays the sound.

#![forbid(unsafe_code)]

use core::f64::consts::TAU;
use core::fmt;

/// The most partials of the firing frequency that are synthesized.
const FIRING_PARTIALS: usize = 40;
/// Partials below the firing frequency, which make the sound uneven (one cylinder firing a
/// little differently from the next).
const ROUGHNESS_PARTIALS: usize = 12;
/// Nothing above this frequency is synthesized, Hz.
const HIGHEST_HZ: f64 = 5000.0;
/// Amplitudes are recomputed every this many samples and interpolated between.
const BLOCK: usize = 64;
/// How fast the revs the sound follows catch up with the revs it is given, seconds.
const RPM_FOLLOW_TIME: f64 = 0.03;
/// How fast the load follows, seconds.
const LOAD_FOLLOW_TIME: f64 = 0.05;
/// How fast the overall level follows (fading in and out), seconds.
const LEVEL_FOLLOW_TIME: f64 = 0.04;

/// The exhaust and the engine block's resonances: centre frequency, width and strength.
const RESONANCES: [(f64, f64, f64); 5] = [
    (85.0, 45.0, 1.0),
    (170.0, 70.0, 0.85),
    (360.0, 140.0, 0.55),
    (750.0, 260.0, 0.32),
    (1500.0, 600.0, 0.16),
];
/// What every partial gets however far from a resonance.
const BROADBAND: f64 = 0.04;

/// What the engine is like.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineSoundSpec {
    /// Number of cylinders, 1 to 12.
    pub cylinders: u32,
    /// The revs at which the roughness is strongest, RPM (idle).
    pub idle_rpm: f64,
    /// The redline, RPM.
    pub redline_rpm: f64,
}

/// A configuration the synthesizer cannot run with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpecError(&'static str);

impl fmt::Display for SpecError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "invalid engine sound configuration: {}", self.0)
    }
}

impl std::error::Error for SpecError {}

/// What the engine is doing right now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineState {
    /// Engine speed, RPM.
    pub rpm: f64,
    /// How hard the engine works, 0 (closed throttle, overrun) to 1 (full throttle).
    pub load: f64,
    /// Running on its own. False while cranking or winding down after a stall.
    pub running: bool,
    /// The rev limiter is cutting fuel.
    pub limiter: bool,
    /// Overall level, 0 (silent) to 1.
    pub level: f64,
}

/// The synthesizer.
#[derive(Debug, Clone)]
pub struct EngineSound {
    sample_rate: f64,
    spec: EngineSoundSpec,
    /// Crankshaft position in cycles of the 4-stroke cycle (two turns), 0 to 1.
    cycle: f64,
    rpm: f64,
    load: f64,
    level: f64,
    running: f64,
    limiter_gate: f64,
    limiter_phase: f64,
    noise_state: u64,
    noise_filter: f64,
    /// Slow random wander of the speed, a fraction.
    wander: f64,
    wander_target: f64,
    wander_countdown: usize,
    amplitudes: [f64; PARTIALS],
    previous: [f64; PARTIALS],
    partials: [usize; PARTIALS],
    in_block: usize,
}

const PARTIALS: usize = FIRING_PARTIALS + ROUGHNESS_PARTIALS;

impl EngineSound {
    /// A synthesizer for sound played at `sample_rate` Hz.
    ///
    /// # Errors
    /// When the sample rate or the engine specification is out of range.
    pub fn new(sample_rate: f64, spec: EngineSoundSpec) -> Result<Self, SpecError> {
        if !(8000.0..=192_000.0).contains(&sample_rate) {
            return Err(SpecError("the sample rate must be between 8 and 192 kHz"));
        }
        if !(1..=12).contains(&spec.cylinders) {
            return Err(SpecError("an engine has 1 to 12 cylinders"));
        }
        if !(spec.idle_rpm > 0.0 && spec.redline_rpm > spec.idle_rpm && spec.redline_rpm < 30_000.0)
        {
            return Err(SpecError("the redline must be above the idle speed"));
        }
        // Partial k is at k times the cycle frequency: the firing harmonics are the multiples of
        // the number of cylinders, the rough ones the orders in between.
        let n = spec.cylinders as usize;
        let mut partials = [0; PARTIALS];
        for (h, partial) in partials.iter_mut().take(FIRING_PARTIALS).enumerate() {
            *partial = (h + 1) * n;
        }
        let rough: Vec<usize> = (1..)
            .filter(|k| k % n != 0)
            .take(ROUGHNESS_PARTIALS)
            .collect();
        partials[FIRING_PARTIALS..].copy_from_slice(&rough);
        Ok(Self {
            sample_rate,
            spec,
            cycle: 0.0,
            rpm: 0.0,
            load: 0.0,
            level: 0.0,
            running: 0.0,
            limiter_gate: 1.0,
            limiter_phase: 0.0,
            noise_state: 0x9E37_79B9_7F4A_7C15,
            noise_filter: 0.0,
            wander: 0.0,
            wander_target: 0.0,
            wander_countdown: 0,
            amplitudes: [0.0; PARTIALS],
            previous: [0.0; PARTIALS],
            partials,
            in_block: BLOCK,
        })
    }

    /// The sample rate this synthesizer was made for, Hz.
    #[must_use]
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }

    /// Fills `out` with the next samples, in -1 to 1, for an engine in `state`. Call it with
    /// consecutive buffers; `state` may change from call to call.
    pub fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        let target_rpm = if state.rpm.is_finite() {
            state.rpm.clamp(0.0, 1.3 * self.spec.redline_rpm)
        } else {
            0.0
        };
        let target_load = if state.load.is_finite() {
            state.load.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let target_level = if state.level.is_finite() {
            state.level.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let target_running = if state.running { 1.0 } else { 0.0 };

        let rpm_blend = blend(RPM_FOLLOW_TIME, self.sample_rate);
        let load_blend = blend(LOAD_FOLLOW_TIME, self.sample_rate);
        let level_blend = blend(LEVEL_FOLLOW_TIME, self.sample_rate);

        for sample in out.iter_mut() {
            self.rpm += rpm_blend * (target_rpm - self.rpm);
            self.load += load_blend * (target_load - self.load);
            self.level += level_blend * (target_level - self.level);
            self.running += level_blend * (target_running - self.running);

            if self.in_block >= BLOCK {
                self.in_block = 0;
                self.update_amplitudes(state.limiter);
            }
            let along = self.in_block as f64 / BLOCK as f64;
            self.in_block += 1;

            // Irregularity: the speed wanders a fraction of a percent, more at idle.
            if self.wander_countdown == 0 {
                self.wander_target = self.random() * 0.012;
                self.wander_countdown = (self.sample_rate * 0.08) as usize + 1;
            }
            self.wander_countdown -= 1;
            self.wander += (self.wander_target - self.wander) * 0.0015;

            let rpm = self.rpm * (1.0 + self.wander * self.roughness());
            self.cycle += rpm / 120.0 / self.sample_rate;
            self.cycle -= self.cycle.floor();

            let mut value = 0.0;
            for i in 0..PARTIALS {
                let amplitude = self.previous[i] + (self.amplitudes[i] - self.previous[i]) * along;
                let phase = (self.cycle * self.partials[i] as f64).fract();
                value += amplitude * (TAU * phase).sin();
            }

            // Intake and combustion noise: low-passed white noise that grows with load and revs.
            let revs = (self.rpm / self.spec.redline_rpm).clamp(0.0, 1.2);
            let white = self.random();
            let cutoff = (0.04 + 0.30 * revs).min(0.45);
            self.noise_filter += cutoff * (white - self.noise_filter);
            value += self.noise_filter * (0.03 + 0.22 * self.load) * (0.2 + revs);

            // Fuel cut at the limiter: the engine stutters.
            self.limiter_phase += 14.0 / self.sample_rate;
            self.limiter_phase -= self.limiter_phase.floor();
            let gate = if state.limiter && self.limiter_phase < 0.5 {
                0.0
            } else {
                1.0
            };
            self.limiter_gate +=
                0.002_f64.max(1.0 / (0.004 * self.sample_rate)) * (gate - self.limiter_gate);

            // Quieter when not running on its own (cranking, winding down).
            let running_gain = 0.3 + 0.7 * self.running;
            let gain = self.level * running_gain * self.limiter_gate * MASTER;
            *sample = (soft_clip(value * gain)) as f32;
        }
    }

    /// 1 at idle, falling to 0.3 toward the redline: how uneven the engine is.
    fn roughness(&self) -> f64 {
        let span = self.spec.redline_rpm - self.spec.idle_rpm;
        (1.0 - 0.7 * ((self.rpm - self.spec.idle_rpm) / span)).clamp(0.3, 1.0)
    }

    fn random(&mut self) -> f64 {
        // xorshift64*, mapped to -1..1.
        let mut x = self.noise_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.noise_state = x;
        let bits = x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11;
        bits as f64 / (1u64 << 52) as f64 - 1.0
    }

    /// The strength of every partial for the next block.
    fn update_amplitudes(&mut self, limiter: bool) {
        self.previous = self.amplitudes;
        let cycle_hz = (self.rpm / 120.0).max(1e-3);
        let n = f64::from(self.spec.cylinders);
        let rough = self.roughness() * (0.25 - 0.1 * self.load);
        // Higher partials fade quickly at low load and stay up at full load.
        let brightness = 5.0 + 14.0 * self.load;
        let firing_scale = 0.25 + 0.75 * (0.35 + 0.65 * self.load);
        for i in 0..PARTIALS {
            let frequency = self.partials[i] as f64 * cycle_hz;
            if frequency > HIGHEST_HZ || frequency > 0.45 * self.sample_rate {
                self.amplitudes[i] = 0.0;
                continue;
            }
            let body = BROADBAND
                + RESONANCES
                    .iter()
                    .map(|&(centre, width, strength)| {
                        let x = (frequency - centre) / width;
                        strength / (1.0 + x * x)
                    })
                    .sum::<f64>();
            self.amplitudes[i] = if i < FIRING_PARTIALS {
                let h = (i + 1) as f64;
                let rolloff = (-h / brightness).exp();
                // A single cylinder is uneven by nature, a big engine is smoother.
                body * rolloff * firing_scale * 1.1 / n.sqrt()
            } else {
                // Roughness partials: strongest when the order is low.
                let k = self.partials[i] as f64;
                body * rough * 0.8 / k.sqrt().max(1.0) / n.sqrt()
            };
        }
        // Cranking or winding down: no combustion, only the mechanical thumping.
        if limiter {
            for amplitude in &mut self.amplitudes {
                *amplitude *= 1.1;
            }
        }
    }
}

/// The master level of the synthesized sound.
const MASTER: f64 = 0.4;

/// A gentle limiter so that loud passages round off and never exceed 1.
fn soft_clip(x: f64) -> f64 {
    x.tanh()
}

/// The one-pole blend per sample that reaches 63% of the way in `time` seconds.
fn blend(time: f64, sample_rate: f64) -> f64 {
    1.0 - (-1.0 / (time * sample_rate)).exp()
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 44_100.0;

    fn four_cylinders() -> EngineSoundSpec {
        EngineSoundSpec {
            cylinders: 4,
            idle_rpm: 850.0,
            redline_rpm: 6500.0,
        }
    }

    fn state(rpm: f64, load: f64) -> EngineState {
        EngineState {
            rpm,
            load,
            running: true,
            limiter: false,
            level: 1.0,
        }
    }

    /// Renders `seconds` after letting the sound settle for half a second.
    fn render(spec: EngineSoundSpec, state: &EngineState, seconds: f64) -> Vec<f32> {
        let mut engine = EngineSound::new(RATE, spec).unwrap();
        let mut settle = vec![0.0; (0.5 * RATE) as usize];
        engine.render(state, &mut settle);
        let mut out = vec![0.0; (seconds * RATE) as usize];
        engine.render(state, &mut out);
        out
    }

    /// The strength of `frequency` in the signal (Goertzel).
    fn strength(signal: &[f32], frequency: f64) -> f64 {
        let w = TAU * frequency / RATE;
        let coefficient = 2.0 * w.cos();
        let (mut s1, mut s2) = (0.0, 0.0);
        for &x in signal {
            let s0 = f64::from(x) + coefficient * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        (s1 * s1 + s2 * s2 - coefficient * s1 * s2).sqrt() / signal.len() as f64
    }

    #[test]
    fn the_sound_has_the_firing_frequency_of_the_engine() {
        // A 4-cylinder at 3000 rpm fires 100 times a second.
        let signal = render(four_cylinders(), &state(3000.0, 0.8), 1.0);
        let at_firing = strength(&signal, 100.0);
        for off in [37.0, 77.0, 133.0, 161.0] {
            assert!(
                at_firing > 3.0 * strength(&signal, off),
                "{at_firing} at 100 Hz against {} at {off} Hz",
                strength(&signal, off)
            );
        }
        // And its harmonics.
        assert!(strength(&signal, 200.0) > 3.0 * strength(&signal, 177.0));
    }

    #[test]
    fn the_pitch_follows_the_revs_and_the_cylinders() {
        let slow = render(four_cylinders(), &state(2000.0, 0.8), 1.0);
        let fast = render(four_cylinders(), &state(4000.0, 0.8), 1.0);
        // 2000 rpm: 66.7 Hz. 4000 rpm: 133.3 Hz.
        assert!(strength(&slow, 66.7) > 3.0 * strength(&slow, 100.0));
        assert!(strength(&fast, 133.3) > 3.0 * strength(&fast, 100.0));
        let v8 = EngineSoundSpec {
            cylinders: 8,
            ..four_cylinders()
        };
        let eight = render(v8, &state(3000.0, 0.8), 1.0);
        // Same revs, twice the cylinders: 200 Hz firing, not 100.
        assert!(strength(&eight, 200.0) > 2.0 * strength(&eight, 100.0 * 1.3));
    }

    #[test]
    fn the_body_stays_put_while_the_pitch_changes() {
        // The exhaust resonates at fixed frequencies, so the energy in the low-mid band is of
        // the same order at 2000 and at 4000 rpm (a recording played faster would move all of
        // it up an octave and leave this band empty).
        let slow = render(four_cylinders(), &state(2000.0, 0.8), 1.0);
        let fast = render(four_cylinders(), &state(4000.0, 0.8), 1.0);
        let band = |signal: &[f32]| {
            (100..=300)
                .map(|f| strength(signal, f64::from(f)).powi(2))
                .sum::<f64>()
        };
        let ratio = band(&slow) / band(&fast);
        assert!((0.25..4.0).contains(&ratio), "{ratio}");
    }

    #[test]
    fn it_gets_louder_with_load_and_brighter() {
        let light = render(four_cylinders(), &state(3000.0, 0.0), 1.0);
        let heavy = render(four_cylinders(), &state(3000.0, 1.0), 1.0);
        let rms = |s: &[f32]| {
            (s.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>() / s.len() as f64).sqrt()
        };
        assert!(
            rms(&heavy) > 1.3 * rms(&light),
            "{} against {}",
            rms(&heavy),
            rms(&light)
        );
        // High partials are what changes: 1 kHz and up.
        let high = |s: &[f32]| {
            (1000..1400)
                .step_by(20)
                .map(|f| strength(s, f64::from(f)))
                .sum::<f64>()
        };
        assert!(high(&heavy) > 2.0 * high(&light));
    }

    #[test]
    fn it_is_silent_when_off_and_never_leaves_the_range() {
        let silent = render(
            four_cylinders(),
            &EngineState {
                level: 0.0,
                ..state(3000.0, 1.0)
            },
            0.5,
        );
        assert!(silent.iter().all(|&x| x.abs() < 1e-3));

        let loud = render(four_cylinders(), &state(7000.0, 1.0), 1.0);
        assert!(loud.iter().all(|&x| x.abs() <= 1.0 && x.is_finite()));
        assert!(loud.iter().any(|&x| x.abs() > 0.1));
    }

    #[test]
    fn it_rolls_off_at_zero_revs() {
        let stopped = render(four_cylinders(), &state(0.0, 0.0), 0.5);
        let rms = (stopped.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>()
            / stopped.len() as f64)
            .sqrt();
        assert!(rms < 0.02, "{rms}");
    }

    #[test]
    fn changes_do_not_click() {
        let mut engine = EngineSound::new(RATE, four_cylinders()).unwrap();
        let mut buffer = vec![0.0; 441];
        let mut last = 0.0f32;
        let mut biggest = 0.0f32;
        for step in 0..200 {
            let rpm = if step % 20 < 10 { 1500.0 } else { 6000.0 };
            let load = if step % 7 < 3 { 0.1 } else { 1.0 };
            engine.render(&state(rpm, load), &mut buffer);
            for &x in &buffer {
                biggest = biggest.max((x - last).abs());
                last = x;
            }
        }
        // No sample-to-sample jump anywhere near a full-scale click.
        assert!(biggest < 0.5, "{biggest}");
    }

    #[test]
    fn the_limiter_makes_it_stutter() {
        let normal = render(four_cylinders(), &state(6400.0, 1.0), 1.0);
        let limited = render(
            four_cylinders(),
            &EngineState {
                limiter: true,
                ..state(6400.0, 1.0)
            },
            1.0,
        );
        let energy = |s: &[f32]| s.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>();
        assert!(energy(&limited) < 0.8 * energy(&normal));
    }

    #[test]
    fn bad_input_is_refused_or_ignored() {
        assert!(EngineSound::new(100.0, four_cylinders()).is_err());
        assert!(
            EngineSound::new(
                RATE,
                EngineSoundSpec {
                    cylinders: 0,
                    ..four_cylinders()
                }
            )
            .is_err()
        );
        assert!(
            EngineSound::new(
                RATE,
                EngineSoundSpec {
                    redline_rpm: 500.0,
                    ..four_cylinders()
                }
            )
            .is_err()
        );
        let mut engine = EngineSound::new(RATE, four_cylinders()).unwrap();
        let mut out = vec![0.0; 1000];
        engine.render(
            &EngineState {
                rpm: f64::NAN,
                load: f64::INFINITY,
                running: true,
                limiter: false,
                level: f64::NAN,
            },
            &mut out,
        );
        assert!(out.iter().all(|x| x.is_finite()));
    }
}
