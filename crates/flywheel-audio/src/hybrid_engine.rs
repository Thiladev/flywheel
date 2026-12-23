//! An engine sound with the pitch of the synthesizer and the texture of the game's recordings.
//!
//! The recordings of the game have no engine speed in them: each is a steady engine sound that the
//! game plays faster or slower. Played alone they follow the revs only roughly, and layered they
//! beat against each other. The synthesizer knows the revs and the firing order, so it gives the
//! sound its pitch. The recordings are heard only above [`TEXTURE_FROM_HZ`], where an engine is
//! rasp and mechanical noise and not notes, so their own pitch cannot clash with the synthesizer.

use crate::{
    EngineSound, EngineSoundSpec, EngineState, EngineVoice, HighPass, SampledEngine, SamplerSpec,
    SpecError,
};

/// The recordings are heard above this frequency, Hz.
const TEXTURE_FROM_HZ: f64 = 700.0;
/// How loud the texture is against the synthesizer, and how hard it is driven.
const TEXTURE_MIX: f64 = 0.55;
const TEXTURE_LEVEL: f64 = 0.7;

/// What the engine is like, and the recordings to give it texture.
#[derive(Clone, Debug)]
pub struct HybridSpec {
    pub engine: EngineSoundSpec,
    pub recordings: SamplerSpec,
}

/// The synthesizer with the recordings above it. Like [`EngineSound`], it is told what the
/// engine is doing and fills buffers.
#[derive(Clone, Debug)]
pub struct HybridEngine {
    synth: EngineSound,
    texture: SampledEngine,
    filter: HighPass,
    synth_buffer: Vec<f32>,
    texture_buffer: Vec<f32>,
}

impl HybridEngine {
    /// An engine sound played at `sample_rate` Hz.
    ///
    /// # Errors
    /// When either part cannot run with what it is given.
    pub fn new(sample_rate: f64, spec: HybridSpec) -> Result<Self, SpecError> {
        Ok(Self {
            synth: EngineSound::new(sample_rate, spec.engine)?,
            texture: SampledEngine::new(sample_rate, spec.recordings)?,
            filter: HighPass::new(sample_rate, TEXTURE_FROM_HZ),
            synth_buffer: Vec::new(),
            texture_buffer: Vec::new(),
        })
    }

    /// Fills `out` with the next samples of the sound for `state`.
    pub fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        self.synth_buffer.resize(out.len(), 0.0);
        self.texture_buffer.resize(out.len(), 0.0);
        self.synth.render(state, &mut self.synth_buffer);
        let texture_state = EngineState {
            level: state.level * TEXTURE_LEVEL,
            ..*state
        };
        self.texture
            .render(&texture_state, &mut self.texture_buffer);
        for ((slot, &synth), &texture) in out
            .iter_mut()
            .zip(&self.synth_buffer)
            .zip(&self.texture_buffer)
        {
            let rasp = self.filter.next(f64::from(texture));
            *slot = (f64::from(synth) + rasp * TEXTURE_MIX).tanh() as f32;
        }
    }
}

impl EngineVoice for HybridEngine {
    fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        HybridEngine::render(self, state, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Recording;
    use core::f64::consts::TAU;

    const RATE: f64 = 44_100.0;

    fn tone(hz: f64) -> Recording {
        let length = 22_050;
        let samples: Vec<i16> = (0..length)
            .map(|n| (8000.0 * (TAU * hz * f64::from(n) / 22_050.0).sin()) as i16)
            .collect();
        Recording::new(&samples, 22_050, Some(0)).unwrap()
    }

    fn spec() -> HybridSpec {
        HybridSpec {
            engine: EngineSoundSpec {
                cylinders: 8,
                idle_rpm: 800.0,
                redline_rpm: 6500.0,
            },
            recordings: SamplerSpec {
                idle: tone(1500.0),
                cruise: tone(1800.0),
                accel: tone(2000.0),
                lift_off: tone(1700.0),
                idle_rpm: 800.0,
                redline_rpm: 6500.0,
            },
        }
    }

    fn state(running: bool) -> EngineState {
        EngineState {
            rpm: 3000.0,
            load: 0.8,
            running,
            limiter: false,
            starter: false,
            gear: 0,
            speed: 0.0,
            level: 1.0,
        }
    }

    fn render(engine: &mut HybridEngine, state: &EngineState, seconds: f64) -> Vec<f32> {
        let mut out = vec![0.0; (seconds * RATE) as usize];
        engine.render(state, &mut out);
        out
    }

    fn rms(samples: &[f32]) -> f64 {
        (samples.iter().map(|s| f64::from(*s).powi(2)).sum::<f64>() / samples.len() as f64).sqrt()
    }

    #[test]
    fn a_stalled_engine_is_much_quieter() {
        let mut engine = HybridEngine::new(RATE, spec()).unwrap();
        render(&mut engine, &state(true), 0.5);
        let running = rms(&render(&mut engine, &state(true), 0.3));
        render(&mut engine, &state(false), 0.5);
        // What is left is the synthesizer winding down, which has no texture on it.
        let stalled = rms(&render(&mut engine, &state(false), 0.3));
        assert!(stalled < 0.6 * running, "{stalled} against {running}");
    }

    #[test]
    fn the_recordings_add_to_the_synthesizer() {
        let mut hybrid = HybridEngine::new(RATE, spec()).unwrap();
        let mut synth = EngineSound::new(RATE, spec().engine).unwrap();
        let with = render(&mut hybrid, &state(true), 1.0);
        let mut alone = vec![0.0; with.len()];
        synth.render(&state(true), &mut alone);
        assert!(with.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
        assert!(rms(&with[22_050..]) > 1.05 * rms(&alone[22_050..]));
    }
}
