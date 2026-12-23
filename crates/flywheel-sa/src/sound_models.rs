//! The engine sounds the plugin can play, and how each is built for a vehicle's engine.

use flywheel_audio::{
    EngineFacts, EngineSoundSpec, EngineVoice, GAS_RATE, GasEngine, GasPreset, MicPosition,
    PipeEngine, Softened,
};

use crate::session::Voice;

/// What every sound is played at, Hz.
pub const SAMPLE_RATE: u32 = GAS_RATE;
/// Nothing above this is played by the pipe model: its top is harsh. Chosen by ear.
const PIPE_CUTOFF_HZ: f64 = 3000.0;

/// One kind of engine sound, as a setting names it.
pub struct SoundModel {
    pub id: &'static str,
    /// `None` if it cannot make this engine.
    pub build: fn(&Voice, &MicPosition) -> Option<Box<dyn EngineVoice>>,
}

/// The models, the default first.
pub static MODELS: [SoundModel; 2] = [
    SoundModel {
        id: "gas",
        build: gas,
    },
    SoundModel {
        id: "pipe",
        build: pipe,
    },
];

/// The gas simulation of the preset the engine names, made to the engine's measure.
fn gas(voice: &Voice, mic: &MicPosition) -> Option<Box<dyn EngineVoice>> {
    let preset = voice
        .preset
        .unwrap_or_else(|| GasPreset::for_cylinders(voice.cylinders));
    let spec = preset.fitted(EngineFacts {
        cylinders: voice.cylinders,
        litres: voice.litres,
        idle_rpm: voice.idle_rpm,
        redline_rpm: voice.redline_rpm,
        turbo: voice.turbo,
    });
    Some(Box::new(GasEngine::new(spec, (mic.build)())))
}

/// The pipes alone, with the engine's layout. It has one place to be heard from.
fn pipe(voice: &Voice, _mic: &MicPosition) -> Option<Box<dyn EngineVoice>> {
    let rate = f64::from(SAMPLE_RATE);
    let spec = EngineSoundSpec {
        cylinders: voice.cylinders.clamp(1, 12),
        idle_rpm: voice.idle_rpm,
        redline_rpm: voice.redline_rpm,
    };
    let engine = PipeEngine::new(rate, spec, voice.layout).ok()?;
    Some(Box::new(Softened::new(engine, rate, PIPE_CUTOFF_HZ)))
}

/// What a sound is built from: when this changes, it is built anew.
#[derive(Clone, Copy, PartialEq)]
pub struct Build {
    model: &'static str,
    mic: &'static str,
    preset: Option<&'static GasPreset>,
    cylinders: u32,
    litres: Option<f64>,
    idle_rpm: f64,
    redline_rpm: f64,
    turbo: bool,
    layout: &'static str,
}

impl Build {
    #[must_use]
    pub fn new(voice: &Voice, model: &SoundModel, mic: &MicPosition) -> Self {
        Self {
            model: model.id,
            mic: mic.id,
            preset: voice.preset,
            cylinders: voice.cylinders,
            litres: voice.litres,
            idle_rpm: voice.idle_rpm,
            redline_rpm: voice.redline_rpm,
            turbo: voice.turbo,
            layout: voice.layout.id(),
        }
    }
}

#[cfg(test)]
mod tests {
    use flywheel_audio::{EngineState, MIC_POSITIONS};
    use flywheel_drivetrain::{InlineLayout, RotaryLayout, VLayout};

    use super::*;

    fn number(engine: &toml::Table, key: &str) -> f64 {
        let value = &engine[key];
        value
            .as_float()
            .or_else(|| value.as_integer().map(|n| n as f64))
            .unwrap()
    }

    /// Every engine the plugin ships names a preset that is there, and makes a sound at idle and
    /// at speed.
    #[test]
    fn every_engine_in_the_data_is_heard() {
        let data: toml::Table = include_str!("../data/engines.toml").parse().unwrap();
        for engine in data["engine"].as_array().unwrap() {
            let engine = engine.as_table().unwrap();
            let id = engine["id"].as_str().unwrap();
            let preset = engine["voice"].as_str().and_then(GasPreset::by_id);
            assert!(preset.is_some(), "{id} names no known preset");
            let voice = Voice {
                rpm: 0.0,
                load: 0.0,
                running: true,
                limiter: false,
                cylinders: number(engine, "cylinders") as u32,
                layout: match engine["layout"].as_str().unwrap() {
                    "rotary" => &RotaryLayout,
                    "v" => &VLayout,
                    _ => &InlineLayout,
                },
                idle_rpm: number(engine, "idle_rpm"),
                redline_rpm: number(engine, "redline_rpm"),
                starter: false,
                gear: 0,
                speed: 0.0,
                litres: Some(number(engine, "litres")),
                turbo: engine.contains_key("turbo"),
                preset,
            };
            let mut sound = gas(&voice, &MIC_POSITIONS[0]).unwrap();
            for (rpm, load) in [(voice.idle_rpm, 0.0), (voice.redline_rpm * 0.6, 0.8)] {
                let state = EngineState {
                    rpm,
                    load,
                    running: true,
                    limiter: false,
                    starter: false,
                    gear: 0,
                    speed: 0.0,
                    level: 1.0,
                };
                let mut out = vec![0.0f32; SAMPLE_RATE as usize];
                for block in out.chunks_mut(2048) {
                    sound.render_stereo(&state, block);
                }
                let settled = &out[out.len() / 2..];
                let rms = (settled.iter().map(|&s| f64::from(s).powi(2)).sum::<f64>()
                    / settled.len() as f64)
                    .sqrt();
                assert!(
                    out.iter().all(|s| s.is_finite()) && (0.01..0.7).contains(&rms),
                    "{id} at {rpm}: {rms}"
                );
            }
        }
    }
}
