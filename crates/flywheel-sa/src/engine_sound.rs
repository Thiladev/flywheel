//! How the sound of a vehicle's engine is built.

use flywheel_audio::{EngineFacts, GasEngine, GasPreset, MicPosition};

use crate::session::Voice;

/// The gas simulation of the preset the engine names, made to the engine's measure.
#[must_use]
pub fn build(voice: &Voice, mic: &MicPosition) -> GasEngine {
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
    GasEngine::new(spec, (mic.build)())
}

/// What a sound is built from: when this changes, it is built anew.
#[derive(Clone, Copy, PartialEq)]
pub struct Build {
    mic: &'static str,
    preset: Option<&'static GasPreset>,
    cylinders: u32,
    litres: Option<f64>,
    idle_rpm: f64,
    redline_rpm: f64,
    turbo: bool,
}

impl Build {
    #[must_use]
    pub fn new(voice: &Voice, mic: &MicPosition) -> Self {
        Self {
            mic: mic.id,
            preset: voice.preset,
            cylinders: voice.cylinders,
            litres: voice.litres,
            idle_rpm: voice.idle_rpm,
            redline_rpm: voice.redline_rpm,
            turbo: voice.turbo,
        }
    }
}

#[cfg(test)]
mod tests {
    use flywheel_audio::{EngineState, GAS_RATE, MIC_POSITIONS};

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
                boost: 0.0,
                shaft: 0.0,
                running: true,
                limiter: false,
                cylinders: number(engine, "cylinders") as u32,
                idle_rpm: number(engine, "idle_rpm"),
                redline_rpm: number(engine, "redline_rpm"),
                starter: false,
                gear: 0,
                speed: 0.0,
                litres: Some(number(engine, "litres")),
                turbo: engine.contains_key("turbo"),
                preset,
            };
            let mut sound = build(&voice, &MIC_POSITIONS[0]);
            for (rpm, load) in [(voice.idle_rpm, 0.0), (voice.redline_rpm * 0.6, 0.8)] {
                let state = EngineState {
                    rpm,
                    load,
                    boost: 0.6,
                    shaft: 0.7,
                    running: true,
                    limiter: false,
                    starter: false,
                    gear: 0,
                    speed: 0.0,
                    level: 1.0,
                };
                let mut out = vec![0.0f32; GAS_RATE as usize];
                for block in out.chunks_mut(2048) {
                    sound.render(&state, block);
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
