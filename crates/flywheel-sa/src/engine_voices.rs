//! Builds the sound of an engine: the synthesizer, with the game's own recordings of the engine's
//! `sound` as texture when they can be read, and the synthesizer alone when they cannot (no sound
//! banks found, or an engine that names no sound or one that does not exist).

use std::path::Path;

use flywheel_audio::{
    EngineSound, EngineSoundSpec, EngineVoice, HybridEngine, HybridSpec, SpecError,
};

use crate::{banks::BankFiles, engine_banks::EngineBankTable, engine_recordings::EngineRecordings};

/// An engine sound, and why it has no recordings if it has none.
pub struct Built {
    pub voice: Box<dyn EngineVoice>,
    pub without_recordings: Option<String>,
}

/// The game's sound banks and the table of which banks each sound is.
pub struct EngineVoices {
    files: Result<BankFiles, String>,
    table: EngineBankTable,
}

impl EngineVoices {
    /// Opens the sound banks in the game's `audio` folder.
    #[must_use]
    pub fn open(audio_dir: Option<&Path>) -> Self {
        let files = match audio_dir {
            Some(dir) => BankFiles::open(dir).map_err(|e| e.to_string()),
            None => Err("the game folder is unknown".to_owned()),
        };
        Self {
            files,
            table: EngineBankTable::built_in(),
        }
    }

    /// The sound of an engine whose recordings are called `sound` (if it has any), played at
    /// `sample_rate` Hz.
    ///
    /// # Errors
    /// When the engine itself is out of range (the revs, the cylinders, the sample rate).
    pub fn build(
        &self,
        sample_rate: f64,
        sound: Option<&str>,
        engine: EngineSoundSpec,
    ) -> Result<Built, SpecError> {
        let recordings = self.files.as_ref().map_err(Clone::clone).and_then(|files| {
            let name = sound.ok_or("the engine names no sound")?;
            let banks = self
                .table
                .for_sound(name)
                .ok_or_else(|| format!("there is no engine sound called {name}"))?;
            EngineRecordings::load(files, banks)
        });
        match recordings {
            Ok(recordings) => Ok(Built {
                voice: Box::new(HybridEngine::new(
                    sample_rate,
                    HybridSpec {
                        engine,
                        recordings: recordings.into_spec(engine.idle_rpm, engine.redline_rpm),
                    },
                )?),
                without_recordings: None,
            }),
            Err(reason) => Ok(Built {
                voice: Box::new(EngineSound::new(sample_rate, engine)?),
                without_recordings: Some(reason),
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn engine() -> EngineSoundSpec {
        EngineSoundSpec {
            cylinders: 8,
            idle_rpm: 800.0,
            redline_rpm: 6500.0,
        }
    }

    #[test]
    fn without_sound_banks_the_synthesizer_plays_alone() {
        let voices = EngineVoices::open(None);
        let built = voices.build(44_100.0, Some("cutlass"), engine()).unwrap();
        assert!(built.without_recordings.is_some());
    }

    #[test]
    fn a_bad_engine_is_refused() {
        let voices = EngineVoices::open(None);
        let bad = EngineSoundSpec {
            redline_rpm: 100.0,
            ..engine()
        };
        assert!(voices.build(44_100.0, None, bad).is_err());
    }

    #[test]
    fn every_engine_that_names_a_sound_names_one_that_exists() {
        let table = EngineBankTable::built_in();
        let vehicles = crate::vehicles::Vehicles::load(None);
        let mut named = 0;
        for entry in vehicles.catalog().vehicles() {
            let Some(tuning) = vehicles.catalog().tuning_for(entry.model) else {
                continue;
            };
            if let Some(sound) = &tuning.engine.sound {
                named += 1;
                assert!(
                    table.for_sound(sound).is_some(),
                    "{} names the sound {sound}",
                    entry.name
                );
            }
        }
        assert!(named > 100, "{named} vehicles have an engine sound");
    }
}
