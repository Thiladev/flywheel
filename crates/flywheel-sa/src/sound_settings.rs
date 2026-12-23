//! The `[sound]` section of `FlywheelSA.toml`.

use flywheel_audio::{MIC_POSITIONS, MicPosition};

use crate::sound_models::{MODELS, SoundModel};

/// Which engine sound is played, and where it is heard from.
#[derive(Clone, Copy)]
pub struct SoundSettings {
    pub model: &'static SoundModel,
    pub mic: &'static MicPosition,
}

impl Default for SoundSettings {
    fn default() -> Self {
        Self {
            model: &MODELS[0],
            mic: &MIC_POSITIONS[0],
        }
    }
}

impl SoundSettings {
    /// Reads the `[sound]` section of the settings file. Whatever it does not say keeps its
    /// default; what cannot be understood is described in the second result. A file that is not
    /// valid TOML gives the defaults (whoever reads the rest of it says so).
    #[must_use]
    pub fn parse(text: &str) -> (Self, Vec<String>) {
        let mut settings = Self::default();
        let mut warnings = Vec::new();
        let Ok(table) = text.parse::<toml::Table>() else {
            return (settings, warnings);
        };
        let Some(sound) = table.get("sound") else {
            return (settings, warnings);
        };
        let Some(sound) = sound.as_table() else {
            warnings.push("sound must be a [sound] section".to_owned());
            return (settings, warnings);
        };
        for (key, value) in sound {
            let name = value.as_str().unwrap_or_default();
            match key.as_str() {
                "model" => match MODELS.iter().find(|model| model.id == name) {
                    Some(model) => settings.model = model,
                    None => warnings.push(format!("sound.model: {value:?} is not a known model")),
                },
                "mic" => match MIC_POSITIONS.iter().find(|mic| mic.id == name) {
                    Some(mic) => settings.mic = mic,
                    None => warnings.push(format!("sound.mic: {value:?} is not a known position")),
                },
                _ => warnings.push(format!("sound.{key} is not a known setting")),
            }
        }
        (settings, warnings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_gas_model_outside_is_the_default() {
        let (settings, warnings) = SoundSettings::parse("");
        assert_eq!((settings.model.id, settings.mic.id), ("gas", "outside"));
        assert!(warnings.is_empty());
    }

    #[test]
    fn the_file_chooses_and_nonsense_is_reported() {
        let (settings, warnings) =
            SoundSettings::parse("[sound]\nmodel = \"pipe\"\nmic = \"cabin\"\n");
        assert_eq!((settings.model.id, settings.mic.id), ("pipe", "cabin"));
        assert!(warnings.is_empty());
        let (settings, warnings) =
            SoundSettings::parse("[sound]\nmodel = 3\nmic = \"moon\"\nloud = true\n");
        assert_eq!((settings.model.id, settings.mic.id), ("gas", "outside"));
        assert_eq!(warnings.len(), 3);
    }
}
