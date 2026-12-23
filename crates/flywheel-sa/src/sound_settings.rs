//! The `[sound]` section of `FlywheelSA.toml`.

use flywheel_audio::{MIC_POSITIONS, MicPosition};

/// Where the engine sound is heard from.
#[derive(Clone, Copy)]
pub struct SoundSettings {
    pub mic: &'static MicPosition,
}

impl Default for SoundSettings {
    fn default() -> Self {
        Self {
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
    fn outside_is_the_default() {
        let (settings, warnings) = SoundSettings::parse("");
        assert_eq!(settings.mic.id, "outside");
        assert!(warnings.is_empty());
    }

    #[test]
    fn the_file_chooses_and_nonsense_is_reported() {
        let (settings, warnings) = SoundSettings::parse("[sound]\nmic = \"cabin\"\n");
        assert_eq!(settings.mic.id, "cabin");
        assert!(warnings.is_empty());
        let (settings, warnings) = SoundSettings::parse("[sound]\nmic = \"moon\"\nloud = true\n");
        assert_eq!(settings.mic.id, "outside");
        assert_eq!(warnings.len(), 2);
    }
}
