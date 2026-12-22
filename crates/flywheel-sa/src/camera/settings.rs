const STRENGTH: (f64, f64) = (0.0, 3.0);
const FOV: (f64, f64) = (0.0, 40.0);
const HEIGHT: (f64, f64) = (0.0, 3.0);
const DISTANCE: (f64, f64) = (0.0, 5.0);

/// The `[camera]` section of `FlywheelSA.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraSettings {
    /// Scales the motion and the widening. 0 turns them off.
    pub strength: f64,
    /// The share of it in the chase views and in the bumper view.
    pub chase: f64,
    pub bumper: f64,
    /// Degrees the field of view widens by at full speed.
    pub fov: f64,
    /// The tremble at speed, at a stall, a start and on the limiter.
    pub shake: f64,
    /// Metres the chase views draw further from the car by full speed.
    pub distance: f64,
    /// Metres the chase views sit above the game's, whatever the strength.
    pub height: f64,
}

impl Default for CameraSettings {
    fn default() -> Self {
        Self {
            strength: 1.0,
            chase: 1.0,
            bumper: 0.35,
            fov: 18.0,
            shake: 1.0,
            distance: 2.5,
            height: 0.6,
        }
    }
}

impl CameraSettings {
    /// Whether anything is asked of the camera at all. If not, the game's is left exactly as it
    /// is.
    #[must_use]
    pub fn moves(&self) -> bool {
        self.strength > 0.0 || self.height > 0.0
    }

    /// Reads the `[camera]` section of the settings file. Whatever it does not say keeps its
    /// default; what cannot be understood is described in the second result. A file that is not
    /// valid TOML gives the defaults (whoever reads the rest of it says so).
    #[must_use]
    pub fn parse(text: &str) -> (Self, Vec<String>) {
        let mut settings = Self::default();
        let mut warnings = Vec::new();
        let Ok(table) = text.parse::<toml::Table>() else {
            return (settings, warnings);
        };
        let Some(camera) = table.get("camera") else {
            return (settings, warnings);
        };
        let Some(camera) = camera.as_table() else {
            warnings.push("camera must be a [camera] section".to_owned());
            return (settings, warnings);
        };
        for (key, value) in camera {
            let (field, (from, to)) = match key.as_str() {
                "strength" => (&mut settings.strength, STRENGTH),
                "chase" => (&mut settings.chase, STRENGTH),
                "bumper" => (&mut settings.bumper, STRENGTH),
                "fov" => (&mut settings.fov, FOV),
                "shake" => (&mut settings.shake, STRENGTH),
                "distance" => (&mut settings.distance, DISTANCE),
                "height" => (&mut settings.height, HEIGHT),
                _ => {
                    warnings.push(format!("camera.{key} is not a known setting"));
                    continue;
                }
            };
            let number = value
                .as_float()
                .or_else(|| value.as_integer().map(|n| n as f64));
            match number {
                Some(n) if (from..=to).contains(&n) => *field = n,
                _ => warnings.push(format!("camera.{key} must be a number from {from} to {to}")),
            }
        }
        (settings, warnings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_settings_are_read_and_bad_ones_reported() {
        let (settings, warnings) =
            CameraSettings::parse("[camera]\nstrength = 0\nfov = 25.5\nbumper = 1\n");
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(
            settings,
            CameraSettings {
                strength: 0.0,
                fov: 25.5,
                bumper: 1.0,
                ..CameraSettings::default()
            }
        );
        let (settings, warnings) =
            CameraSettings::parse("[camera]\nfov = 90\nshake = \"lots\"\nspin = 1\n");
        assert_eq!(settings, CameraSettings::default());
        assert_eq!(warnings.len(), 3, "{warnings:?}");
        assert_eq!(CameraSettings::parse("").0, CameraSettings::default());
    }
}
