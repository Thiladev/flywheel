//! The `[physics]` section of `FlywheelSA.toml`.

/// The cars the physics applies to unless the file says otherwise: the Sabre and the Stallion.
const MODELS: [u16; 2] = [475, 439];
const GRIP: (f64, f64) = (0.3, 3.0);
const STIFFNESS: (f64, f64) = (0.5, 2.0);
const DAMPING: (f64, f64) = (0.0, 3.0);
const ANTI_ROLL: (f64, f64) = (0.0, 2.0);

#[derive(Debug, Clone, PartialEq)]
pub struct PhysicsSettings {
    /// The whole feature.
    pub enabled: bool,
    /// The model numbers it applies to; empty for every supported car.
    pub models: Vec<u16>,
    /// Scales the tyre grip.
    pub grip: f64,
    /// Scales the springs' bounce frequency.
    pub stiffness: f64,
    /// Scales the dampers.
    pub damping: f64,
    /// Extra roll stiffness, as a share of the springs' own.
    pub anti_roll: f64,
}

impl Default for PhysicsSettings {
    fn default() -> Self {
        Self {
            enabled: true,
            models: MODELS.to_vec(),
            grip: 1.0,
            stiffness: 1.0,
            damping: 1.0,
            anti_roll: 0.0,
        }
    }
}

impl PhysicsSettings {
    /// Whether the physics is asked for the car of `model`.
    #[must_use]
    pub fn applies_to(&self, model: i16) -> bool {
        self.enabled
            && (self.models.is_empty()
                || u16::try_from(model).is_ok_and(|model| self.models.contains(&model)))
    }

    /// Reads the `[physics]` section of the settings file. Whatever it does not say keeps its
    /// default; what cannot be understood is described in the second result. A file that is not
    /// valid TOML gives the defaults (whoever reads the rest of it says so).
    #[must_use]
    pub fn parse(text: &str) -> (Self, Vec<String>) {
        let mut settings = Self::default();
        let mut warnings = Vec::new();
        let Ok(table) = text.parse::<toml::Table>() else {
            return (settings, warnings);
        };
        let Some(physics) = table.get("physics") else {
            return (settings, warnings);
        };
        let Some(physics) = physics.as_table() else {
            warnings.push("physics must be a [physics] section".to_owned());
            return (settings, warnings);
        };
        for (key, value) in physics {
            let (field, (from, to)) = match key.as_str() {
                "enabled" => {
                    match value.as_bool() {
                        Some(enabled) => settings.enabled = enabled,
                        None => warnings.push("physics.enabled must be true or false".to_owned()),
                    }
                    continue;
                }
                "models" => {
                    let models = value.as_array().and_then(|array| {
                        array
                            .iter()
                            .map(|model| model.as_integer().and_then(|n| u16::try_from(n).ok()))
                            .collect::<Option<Vec<_>>>()
                    });
                    match models {
                        Some(models) => settings.models = models,
                        None => warnings
                            .push("physics.models must be a list of model numbers".to_owned()),
                    }
                    continue;
                }
                "grip" => (&mut settings.grip, GRIP),
                "stiffness" => (&mut settings.stiffness, STIFFNESS),
                "damping" => (&mut settings.damping, DAMPING),
                "anti_roll" => (&mut settings.anti_roll, ANTI_ROLL),
                _ => {
                    warnings.push(format!("physics.{key} is not a known setting"));
                    continue;
                }
            };
            let number = value
                .as_float()
                .or_else(|| value.as_integer().map(|n| n as f64));
            match number {
                Some(n) if (from..=to).contains(&n) => *field = n,
                _ => warnings.push(format!(
                    "physics.{key} must be a number from {from} to {to}"
                )),
            }
        }
        (settings, warnings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn on_unless_switched_off() {
        let settings = PhysicsSettings::parse("").0;
        assert_eq!(settings, PhysicsSettings::default());
        assert!(settings.applies_to(475));
        let off = PhysicsSettings::parse("[physics]\nenabled = false\n").0;
        assert!(!off.applies_to(475));
    }

    #[test]
    fn the_listed_models_or_every_one() {
        let on = PhysicsSettings::parse("[physics]\nenabled = true\n").0;
        assert!(on.applies_to(475) && on.applies_to(439));
        assert!(!on.applies_to(411) && !on.applies_to(-1));
        let all = PhysicsSettings::parse("[physics]\nenabled = true\nmodels = []\n").0;
        assert!(all.applies_to(411));
    }

    #[test]
    fn the_settings_are_read_and_bad_ones_reported() {
        let (settings, warnings) = PhysicsSettings::parse(
            "[physics]\nenabled = true\nmodels = [411]\ngrip = 1.5\nstiffness = 1\nanti_roll = 0.5\n",
        );
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(
            settings,
            PhysicsSettings {
                enabled: true,
                models: vec![411],
                grip: 1.5,
                anti_roll: 0.5,
                ..PhysicsSettings::default()
            }
        );
        let (settings, warnings) = PhysicsSettings::parse(
            "[physics]\nenabled = 1\nmodels = [\"sabre\"]\ngrip = 9\nspin = 1\n",
        );
        assert_eq!(settings, PhysicsSettings::default());
        assert_eq!(warnings.len(), 4, "{warnings:?}");
    }
}
