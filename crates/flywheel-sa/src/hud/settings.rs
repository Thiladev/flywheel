use super::Corner;

const SCALE: (f64, f64) = (0.5, 3.0);

/// The `[hud]` section of `FlywheelSA.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HudSettings {
    /// The dials are drawn.
    pub show: bool,
    pub position: Corner,
    /// 1 is the ordinary size.
    pub scale: f32,
    /// The lines of text with the controls and the numbers are written too.
    pub text: bool,
}

impl Default for HudSettings {
    fn default() -> Self {
        Self {
            show: true,
            position: Corner::default(),
            scale: 1.0,
            text: false,
        }
    }
}

impl HudSettings {
    /// Reads the `[hud]` section of the settings file. Whatever it does not say keeps its
    /// default; what cannot be understood is described in the second result. A file that is not
    /// valid TOML gives the defaults (whoever reads the rest of it says so).
    #[must_use]
    pub fn parse(text: &str) -> (Self, Vec<String>) {
        let mut settings = Self::default();
        let mut warnings = Vec::new();
        let Ok(table) = text.parse::<toml::Table>() else {
            return (settings, warnings);
        };
        let Some(hud) = table.get("hud") else {
            return (settings, warnings);
        };
        let Some(hud) = hud.as_table() else {
            warnings.push("hud must be a [hud] section".to_owned());
            return (settings, warnings);
        };
        for (key, value) in hud {
            match key.as_str() {
                "show" => match value.as_bool() {
                    Some(show) => settings.show = show,
                    None => warnings.push("hud.show must be true or false".to_owned()),
                },
                "text" => match value.as_bool() {
                    Some(text) => settings.text = text,
                    None => warnings.push("hud.text must be true or false".to_owned()),
                },
                "position" => {
                    let corner = value
                        .as_str()
                        .and_then(|name| Corner::ALL.into_iter().find(|c| c.name() == name));
                    match corner {
                        Some(corner) => settings.position = corner,
                        None => warnings.push(
                            "hud.position must be bottom-right, bottom-left, top-right or top-left"
                                .to_owned(),
                        ),
                    }
                }
                "scale" => {
                    let scale = value
                        .as_float()
                        .or_else(|| value.as_integer().map(|n| n as f64));
                    match scale {
                        Some(n) if (SCALE.0..=SCALE.1).contains(&n) => settings.scale = n as f32,
                        _ => warnings.push("hud.scale must be a number from 0.5 to 3".to_owned()),
                    }
                }
                _ => warnings.push(format!("hud.{key} is not a known setting")),
            }
        }
        (settings, warnings)
    }
}
