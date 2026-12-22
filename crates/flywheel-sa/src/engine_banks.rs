//! The game's engine sound banks, by name (phase 7).
//!
//! The table is kept in `data/engine_banks.toml`: for each name an engine can give as its `sound`,
//! the bank of the player's car and the bank used for idling, as the game numbers its banks.

use std::collections::HashMap;

const TABLE: &str = include_str!("../data/engine_banks.toml");

/// The two banks of an engine sound.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EngineBanks {
    /// The bank for the player's car: pulling, cruising and lifting off.
    pub player: usize,
    /// The bank that has the idle loop.
    pub dummy: usize,
}

/// The banks of every engine sound.
#[derive(Clone, Debug, Default)]
pub struct EngineBankTable {
    sounds: HashMap<String, EngineBanks>,
}

impl EngineBankTable {
    /// The built-in table.
    ///
    /// # Panics
    /// If the built-in file is broken, which a test catches.
    #[must_use]
    pub fn built_in() -> Self {
        Self::parse(TABLE).expect("the built-in engine bank table")
    }

    /// Reads a table from text.
    ///
    /// # Errors
    /// When the text is not a `[sounds]` table of `name = [player, dummy]`.
    pub fn parse(text: &str) -> Result<Self, String> {
        let table: toml::Table = text.parse().map_err(|e: toml::de::Error| e.to_string())?;
        let Some(toml::Value::Table(sounds)) = table.get("sounds") else {
            return Err("there is no [sounds] table".to_owned());
        };
        let mut parsed = HashMap::new();
        for (name, value) in sounds {
            let banks = value
                .as_array()
                .filter(|banks| banks.len() == 2)
                .and_then(|banks| {
                    let id = |v: &toml::Value| usize::try_from(v.as_integer()?).ok();
                    Some(EngineBanks {
                        player: id(&banks[0])?,
                        dummy: id(&banks[1])?,
                    })
                })
                .ok_or_else(|| format!("sound {name} needs [player bank, dummy bank]"))?;
            parsed.insert(name.clone(), banks);
        }
        Ok(Self { sounds: parsed })
    }

    /// The banks of the sound called `name`, if there is one.
    #[must_use]
    pub fn for_sound(&self, name: &str) -> Option<EngineBanks> {
        self.sounds.get(name).copied()
    }

    /// How many sounds there are.
    #[must_use]
    pub fn len(&self) -> usize {
        self.sounds.len()
    }

    /// Whether there are none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.sounds.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_built_in_table_has_the_game_engines() {
        let table = EngineBankTable::built_in();
        assert!(table.len() >= 30, "{}", table.len());
        assert_eq!(
            table.for_sound("cutlass"),
            Some(EngineBanks {
                player: 46,
                dummy: 45
            })
        );
        assert_eq!(table.for_sound("90s").map(|b| b.player), Some(8));
        assert_eq!(table.for_sound("no such engine"), None);
    }

    #[test]
    fn a_bad_table_is_refused() {
        assert!(EngineBankTable::parse("nothing = 1").is_err());
        assert!(EngineBankTable::parse("[sounds]\ncutlass = [1]").is_err());
        assert!(EngineBankTable::parse("[sounds]\ncutlass = [1, -2]").is_err());
        assert!(EngineBankTable::parse("[sounds]\ncutlass = [3, 2]").is_ok());
    }
}
