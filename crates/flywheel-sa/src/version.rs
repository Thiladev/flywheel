//! Which GTA: San Andreas executable we were loaded into.

use std::fmt;

/// Supported executables. Both are PC 1.0 US.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GameVersion {
    UsCompact,
    UsHoodlum,
}

impl GameVersion {
    /// Address of the first word of code in every 1.0 US executable.
    pub const CODE_START: usize = 0x40_1000;

    /// Identify the executable from the `u32` found at [`Self::CODE_START`].
    ///
    /// Values are from plugin-sdk. The Hoodlum one is the packed state, which is what is in
    /// memory when an ASI loader runs.
    pub const fn detect(first_code_word: u32) -> Option<Self> {
        match first_code_word {
            0x53EC_8B55 => Some(Self::UsCompact),
            0x1619_7BE9 => Some(Self::UsHoodlum),
            _ => None,
        }
    }
}

impl fmt::Display for GameVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::UsCompact => "1.0 US Compact",
            Self::UsHoodlum => "1.0 US Hoodlum",
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_supported_executables() {
        assert_eq!(
            GameVersion::detect(0x53EC_8B55),
            Some(GameVersion::UsCompact)
        );
        assert_eq!(
            GameVersion::detect(0x1619_7BE9),
            Some(GameVersion::UsHoodlum)
        );
    }

    #[test]
    fn rejects_anything_else() {
        assert_eq!(GameVersion::detect(0), None);
        assert_eq!(GameVersion::detect(0xDEAD_BEEF), None);
    }

    #[test]
    fn names_read_like_the_log_line() {
        assert_eq!(GameVersion::UsCompact.to_string(), "1.0 US Compact");
        assert_eq!(GameVersion::UsHoodlum.to_string(), "1.0 US Hoodlum");
    }
}
