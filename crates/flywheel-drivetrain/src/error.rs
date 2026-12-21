//! Configuration errors.

use core::fmt;

/// A configuration the simulation cannot run with (a negative inertia, an unsorted curve, ...).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigError(&'static str);

impl ConfigError {
    /// What is wrong, as a short sentence.
    #[must_use]
    pub fn message(&self) -> &'static str {
        self.0
    }
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "invalid drivetrain configuration: {}", self.0)
    }
}

impl std::error::Error for ConfigError {}

/// `Ok` when `condition` holds, otherwise a [`ConfigError`] with `message`.
pub(crate) fn ensure(condition: bool, message: &'static str) -> Result<(), ConfigError> {
    if condition {
        Ok(())
    } else {
        Err(ConfigError(message))
    }
}

/// True when `value` is finite and strictly positive.
pub(crate) fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}
