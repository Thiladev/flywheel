use core::fmt;

/// A configuration an engine sound cannot run with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpecError(pub(crate) &'static str);

impl fmt::Display for SpecError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "invalid engine sound configuration: {}", self.0)
    }
}

impl std::error::Error for SpecError {}
