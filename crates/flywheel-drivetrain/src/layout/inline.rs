use super::{EngineLayout, Firing};

/// Cylinders in a row: they fire at even intervals into equal pipes, which sounds smooth.
#[derive(Clone, Copy, Debug, Default)]
pub struct InlineLayout;

impl EngineLayout for InlineLayout {
    fn id(&self) -> &'static str {
        "inline"
    }

    fn firings(&self, cylinders: u32) -> Vec<Firing> {
        (0..cylinders).map(|n| Firing::even(n, cylinders)).collect()
    }
}
