use super::{EngineLayout, Firing};

/// A rotary's ports open and shut fast into a short exhaust, which makes it sharp and buzzy.
const PIPE_LENGTH: f32 = 0.55;

/// A Wankel engine: `cylinders` is the number of firings in two turns of the output shaft.
#[derive(Clone, Copy, Debug, Default)]
pub struct RotaryLayout;

impl EngineLayout for RotaryLayout {
    fn id(&self) -> &'static str {
        "rotary"
    }

    fn firings(&self, cylinders: u32) -> Vec<Firing> {
        (0..cylinders).map(|n| Firing::even(n, cylinders)).collect()
    }

    fn pipe_length(&self) -> f32 {
        PIPE_LENGTH
    }
}
