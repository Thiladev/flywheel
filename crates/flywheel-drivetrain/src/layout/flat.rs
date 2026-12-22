use super::{EngineLayout, Firing};

/// Headers of unequal length on a flat-four: two pulses arrive early and two late, which is the
/// rumble of a boxer.
const FOUR_HEADER: f32 = 0.002_8;
const HEADER: f32 = 0.000_4;
const LEVEL: f32 = 0.75;

/// Two banks lying flat, opposite each other.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlatLayout;

impl EngineLayout for FlatLayout {
    fn id(&self) -> &'static str {
        "flat"
    }

    fn firings(&self, cylinders: u32) -> Vec<Firing> {
        (0..cylinders)
            .map(|n| {
                let firing = Firing::even(n, cylinders);
                if cylinders == 4 && n >= 2 {
                    firing.on_far_bank(FOUR_HEADER, LEVEL)
                } else if cylinders != 4 && n % 2 == 1 {
                    firing.on_far_bank(HEADER, LEVEL)
                } else {
                    firing
                }
            })
            .collect()
    }
}
