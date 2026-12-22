use super::{EngineLayout, Firing};

/// The far bank of a V: its exhaust has further to go and is a little muffled.
const HEADER: f32 = 0.000_8;
const LEVEL: f32 = 0.8;

/// Two banks in a V, firing in turns: a flat-plane V8, and the sound of a V6, V10 or V12. A
/// V-twin and a V4 fire unevenly, which is what they sound like.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlatPlaneVLayout;

impl EngineLayout for FlatPlaneVLayout {
    fn id(&self) -> &'static str {
        "flat-plane-v"
    }

    fn firings(&self, cylinders: u32) -> Vec<Firing> {
        match cylinders {
            // A 45 degree V-twin: 315 and 405 degrees apart.
            2 => vec![
                Firing::at(0.0),
                Firing::at(0.4375).on_far_bank(HEADER, LEVEL),
            ],
            // A 90 degree V4 with a 180 degree crank.
            4 => vec![
                Firing::at(0.0),
                Firing::at(0.25).on_far_bank(HEADER, LEVEL),
                Firing::at(0.625).on_far_bank(HEADER, LEVEL),
                Firing::at(0.875),
            ],
            _ => (0..cylinders)
                .map(|n| {
                    let firing = Firing::even(n, cylinders);
                    if n % 2 == 0 {
                        firing
                    } else {
                        firing.on_far_bank(HEADER, LEVEL)
                    }
                })
                .collect(),
        }
    }
}
