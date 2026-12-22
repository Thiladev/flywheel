use super::{EngineLayout, Firing, FlatPlaneVLayout};

const HEADER: f32 = 0.002_4;
const LEVEL: f32 = 0.6;
/// Which bank fires at each of the eight firings: unevenly on each side (the American V8's
/// 1-8-4-3-6-5-7-2), which is its burble.
const FAR_BANK: [bool; 8] = [false, true, true, false, true, false, false, true];

/// A V. With eight cylinders it has the cross-plane crank of the American V8s; with another
/// number its banks fire as [`FlatPlaneVLayout`]'s do.
#[derive(Clone, Copy, Debug, Default)]
pub struct VLayout;

impl EngineLayout for VLayout {
    fn id(&self) -> &'static str {
        "v"
    }

    fn firings(&self, cylinders: u32) -> Vec<Firing> {
        if cylinders as usize != FAR_BANK.len() {
            return FlatPlaneVLayout.firings(cylinders);
        }
        FAR_BANK
            .iter()
            .zip(0..)
            .map(|(&far, n)| {
                let firing = Firing::even(n, cylinders);
                if far {
                    firing.on_far_bank(HEADER, LEVEL)
                } else {
                    firing
                }
            })
            .collect()
    }
}
