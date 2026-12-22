//! How an engine's cylinders are arranged. The simulation does not care; an engine sound does:
//! when the cylinders fire and how long their exhaust takes to get out. Each arrangement is a
//! type of its own.

use core::fmt::Debug;

mod firing;
mod flat;
mod flat_plane_v;
mod inline;
mod rotary;
mod v;

pub use firing::Firing;
pub use flat::FlatLayout;
pub use flat_plane_v::FlatPlaneVLayout;
pub use inline::InlineLayout;
pub use rotary::RotaryLayout;
pub use v::VLayout;

/// An arrangement of cylinders.
pub trait EngineLayout: Debug + Send + Sync {
    /// Its name, as data files write it. No two layouts have the same one.
    fn id(&self) -> &'static str;

    /// The firings of one cycle of an engine of `cylinders` cylinders, one for each cylinder.
    fn firings(&self, cylinders: u32) -> Vec<Firing>;

    /// How long its exhaust pipes are against an ordinary engine's of the same revs.
    fn pipe_length(&self) -> f32 {
        1.0
    }
}

impl PartialEq for dyn EngineLayout {
    fn eq(&self, other: &Self) -> bool {
        self.id() == other.id()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LAYOUTS: [&dyn EngineLayout; 5] = [
        &InlineLayout,
        &VLayout,
        &FlatPlaneVLayout,
        &FlatLayout,
        &RotaryLayout,
    ];

    #[test]
    fn every_cylinder_fires_once_a_cycle() {
        for layout in LAYOUTS {
            for cylinders in 1..=12 {
                let firings = layout.firings(cylinders);
                assert_eq!(firings.len(), cylinders as usize, "{}", layout.id());
                assert!(
                    firings.iter().all(|f| (0.0..1.0).contains(&f.at)),
                    "{} {cylinders}: {firings:?}",
                    layout.id()
                );
            }
        }
    }

    #[test]
    fn layouts_are_told_apart_by_their_names() {
        for (i, a) in LAYOUTS.iter().enumerate() {
            for (j, b) in LAYOUTS.iter().enumerate() {
                assert_eq!(*a == *b, i == j, "{} and {}", a.id(), b.id());
            }
        }
    }

    #[test]
    fn a_cross_plane_v8_fires_unevenly_on_each_side() {
        let far = |layout: &dyn EngineLayout| {
            layout
                .firings(8)
                .iter()
                .map(|f| f.header > 0.0)
                .collect::<Vec<_>>()
        };
        let in_turns: Vec<bool> = (0..8).map(|n| n % 2 == 1).collect();
        assert_eq!(far(&FlatPlaneVLayout), in_turns);
        assert_ne!(far(&VLayout), in_turns);
        // With another number of cylinders, a V is a plain V.
        assert_eq!(VLayout.firings(6), FlatPlaneVLayout.firings(6));
    }
}
