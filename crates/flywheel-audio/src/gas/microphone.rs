use core::fmt::Debug;

/// The four signals of the engine at the output rate: the exhaust's two sides, the intake and
/// the block.
pub(crate) type Sources = [f64; 4];

/// Where the engine is heard from.
pub trait Microphone: Debug + Send {
    /// Left and right of what is heard directly.
    fn mix(&mut self, sources: Sources) -> (f64, f64);

    /// How much of the space around it comes back.
    fn space(&self) -> f64;

    /// What comes back off the ground `left` and `right` samples late, if the ground is heard.
    fn ground(&self) -> Option<(f64, f64)> {
        None
    }
}

/// One of the places to listen from, as a setting names it.
#[derive(Debug)]
pub struct MicPosition {
    pub id: &'static str,
    pub build: fn() -> Box<dyn Microphone>,
}
