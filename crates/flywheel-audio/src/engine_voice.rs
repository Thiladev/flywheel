use crate::EngineState;

/// An engine sound, whatever it is made of: told what the engine is doing, it fills buffers.
pub trait EngineVoice: Send {
    /// Fills `out` with the next samples of the sound for `state`.
    fn render(&mut self, state: &EngineState, out: &mut [f32]);
}
