use crate::EngineState;

/// An engine sound, whatever it is made of: told what the engine is doing, it fills buffers.
pub trait EngineVoice: Send {
    /// Fills `out` with the next samples of the sound for `state`.
    fn render(&mut self, state: &EngineState, out: &mut [f32]);

    /// Fills `out` with the next samples in stereo, left and right in turn. A voice with one
    /// channel is the same on both.
    fn render_stereo(&mut self, state: &EngineState, out: &mut [f32]) {
        let frames = out.len() / 2;
        self.render(state, &mut out[..frames]);
        // From the back, so that no sample is overwritten before it is spread.
        for i in (0..frames).rev() {
            out[2 * i + 1] = out[i];
            out[2 * i] = out[i];
        }
    }
}
