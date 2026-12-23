//! Pipes: one-dimensional pressure waves running in both directions.

use super::{SR, clamp, delay::Delay, one_pole::OnePole};

#[derive(Clone, Debug, Default)]
pub(crate) struct Pipe {
    /// Runs away from the engine, and back.
    forward: Delay,
    backward: Delay,
    /// Wall friction eats the high frequencies.
    loss_forward: OnePole,
    loss_backward: OnePole,
    /// Travel time, samples.
    travel: f64,
    /// Impedance and admittance.
    pub(crate) z: f64,
    pub(crate) y: f64,
    /// Broadband loss.
    gain: f64,
    /// Wave steepening: loud peaks travel faster.
    steepness: f64,
    shift: f64,
    /// What arrives at the far end and at the engine end.
    pub(crate) out_far: f64,
    pub(crate) out_near: f64,
}

/// What a pipe is made of.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PipeShape {
    /// Metres and square metres.
    pub(crate) length: f64,
    pub(crate) area: f64,
    /// Speed of sound, m/s, and density of the gas in it.
    pub(crate) speed: f64,
    pub(crate) density: f64,
    /// Hz.
    pub(crate) loss_cutoff: f64,
    pub(crate) gain: f64,
    pub(crate) steepness: f64,
}

impl Pipe {
    pub(crate) fn new(shape: PipeShape) -> Self {
        let z = shape.density * shape.speed / shape.area;
        let travel = (shape.length / shape.speed * SR).max(3.0);
        Self {
            forward: Delay::new(travel * 1.5 + 8.0),
            backward: Delay::new(travel * 1.5 + 8.0),
            loss_forward: OnePole::new(shape.loss_cutoff, SR),
            loss_backward: OnePole::new(shape.loss_cutoff, SR),
            travel,
            z,
            y: 1.0 / z,
            gain: shape.gain,
            steepness: shape.steepness,
            shift: 0.0,
            out_far: 0.0,
            out_near: 0.0,
        }
    }

    /// Brings the waves to the ends. `speed` is the speed of sound relative to the ordinary
    /// (hot gas is faster).
    pub(crate) fn arrive(&mut self, speed: f64) {
        let d = self.travel / speed;
        // Crests catch up with troughs and form shock fronts.
        let k = clamp(self.out_far * 8.9e-6 * self.steepness, -0.14, 0.14);
        self.shift += 0.25 * (k - self.shift);
        let far = self.forward.read((d * (1.0 - self.shift)).max(1.0));
        self.out_far = self.loss_forward.lp(far) * self.gain;
        let near = self.backward.read(d.max(1.0));
        self.out_near = self.loss_backward.lp(near) * self.gain;
    }

    pub(crate) fn send(&mut self, forward: f64, backward: f64) {
        self.forward.write(forward);
        self.backward.write(backward);
    }
}
