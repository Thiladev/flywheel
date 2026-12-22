use crate::DelayLine;

/// At this amplitude a waveguide starts to squash what passes through it, so that a pipe whose
/// reflections add up cannot run away.
const MAX_AMPLITUDE: f32 = 20.0;

/// A pipe: a wave going one way down it and another coming back, each delayed by the length of
/// the pipe, with a share of each reflected at the ends.
///
/// `alpha` is the reflection at the first end and `beta` at the second. A reflection of 1 is a
/// closed end, 0 an open one that lets everything out (into the next pipe, or into the air).
#[derive(Clone, Debug)]
pub(crate) struct WaveGuide {
    forward: DelayLine,
    backward: DelayLine,
    pub(crate) alpha: f32,
    pub(crate) beta: f32,
    backward_out: f32,
    forward_out: f32,
}

/// What came out of both ends of a waveguide.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Popped {
    /// At the first end, after what the end reflected.
    pub(crate) first: f32,
    /// At the second end.
    pub(crate) second: f32,
}

fn squash(sample: f32) -> f32 {
    let size = sample.abs();
    if size > MAX_AMPLITUDE {
        sample.signum() * (-1.0 / (size - MAX_AMPLITUDE + 1.0) + 1.0 + MAX_AMPLITUDE)
    } else {
        sample
    }
}

impl WaveGuide {
    /// A pipe whose sound takes `delay` samples to go from one end to the other.
    pub(crate) fn new(delay: usize, alpha: f32, beta: f32) -> Self {
        Self {
            forward: DelayLine::new(delay),
            backward: DelayLine::new(delay),
            alpha,
            beta,
            backward_out: 0.0,
            forward_out: 0.0,
        }
    }

    /// What arrives at the two ends now.
    pub(crate) fn pop(&mut self) -> Popped {
        self.backward_out = squash(self.backward.pop());
        self.forward_out = squash(self.forward.pop());
        Popped {
            first: self.backward_out * (1.0 - self.alpha.abs()),
            second: self.forward_out * (1.0 - self.beta.abs()),
        }
    }

    /// Puts sound into the two ends, on top of what the ends reflect, and moves on one sample.
    pub(crate) fn push(&mut self, into_first: f32, into_second: f32) {
        self.forward
            .push(self.backward_out * self.alpha + into_first);
        self.backward
            .push(self.forward_out * self.beta + into_second);
        self.forward.advance();
        self.backward.advance();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_open_pipe_passes_a_pulse_through_once() {
        let mut pipe = WaveGuide::new(5, 0.0, 0.0);
        let mut at_second_end = Vec::new();
        for n in 0..12 {
            let popped = pipe.pop();
            at_second_end.push(popped.second);
            pipe.push(if n == 0 { 1.0 } else { 0.0 }, 0.0);
        }
        let heard: Vec<usize> = (0..12).filter(|&n| at_second_end[n] > 0.5).collect();
        assert_eq!(heard.len(), 1, "{at_second_end:?}");
    }

    #[test]
    fn a_closed_end_sends_the_pulse_back() {
        let mut pipe = WaveGuide::new(4, 0.0, 1.0);
        let mut at_first_end = Vec::new();
        for n in 0..20 {
            let popped = pipe.pop();
            at_first_end.push(popped.first);
            pipe.push(if n == 0 { 1.0 } else { 0.0 }, 0.0);
        }
        // Out through the closed end it cannot go: it comes back to the first end.
        assert!(at_first_end.iter().any(|&x| x > 0.5), "{at_first_end:?}");
    }

    #[test]
    fn a_runaway_pipe_is_held() {
        assert!(squash(1000.0) < 22.0);
        assert!((squash(3.0) - 3.0).abs() < 1e-6);
    }
}
