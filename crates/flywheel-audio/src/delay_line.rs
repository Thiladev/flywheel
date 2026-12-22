/// A fixed delay: what is pushed comes out of `pop` one sample fewer than the length later (the
/// way the pipe lengths of the model this is after were tuned).
///
/// Used the way the waveguide needs it: `pop`, work with the sample, `push` the new one, then
/// `advance`.
#[derive(Clone, Debug)]
pub(crate) struct DelayLine {
    samples: Vec<f32>,
    position: usize,
}

impl DelayLine {
    /// A delay of `length` samples, at least one.
    pub(crate) fn new(length: usize) -> Self {
        Self {
            samples: vec![0.0; length.max(1)],
            position: 0,
        }
    }

    /// The sample pushed `length - 1` samples ago.
    pub(crate) fn pop(&self) -> f32 {
        self.samples[(self.position + 1) % self.samples.len()]
    }

    /// Sets the sample that comes out `length` samples from now.
    pub(crate) fn push(&mut self, sample: f32) {
        let length = self.samples.len();
        self.samples[self.position % length] = sample;
    }

    pub(crate) fn advance(&mut self) {
        self.position = (self.position + 1) % self.samples.len();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sample_comes_out_one_short_of_the_length() {
        let mut line = DelayLine::new(3);
        let mut out = Vec::new();
        for n in 0..8 {
            out.push(line.pop());
            line.push(if n == 0 { 1.0 } else { 0.0 });
            line.advance();
        }
        assert_eq!(out.iter().position(|&x| x == 1.0), Some(2));
    }
}
