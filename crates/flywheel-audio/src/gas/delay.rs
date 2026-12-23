/// A delay line that can be read between samples.
#[derive(Clone, Debug, Default)]
pub(crate) struct Delay {
    buffer: Vec<f32>,
    mask: usize,
    write: usize,
}

impl Delay {
    pub(crate) fn new(max_samples: f64) -> Self {
        let mut n = 16;
        while n < max_samples as usize + 8 {
            n <<= 1;
        }
        Self {
            buffer: vec![0.0; n],
            mask: n - 1,
            write: 0,
        }
    }

    pub(crate) fn write(&mut self, x: f64) {
        self.buffer[self.write & self.mask] = x as f32;
        self.write = self.write.wrapping_add(1);
    }

    /// What was written `d` samples ago, `d` at least 1.
    pub(crate) fn read(&self, d: f64) -> f64 {
        let i = d as usize;
        let f = d - i as f64;
        let at = self.write.wrapping_sub(i);
        f64::from(self.buffer[at & self.mask]) * (1.0 - f)
            + f64::from(self.buffer[at.wrapping_sub(1) & self.mask]) * f
    }
}
