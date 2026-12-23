/// The original's xorshift noise.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rng(u32);

impl Default for Rng {
    fn default() -> Self {
        Self(0x9E37_79B9)
    }
}

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0
    }

    /// 0 to 1.
    pub(crate) fn uni(&mut self) -> f64 {
        f64::from(self.next()) * (1.0 / 4_294_967_296.0)
    }

    /// -1 to 1.
    pub(crate) fn bi(&mut self) -> f64 {
        self.uni() * 2.0 - 1.0
    }

    pub(crate) fn gauss(&mut self) -> f64 {
        (self.uni() + self.uni() + self.uni() + self.uni() - 2.0) * 1.732
    }
}
