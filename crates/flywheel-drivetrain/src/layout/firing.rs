/// When one cylinder of an engine fires, and how its exhaust gets out: what an engine sound is
/// made from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Firing {
    /// When it fires, in turns of the 4-stroke cycle (two turns of the crankshaft), 0 to 1.
    pub at: f32,
    /// How much longer its exhaust takes to reach the collector than the shortest, s.
    pub header: f32,
    /// How loud its exhaust is heard, 1 as loud as the loudest.
    pub level: f32,
}

impl Firing {
    /// A cylinder firing at `at`, with the short header and full level.
    #[must_use]
    pub fn at(at: f32) -> Self {
        Self {
            at,
            header: 0.0,
            level: 1.0,
        }
    }

    /// The `n`th of `count` cylinders that fire at even intervals.
    #[must_use]
    pub fn even(n: u32, count: u32) -> Self {
        Self::at(n as f32 / count as f32)
    }

    /// The same, on the bank whose exhaust takes `header` seconds longer and is heard at `level`.
    #[must_use]
    pub fn on_far_bank(self, header: f32, level: f32) -> Self {
        Self {
            header,
            level,
            ..self
        }
    }
}
