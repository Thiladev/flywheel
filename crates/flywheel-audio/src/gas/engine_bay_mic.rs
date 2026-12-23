use super::{
    GAS_RATE,
    biquad::Biquad,
    microphone::{Microphone, Sources},
};

/// Under the bonnet: the block and the intake close by, the exhaust behind them.
#[derive(Debug)]
pub(crate) struct EngineBayMic {
    exhaust: [Biquad; 2],
}

impl Default for EngineBayMic {
    fn default() -> Self {
        Self {
            exhaust: [Biquad::lowpass(1500.0, 0.6, f64::from(GAS_RATE)); 2],
        }
    }
}

impl Microphone for EngineBayMic {
    fn mix(&mut self, s: Sources) -> (f64, f64) {
        let near = 1.5 * s[2] + 2.6 * s[3];
        (
            0.45 * self.exhaust[0].run(s[0]) + near,
            0.45 * self.exhaust[1].run(s[1]) + near,
        )
    }

    fn space(&self) -> f64 {
        0.10
    }
}
