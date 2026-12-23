use super::{
    GAS_RATE,
    biquad::Biquad,
    microphone::{Microphone, Sources},
};

/// From the driver's seat: through the bulkhead, with the body's boom.
#[derive(Debug)]
pub(crate) struct CabinMic {
    wall: [Biquad; 2],
    boom: [Biquad; 2],
    intake: Biquad,
    mechanical: Biquad,
}

impl Default for CabinMic {
    fn default() -> Self {
        let rate = f64::from(GAS_RATE);
        Self {
            wall: [Biquad::lowpass(620.0, 0.6, rate); 2],
            boom: [Biquad::bandpass(95.0, 0.9, rate); 2],
            intake: Biquad::lowpass(1500.0, 0.6, rate),
            mechanical: Biquad::lowpass(1400.0, 0.6, rate),
        }
    }
}

impl Microphone for CabinMic {
    fn mix(&mut self, s: Sources) -> (f64, f64) {
        let through = 1.2 * self.intake.run(s[2]) + 1.2 * self.mechanical.run(s[3]) + 0.10 * s[2];
        let mut left = self.wall[0].run(s[0]) * 0.85 + 0.05 * s[0] + through;
        let mut right = self.wall[1].run(s[1]) * 0.85 + 0.05 * s[1] + through;
        left += 0.9 * self.boom[0].run(left);
        right += 0.9 * self.boom[1].run(right);
        (left, right)
    }

    fn space(&self) -> f64 {
        0.05
    }
}
