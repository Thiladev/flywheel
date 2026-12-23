use super::microphone::{Microphone, Sources};

#[derive(Debug, Default)]
pub(crate) struct OutsideMic;

impl Microphone for OutsideMic {
    fn mix(&mut self, s: Sources) -> (f64, f64) {
        (
            s[0] + 0.55 * s[2] + 0.8 * s[3],
            s[1] + 0.55 * s[2] + 0.8 * s[3],
        )
    }

    fn space(&self) -> f64 {
        0.16
    }

    fn ground(&self) -> Option<(f64, f64)> {
        Some((173.0, 191.0))
    }
}
