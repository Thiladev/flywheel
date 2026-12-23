//! An engine sound with its top taken off.
//!
//! The harmonics of the synthesizer go up to 5 kHz and all of them are exact multiples of the
//! firing frequency, which is what makes it buzz like a saw. A low-pass filter on the output takes
//! the buzz out and leaves the body of the note.

use crate::{EngineState, EngineVoice, LowPass};

/// Another engine sound, through a low-pass filter.
#[derive(Clone, Debug)]
pub struct Softened<V> {
    inner: V,
    filter: LowPass,
}

impl<V: EngineVoice> Softened<V> {
    /// `inner`, played at `sample_rate` Hz, with nothing above about `cutoff` Hz.
    #[must_use]
    pub fn new(inner: V, sample_rate: f64, cutoff: f64) -> Self {
        Self {
            inner,
            filter: LowPass::new(sample_rate, cutoff),
        }
    }
}

impl<V: EngineVoice> EngineVoice for Softened<V> {
    fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        self.inner.render(state, out);
        for sample in out {
            *sample = self.filter.next(f64::from(*sample)) as f32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EngineSound, EngineSoundSpec};

    const RATE: f64 = 44_100.0;

    fn engine() -> EngineSound {
        EngineSound::new(
            RATE,
            EngineSoundSpec {
                cylinders: 8,
                idle_rpm: 800.0,
                redline_rpm: 6500.0,
            },
        )
        .unwrap()
    }

    /// How much the signal changes from one sample to the next: high-frequency content.
    fn roughness(samples: &[f32]) -> f64 {
        samples
            .windows(2)
            .map(|pair| f64::from(pair[1] - pair[0]).powi(2))
            .sum::<f64>()
            / samples.len() as f64
    }

    #[test]
    fn the_top_is_taken_off_the_sound() {
        let state = EngineState {
            rpm: 5000.0,
            load: 1.0,
            running: true,
            limiter: false,
            starter: false,
            gear: 0,
            speed: 0.0,
            level: 1.0,
        };
        let mut plain = engine();
        let mut softened = Softened::new(engine(), RATE, 1800.0);
        let mut a = vec![0.0; 44_100];
        let mut b = vec![0.0; 44_100];
        plain.render(&state, &mut a);
        softened.render(&state, &mut b);
        assert!(b.iter().all(|s| s.is_finite()));
        assert!(
            roughness(&b[22_050..]) < 0.5 * roughness(&a[22_050..]),
            "{} against {}",
            roughness(&b[22_050..]),
            roughness(&a[22_050..])
        );
    }
}
