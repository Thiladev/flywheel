/// The level every recording is brought to (RMS), so that loops recorded at different volumes
/// mix evenly.
const TARGET_RMS: f32 = 0.2;
/// The most a quiet recording is amplified by.
const MAX_GAIN: f32 = 12.0;
/// The least samples a recording must have.
const MIN_SAMPLES: usize = 64;

/// One recording, ready to play.
#[derive(Clone, Debug, PartialEq)]
pub struct Recording {
    pub(crate) samples: Vec<f32>,
    pub(crate) sample_rate: f64,
    /// Where playing comes back to at the end of a loop.
    pub(crate) loop_start: usize,
}

impl Recording {
    /// A recording of 16-bit samples at `sample_rate` Hz. If it loops, `loop_start` is the sample
    /// it comes back to. `None` if it is too short to use.
    #[must_use]
    pub fn new(samples: &[i16], sample_rate: u32, loop_start: Option<usize>) -> Option<Self> {
        if samples.len() < MIN_SAMPLES || sample_rate == 0 {
            return None;
        }
        let mut samples: Vec<f32> = samples.iter().map(|&s| f32::from(s) / 32768.0).collect();
        let mean = samples.iter().sum::<f32>() / samples.len() as f32;
        samples.iter_mut().for_each(|s| *s -= mean);
        let rms = (samples.iter().map(|s| s * s).sum::<f32>() / samples.len() as f32).sqrt();
        if rms > 0.0 {
            let gain = (TARGET_RMS / rms).min(MAX_GAIN);
            samples.iter_mut().for_each(|s| *s *= gain);
        }
        let loop_start = loop_start.filter(|&at| at < samples.len() / 2).unwrap_or(0);
        Some(Self {
            samples,
            sample_rate: f64::from(sample_rate),
            loop_start,
        })
    }

    /// The sample at a fractional position, between its neighbours.
    pub(crate) fn at(&self, position: f64) -> f32 {
        let last = self.samples.len() - 1;
        let floor = position.floor().max(0.0);
        let index = (floor as usize).min(last);
        let next = (index + 1).min(last);
        let fraction = (position - floor).clamp(0.0, 1.0) as f32;
        self.samples[index] + (self.samples[next] - self.samples[index]) * fraction
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A sine of `hz` that lasts a whole number of cycles, at 22.05 kHz.
    pub(crate) fn tone(hz: f64, seconds: f64) -> Recording {
        let rate = 22_050.0;
        let cycles = (hz * seconds).round();
        let length = (cycles / hz * rate) as usize;
        let samples: Vec<i16> = (0..length)
            .map(|n| {
                (8000.0 * (core::f64::consts::TAU * cycles * n as f64 / length as f64).sin()) as i16
            })
            .collect();
        Recording::new(&samples, 22_050, Some(0)).unwrap()
    }

    #[test]
    fn a_recording_that_is_too_short_is_refused() {
        assert!(Recording::new(&[1; 10], 18_000, None).is_none());
        assert!(Recording::new(&[1; 100], 0, None).is_none());
    }

    #[test]
    fn recordings_are_brought_to_the_same_level() {
        let quiet = Recording::new(
            &(0..1000)
                .map(|n| if n % 2 == 0 { 1500 } else { -1500 })
                .collect::<Vec<_>>(),
            18_000,
            None,
        )
        .unwrap();
        let loud = Recording::new(
            &(0..1000)
                .map(|n| if n % 2 == 0 { 9000 } else { -9000 })
                .collect::<Vec<_>>(),
            18_000,
            None,
        )
        .unwrap();
        let level = |r: &Recording| {
            (r.samples.iter().map(|s| s * s).sum::<f32>() / r.samples.len() as f32).sqrt()
        };
        assert!(
            (level(&quiet) - level(&loud)).abs() < 0.02,
            "{} {}",
            level(&quiet),
            level(&loud)
        );
    }
}
