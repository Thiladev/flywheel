use core::f64::consts::TAU;

/// A one-pole low-pass filter: a running average that follows the input with a delay.
#[derive(Clone, Debug)]
pub(crate) struct OnePole {
    alpha: f32,
    last: f32,
}

impl OnePole {
    /// A filter at `cutoff` Hz for sound at `sample_rate` Hz.
    pub(crate) fn new(sample_rate: f64, cutoff: f64) -> Self {
        let step = TAU * cutoff / sample_rate;
        Self {
            alpha: (step / (step + 1.0)) as f32,
            last: 0.0,
        }
    }

    pub(crate) fn next(&mut self, sample: f32) -> f32 {
        self.last += (sample - self.last) * self.alpha;
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_settles_on_a_steady_input_and_smooths_a_fast_one() {
        let mut filter = OnePole::new(44_100.0, 100.0);
        let settled = (0..5000).map(|_| filter.next(1.0)).last().unwrap();
        assert!((settled - 1.0).abs() < 0.01);
        let mut filter = OnePole::new(44_100.0, 100.0);
        let peak = (0..5000)
            .map(|n| filter.next(if n % 2 == 0 { 1.0 } else { -1.0 }))
            .fold(0.0f32, |a, b| a.max(b.abs()));
        assert!(peak < 0.1, "{peak}");
    }
}
