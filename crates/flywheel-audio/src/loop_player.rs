use crate::Recording;

/// How long the end of a loop fades into its start, s (of the recording).
const LOOP_CROSSFADE: f64 = 0.06;

/// A recording that plays round and round.
#[derive(Clone, Debug)]
pub(crate) struct LoopPlayer {
    pub(crate) recording: Recording,
    position: f64,
}

impl LoopPlayer {
    pub(crate) fn new(recording: Recording) -> Self {
        let position = recording.loop_start as f64;
        Self {
            recording,
            position,
        }
    }

    /// The next sample, advancing by `step` samples of the recording.
    pub(crate) fn next(&mut self, step: f64) -> f32 {
        let recording = &self.recording;
        let length = recording.samples.len() as f64;
        let start = recording.loop_start as f64;
        // The end of the loop fades into the start of it, so that it has no click.
        let fade = (LOOP_CROSSFADE * recording.sample_rate).min((length - start) / 3.0);
        let fade_from = length - fade;
        let mut sample = recording.at(self.position);
        if self.position >= fade_from {
            let t = ((self.position - fade_from) / fade) as f32;
            let head = recording.at(start + (self.position - fade_from));
            sample = sample * (1.0 - t) + head * t;
        }
        self.position += step;
        if self.position >= length {
            self.position = start + fade + (self.position - length);
        }
        sample
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recording::tests::tone;

    const RATE: f64 = 44_100.0;

    #[test]
    fn a_loop_goes_round_without_a_click() {
        let mut player = LoopPlayer::new(tone(100.0, 0.5));
        let step = 22_050.0 / RATE;
        let samples: Vec<f32> = (0..(3.0 * RATE) as usize)
            .map(|_| player.next(step))
            .collect();
        // A tone of 100 Hz at 44.1 kHz and this level cannot move more than this in a sample.
        let limit = 2.0 * core::f32::consts::PI * 100.0 / RATE as f32 * 0.4;
        let worst = samples
            .windows(2)
            .map(|p| (p[1] - p[0]).abs())
            .fold(0.0, f32::max);
        assert!(worst < 1.6 * limit, "a step of {worst} against {limit}");
    }
}
