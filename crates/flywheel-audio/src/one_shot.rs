use crate::Recording;

/// A recording that plays once when asked to.
#[derive(Clone, Debug)]
pub(crate) struct OneShot {
    pub(crate) recording: Recording,
    pub(crate) position: Option<f64>,
}

impl OneShot {
    pub(crate) fn start(&mut self) {
        self.position = Some(0.0);
    }

    pub(crate) fn next(&mut self, step: f64) -> f32 {
        let Some(position) = self.position else {
            return 0.0;
        };
        if position >= (self.recording.samples.len() - 1) as f64 {
            self.position = None;
            return 0.0;
        }
        self.position = Some(position + step);
        self.recording.at(position)
    }
}
