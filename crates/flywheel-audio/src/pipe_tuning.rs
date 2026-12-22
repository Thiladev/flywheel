/// How rough the pipe model sounds. Each number is a share of what the model it is after has: 1
/// is that, 0 none. The default is much smoother than that model, chosen by ear: its own sound
/// was too gravelly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipeTuning {
    /// How much the crank's speed wanders at random, which makes the firings uneven in time.
    pub crank_wander: f32,
    /// How loud the hiss of the intake is.
    pub intake_hiss: f32,
    /// How different the cylinders' pipes are from each other. At 0 they are all alike.
    pub unevenness: f32,
}

impl Default for PipeTuning {
    fn default() -> Self {
        Self {
            crank_wander: 0.25,
            intake_hiss: 0.25,
            unevenness: 0.3,
        }
    }
}
