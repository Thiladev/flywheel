/// The longest step the spring is moved by at once, s, so that it behaves the same at any frame
/// rate.
const STEP: f64 = 1.0 / 240.0;

/// A damped spring: what a head on a neck does.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Spring {
    value: f64,
    speed: f64,
    /// Natural frequency, rad/s.
    frequency: f64,
    /// 1 does not overshoot.
    damping: f64,
}

impl Spring {
    pub(crate) const fn new(frequency: f64, damping: f64) -> Self {
        Self {
            value: 0.0,
            speed: 0.0,
            frequency,
            damping,
        }
    }

    /// A knock: changes its speed at once.
    pub(crate) fn kick(&mut self, speed: f64) {
        self.speed += speed;
    }

    /// Moves it for `dt` seconds towards `target`.
    pub(crate) fn advance(&mut self, target: f64, dt: f64) -> f64 {
        let steps = (dt / STEP).ceil().max(1.0);
        let step = dt / steps;
        for _ in 0..steps as u32 {
            let pull = self.frequency * self.frequency * (target - self.value);
            let drag = 2.0 * self.damping * self.frequency * self.speed;
            self.speed += (pull - drag) * step;
            self.value += self.speed * step;
        }
        self.value
    }
}
