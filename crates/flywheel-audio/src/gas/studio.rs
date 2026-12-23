//! From the simulation's signals to what is played: down to the output rate, the microphones,
//! a little space around them and a recorder's level control.

use core::f64::consts::PI;

use super::{
    GAS_RATE,
    delay::Delay,
    gas_core::Signals,
    microphone::{Microphone, Sources},
    one_pole::OnePole,
};

/// Length of the filter that takes the simulation down to the output rate.
const TAPS: usize = 47;
/// The original's volume.
const VOLUME: f64 = 0.8;

#[derive(Debug)]
pub(crate) struct Studio {
    microphone: Box<dyn Microphone>,
    fir: [f64; TAPS],
    history: [[f64; TAPS]; 4],
    at: usize,
    /// Delay lines feeding each other, and their lengths.
    space: [Delay; 4],
    lengths: [f64; 4],
    damping: [OnePole; 4],
    ground: [Delay; 2],
    offset: [OnePole; 2],
    power: f64,
    gain: f64,
}

/// Clean to 0.6, then rounds off.
fn limit(x: f64) -> f64 {
    let a = x.abs();
    if a <= 0.6 {
        return x;
    }
    (0.6 + 0.38 * ((a - 0.6) / 0.38).tanh()).copysign(x)
}

/// A half-band low-pass.
fn taps() -> [f64; TAPS] {
    let last = (TAPS - 1) as f64;
    let mut fir = [0.0; TAPS];
    for (i, h) in fir.iter_mut().enumerate() {
        let x = i as f64 - last / 2.0;
        *h = if x == 0.0 {
            0.46
        } else {
            (PI * 0.46 * x).sin() / (PI * x)
        };
        *h *= 0.42 - 0.5 * (2.0 * PI * i as f64 / last).cos()
            + 0.08 * (4.0 * PI * i as f64 / last).cos();
    }
    let sum: f64 = fir.iter().sum();
    fir.map(|h| h / sum)
}

impl Studio {
    pub(crate) fn new(microphone: Box<dyn Microphone>) -> Self {
        let rate = f64::from(GAS_RATE);
        let lengths = [0.0297, 0.0371, 0.0411, 0.0437].map(|seconds| seconds * rate);
        Self {
            microphone,
            fir: taps(),
            history: [[0.0; TAPS]; 4],
            at: 0,
            space: lengths.map(Delay::new),
            lengths,
            damping: [OnePole::new(2600.0, rate); 4],
            ground: [Delay::new(400.0), Delay::new(400.0)],
            offset: [OnePole::new(30.0, rate); 2],
            power: 0.0,
            gain: 0.3,
        }
    }

    /// Takes one step of the simulation; two make an output sample.
    pub(crate) fn hear(&mut self, s: Signals) {
        for (history, value) in
            self.history
                .iter_mut()
                .zip([s.left, s.right, s.intake, s.mechanical])
        {
            history[self.at] = value;
        }
        self.at = (self.at + 1) % TAPS;
    }

    /// The next output sample, left and right.
    pub(crate) fn frame(&mut self) -> (f64, f64) {
        let mut sources: Sources = [0.0; 4];
        for i in 0..TAPS {
            let j = (self.at + i) % TAPS;
            for (source, history) in sources.iter_mut().zip(&self.history) {
                *source += self.fir[i] * history[j];
            }
        }
        let (mut left, mut right) = self.microphone.mix(sources);

        // A reflection off the ground, then a small diffuse space.
        self.ground[0].write(left);
        self.ground[1].write(right);
        if let Some((l, r)) = self.microphone.ground() {
            left += 0.30 * self.ground[0].read(l);
            right += 0.30 * self.ground[1].read(r);
        }
        let mut f = [0.0; 4];
        for (i, out) in f.iter_mut().enumerate() {
            *out = self.damping[i].lp(self.space[i].read(self.lengths[i])) * 0.80;
        }
        let sum: f64 = f.iter().sum();
        for (i, line) in self.space.iter_mut().enumerate() {
            line.write(if i & 1 == 1 { right } else { left } * 0.5 + f[i] - 0.5 * sum);
        }
        let wet = self.microphone.space();
        left += wet * (f[0] + f[2] - f[3]) * 1.4;
        right += wet * (f[1] + f[3] - f[2]) * 1.4;
        left = self.offset[0].hp(left);
        right = self.offset[1].hp(right);

        // A recorder's level control: idle stays audible, full throttle does not clip.
        let power = 0.5 * (left * left + right * right);
        self.power += if power > self.power { 0.0009 } else { 0.0001 } * (power - self.power);
        let level = self.power.sqrt() + 1e-4;
        let wanted = (level / 0.9).powf(-0.55) * 0.24;
        self.gain += 0.002 * (wanted.min(1.6) - self.gain);
        let gain = self.gain * VOLUME * 1.15;
        (limit(left * gain), limit(right * gain))
    }
}
