//! The exhaust system: headers into collectors, pipe sections, tips, and the afterfire.

use super::{DT, clamp, gas_core::GasCore, one_pole::OnePole, pipe::Pipe};

/// One header pipe from a cylinder (or rotor) to its bank's collector.
#[derive(Clone, Debug, Default)]
pub(crate) struct Header {
    pub(crate) pipe: Pipe,
    pub(crate) flow: f64,
    pub(crate) last_flow: f64,
}

/// One side's exhaust from the collector to the tip.
#[derive(Clone, Debug, Default)]
pub(crate) struct Bank {
    pub(crate) pipes: Vec<Pipe>,
    pub(crate) headers: Vec<usize>,
    pub(crate) tip: OnePole,
    pub(crate) noise_high: OnePole,
    pub(crate) noise_low: OnePole,
    pub(crate) air: OnePole,
    /// Unburnt mixture, and the pop it is making.
    pub(crate) fuel: f64,
    pop: f64,
    pop_tail: f64,
    pop_amplitude: f64,
    pop_rise: f64,
    pop_time: f64,
    pub(crate) pan: (f64, f64),
    junction: f64,
    into: f64,
}

impl GasCore {
    /// Unburnt mixture lighting up in the hot exhaust: the pops and bangs.
    fn afterfire(&mut self, bank: &mut Bank) -> f64 {
        bank.fuel -= bank.fuel * DT * 1.6;
        if bank.pop < 0.02 {
            let unit = self.swept * 1.2;
            let f = bank.fuel / unit;
            if f > 0.15
                && self.warmth > 0.12
                && self.rng.uni() < DT * f.min(6.0) * 7.0 * (0.15 + self.spec.crackle)
            {
                bank.pop_amplitude = f.min(4.0) * (0.25 + self.rng.uni()) * unit * 55_000.0;
                bank.pop = 1.0;
                bank.pop_tail = 1.0;
                bank.pop_rise = 0.0;
                bank.pop_time = 0.0010 + 0.0022 * self.rng.uni();
                bank.fuel *= 0.35;
            }
        }
        if bank.pop_tail <= 1e-4 {
            return 0.0;
        }
        bank.pop -= bank.pop * DT / bank.pop_time;
        bank.pop_tail -= bank.pop_tail * DT / (bank.pop_time * 4.0);
        bank.pop_rise += (1.0 - bank.pop_rise) * DT / 0.00012;
        // The burning pocket swells, then shrinks as it cools: a crack, not a thud. Limited so it
        // never exceeds a strong blowdown pulse.
        let swell = (bank.pop - 0.25 * bank.pop_tail) * bank.pop_rise;
        clamp(bank.pop_amplitude * 1.25 * swell, -0.25, 0.60) * (1.0 + 0.5 * self.rng.bi())
    }

    /// Returns what the tips radiate, left and right.
    pub(crate) fn step_exhaust(&mut self) -> (f64, f64) {
        let mut out = (0.0, 0.0);
        self.exhaust_mass_flow -= self.exhaust_mass_flow * DT * 6.0;
        let mut banks = core::mem::take(&mut self.banks);
        // Headers meet at the collector.
        for bank in &mut banks {
            let first = &bank.pipes[0];
            let mut num = first.y * first.out_near;
            let mut den = first.y;
            for &h in &bank.headers {
                num += self.headers[h].pipe.y * self.headers[h].pipe.out_far;
                den += self.headers[h].pipe.y;
            }
            bank.junction = (2.0 * num + self.afterfire(bank)) / den;
        }
        let sections = banks[0].pipes.len();
        for bank in &mut banks {
            for &h in &bank.headers {
                let header = &mut self.headers[h];
                let near = header.pipe.out_near + header.pipe.z * header.flow;
                header.pipe.send(near, bank.junction - header.pipe.out_far);
                header.last_flow = header.flow;
            }
        }
        for bank in &mut banks {
            bank.into = bank.junction - bank.pipes[0].out_near;
        }

        for k in 0..sections {
            if k + 1 < sections {
                let mut average = 0.0;
                for bank in &mut banks {
                    let (p, q) = (&bank.pipes[k], &bank.pipes[k + 1]);
                    bank.junction = 2.0 * (p.y * p.out_far + q.y * q.out_near) / (p.y + q.y);
                    average += bank.junction;
                }
                average /= banks.len() as f64;
                let mix = if self.spec.cross_after == Some(k) {
                    self.spec.cross_mix
                } else {
                    0.0
                };
                for bank in &mut banks {
                    let junction = bank.junction + mix * (average - bank.junction);
                    let next = junction - bank.pipes[k + 1].out_near;
                    let back = junction - bank.pipes[k].out_far;
                    bank.pipes[k].send(bank.into, back);
                    bank.into = next;
                }
            } else {
                // The tailpipe tip.
                for bank in &mut banks {
                    let far = bank.pipes[k].out_far;
                    let back = -bank.tip.lp(far) * 0.88;
                    let mut radiated = far + back;
                    let flow = (far - back).abs();
                    let noise = self.rng.bi();
                    let mut noise = bank.noise_high.lp(noise);
                    noise -= bank.noise_low.lp(noise);
                    radiated += noise * flow * 0.022 * self.spec.exhaust_noise;
                    bank.pipes[k].send(bank.into, back);
                    let radiated = bank.air.lp(radiated);
                    out.0 += radiated * bank.pan.0;
                    out.1 += radiated * bank.pan.1;
                }
            }
        }
        self.banks = banks;
        out
    }
}
