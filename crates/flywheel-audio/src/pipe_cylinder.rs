use core::f32::consts::TAU;

use flywheel_drivetrain::Firing;

use crate::WaveGuide;

// What a cylinder is, taken from the physically informed model the sound is after (see
// `PipeEngine`).
/// How much the cylinder's own pressure (the piston moving, the fuel burning) is heard.
const PISTON_MOTION: f32 = 2.430_176_5;
const IGNITION: f32 = 5.0;
/// How much of the piston's own pressure is left when no fuel burns (the engine being turned).
const PUMPING: f32 = 0.25;
/// How long the fuel takes to burn, in turns of the engine's cycle.
const IGNITION_TIME: f32 = 0.069_147_64;
/// How closed each valve is to sound: 1 reflects everything, 0 lets everything through.
const INTAKE_OPEN: f32 = 0.006_074_19;
const INTAKE_CLOSED: f32 = 1.0;
const EXHAUST_OPEN: f32 = -0.000_701_546_67;
const EXHAUST_CLOSED: f32 = 0.714_501_6;

/// The pipes of one cylinder, in seconds of sound: from the valve to the first junction of the
/// exhaust, the intake, and from the exhaust to the collector. Cylinder after cylinder they
/// differ, as the pipes of a real engine do, which is what keeps the sound from being a
/// perfectly regular tone.
const PIPES: [(f32, f32, f32, f32); 4] = [
    // exhaust, intake, extractor (s), exhaust reflection
    (0.000_958_333_3, 0.000_145_833_33, 0.000_583_333_3, 0.7145),
    (0.000_333_333_33, 0.000_125, 0.001_75, 0.7145),
    (0.000_708_333_33, 0.000_229_166_66, 0.002_708_333_3, 0.1065),
    (0.000_958_333_3, 0.000_145_833_33, 0.000_583_333_3, 0.7145),
];

/// What a cylinder gives out for one sample.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CylinderOut {
    pub(crate) intake: f32,
    pub(crate) exhaust: f32,
    pub(crate) vibration: f32,
}

/// One cylinder: its pressure, and the exhaust, intake and extractor pipes it breathes through.
#[derive(Clone, Debug)]
pub(crate) struct PipeCylinder {
    /// Where its crank is against the first cylinder's, in turns of the cycle.
    pub(crate) crank_offset: f32,
    exhaust: WaveGuide,
    intake: WaveGuide,
    extractor: WaveGuide,
    /// How loud its exhaust is heard.
    level: f32,
    pressure: f32,
    extractor_exhaust: f32,
}

fn exhaust_valve(crank: f32) -> f32 {
    if 0.75 < crank && crank < 1.0 {
        -(crank * 2.0 * TAU).sin()
    } else {
        0.0
    }
}

/// How open the intake valve is, 0 to 1, for a crank position in turns of the cycle.
pub(crate) fn intake_valve(crank: f32) -> f32 {
    if 0.0 < crank && crank < 0.25 {
        (crank * 2.0 * TAU).sin()
    } else {
        0.0
    }
}

fn piston_motion(crank: f32) -> f32 {
    (crank * 2.0 * TAU).cos()
}

fn fuel_ignition(crank: f32, ignition_time: f32) -> f32 {
    if 0.5 < crank && crank < ignition_time / 2.0 + 0.5 {
        (TAU * ((crank - 0.5) / ignition_time)).sin()
    } else {
        0.0
    }
}

impl PipeCylinder {
    /// The `index`th cylinder of an engine, firing as `firing` says, for sound at `sample_rate`
    /// Hz. `unevenness` is how far its pipes are from the average ones, from 0 (the average) to
    /// 1 (its own), and `length` is what the engine's exhaust pipes are stretched by.
    pub(crate) fn new(
        index: usize,
        firing: Firing,
        unevenness: f32,
        length: f32,
        sample_rate: f64,
    ) -> Self {
        let own = PIPES[index % PIPES.len()];
        let count = PIPES.len() as f32;
        let mean = PIPES.iter().fold((0.0, 0.0, 0.0, 0.0), |sum, pipe| {
            (
                sum.0 + pipe.0 / count,
                sum.1 + pipe.1 / count,
                sum.2 + pipe.2 / count,
                sum.3 + pipe.3 / count,
            )
        });
        let blend = |mean: f32, own: f32| mean + (own - mean) * unevenness;
        let exhaust = blend(mean.0, own.0);
        let intake = blend(mean.1, own.1);
        let extractor = blend(mean.2, own.2);
        let reflection = blend(mean.3, own.3);
        let samples = |seconds: f32| (f64::from(seconds) * sample_rate) as usize;
        Self {
            // A cylinder further on in the crank fires earlier.
            crank_offset: (-firing.at).rem_euclid(1.0),
            exhaust: WaveGuide::new(samples(exhaust * length), reflection, 0.06),
            intake: WaveGuide::new(samples(intake), 1.0, -0.757_582_7),
            extractor: WaveGuide::new(
                samples(extractor * length + firing.header),
                0.0,
                -0.000_812_947_75,
            ),
            level: firing.level,
            pressure: 0.0,
            extractor_exhaust: 0.0,
        }
    }

    /// What comes out of the cylinder's pipes now. `fuel` is how much it burns, 0 to 1.
    pub(crate) fn pop(
        &mut self,
        crank_position: f32,
        exhaust_collector: f32,
        intake_valve_shift: f32,
        exhaust_valve_shift: f32,
        fuel: f32,
    ) -> CylinderOut {
        let crank = (crank_position + self.crank_offset).rem_euclid(1.0);
        self.pressure = piston_motion(crank) * PISTON_MOTION * (PUMPING + (1.0 - PUMPING) * fuel)
            + fuel_ignition(crank, IGNITION_TIME) * IGNITION * fuel;

        let exhaust_open = exhaust_valve((crank + exhaust_valve_shift).rem_euclid(1.0));
        let intake_open = intake_valve((crank + intake_valve_shift).rem_euclid(1.0));
        self.exhaust.alpha = EXHAUST_CLOSED + (EXHAUST_OPEN - EXHAUST_CLOSED) * exhaust_open;
        self.intake.alpha = INTAKE_CLOSED + (INTAKE_OPEN - INTAKE_CLOSED) * intake_open;

        let exhaust = self.exhaust.pop();
        let intake = self.intake.pop();
        let extractor = self.extractor.pop();
        self.extractor_exhaust = extractor.first;
        self.extractor.push(exhaust.second, exhaust_collector);

        CylinderOut {
            intake: intake.second,
            exhaust: extractor.second * self.level,
            vibration: self.pressure,
        }
    }

    /// Puts the cylinder's pressure into its pipes; after `pop`. `intake` is what comes in from
    /// the intake collector.
    pub(crate) fn push(&mut self, intake: f32) {
        let into_exhaust = (1.0 - self.exhaust.alpha.abs()) * self.pressure * 0.5;
        self.exhaust.push(into_exhaust, self.extractor_exhaust);
        let into_intake = (1.0 - self.intake.alpha.abs()) * self.pressure * 0.5;
        self.intake.push(into_intake, intake);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_valves_open_in_their_part_of_the_cycle() {
        assert_eq!(intake_valve(0.5), 0.0);
        assert!(intake_valve(0.125) > 0.9);
        assert_eq!(exhaust_valve(0.5), 0.0);
        assert!(exhaust_valve(0.875) > 0.9);
    }

    #[test]
    fn a_cylinder_burns_once_a_cycle() {
        let mut cylinder = PipeCylinder::new(0, Firing::at(0.0), 1.0, 1.0, 44_100.0);
        let mut burning = 0;
        for n in 0..1000 {
            let crank = n as f32 / 1000.0;
            cylinder.pop(crank, 0.0, 0.0, 0.0, 1.0);
            cylinder.push(0.0);
            if cylinder.pressure.abs() > 4.0 && fuel_ignition(crank, IGNITION_TIME) != 0.0 {
                burning += 1;
            }
        }
        assert!(burning > 0 && burning < 100, "{burning}");
    }
}
