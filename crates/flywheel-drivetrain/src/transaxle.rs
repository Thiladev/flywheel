//! The differentials between the gearbox and four wheels. The engine sees one rotor: this turns
//! the four into it, and shares the torque that comes back.

use crate::differential::{DifferentialType, DriveLayout, Rotor};

/// What couples the two axles of an all-wheel drive.
const CENTRE: DifferentialType = DifferentialType::LIMITED_SLIP;

/// The four driven (or not) wheels: front then rear, each left then right.
pub type Wheels = [[Rotor; 2]; 2];

/// The torque the drivetrain puts on each wheel, N·m, in the order of [`Wheels`].
pub type WheelTorques = [[f64; 2]; 2];

#[derive(Debug, Clone, Copy)]
pub(crate) struct Transaxle {
    layout: DriveLayout,
    /// Between the two wheels of a driven axle.
    pub(crate) differential: DifferentialType,
}

/// The four wheels as the gearbox feels them, with what is needed to share out its torque.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Reduced {
    pub(crate) input: Rotor,
    /// The front axle's share of the input.
    share: f64,
    centre: f64,
    axles: [f64; 2],
}

/// Two rotors behind a differential that gives `share` of the input to the first, as one.
fn joined(share: f64, first: Rotor, second: Rotor) -> Rotor {
    let rest = 1.0 - share;
    let inertia = 1.0 / (share * share / first.inertia + rest * rest / second.inertia);
    Rotor {
        speed: share * first.speed + rest * second.speed,
        inertia,
        torque: inertia
            * (share * first.torque / first.inertia + rest * second.torque / second.inertia),
    }
}

fn with_torque(rotor: Rotor, more: f64) -> Rotor {
    Rotor {
        torque: rotor.torque + more,
        ..rotor
    }
}

impl Transaxle {
    pub(crate) fn new(layout: DriveLayout) -> Self {
        Self {
            layout,
            differential: DifferentialType::OPEN,
        }
    }

    /// `input` is the torque that went in a step ago, which sets what the plates of a limited
    /// slip differential hold.
    pub(crate) fn reduce(&self, wheels: &Wheels, input: f64, h: f64) -> Reduced {
        let (share, _) = self.layout.split(1.0);
        let driven = [share > 0.0, share < 1.0];
        let split = self.layout.split(input);
        let torques = [split.0, split.1];
        let axles = [0, 1].map(|axle| {
            // Wheels that are not driven turn by themselves.
            let kind = if driven[axle] {
                self.differential
            } else {
                DifferentialType::OPEN
            };
            let [left, right] = wheels[axle];
            kind.transfer(torques[axle], 0.5, left, right, h)
        });
        let [front, rear] = [0, 1].map(|axle| {
            let [left, right] = wheels[axle];
            joined(
                0.5,
                with_torque(left, -axles[axle]),
                with_torque(right, axles[axle]),
            )
        });
        let centre = if driven == [true, true] {
            CENTRE.transfer(input, share, front, rear, h)
        } else {
            0.0
        };
        Reduced {
            input: joined(
                share,
                with_torque(front, -centre),
                with_torque(rear, centre),
            ),
            share,
            centre,
            axles,
        }
    }
}

impl Reduced {
    /// Each wheel's torque when `input` goes in.
    pub(crate) fn torques(&self, input: f64) -> WheelTorques {
        let axle = [
            self.share * input - self.centre,
            (1.0 - self.share) * input + self.centre,
        ];
        [0, 1].map(|i| [axle[i] / 2.0 - self.axles[i], axle[i] / 2.0 + self.axles[i]])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wheels(speeds: [[f64; 2]; 2]) -> Wheels {
        speeds.map(|axle| {
            axle.map(|speed| Rotor {
                speed,
                inertia: 2.0,
                torque: 0.0,
            })
        })
    }

    #[test]
    fn the_gearbox_feels_the_driven_wheels_alone() {
        let wheels = wheels([[5.0, 7.0], [10.0, 14.0]]);
        let rear = Transaxle::new(DriveLayout::Rear).reduce(&wheels, 0.0, 0.001);
        assert!((rear.input.speed - 12.0).abs() < 1e-9);
        assert!((rear.input.inertia - 4.0).abs() < 1e-9);
        assert_eq!(rear.torques(100.0), [[0.0, 0.0], [50.0, 50.0]]);
        let front = Transaxle::new(DriveLayout::Front).reduce(&wheels, 0.0, 0.001);
        assert!((front.input.speed - 6.0).abs() < 1e-9);
        assert_eq!(front.torques(100.0), [[50.0, 50.0], [0.0, 0.0]]);
    }

    #[test]
    fn all_wheel_drive_feels_all_four_and_keeps_the_total() {
        let layout = DriveLayout::All { front_share: 0.4 };
        let still = wheels([[0.0; 2]; 2]);
        let all = Transaxle::new(layout).reduce(&still, 0.0, 0.001);
        let torques = all.torques(1000.0);
        let total: f64 = torques.iter().flatten().sum();
        assert!((total - 1000.0).abs() < 1e-9);
        assert!((torques[0][0] - 200.0).abs() < 1e-9 && (torques[1][0] - 300.0).abs() < 1e-9);
    }
}
