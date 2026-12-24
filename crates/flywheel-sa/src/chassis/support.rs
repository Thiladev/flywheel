//! Which cars the physics can take, and which frames of theirs it leaves to the game.

/// Rhino, RC Bandit, RC Tiger and Vortex: they do not stand on four ordinary wheels.
const SPECIAL_MODELS: [i16; 4] = [432, 441, 564, 539];
/// The handling flag of hydraulics.
const HYDRAULICS: u32 = 0x2_0000;
/// `CPhysical`'s flag for gravity.
const APPLY_GRAVITY: u32 = 0x2;
/// Its flags that hold the car still or in place against forces: no turn force, no move force,
/// infinite mass, no vertical force.
const HELD: u32 = 0x10 | 0x20 | 0x40 | 0x80;
/// Below this much of the car's up axis pointing up, the game keeps the car.
const TIPPED: f32 = 0.3;
/// The game's helper that rolls a car back onto its wheels works below this forward speed,
/// metres per 1/50 s.
const ROLL_BACK_SPEED: f32 = 0.02;

/// What decides whether the physics can take a car.
#[derive(Debug, Clone, Copy)]
pub struct Candidate {
    pub model: i16,
    pub vehicle_type: u32,
    pub vehicle_sub_type: u32,
    /// 0 for the car the player is driving.
    pub status: u8,
    pub handling_flags: u32,
    pub physical_flags: u32,
}

impl Candidate {
    /// Why the car is left to the game, if it is.
    #[must_use]
    pub fn refusal(&self) -> Option<&'static str> {
        if self.vehicle_type != 0 || self.vehicle_sub_type != 0 {
            Some("not an ordinary car")
        } else if SPECIAL_MODELS.contains(&self.model) {
            Some("a special vehicle")
        } else if self.status != 0 {
            Some("not being driven")
        } else if self.handling_flags & HYDRAULICS != 0 {
            Some("it has hydraulics")
        } else if self.physical_flags & APPLY_GRAVITY == 0 || self.physical_flags & HELD != 0 {
            Some("the game is holding it")
        } else {
            None
        }
    }
}

/// Whether the game keeps this frame: the car is tipped over, or it is all but stopped with
/// one side off the ground, where the game rolls it back. `compression` is the game's, 1 in the
/// air, front left, rear left, front right, rear right.
#[must_use]
pub fn game_keeps_frame(up_z: f32, forward_speed: f32, compression: [f32; 4]) -> bool {
    let off = compression.map(|c| c >= 1.0);
    let one_side = (off[0] && off[1]) || (off[2] && off[3]);
    // Written so that a NaN keeps the frame too.
    let upright = up_z >= TIPPED;
    !upright || (forward_speed.abs() < ROLL_BACK_SPEED && one_side)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SABRE: Candidate = Candidate {
        model: 475,
        vehicle_type: 0,
        vehicle_sub_type: 0,
        status: 0,
        handling_flags: 0x4,
        physical_flags: 0x2 | 0x8,
    };

    #[test]
    fn an_ordinary_driven_car_is_taken() {
        assert_eq!(SABRE.refusal(), None);
    }

    #[test]
    fn the_others_are_not() {
        for other in [
            Candidate {
                vehicle_sub_type: 2,
                ..SABRE
            },
            Candidate {
                model: 432,
                ..SABRE
            },
            Candidate { status: 4, ..SABRE },
            Candidate {
                handling_flags: 0x2_0004,
                ..SABRE
            },
            Candidate {
                physical_flags: 0x2 | 0x40,
                ..SABRE
            },
            Candidate {
                physical_flags: 0x8,
                ..SABRE
            },
        ] {
            assert!(other.refusal().is_some(), "{other:?}");
        }
    }

    #[test]
    fn a_tipped_car_and_one_to_roll_back_stay_with_the_game() {
        let down = [0.7; 4];
        let left_off = [1.0, 1.0, 0.7, 0.7];
        assert!(!game_keeps_frame(1.0, 0.5, down));
        assert!(!game_keeps_frame(1.0, 0.0, down));
        assert!(!game_keeps_frame(1.0, 0.5, left_off));
        assert!(game_keeps_frame(1.0, 0.01, left_off));
        assert!(game_keeps_frame(1.0, -0.01, [0.7, 0.7, 1.0, 1.0]));
        assert!(game_keeps_frame(0.2, 0.5, down));
        assert!(game_keeps_frame(f32::NAN, 0.5, down));
    }
}
