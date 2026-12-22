//! Game memory layouts for the 1.0 US executable.
//!
//! Each struct holds only the fields we use, padded out to their real offsets. They are
//! views over game memory: never build one, only cast a pointer the game gave us. The
//! offsets come from gta-reversed and plugin-sdk, and the assertions below fail the build
//! if the padding arithmetic here drifts from them.

use core::mem::{offset_of, size_of};

/// One gear of a `cTransmission` (`tTransmissionGear`).
#[repr(C)]
pub struct TransmissionGear {
    pub max_velocity: f32,
    pub change_up_velocity: f32,
    pub change_down_velocity: f32,
}

/// `cTransmission`. It lives inside the handling data, so every car of a model shares one.
#[repr(C)]
pub struct Transmission {
    pub gears: [TransmissionGear; 6],
    /// `F`, `R` or `4`.
    pub drive_type: u8,
    /// `P`, `D` or `E`.
    pub engine_type: u8,
    pub number_of_gears: u8,
    _field_4b: u8,
    pub handling_flags: u32,
    pub engine_acceleration: f32,
    pub engine_inertia: f32,
    pub max_gear_velocity: f32,
    _field_5c: i32,
    pub min_gear_velocity: f32,
    pub current_speed: f32,
}

/// `tHandlingData`: the per-model handling line.
#[repr(C)]
pub struct HandlingData {
    _pad0: [u8; 0x4],
    /// Mass in kg.
    pub mass: f32,
    _pad1: [u8; 0x10 - 0x8],
    pub drag_mult: f32,
    _pad2: [u8; 0x2C - 0x14],
    pub transmission: Transmission,
    /// `m_fBrakeDeceleration`.
    pub brake_deceleration: f32,
    _pad3: [u8; 0xE0 - 0x98],
}

/// The start of a `CMatrix`.
#[repr(C)]
pub struct Matrix {
    pub right: [f32; 3],
    _flags: u32,
    /// Of length 1.
    pub forward: [f32; 3],
    _flags1: u32,
    pub up: [f32; 3],
    _flags2: u32,
    pub position: [f32; 3],
}

/// The start of `CVehicle` (through `CEntity` and `CPhysical`).
#[repr(C)]
pub struct Vehicle {
    _pad11: [u8; 0x14],
    /// `CPlaceable::m_matrix`: where the vehicle is and which way it faces.
    pub matrix: *const Matrix,
    _pad0: [u8; 0x22 - 0x18],
    /// `CEntity::m_nModelIndex`.
    pub model_index: i16,
    _pad10: [u8; 0x44 - 0x24],
    /// `CPhysical::m_vecMoveSpeed`, game units per time step.
    pub move_speed: [f32; 3],
    _pad1: [u8; 0x58 - 0x50],
    /// `CPhysical::m_vecTurnSpeed.z`: yaw rate.
    pub turn_speed_z: f32,
    _pad2: [u8; 0x94 - 0x5C],
    /// `CPhysical::m_fVelocityFrequency`.
    pub velocity_frequency: f32,
    /// `CPhysical::m_fAirResistance`. For a vehicle the game slows the speed by the factor
    /// `(1 - |speed| * air_resistance) ^ time_step` every frame (`CPhysical::ApplyAirResistance`).
    pub air_resistance: f32,
    _pad3: [u8; 0x384 - 0x9C],
    /// `CVehicle::m_pHandlingData`.
    pub handling: *mut HandlingData,
    _pad4: [u8; 0x428 - 0x388],
    /// The first byte of `CVehicle`'s flag bits: `bIsLawEnforcer`, `bIsAmbulanceOnDuty`,
    /// `bIsFireTruckOnDuty`, `bIsLocked`, `bEngineOn`, `bIsHandbrakeOn`, ... from bit 0.
    pub flags: u8,
    _pad5: [u8; 0x494 - 0x429],
    /// `CVehicle::m_fSteerAngle`.
    pub steer_angle: f32,
    _pad6: [u8; 0x49C - 0x498],
    /// `CVehicle::m_fGasPedal`.
    pub gas_pedal: f32,
    /// `CVehicle::m_fBreakPedal` (sic).
    pub brake_pedal: f32,
    _pad7: [u8; 0x4B4 - 0x4A4],
    /// `CVehicle::m_nCurrentGear`. 0 is reverse.
    pub current_gear: u8,
    _pad8: [u8; 0x4B8 - 0x4B5],
    /// `CVehicle::m_fGearChangeCount`.
    pub gear_change_count: f32,
    _pad9: [u8; 0x590 - 0x4BC],
    /// `CVehicle::m_nVehicleType` (`eVehicleType`): 0 automobile, 9 bike, 5 boat, ...
    pub vehicle_type: u32,
}

impl Vehicle {
    /// Bit of [`Self::flags`] that is `bIsHandbrakeOn`.
    const HANDBRAKE_BIT: u8 = 1 << 5;

    pub fn handbrake_on(&self) -> bool {
        self.flags & Self::HANDBRAKE_BIT != 0
    }
}

impl Vehicle {
    /// The vehicle that owns this `currentGear` byte.
    ///
    /// `CalculateDriveAcceleration` is handed a reference to `m_nCurrentGear`, and the car
    /// is the only thing that knows which vehicle it belongs to.
    ///
    /// # Safety
    /// `current_gear` must point at the `m_nCurrentGear` of a vehicle.
    pub unsafe fn from_current_gear(current_gear: *mut u8) -> *mut Vehicle {
        // SAFETY: the caller promises the byte sits inside a vehicle, at this offset.
        unsafe { current_gear.sub(offset_of!(Vehicle, current_gear)).cast() }
    }
}

const _: () = {
    assert!(size_of::<TransmissionGear>() == 0xC);

    assert!(offset_of!(Transmission, drive_type) == 0x48);
    assert!(offset_of!(Transmission, engine_type) == 0x49);
    assert!(offset_of!(Transmission, number_of_gears) == 0x4A);
    assert!(offset_of!(Transmission, handling_flags) == 0x4C);
    assert!(offset_of!(Transmission, engine_acceleration) == 0x50);
    assert!(offset_of!(Transmission, engine_inertia) == 0x54);
    assert!(offset_of!(Transmission, max_gear_velocity) == 0x58);
    assert!(offset_of!(Transmission, min_gear_velocity) == 0x60);
    assert!(offset_of!(Transmission, current_speed) == 0x64);
    assert!(size_of::<Transmission>() == 0x68);

    assert!(size_of::<HandlingData>() == 0xE0);
    assert!(offset_of!(HandlingData, mass) == 0x4);
    assert!(offset_of!(HandlingData, drag_mult) == 0x10);
    assert!(offset_of!(HandlingData, transmission) == 0x2C);
    assert!(offset_of!(HandlingData, brake_deceleration) == 0x94);

    assert!(offset_of!(Matrix, forward) == 0x10);
    assert!(offset_of!(Matrix, position) == 0x30);
    assert!(offset_of!(Vehicle, matrix) == 0x14);
    assert!(offset_of!(Vehicle, move_speed) == 0x44);
    assert!(offset_of!(Vehicle, model_index) == 0x22);
    assert!(offset_of!(Vehicle, turn_speed_z) == 0x58);
    assert!(offset_of!(Vehicle, velocity_frequency) == 0x94);
    assert!(offset_of!(Vehicle, air_resistance) == 0x98);
    assert!(offset_of!(Vehicle, handling) == 0x384);
    assert!(offset_of!(Vehicle, flags) == 0x428);
    assert!(offset_of!(Vehicle, steer_angle) == 0x494);
    assert!(offset_of!(Vehicle, gas_pedal) == 0x49C);
    assert!(offset_of!(Vehicle, brake_pedal) == 0x4A0);
    assert!(offset_of!(Vehicle, current_gear) == 0x4B4);
    assert!(offset_of!(Vehicle, gear_change_count) == 0x4B8);
    assert!(offset_of!(Vehicle, vehicle_type) == 0x590);
};
