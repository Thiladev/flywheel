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
    _pad2: [u8; 0x28 - 0x14],
    /// `m_fTractionMultiplier`.
    pub traction_multiplier: f32,
    pub transmission: Transmission,
    /// `m_fBrakeDeceleration`.
    pub brake_deceleration: f32,
    /// `m_fBrakeBias`: the front's share of the braking.
    pub brake_bias: f32,
    _pad3: [u8; 0xA0 - 0x9C],
    /// `m_fSteeringLock`: the most the front wheels turn, degrees.
    pub steering_lock: f32,
    /// `m_fTractionLoss`: the share of the grip left when sliding.
    pub traction_loss: f32,
    /// `m_fTractionBias`: the front's share of the traction.
    pub traction_bias: f32,
    /// `m_fSuspensionForceLevel`.
    pub suspension_force: f32,
    _pad4: [u8; 0xC0 - 0xB0],
    /// `m_fSuspensionBiasBetweenFrontAndRear`: the front's share of the spring force.
    pub suspension_bias: f32,
    _pad5: [u8; 0xE0 - 0xC4],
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
    _pad10: [u8; 0x36 - 0x24],
    /// `CEntity`'s type in the low 3 bits, and its status above them: 0 for the player's.
    pub type_and_status: u8,
    _pad14: [u8; 0x40 - 0x37],
    /// `CPhysical`'s flag bits: gravity, infinite mass and so on.
    pub physical_flags: u32,
    /// `CPhysical::m_vecMoveSpeed`, game units per time step.
    pub move_speed: [f32; 3],
    /// `CPhysical::m_vecTurnSpeed`, radians per time step about the world axes; z is up.
    pub turn_speed: [f32; 3],
    _pad12: [u8; 0x8C - 0x5C],
    /// `CPhysical::m_fMass`, kg.
    pub mass: f32,
    /// `CPhysical::m_fTurnMass`, the one moment of inertia, kg m².
    pub turn_mass: f32,
    /// `CPhysical::m_fVelocityFrequency`.
    pub velocity_frequency: f32,
    /// `CPhysical::m_fAirResistance`. For a vehicle the game slows the speed by the factor
    /// `(1 - |speed| * air_resistance) ^ time_step` every frame (`CPhysical::ApplyAirResistance`).
    pub air_resistance: f32,
    _pad13: [u8; 0xA4 - 0x9C],
    /// `CPhysical::m_vecCentreOfMass`, in the vehicle's axes.
    pub centre_of_mass: [f32; 3],
    _pad3: [u8; 0x384 - 0xB0],
    /// `CVehicle::m_pHandlingData`.
    pub handling: *mut HandlingData,
    _pad4: [u8; 0x38C - 0x388],
    /// `CVehicle`'s own copy of the handling flags.
    pub handling_flags: u32,
    _pad15: [u8; 0x428 - 0x390],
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
    /// `CVehicle::m_nVehicleSubType`, with the same values.
    pub vehicle_sub_type: u32,
}

/// `CColPoint`: where something touches.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ColPoint {
    pub point: [f32; 3],
    _pad0: [u8; 0x10 - 0xC],
    pub normal: [f32; 3],
    _pad1: [u8; 0x20 - 0x1C],
    /// `m_nSurfaceTypeA`: the game sets it to the wheel's before asking about grip.
    pub surface_a: u8,
    _pad2: [u8; 0x23 - 0x21],
    /// `m_nSurfaceTypeB`: what the wheel is on.
    pub surface_b: u8,
    _pad3: [u8; 0x2C - 0x24],
}

/// The start of `CAutomobile`, the vehicles with four sprung wheels. Every array of four is
/// front left, rear left, front right, rear right.
#[repr(C)]
pub struct Automobile {
    pub vehicle: Vehicle,
    _pad4: [u8; 0x5A0 - size_of::<Vehicle>()],
    /// `m_damageManager.m_fWheelDamageEffect`: what a burst tyre keeps of its grip.
    pub wheel_damage_effect: f32,
    _pad5: [u8; 0x5A5 - 0x5A4],
    /// `m_damageManager`'s wheel status: 0 sound, 1 burst, 2 missing.
    pub wheel_status: [u8; 4],
    _pad0: [u8; 0x724 - 0x5A9],
    /// `m_wheelColPoint`: where each wheel touches, in the world.
    pub contacts: [ColPoint; 4],
    /// `m_fWheelsSuspensionCompression`: 0 at the upper limit, 1 when fully extended or in
    /// the air.
    pub compression: [f32; 4],
    _pad1: [u8; 0x7F4 - 0x7E4],
    /// `m_WheelCounts`: above 0 while the wheel is on the ground, or just was.
    pub wheel_counts: [f32; 4],
    _pad6: [u8; 0x828 - 0x804],
    /// `m_wheelRotation`, rad.
    pub wheel_rotation: [f32; 4],
    _pad7: [u8; 0x848 - 0x838],
    /// `m_wheelSpeed`, rad per 1/50 s, negative forwards.
    pub wheel_speed: [f32; 4],
    _pad8: [u8; 0x86A - 0x858],
    /// `m_bDoingBurnout`.
    pub doing_burnout: u8,
    _pad9: [u8; 0x878 - 0x86B],
    /// `m_aSuspensionSpringLength`, metres.
    pub spring_length: [f32; 4],
    /// `m_aSuspensionLineLength`, metres.
    pub line_length: [f32; 4],
    _pad2: [u8; 0x8A4 - 0x898],
    /// `m_fTireTemperature`: scales the rear tyres' grip.
    pub tyre_temperature: f32,
    _pad10: [u8; 0x8E8 - 0x8A8],
    /// `m_apWheelCollisionEntity`: the moving thing under each wheel, or null.
    pub wheel_entity: [*const Vehicle; 4],
    /// `m_vWheelCollisionPos`: where on it, from its position.
    pub wheel_entity_position: [[f32; 3]; 4],
    _pad3: [u8; 0x968 - 0x928],
    /// `m_WheelStates`: 0 normal, 1 spinning, 2 skidding, 3 locked.
    pub wheel_states: [i32; 4],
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
    assert!(offset_of!(HandlingData, traction_multiplier) == 0x28);
    assert!(offset_of!(HandlingData, brake_bias) == 0x98);
    assert!(offset_of!(HandlingData, steering_lock) == 0xA0);
    assert!(offset_of!(HandlingData, traction_loss) == 0xA4);
    assert!(offset_of!(HandlingData, traction_bias) == 0xA8);
    assert!(offset_of!(HandlingData, suspension_force) == 0xAC);
    assert!(offset_of!(HandlingData, suspension_bias) == 0xC0);
    assert!(offset_of!(HandlingData, transmission) == 0x2C);
    assert!(offset_of!(HandlingData, brake_deceleration) == 0x94);

    assert!(offset_of!(Matrix, forward) == 0x10);
    assert!(offset_of!(Matrix, position) == 0x30);
    assert!(offset_of!(Vehicle, matrix) == 0x14);
    assert!(offset_of!(Vehicle, move_speed) == 0x44);
    assert!(offset_of!(Vehicle, model_index) == 0x22);
    assert!(offset_of!(Vehicle, turn_speed) == 0x50);
    assert!(offset_of!(Vehicle, type_and_status) == 0x36);
    assert!(offset_of!(Vehicle, physical_flags) == 0x40);
    assert!(offset_of!(Vehicle, mass) == 0x8C);
    assert!(offset_of!(Vehicle, turn_mass) == 0x90);
    assert!(offset_of!(Vehicle, handling_flags) == 0x38C);
    assert!(size_of::<ColPoint>() == 0x2C);
    assert!(offset_of!(ColPoint, normal) == 0x10);
    assert!(offset_of!(ColPoint, surface_a) == 0x20);
    assert!(offset_of!(ColPoint, surface_b) == 0x23);
    assert!(offset_of!(Automobile, wheel_damage_effect) == 0x5A0);
    assert!(offset_of!(Automobile, wheel_status) == 0x5A5);
    assert!(offset_of!(Automobile, wheel_counts) == 0x7F4);
    assert!(offset_of!(Automobile, wheel_rotation) == 0x828);
    assert!(offset_of!(Automobile, wheel_speed) == 0x848);
    assert!(offset_of!(Automobile, doing_burnout) == 0x86A);
    assert!(offset_of!(Automobile, tyre_temperature) == 0x8A4);
    assert!(offset_of!(Automobile, contacts) == 0x724);
    assert!(offset_of!(Automobile, wheel_entity) == 0x8E8);
    assert!(offset_of!(Automobile, wheel_entity_position) == 0x8F8);
    assert!(offset_of!(Vehicle, velocity_frequency) == 0x94);
    assert!(offset_of!(Vehicle, air_resistance) == 0x98);
    assert!(offset_of!(Vehicle, centre_of_mass) == 0xA4);
    assert!(offset_of!(Vehicle, handling) == 0x384);
    assert!(offset_of!(Vehicle, flags) == 0x428);
    assert!(offset_of!(Vehicle, steer_angle) == 0x494);
    assert!(offset_of!(Vehicle, gas_pedal) == 0x49C);
    assert!(offset_of!(Vehicle, brake_pedal) == 0x4A0);
    assert!(offset_of!(Vehicle, current_gear) == 0x4B4);
    assert!(offset_of!(Vehicle, gear_change_count) == 0x4B8);
    assert!(offset_of!(Vehicle, vehicle_type) == 0x590);
    assert!(offset_of!(Vehicle, vehicle_sub_type) == 0x594);
    assert!(offset_of!(Matrix, up) == 0x20);

    assert!(offset_of!(Automobile, vehicle) == 0);
    assert!(offset_of!(Automobile, compression) == 0x7D4);
    assert!(offset_of!(Automobile, spring_length) == 0x878);
    assert!(offset_of!(Automobile, line_length) == 0x888);
    assert!(offset_of!(Automobile, wheel_states) == 0x968);
};
