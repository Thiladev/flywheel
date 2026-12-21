//! Game memory layouts for the 1.0 US executable.
//!
//! Each struct holds only the fields we use, padded out to their real offsets. They are
//! views over game memory: never build one, only cast a pointer the game gave us. The
//! offsets come from gta-reversed and plugin-sdk, and the assertions below fail the build
//! if the padding arithmetic here drifts from them.

use core::mem::{offset_of, size_of};

/// `tHandlingData`: the per-model handling line.
#[repr(C)]
pub struct HandlingData {
    _pad0: [u8; 0x4],
    /// Mass in kg.
    pub mass: f32,
    _pad1: [u8; 0xE0 - 0x8],
}

/// `cTransmission`. It lives inside the handling data, so every car of a model shares one.
/// Opaque until a phase needs its fields.
#[repr(C)]
pub struct Transmission {
    _opaque: [u8; 0x68],
}

/// The start of `CVehicle` (through `CEntity` and `CPhysical`).
#[repr(C)]
pub struct Vehicle {
    _pad0: [u8; 0x22],
    /// `CEntity::m_nModelIndex`.
    pub model_index: i16,
    _pad1: [u8; 0x384 - 0x24],
    /// `CVehicle::m_pHandlingData`.
    pub handling: *mut HandlingData,
    _pad2: [u8; 0x49C - 0x388],
    /// `CVehicle::m_fGasPedal`.
    pub gas_pedal: f32,
    /// `CVehicle::m_fBreakPedal` (sic).
    pub brake_pedal: f32,
    _pad3: [u8; 0x4B4 - 0x4A4],
    /// `CVehicle::m_nCurrentGear`. 0 is reverse.
    pub current_gear: u8,
    _pad4: [u8; 0x4B8 - 0x4B5],
    /// `CVehicle::m_fGearChangeCount`.
    pub gear_change_count: f32,
}

const _: () = {
    assert!(size_of::<HandlingData>() == 0xE0);
    assert!(offset_of!(HandlingData, mass) == 0x4);

    assert!(size_of::<Transmission>() == 0x68);

    assert!(offset_of!(Vehicle, model_index) == 0x22);
    assert!(offset_of!(Vehicle, handling) == 0x384);
    assert!(offset_of!(Vehicle, gas_pedal) == 0x49C);
    assert!(offset_of!(Vehicle, brake_pedal) == 0x4A0);
    assert!(offset_of!(Vehicle, current_gear) == 0x4B4);
    assert!(offset_of!(Vehicle, gear_change_count) == 0x4B8);
};
