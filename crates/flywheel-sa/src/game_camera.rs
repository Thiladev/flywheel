//! The game's camera (`TheCamera`) and field of view, at the 1.0 US addresses.

use core::{mem::transmute_copy, ptr};

use crate::camera::Pose;

/// `eCamMode` of the active `CCam`.
const ACTIVE_CAM: usize = 0x59;
const CAMS: usize = 0x174;
const CAM_SIZE: usize = 0x238;
const CAM_MODE: usize = 0x0C;
/// `CCamera::m_pRwCamera`.
const RW_CAMERA: usize = 0x954;
/// The rows of `CCamera::m_mCameraMatrix`.
const RIGHT: usize = 0x974;
const FORWARD: usize = 0x984;
const UP: usize = 0x994;
const POSITION: usize = 0x9A4;
/// `CDraw::ms_fFOV`, degrees.
const FOV: usize = 0x8D5038;
/// `CCamera::CalculateDerivedValues` and `CCamera::CopyCameraMatrixToRWCam`.
const CALCULATE_DERIVED_VALUES: usize = 0x5150E0;
const COPY_TO_RW_CAMERA: usize = 0x50AFA0;

/// The camera the game handed to `CCamera::Process`.
#[derive(Clone, Copy)]
pub struct GameCamera(usize);

impl GameCamera {
    /// # Safety
    /// `address` must be the game's `CCamera`.
    pub unsafe fn new(address: usize) -> Self {
        Self(address)
    }

    fn read<T: Copy>(self, offset: usize) -> T {
        // SAFETY: the offsets are inside the `CCamera` this was made from.
        unsafe { ptr::read((self.0 + offset) as *const T) }
    }

    fn write<T>(self, offset: usize, value: T) {
        // SAFETY: as above.
        unsafe { ptr::write((self.0 + offset) as *mut T, value) }
    }

    /// The mode of the camera in use.
    pub fn mode(self) -> u16 {
        let active = usize::from(self.read::<u8>(ACTIVE_CAM).min(2));
        self.read(CAMS + active * CAM_SIZE + CAM_MODE)
    }

    pub fn pose(self) -> Pose {
        Pose {
            right: self.read(RIGHT),
            forward: self.read(FORWARD),
            up: self.read(UP),
            position: self.read(POSITION),
        }
    }

    pub fn set_pose(self, pose: Pose) {
        self.write(RIGHT, pose.right);
        self.write(FORWARD, pose.forward);
        self.write(UP, pose.up);
        self.write(POSITION, pose.position);
    }

    pub fn fov() -> f32 {
        // SAFETY: a float global in the exe's data.
        unsafe { ptr::read(FOV as *const f32) }
    }

    pub fn set_fov(degrees: f32) {
        // SAFETY: as above.
        unsafe { ptr::write(FOV as *mut f32, degrees) }
    }

    /// Makes the culling data and the renderer's camera follow a pose or field of view that was
    /// changed after the game had worked them out.
    pub fn refresh(self) {
        if self.read::<usize>(RW_CAMERA) == 0 {
            return;
        }
        type Derive = unsafe extern "fastcall" fn(usize, usize, u32, u32);
        type Copy = unsafe extern "fastcall" fn(usize, usize, u32);
        // SAFETY: both are thiscall members of `CCamera`, which is fastcall with an unused EDX:
        // `CalculateDerivedValues(bool bForMirror, bool bOriented)` and
        // `CopyCameraMatrixToRWCam(bool bUpdateMatrix)`. The game passes false and true to the
        // first; true to the second keeps what it stored as last frame's matrix.
        unsafe {
            let derive: Derive = transmute_copy(&CALCULATE_DERIVED_VALUES);
            let copy: Copy = transmute_copy(&COPY_TO_RW_CAMERA);
            derive(self.0, 0, 0, 1);
            copy(self.0, 0, 1);
        }
    }
}
