//! The vehicle physics' hooks: `CAutomobile::ProcessSuspension` and `ProcessCarWheelPair`.
//!
//! For a car the physics takes, the suspension hook moves the body on springs of its own in
//! place of the original, and the wheel pair hook runs the original with less grip and its own
//! steering limit, then puts its force's pitch and roll right. Every other car, and every frame
//! the physics cannot do, goes to the originals as the game asked. The player's car is measured
//! either way.

use std::{
    panic::{self, AssertUnwindSafe},
    sync::{Mutex, MutexGuard, OnceLock, PoisonError},
};

use flywheel_chassis::{Axes, Body, Contact, Inertia, SteeringLimit, Travel, Vec3};
use retour::GenericDetour;

use crate::{
    api,
    chassis::{
        Axle, Candidate, Frame, PhysicsSettings, Recorder, Stock, SuspensionLine, WheelCall,
        game_keeps_frame,
    },
    game::Automobile,
    hooks,
};

/// The game's speeds are metres per 1/50 s, and its time step is in 1/50 s.
const PER_SECOND: f64 = 50.0;
/// The longest frame the game's own suspension takes into account, in time steps.
const LONGEST_STEP: f32 = 3.0;

const PROCESS_SUSPENSION: usize = 0x6AFB10;
const PROCESS_CAR_WHEEL_PAIR: usize = 0x6A4EC0;
/// How the two functions start in the exe the addresses come from.
const SUSPENSION_START: [u8; 6] = [0x81, 0xEC, 0x40, 0x01, 0x00, 0x00];
const WHEEL_PAIR_START: [u8; 9] = [0x55, 0x8B, 0xEC, 0x90, 0xE9, 0xA8, 0xE9, 0xD5, 0xFF];
/// `CModelInfo::ms_modelInfoPtrs`.
const MODEL_INFOS: usize = 0xA9B0C8;

/// `void CAutomobile::ProcessSuspension()`, thiscall written as fastcall with an unused EDX.
type SuspensionFn = unsafe extern "fastcall" fn(*mut Automobile, usize);

/// `void CAutomobile::ProcessCarWheelPair(int left, int right, float steer,
/// CVector contactSpeeds[4], CVector contactPoints[4], float traction, float acceleration,
/// float brake, bool front)`.
type WheelPairFn = unsafe extern "fastcall" fn(
    *mut Automobile,
    usize,
    i32,
    i32,
    f32,
    *const [[f32; 3]; 4],
    *const [[f32; 3]; 4],
    f32,
    f32,
    f32,
    u8,
);

static SUSPENSION: OnceLock<GenericDetour<SuspensionFn>> = OnceLock::new();
static WHEEL_PAIR: OnceLock<GenericDetour<WheelPairFn>> = OnceLock::new();
static STATE: Mutex<State> = Mutex::new(State {
    recorder: Recorder::new(),
    described: None,
    active: None,
    reported: None,
});

/// A car and its model.
type CarKey = (usize, i16);

struct State {
    recorder: Recorder,
    /// The car whose derived numbers are in the log.
    described: Option<CarKey>,
    /// The car the physics is running this frame.
    active: Option<Active>,
    /// The last car the log was told about, and why the physics left it to the game, if it did.
    reported: Option<(CarKey, Result<(), String>)>,
}

/// What the suspension hook leaves for the wheel pair hook of the same frame.
#[derive(Clone, Copy)]
struct Active {
    car: usize,
    frame: u32,
    /// `m_fSteerAngle` before the stock limiter.
    steer: f32,
    tyre_scale: f32,
    steering: SteeringLimit,
    mass: f64,
    inertia: Inertia,
    axes: Axes,
    /// The centre of mass from the car's position, in the world.
    centre: Vec3,
}

fn state() -> MutexGuard<'static, State> {
    STATE.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Install the hooks. Call once, from the game's address space.
pub fn install() -> Result<(), retour::Error> {
    check_start("ProcessSuspension", PROCESS_SUSPENSION, &SUSPENSION_START);
    check_start(
        "ProcessCarWheelPair",
        PROCESS_CAR_WHEEL_PAIR,
        &WHEEL_PAIR_START,
    );
    // SAFETY: the addresses are the 1.0 US functions with exactly these signatures, and the
    // detours below keep them.
    unsafe {
        let suspension = GenericDetour::<SuspensionFn>::new(
            std::mem::transmute::<usize, SuspensionFn>(PROCESS_SUSPENSION),
            suspension_detour,
        )?;
        let wheel_pair = GenericDetour::<WheelPairFn>::new(
            std::mem::transmute::<usize, WheelPairFn>(PROCESS_CAR_WHEEL_PAIR),
            wheel_pair_detour,
        )?;

        // Store before enabling: a detour must find its original as soon as it can run.
        let (Ok(()), Ok(())) = (SUSPENSION.set(suspension), WHEEL_PAIR.set(wheel_pair)) else {
            unreachable!("hooks are installed once");
        };
        if let Some(hook) = SUSPENSION.get() {
            hook.enable()?;
        }
        if let Some(hook) = WHEEL_PAIR.get() {
            hook.enable()?;
        }
    }
    Ok(())
}

/// Say so in the log if something else has already changed the start of a function.
fn check_start<const N: usize>(name: &str, address: usize, expected: &[u8; N]) {
    // SAFETY: the address is in the game's code, which is readable.
    let found = unsafe { std::ptr::read_unaligned(address as *const [u8; N]) };
    if found != *expected {
        tracing::warn!(
            "chassis: {name} starts {found:02X?}, not {expected:02X?}: another mod has changed it"
        );
    }
}

unsafe extern "fastcall" fn suspension_detour(car: *mut Automobile, edx: usize) {
    let Some(hook) = SUSPENSION.get() else {
        return;
    };
    let mut simulated = false;
    if is_measured(car) {
        // Before anything changes, so that the values are the ones the game gives. A bug in
        // here must never reach the game, and then the original runs.
        let _ = panic::catch_unwind(AssertUnwindSafe(|| {
            // SAFETY: `car` is the live car the game is processing.
            unsafe { measure(&*car, car as usize) };
        }));
        simulated = panic::catch_unwind(AssertUnwindSafe(|| {
            // SAFETY: as above, and nothing else holds a reference to it.
            unsafe { simulate(car) }
        }))
        .unwrap_or(false);
    }
    if !simulated {
        // SAFETY: same arguments the game gave us.
        unsafe { hook.call(car, edx) };
    }
}

unsafe extern "fastcall" fn wheel_pair_detour(
    car: *mut Automobile,
    edx: usize,
    left: i32,
    right: i32,
    steer: f32,
    contact_speeds: *const [[f32; 3]; 4],
    contact_points: *const [[f32; 3]; 4],
    traction: f32,
    acceleration: f32,
    brake: f32,
    front: u8,
) {
    let Some(hook) = WHEEL_PAIR.get() else {
        return;
    };
    let (mut steer, mut traction, mut brake) = (steer, traction, brake);
    let mut corrected = None;
    let _ = panic::catch_unwind(AssertUnwindSafe(|| {
        if !is_measured(car) {
            return;
        }
        let active = state()
            .active
            .filter(|active| active.car == car as usize && active.frame == api::frame_counter());
        if let Some(active) = active {
            traction *= active.tyre_scale;
            brake *= active.tyre_scale;
            // Below -100 the axle does not steer.
            if front != 0 && steer > -100.0 {
                // SAFETY: `car` is the live car the game is processing.
                steer = unsafe { limit_steering(car, &active) };
            }
            // SAFETY: as above.
            let vehicle = unsafe { &(*car).vehicle };
            corrected = Some((active, vehicle.move_speed, vehicle.turn_speed));
        }
        state().recorder.wheel_call(
            car as usize,
            front != 0,
            WheelCall {
                steer,
                traction,
                acceleration,
                brake,
            },
        );
    }));
    // SAFETY: the arguments the game gave us, three of them scaled or limited.
    unsafe {
        hook.call(
            car,
            edx,
            left,
            right,
            steer,
            contact_speeds,
            contact_points,
            traction,
            acceleration,
            brake,
            front,
        );
    }
    if let Some((active, move_speed, turn_speed)) = corrected {
        let _ = panic::catch_unwind(AssertUnwindSafe(|| {
            // SAFETY: `car` is the live car the game is processing.
            unsafe { correct_turn(car, &active, [left, right], move_speed, turn_speed) };
        }));
    }
}

/// Run the physics' suspension on the player's car, if it takes it this frame. `false` leaves
/// the frame to the original.
///
/// # Safety
/// `car` must be the live car the game is processing, with no reference to it held.
unsafe fn simulate(car: *mut Automobile) -> bool {
    state().active = None;
    // SAFETY: promised by the caller; the reference ends before anything is written.
    let plan = unsafe { plan(&*car, car as usize) };
    let Some((active, body, loads)) = plan else {
        return false;
    };
    let speeds = |v: Vec3| [v.x, v.y, v.z].map(|c| (c / PER_SECOND) as f32);
    let (move_speed, turn_speed) = (speeds(body.velocity), speeds(body.angular_velocity));
    if !move_speed.iter().chain(&turn_speed).all(|v| v.is_finite()) {
        return false;
    }
    // SAFETY: promised by the caller.
    unsafe {
        (*car).vehicle.move_speed = move_speed;
        (*car).vehicle.turn_speed = turn_speed;
    }
    let mut state = state();
    state.active = Some(active);
    state.recorder.loads(active.car, loads);
    true
}

fn vector([x, y, z]: [f32; 3]) -> Vec3 {
    Vec3::new(x.into(), y.into(), z.into())
}

/// What the physics makes of this frame: the body as its suspension leaves it, and each
/// wheel's push.
///
/// # Safety
/// `car` must be a live car.
unsafe fn plan(car: &Automobile, address: usize) -> Option<(Active, Body, [f64; 4])> {
    let vehicle = &car.vehicle;
    let settings = hooks::physics_settings(vehicle.model_index)?;
    let key = (address, vehicle.model_index);
    let candidate = Candidate {
        model: vehicle.model_index,
        vehicle_type: vehicle.vehicle_type,
        vehicle_sub_type: vehicle.vehicle_sub_type,
        status: vehicle.type_and_status >> 3,
        handling_flags: vehicle.handling_flags,
        physical_flags: vehicle.physical_flags,
    };
    if let Some(reason) = candidate.refusal() {
        report(key, Err(reason.to_owned()));
        return None;
    }
    // SAFETY: a live vehicle's matrix, if it has one.
    let matrix = unsafe { vehicle.matrix.as_ref() }?;
    let axes = Axes {
        right: vector(matrix.right),
        forward: vector(matrix.forward),
        up: vector(matrix.up),
    };
    let time_step = api::time_step();
    let forward_speed = vector(vehicle.move_speed).dot(axes.forward) as f32;
    // Written so that a NaN time step leaves the frame to the game too.
    let running = time_step > 0.0;
    if !running || game_keeps_frame(matrix.up[2], forward_speed, car.compression) {
        return None;
    }

    let gravity = f64::from(api::gravity()) * PER_SECOND * PER_SECOND;
    // SAFETY: `car` is a live car.
    let setup = unsafe { stock(car) }.and_then(|stock| {
        stock
            .setup(&settings, gravity)
            .map_err(|error| error.to_string())
    });
    let setup = match setup {
        Ok(setup) => setup,
        Err(reason) => {
            report(key, Err(reason));
            return None;
        }
    };
    report(key, Ok(()));
    describe_settings(&settings);

    let dt = f64::from(time_step.min(LONGEST_STEP)) / PER_SECOND;
    let [x, y, z] = vehicle.centre_of_mass.map(f64::from);
    let centre = axes.right * x + axes.forward * y + axes.up * z;
    let position = vector(matrix.position);
    let mut body = Body {
        mass: f64::from(vehicle.mass),
        inertia: setup.inertia,
        axes,
        // The game gave the whole frame's gravity; the sub-steps give it back with the
        // springs.
        velocity: vector(vehicle.move_speed) * PER_SECOND + Vec3::UP * (gravity * dt),
        angular_velocity: vector(vehicle.turn_speed) * PER_SECOND,
    };
    let contacts: [Option<Contact>; 4] = std::array::from_fn(|i| {
        let compression = car.compression[i];
        if compression >= 1.0 {
            return None;
        }
        let normal = vector(car.contacts[i].normal)
            .normalized()
            .unwrap_or(axes.up);
        let entity = car.wheel_entity[i];
        let ground_velocity = if entity.is_null() {
            Vec3::ZERO
        } else {
            // SAFETY: the game keeps a wheel's entity only while it is a live moving one.
            vector(unsafe { api::speed_at(entity, car.wheel_entity_position[i]) }) * PER_SECOND
        };
        Some(Contact {
            arm: vector(car.contacts[i].point) - position - centre,
            // Out of the surface towards the car.
            normal: if normal.dot(axes.up) < 0.0 {
                -normal
            } else {
                normal
            },
            ground_velocity,
            compression: f64::from((1.0 - compression) * car.spring_length[i]),
        })
    });
    let loads = setup.suspension.step(&mut body, &contacts, gravity, dt)?;
    let active = Active {
        car: address,
        frame: api::frame_counter(),
        steer: vehicle.steer_angle,
        tyre_scale: setup.tyre_scale,
        steering: setup.steering,
        mass: body.mass,
        inertia: setup.inertia,
        axes,
        centre,
    };
    Some((active, body, loads))
}

/// The steering the front wheels get: the driver's, held to what the tyres can use. The
/// drawn wheels get it too.
///
/// # Safety
/// `car` must be the live car the game is processing, with no reference to it held.
unsafe fn limit_steering(car: *mut Automobile, active: &Active) -> f32 {
    // SAFETY: promised by the caller.
    let vehicle = unsafe { &(*car).vehicle };
    let velocity = vector(vehicle.move_speed) * PER_SECOND;
    let travel = Travel {
        forward: velocity.dot(active.axes.forward),
        left: -velocity.dot(active.axes.right),
        yaw_rate: vector(vehicle.turn_speed).dot(active.axes.up) * PER_SECOND,
        handbrake: vehicle.handbrake_on(),
    };
    let steer = active.steering.limit(f64::from(active.steer), travel) as f32;
    // SAFETY: promised by the caller.
    unsafe { (*car).vehicle.steer_angle = steer };
    steer
}

/// The original turns the body as if it had one inertia, and only partly. Keep its yaw, and
/// give pitch and roll what its force does at the height it acts.
///
/// # Safety
/// `car` must be the live car the game is processing, with no reference to it held.
unsafe fn correct_turn(
    car: *mut Automobile,
    active: &Active,
    wheels: [i32; 2],
    move_speed: [f32; 3],
    turn_speed: [f32; 3],
) {
    // SAFETY: promised by the caller; the reference ends before the write.
    let turned = unsafe {
        let car = &*car;
        let vehicle = &car.vehicle;
        let Some(matrix) = vehicle.matrix.as_ref() else {
            return;
        };
        let position = vector(matrix.position);
        let arms = wheels
            .iter()
            .filter_map(|&wheel| usize::try_from(wheel).ok())
            .filter(|&wheel| car.compression.get(wheel).is_some_and(|&c| c < 1.0))
            .map(|wheel| vector(car.contacts[wheel].point) - position - active.centre);
        let (sum, count) = arms.fold((Vec3::ZERO, 0_u32), |(sum, count), arm| {
            (sum + arm, count + 1)
        });
        if count == 0 {
            return;
        }
        let body = Body {
            mass: active.mass,
            inertia: active.inertia,
            axes: active.axes,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        };
        let change = body.ground_force_turn(
            vector(vehicle.move_speed) - vector(move_speed),
            vector(vehicle.turn_speed) - vector(turn_speed),
            sum * (1.0 / f64::from(count)),
        );
        vector(turn_speed) + change
    };
    let turned = [turned.x, turned.y, turned.z].map(|c| c as f32);
    if turned.iter().all(|v| v.is_finite()) {
        // SAFETY: promised by the caller.
        unsafe { (*car).vehicle.turn_speed = turned };
    }
}

/// Tell the log, once per car and answer, whether the physics takes it.
fn report(car: CarKey, answer: Result<(), String>) {
    let news = (car, answer);
    let mut state = state();
    if state.reported.as_ref() == Some(&news) {
        return;
    }
    match &news.1 {
        Ok(()) => tracing::info!("chassis: physics on for vehicle {}", car.1),
        Err(reason) => tracing::info!(
            "chassis: vehicle {} keeps the game's physics: {reason}",
            car.1
        ),
    }
    state.reported = Some(news);
}

/// Tell the log, once, what the settings ask.
fn describe_settings(settings: &PhysicsSettings) {
    static SAID: OnceLock<()> = OnceLock::new();
    SAID.get_or_init(|| {
        tracing::info!(
            "chassis: grip {}, stiffness {}, damping {}, anti-roll {}",
            settings.grip,
            settings.stiffness,
            settings.damping,
            settings.anti_roll,
        );
    });
}

/// Whether `car` is the player's, and a car proper: not a monster truck, quad or trailer.
fn is_measured(car: *mut Automobile) -> bool {
    if car.is_null() || car.cast() != api::find_player_vehicle() {
        return false;
    }
    // SAFETY: `car` is the live car the game is processing.
    let vehicle = unsafe { &(*car).vehicle };
    vehicle.vehicle_type == 0 && vehicle.vehicle_sub_type == 0
}

fn measure(car: &Automobile, address: usize) {
    let vehicle = &car.vehicle;
    // SAFETY: a live vehicle's matrix, if it has one.
    let Some(matrix) = (unsafe { vehicle.matrix.as_ref() }) else {
        return;
    };
    let frame = Frame {
        time_step: api::time_step(),
        velocity: vehicle.move_speed,
        turn_speed: vehicle.turn_speed,
        right: matrix.right,
        forward: matrix.forward,
        up: matrix.up,
        steer: vehicle.steer_angle,
        compression: std::array::from_fn(|i| (1.0 - car.compression[i]) * car.spring_length[i]),
        loads: None,
        front: None,
        rear: None,
    };

    let mut state = state();
    let key = (address, vehicle.model_index);
    if state.described != Some(key) {
        state.described = Some(key);
        describe(car);
    }
    let line = state
        .recorder
        .frame(address, api::frame_counter(), frame, car.wheel_states);
    drop(state);
    if let Some(line) = line {
        tracing::info!("{line}");
    }
}

/// What the stock handling and the model say about this car.
///
/// # Safety
/// `car` must be a live car.
unsafe fn stock(car: &Automobile) -> Result<Stock, String> {
    let vehicle = &car.vehicle;
    // SAFETY: a live vehicle's handling data, if it has any.
    let handling = unsafe { vehicle.handling.as_ref() }.ok_or("no handling data")?;
    // SAFETY: the model of a live vehicle is loaded.
    let lines = unsafe { suspension_lines(vehicle.model_index) }.ok_or("no suspension lines")?;
    Ok(Stock {
        mass: vehicle.mass,
        centre_of_mass: vehicle.centre_of_mass,
        force_level: handling.suspension_force,
        bias: handling.suspension_bias,
        turn_mass: vehicle.turn_mass,
        traction_multiplier: handling.traction_multiplier,
        lines,
        spring_length: car.spring_length,
        line_length: car.line_length,
    })
}

/// Log the numbers derived for this car.
fn describe(car: &Automobile) {
    let model = car.vehicle.model_index;
    // SAFETY: `car` is a live car.
    let stock = match unsafe { stock(car) } {
        Ok(stock) => stock,
        Err(reason) => {
            tracing::warn!("chassis: vehicle {model}: {reason}");
            return;
        }
    };
    tracing::info!(
        "chassis: vehicle {model}: mass {:.0} kg, centre of mass {:.2?}, suspension force {:.2} bias {:.2}, traction {:.2}, spring {:.3?} m",
        stock.mass,
        stock.centre_of_mass,
        stock.force_level,
        stock.bias,
        stock.traction_multiplier,
        stock.spring_length,
    );
    match stock.geometry() {
        Ok(geometry) => {
            let axle = |name: &str, axle: Axle| {
                tracing::info!(
                    "chassis: {name} axle: {:.0} N a wheel, rest compression {:.3} m, stock frequency {:.2} Hz, track {:.2} m",
                    axle.load,
                    axle.rest,
                    axle.frequency,
                    axle.track,
                );
            };
            tracing::info!(
                "chassis: collision line check passed, wheelbase {:.2} m, derived stock grip {:.1} m/s2",
                geometry.wheelbase,
                geometry.stock_grip,
            );
            axle("front", geometry.front);
            axle("rear", geometry.rear);
        }
        Err(error) => tracing::warn!("chassis: vehicle {model}: {error}"),
    }
}

/// The four suspension lines of the collision model of `model`, shared by every car of the
/// model: only ever read.
///
/// # Safety
/// `model` must be the loaded model of an automobile.
unsafe fn suspension_lines(model: i16) -> Option<[SuspensionLine; 4]> {
    /// One `CColLine`: start, a size, end, a size.
    #[repr(C)]
    #[derive(Clone, Copy)]
    struct Line {
        start: [f32; 3],
        _start_size: f32,
        end: [f32; 3],
        _end_size: f32,
    }
    const _: () = assert!(size_of::<Line>() == 0x20);

    let index = usize::try_from(model).ok()?;
    // SAFETY: the caller promises a loaded model, so the chain from the model info to the
    // lines is the game's own. Each pointer is checked for null before it is followed.
    unsafe {
        let pointer = |address: usize| {
            let value = std::ptr::read(address as *const usize);
            (value != 0).then_some(value)
        };
        let info = pointer(MODEL_INFOS + 4 * index)?;
        let col_model = pointer(info + 0x14)?;
        let data = pointer(col_model + 0x2C)?;
        let lines = std::ptr::read(pointer(data + 0x10)? as *const [Line; 4]);
        Some(lines.map(|line| SuspensionLine {
            start: line.start,
            end: line.end,
        }))
    }
}
