//! The vehicle physics' hooks: `CAutomobile::ProcessSuspension`, `ProcessCarWheelPair` and
//! `PreRender`.
//!
//! For a car the physics takes, the suspension hook moves the body on springs of its own in
//! place of the original, and the wheel pair hook runs tyres and wheels of its own in place of
//! that one: it holds the first axle's call and, on the second, does all four wheels together,
//! with its own steering, and Flywheel's engine stepped against them if it drives the car (the
//! drive hook has then only stored the pedals). The `PreRender` hook draws the wheels turning
//! as they do. Every other car, and every frame the physics cannot do, goes to the originals as
//! the game asked. The player's car is measured either way.

use std::{
    panic::{self, AssertUnwindSafe},
    sync::{Mutex, MutexGuard, OnceLock, PoisonError},
};

use flywheel_chassis::{
    Axes, Body, Contact, Inertia, Rack, Steady, Steering, Stepped, Travel, Tyre, Vec3, Wheel,
    step_tyres,
};
use retour::GenericDetour;

use crate::{
    api,
    chassis::{
        Axle, AxleDemand, Candidate, Frame, Ground, PhysicsSettings, Recorder, Stock,
        SuspensionLine, TyreSetup, WheelCall, game_keeps_frame,
    },
    game::{Automobile, ColPoint},
    hooks,
    session::Driven,
};

/// The game's speeds are metres per 1/50 s, and its time step is in 1/50 s.
const PER_SECOND: f64 = 50.0;
/// The longest frame the game's own suspension takes into account, in time steps.
const LONGEST_STEP: f32 = 3.0;
/// `SURFACE_WHEELBASE`, what a wheel is made of to the game's grip table.
const WHEEL_SURFACE: u8 = 60;
/// The grip of a wheel on a dry road in that table.
const ROAD_GRIP: f32 = 4.5;
/// The adhesion group of road; those above it are loose ground.
const ROAD_GROUP: u8 = 2;
/// The wheel status of a burst tyre.
const BURST: u8 = 1;

const PROCESS_SUSPENSION: usize = 0x6AFB10;
const PROCESS_CAR_WHEEL_PAIR: usize = 0x6A4EC0;
const PRE_RENDER: usize = 0x6AAB50;
/// How the three functions start in the exe the addresses come from.
const SUSPENSION_START: [u8; 6] = [0x81, 0xEC, 0x40, 0x01, 0x00, 0x00];
const WHEEL_PAIR_START: [u8; 9] = [0x55, 0x8B, 0xEC, 0x90, 0xE9, 0xA8, 0xE9, 0xD5, 0xFF];
const PRE_RENDER_START: [u8; 8] = [0x6A, 0xFF, 0x90, 0xE9, 0x34, 0xE1, 0xD5, 0xFF];
/// The radius of a car's wheel where Flywheel's drivetrain does not say, m.
const WHEEL_RADIUS: f64 = 0.33;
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

/// `void CAutomobile::PreRender()`.
type PreRenderFn = unsafe extern "fastcall" fn(*mut Automobile, usize);

static SUSPENSION: OnceLock<GenericDetour<SuspensionFn>> = OnceLock::new();
static RENDER: OnceLock<GenericDetour<PreRenderFn>> = OnceLock::new();
static WHEEL_PAIR: OnceLock<GenericDetour<WheelPairFn>> = OnceLock::new();
static STATE: Mutex<State> = Mutex::new(State {
    recorder: Recorder::new(),
    described: None,
    active: None,
    rack: Rack::STRAIGHT,
    held: None,
    reported: None,
    rolling: None,
});

/// A car and its model.
type CarKey = (usize, i16);

struct State {
    recorder: Recorder,
    /// The car whose derived numbers are in the log.
    described: Option<CarKey>,
    /// The car the physics is running this frame.
    active: Option<Active>,
    /// Its front wheels on their way to the car's course.
    rack: Rack,
    /// The first axle's call of this frame, waiting for the second.
    held: Option<PairCall>,
    /// The last car the log was told about, and why the physics left it to the game, if it did.
    reported: Option<(CarKey, Result<(), String>)>,
    /// The car's wheels as the last frame left them turning.
    rolling: Option<Rolling>,
}

#[derive(Clone, Copy)]
struct Rolling {
    car: usize,
    frame: u32,
    /// rad/s, forwards positive.
    speeds: [f64; 4],
}

/// What the suspension hook leaves for the wheel pair hook of the same frame.
#[derive(Clone, Copy)]
struct Active {
    car: usize,
    frame: u32,
    /// `m_fSteerAngle` before the stock limiter.
    steer: f32,
    steering: Steering,
    /// The frame's length, s.
    dt: f64,
    mass: f64,
    inertia: Inertia,
    axes: Axes,
    /// The centre of mass from the car's position, in the world.
    centre: Vec3,
    tyres: TyreSetup,
    /// Each wheel's push into the ground, N.
    loads: [f64; 4],
}

/// The arguments of one `ProcessCarWheelPair` call. The two pointers are kept as numbers: the
/// game's arrays they point to live on until both calls have returned.
#[derive(Clone, Copy)]
struct PairCall {
    left: i32,
    right: i32,
    steer: f32,
    contact_speeds: usize,
    contact_points: usize,
    traction: f32,
    acceleration: f32,
    brake: f32,
    front: u8,
}

impl PairCall {
    fn demand(&self) -> AxleDemand {
        AxleDemand {
            steer: self.steer,
            traction: self.traction,
            acceleration: self.acceleration,
            brake: self.brake,
        }
    }
}

/// What the wheel pair hook does with a call.
enum Action {
    /// Run the original with these arguments.
    Original(PairCall),
    /// Nothing: the tyres have done it, or will on the other axle's call.
    Replaced,
    /// The tyres failed: run the original for the held call and this one.
    Both([PairCall; 2]),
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
    check_start("PreRender", PRE_RENDER, &PRE_RENDER_START);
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

        let render = GenericDetour::<PreRenderFn>::new(
            std::mem::transmute::<usize, PreRenderFn>(PRE_RENDER),
            pre_render_detour,
        )?;

        // Store before enabling: a detour must find its original as soon as it can run.
        let (Ok(()), Ok(()), Ok(())) = (
            SUSPENSION.set(suspension),
            WHEEL_PAIR.set(wheel_pair),
            RENDER.set(render),
        ) else {
            unreachable!("hooks are installed once");
        };
        if let Some(hook) = SUSPENSION.get() {
            hook.enable()?;
        }
        if let Some(hook) = WHEEL_PAIR.get() {
            hook.enable()?;
        }
        if let Some(hook) = RENDER.get() {
            hook.enable()?;
        }
    }
    Ok(())
}

/// Whether the physics runs the wheels of `car` this frame: its suspension has run, and the
/// wheel pair calls to come will be replaced.
pub(crate) fn wheels_simulated(car: usize) -> bool {
    state()
        .active
        .is_some_and(|active| active.car == car && active.frame == api::frame_counter())
}

/// The game draws each wheel turning as fast as it reckons the road goes by. Draw the player's
/// as they really turn.
unsafe extern "fastcall" fn pre_render_detour(car: *mut Automobile, edx: usize) {
    let Some(hook) = RENDER.get() else {
        return;
    };
    let speeds = panic::catch_unwind(AssertUnwindSafe(|| {
        let rolling = state().rolling?;
        (rolling.car == car as usize && rolling.frame == api::frame_counter() && is_measured(car))
            // rad per 1/50 s, and negative forwards.
            .then(|| rolling.speeds.map(|speed| (-speed / PER_SECOND) as f32))
    }))
    .unwrap_or(None);
    // SAFETY: `car` is the live car the game is drawing; nothing holds a reference.
    let before = speeds.map(|_| unsafe { (*car).wheel_rotation });
    // SAFETY: same arguments the game gave us.
    unsafe { hook.call(car, edx) };
    if let (Some(speeds), Some(before)) = (speeds, before) {
        let time_step = api::time_step();
        for i in 0..4 {
            // SAFETY: as above. The original has turned the wheels its way; turn them ours.
            unsafe {
                (*car).wheel_speed[i] = speeds[i];
                (*car).wheel_rotation[i] = before[i] + time_step * speeds[i];
            }
        }
    }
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
    let given = PairCall {
        left,
        right,
        steer,
        contact_speeds: contact_speeds as usize,
        contact_points: contact_points as usize,
        traction,
        acceleration,
        brake,
        front,
    };
    let original = |call: PairCall| {
        // SAFETY: the arguments the game gave us in this frame, the steering, traction and
        // brake possibly changed.
        unsafe {
            hook.call(
                car,
                edx,
                call.left,
                call.right,
                call.steer,
                call.contact_speeds as *const [[f32; 3]; 4],
                call.contact_points as *const [[f32; 3]; 4],
                call.traction,
                call.acceleration,
                call.brake,
                call.front,
            );
        }
    };
    let action = panic::catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: `car` is the car the game is processing, and nothing holds a reference.
        unsafe { wheel_pair(car, given) }
    }))
    .unwrap_or(Action::Original(given));
    match action {
        Action::Original(call) => original(call),
        Action::Replaced => {}
        Action::Both(calls) => calls.into_iter().for_each(original),
    }
}

/// Decide what becomes of one wheel pair call, and do the tyres when both are in.
///
/// # Safety
/// `car` must be the car the game is processing, or null, with no reference to it held.
unsafe fn wheel_pair(car: *mut Automobile, mut call: PairCall) -> Action {
    if !is_measured(car) {
        return Action::Original(call);
    }
    let active = state()
        .active
        .filter(|active| active.car == car as usize && active.frame == api::frame_counter());
    if let Some(active) = &active {
        // Below -100 the axle does not steer.
        if call.front != 0 && call.steer > -100.0 {
            // SAFETY: promised by the caller.
            call.steer = unsafe { steer_front_wheels(car, active) };
        }
    }
    state().recorder.wheel_call(
        car as usize,
        call.front != 0,
        WheelCall {
            steer: call.steer,
            traction: call.traction,
            acceleration: call.acceleration,
            brake: call.brake,
        },
    );
    let Some(active) = active else {
        state().held = None;
        return Action::Original(call);
    };
    // The first axle's call waits for the second. The suspension hook drops a call left over
    // from an earlier frame.
    let held = state().held.take();
    let Some(held) = held else {
        state().held = Some(call);
        return Action::Replaced;
    };
    let done = panic::catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: promised by the caller.
        unsafe { run_tyres(car, &active, [held, call]) }
    }))
    .unwrap_or(false);
    if done {
        Action::Replaced
    } else {
        Action::Both([held, call])
    }
}

/// Turn all four wheels and give them their forces for this frame, with Flywheel's engine
/// against them if it drives the car, and leave the game's wheel states, wheel speeds, gear and
/// tyre temperature to match. `false`, with nothing changed, if it cannot.
///
/// # Safety
/// `car` must be the live car the game is processing, with no reference to it held.
unsafe fn run_tyres(car: *mut Automobile, active: &Active, calls: [PairCall; 2]) -> bool {
    let [front, rear] = match calls.map(|call| call.front != 0) {
        [true, false] => calls,
        [false, true] => [calls[1], calls[0]],
        _ => return false,
    };
    let axles = [front.demand(), rear.demand()];
    let time_step = api::time_step();
    // Written so that a NaN fails too.
    let running = time_step > 0.0;
    if !running {
        return false;
    }
    let held_speeds = state().rolling.filter(|rolling| {
        rolling.car == car as usize && api::frame_counter().wrapping_sub(rolling.frame) == 1
    });
    hooks::with_turning_session(car.cast(), |session| {
        let radius = session
            .as_ref()
            .map_or(WHEEL_RADIUS, |session| session.wheel_radius());
        // SAFETY: promised by the caller; the reference ends before anything is written.
        let planned = unsafe { wheel_frame(&*car, active, axles, radius, held_speeds) };
        let Some((mut body, tyres, mut wheels, thrust)) = planned else {
            return (false, None);
        };
        let dt = f64::from(time_step.min(LONGEST_STEP)) / PER_SECOND;
        let forward = body.axes.forward;
        // SAFETY: promised by the caller.
        let velocity = unsafe { (*car).vehicle.move_speed };
        let along = vector(velocity).dot(forward) as f32;

        let (stepped, response) = match session {
            Some(session) => {
                body.velocity += forward * session.push(time_step, along);
                let Some(stepped) = step_tyres(&mut body, &tyres, &mut wheels, session, dt) else {
                    return (false, None);
                };
                let ended = (body.velocity.dot(forward) / PER_SECOND) as f32;
                let driven = driven(active, &stepped, &wheels);
                (stepped, session.finish_wheels(driven, ended))
            }
            // The game's thrust, as torque at each wheel.
            None => {
                let mut torques = Steady(thrust);
                let Some(stepped) = step_tyres(&mut body, &tyres, &mut wheels, &mut torques, dt)
                else {
                    return (false, None);
                };
                (stepped, None)
            }
        };

        let speeds = |v: Vec3| [v.x, v.y, v.z].map(|c| (c / PER_SECOND) as f32);
        let (move_speed, turn_speed) = (speeds(body.velocity), speeds(body.angular_velocity));
        if !move_speed.iter().chain(&turn_speed).all(|v| v.is_finite()) {
            return (false, response);
        }
        state().rolling = Some(Rolling {
            car: car as usize,
            frame: api::frame_counter(),
            speeds: wheels.map(|wheel| wheel.speed),
        });
        // SAFETY: promised by the caller.
        let car = unsafe { &mut *car };
        car.vehicle.move_speed = move_speed;
        car.vehicle.turn_speed = turn_speed;
        if let Some(response) = &response {
            car.vehicle.current_gear = response.gear_byte;
        }
        let gas = car.vehicle.gas_pedal;
        for i in 0..4 {
            if tyres[i].is_some() {
                car.wheel_states[i] = active.tyres.game_state(i, stepped.states[i], gas);
            }
            car.wheel_speed[i] = (-wheels[i].speed / PER_SECOND) as f32;
        }
        car.tyre_temperature = active.tyres.cooled(car.tyre_temperature, time_step);
        (true, response)
    })
}

/// What the tyres did to the driven wheels.
fn driven(active: &Active, stepped: &Stepped, wheels: &[Wheel; 4]) -> Driven {
    let sum = |of: [f64; 4]| {
        (0..4)
            .filter(|&i| active.tyres.driven(i))
            .map(|i| of[i])
            .sum()
    };
    let rims = wheels.map(|wheel| wheel.speed * wheel.radius);
    Driven {
        force: sum(stepped.forward_force),
        brake_torque: sum(stepped.brake_torque),
        rims: (
            rims.into_iter().fold(f64::MIN, f64::max),
            rims.into_iter().fold(f64::MAX, f64::min),
        ),
    }
}

/// The body, its tyres, its wheels and what the game's thrust would put on each.
type WheelFrameParts = (Body, [Option<Tyre>; 4], [Wheel; 4], [f64; 4]);

/// What this frame's tyre step starts from. The wheels go on turning as `held` left them, or
/// roll with the car where nothing did.
///
/// # Safety
/// `car` must be a live car.
unsafe fn wheel_frame(
    car: &Automobile,
    active: &Active,
    axles: [AxleDemand; 2],
    radius: f64,
    held: Option<Rolling>,
) -> Option<WheelFrameParts> {
    let vehicle = &car.vehicle;
    // SAFETY: a live vehicle's matrix, if it has one.
    let matrix = unsafe { vehicle.matrix.as_ref() }?;
    let position = vector(matrix.position);
    let axes = Axes {
        right: vector(matrix.right),
        forward: vector(matrix.forward),
        up: vector(matrix.up),
    };
    let body = Body {
        mass: active.mass,
        inertia: active.inertia,
        axes,
        velocity: vector(vehicle.move_speed) * PER_SECOND,
        angular_velocity: vector(vehicle.turn_speed) * PER_SECOND,
    };
    let time_step = api::time_step();
    let handbrake = vehicle.handbrake_on();
    let burnout = car.doing_burnout != 0;
    let rolling = body.velocity.dot(axes.forward) / radius;
    let grounded: [bool; 4] =
        std::array::from_fn(|i| car.wheel_counts[i] > 0.0 && active.loads[i] > 0.0);
    // Every wheel is asked, in the air too: its brake and the engine still turn it.
    let demands = std::array::from_fn::<_, 4, _>(|i| {
        let contact = &car.contacts[i];
        let ground = Ground {
            surface: 1.0,
            wet: 1.0,
            loose: false,
            damage: if car.wheel_status[i] == BURST {
                car.wheel_damage_effect
            } else {
                1.0
            },
            rear_temperature: car.tyre_temperature,
            handbrake,
            time_step,
        };
        let ground = if grounded[i] {
            Ground {
                // SAFETY: the collision point of a wheel on the ground.
                surface: unsafe { surface_grip(contact) },
                wet: api::wet_multiplier(contact.surface_b),
                loose: api::adhesion_group(contact.surface_b) > ROAD_GROUP,
                ..ground
            }
        } else {
            ground
        };
        active.tyres.demand(i, axles[i % 2], ground)
    });
    let tyres: [Option<Tyre>; 4] = std::array::from_fn(|i| {
        if !grounded[i] {
            return None;
        }
        let contact = &car.contacts[i];
        let normal = vector(contact.normal).normalized().unwrap_or(axes.up);
        let normal = if normal.dot(axes.up) < 0.0 {
            -normal
        } else {
            normal
        };
        let straight = (axes.forward - normal * axes.forward.dot(normal)).normalized()?;
        let to_left = normal.cross(straight);
        let axle = axles[i % 2];
        // Below -100 the axle does not steer.
        let steer = if axle.steer > -100.0 {
            f64::from(axle.steer)
        } else {
            0.0
        };
        let (sin, cos) = steer.sin_cos();
        let entity = car.wheel_entity[i];
        let ground_velocity = if entity.is_null() {
            Vec3::ZERO
        } else {
            // SAFETY: the game keeps a wheel's entity only while it is a live moving one.
            vector(unsafe { api::speed_at(entity, car.wheel_entity_position[i]) }) * PER_SECOND
        };
        Some(Tyre {
            arm: vector(contact.point) - position - active.centre,
            forward: straight * cos + to_left * sin,
            left: to_left * cos - straight * sin,
            ground_velocity,
            load: active.loads[i],
            static_load: active.tyres.static_load[i],
            grip: demands[i].grip,
            sliding: active.tyres.sliding,
        })
    });
    let wheels = std::array::from_fn(|i| {
        let speed = held.map_or(rolling, |held| held.speeds[i]);
        active.tyres.wheel(i, demands[i], speed, radius, burnout)
    });
    let thrust = demands.map(|demand| demand.drive * radius);
    let thrust = thrust.map(|torque| if torque.is_finite() { torque } else { 0.0 });
    Some((body, tyres, wheels, thrust))
}

/// The grip of what `contact` is on, against dry road.
///
/// # Safety
/// `contact` must be a wheel's collision point in a live car.
unsafe fn surface_grip(contact: &ColPoint) -> f32 {
    let mut asked = *contact;
    asked.surface_a = WHEEL_SURFACE;
    // SAFETY: a whole `CColPoint`, as the game lays it out.
    unsafe { api::adhesive_limit((&raw const asked).cast()) / ROAD_GRIP }
}

/// Run the physics' suspension on the player's car, if it takes it this frame. `false` leaves
/// the frame to the original.
///
/// # Safety
/// `car` must be the live car the game is processing, with no reference to it held.
unsafe fn simulate(car: *mut Automobile) -> bool {
    {
        let mut state = state();
        state.active = None;
        state.held = None;
    }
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
        steering: setup.steering,
        dt,
        mass: body.mass,
        inertia: setup.inertia,
        axes,
        centre,
        tyres: setup.tyres,
        loads,
    };
    Some((active, body, loads))
}

/// The steering the front wheels get, from the driver's and the way the car is going. The
/// drawn wheels get it too.
///
/// # Safety
/// `car` must be the live car the game is processing, with no reference to it held.
unsafe fn steer_front_wheels(car: *mut Automobile, active: &Active) -> f32 {
    // SAFETY: promised by the caller.
    let vehicle = unsafe { &(*car).vehicle };
    let velocity = vector(vehicle.move_speed) * PER_SECOND;
    let travel = Travel {
        forward: velocity.dot(active.axes.forward),
        left: -velocity.dot(active.axes.right),
    };
    let input = f64::from(active.steer);
    let steer = active
        .steering
        .wheels(&mut state().rack, input, travel, active.dt) as f32;
    // SAFETY: promised by the caller.
    unsafe { (*car).vehicle.steer_angle = steer };
    steer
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
        traction_bias: handling.traction_bias,
        traction_loss: handling.traction_loss,
        brake_bias: handling.brake_bias,
        steering_lock: handling.steering_lock,
        drive_type: handling.transmission.drive_type,
        handling_flags: vehicle.handling_flags,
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
