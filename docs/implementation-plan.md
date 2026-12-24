# Implementation plan

How Flywheel goes from an empty workspace to a playable FlywheelSA release: a realistic engine, clutch and gearbox for GTA: San Andreas, with manual gearboxes first.

## Goals

- Replace San Andreas's fake, speed-based gearbox with a real drivetrain simulation: engine torque curve, flywheel inertia, clutch slip, gear ratios, final drive.
- Gearbox types: manual (H-pattern and sequential), automatic, later CVT.
- Keyboard, controller and wheel (with pedals and H-shifter) support.
- Per-vehicle tuning in plain files, editable while the game runs.
- Keep the simulation game-agnostic, so later games (Vice City, GTA III, IV) reuse it.

## Not goals for the first release

- Replacing SA's tire and suspension model. Flywheel only replaces how much drive force reaches the wheels.
- AI vehicles. They keep the stock behaviour.
- Planes, helicopters and boats.
- The Definitive Edition, or any exe other than PC 1.0 US.

## Architecture

```
crates/
  flywheel-drivetrain/   pure Rust, no game code, SI units, fully unit-tested
  flywheel-audio/        the engine sound simulation, no game code
  flywheel-camera/       the camera motion, no game code
  flywheel-sa/           .asi plugin: game structs, hooks, input, HUD, sound output, config
  xtask/                 build, install and report commands
```

- **`flywheel-drivetrain`** is the simulation. It takes inputs (throttle, clutch, gear request, wheel speed), steps with a fixed timestep, and returns wheel torque and engine state (RPM, stalled, gear). It knows nothing about any game.
- **`flywheel-sa`** is a thin layer between the game and the sim. It reads the car's state, calls the sim, converts the result to SA's units and hands it back to the game. Unsafe code lives only here.

Later games add `flywheel-<game>` crates that reuse `flywheel-drivetrain`.

## Game facts this plan relies on

Taken from [gta-reversed](https://github.com/gta-reversed/gta-reversed) and [plugin-sdk](https://github.com/DK22Pac/plugin-sdk) for the 1.0 US exe. Each one gets a compile-time or start-up check in code.

| What | Value | Notes |
|---|---|---|
| `cTransmission::CalculateDriveAcceleration` | `0x6D05E0` | `thiscall`. The main hook. Called from `CAutomobile::ProcessControl` |
| `cTransmission` size | `0x68` | Lives inside the handling data, so it's **shared by every car of a model** |
| `CVehicle::m_pHandlingData` | `0x384` | |
| `CVehicle::m_fGasPedal` / `m_fBreakPedal` | `0x49C` / `0x4A0` | |
| `CVehicle::m_nCurrentGear` | `0x4B4` | `u8`, 0 = reverse |
| `CVehicle::m_fGearChangeCount` | `0x4B8` | |
| `CEntity::m_nModelIndex` | `0x22` | `i16` |
| `tHandlingData::m_fMass` | `0x4` | kg. Size of `tHandlingData` is `0xE0` |
| `FindPlayerVehicle(int, bool)` | `0x56E0D0` | `cdecl` |
| `CTimer::ms_fTimeStep` | `0xB7CB5C` | Frame time in 1/50 s units (1.0 at 50 fps) |
| `CGame::Process` | `0x53BEE0` | Per-frame hook point if needed |
| Exe check: 1.0 US Compact | `*(u32*)0x401000 == 0x53EC8B55` | From plugin-sdk |
| Exe check: 1.0 US Hoodlum | `*(u32*)0x401000 == 0x16197BE9` | From plugin-sdk |

The drive hook signature:

```cpp
float cTransmission::CalculateDriveAcceleration(
    const float& gasPedal, uint8& currentGear, float& gearChangeCount,
    float& velocity, float* inertia1, float* inertia2,
    uint8 driveWheelsOnGround, uint8 handlingCheat);
```

- **Finding the car:** the hook's `this` is the shared transmission, not the car. `currentGear` points into the car, so the car is at `(u8*)&currentGear - 0x4B4`. Compare that with `FindPlayerVehicle()` to pick out the player's car.
- **Units:** game velocity is metres per 1/50 s, so m/s = `velocity * 50`. The returned value is a velocity change for this step: the stock code multiplies by `CTimer::ms_fTimeStep`, and the caller divides by `m_fVelocityFrequency`.
- **Bikes:** in gta-reversed, only `CAutomobile` calls this function. `CBike::ProcessControl` (`0x6B9250`) isn't reverse-engineered yet, so this was checked in game in phase 2: bikes do go through the hook.

## Vehicle kinds

| Class | Includes | Goes through the hook? | Plan |
|---|---|---|---|
| `CAutomobile` | Cars, vans, trucks, buses | Yes | Main target |
| `CQuadBike`, `CMonsterTruck` | Quads, monster trucks | Yes (subclasses of `CAutomobile`) | Covered by the same hook |
| `CTrailer` | Trailers | Subclass of `CAutomobile`, no engine | Skip |
| `CPlane`, `CHeli` | Aircraft | Subclasses of `CAutomobile`, but the transmission is skipped for them | Skip |
| `CBike` | Motorbikes | Yes (checked in phase 2) | Same hook; support in phase 9 |
| `CBmx` | BMX | Pedal-powered | Skip |
| `CBoat` | Boats | Separate code and handling data | Maybe later, with a simpler engine-plus-propeller model |
| `CTrain` | Trains | Track-bound | Skip |

Most differences between vehicles are just parameters of the same model (a sportbike is a light, high-revving engine with a sequential box; a bus is a heavy diesel with an automatic). Only two parts come in different types:

- **Power source:** combustion engine (idle, stalling, clutch) or electric motor (flat torque then constant power, no clutch, no stall). SA marks electric vehicles with engine type `E`.
- **Gearbox:** manual H-pattern, sequential, automatic, or single-speed.

## Phases

Each phase ends with something you can check, either in tests or in game.

| Phase | Status |
|---|---|
| 0. Toolchain and dev install | Done |
| 1. Plugin bootstrap | Done |
| 2. Observe the stock drivetrain | Done |
| 3. Drivetrain simulation | Done |
| 4. Drive the player's car with the sim | Done |
| 5. Input | Built. Keyboard works; the controller layout is rough, to be revisited |
| 6. Per-vehicle configuration | Done, with some parts left for later. Engine response added after: done |
| 7. Engine sound | Done. Physical turbo model added after: done |
| 8. HUD | Done, including the boost gauge added after |
| 9. Coverage and release | Not started |
| 10. Camera motion | Done |

### Phase 0: Toolchain and dev install (done)

- Windows linker: `cargo-xwin` (MSVC, gives PDB debug files, requires accepting Microsoft's license). Chosen over `mingw-w64-gcc`.
- Set up a clean dev install: SA 1.0 US Compact exe, Ultimate ASI Loader, SilentPatch, nothing else. Keep a separate install for playing.
- Run it under Proton or Wine with the ASI loader's DLL override (for example `WINEDLLOVERRIDES="vorbisFile=n,b"`).
- Add `cargo xtask debug:build`: build `flywheel-sa` and copy it as `FlywheelSA.asi` into the game directory given by `GTASA_DIR` in a gitignored `.env`.

**Done when:** an empty `.asi` builds, is copied over and the game starts with it loaded.

### Phase 1: Plugin bootstrap (done)

- `DllMain`: on attach, check the exe version (table above) and do nothing if it's not 1.0 US.
- Log to `FlywheelSA.log` next to the exe with `tracing`. Panic hook that writes the message and backtrace to the log.
- `#[repr(C)]` game structs for only the fields we need, with `const` size and offset assertions.
- Hooking with `retour`, without its nightly `thiscall` support: a `thiscall` function takes `this` in ECX and the rest on the stack, so it is hooked as an `extern "fastcall"` function with a dummy second (EDX) argument. The first hook lands in phase 2, where `retour` is added.

Notes from the implementation:

- The plugin links the CRT statically (`.cargo/config.toml`), so it doesn't depend on the Visual C++ runtime being installed in the game's Wine prefix.
- On an unsupported exe the plugin does nothing at all, not even a log file, as specified.
- The game structs only compile for 32-bit targets, where `cargo check -p flywheel-sa --target i686-pc-windows-msvc` runs the offset assertions.

**Done when:** the log shows "loaded, game version 1.0 US Compact" and the game runs normally.

### Phase 2: Observe the stock drivetrain (done)

- Hook `CalculateDriveAcceleration` and pass through to the original.
- For the player's car only, log gas, brake, gear, speed (km/h), returned acceleration, timestep, model ID, mass, and the stock handling values (gear count, max speed, engine acceleration, inertia, drive type).
- A small on-screen debug overlay with the same values.
- Ride a motorbike and check whether the hook fires for it (the car recovered from `currentGear` will be a `CBike`).
- Measure SA's own air resistance: coast down from top speed with no throttle and log the deceleration. (Result at the time: no real air drag in the stock model. Corrected later: the game does apply `speed *= pow(1 - |speed| * m_fAirResistance, time_step)` per vehicle, and FlywheelSA gives that loss back so the simulation's drag is not counted twice. Top speed is the top gear's cap and the off-throttle slowdown is a constant deceleration from outside the transmission, see `docs/stock-drivetrain.md`.)

Implemented. The results are in [stock-drivetrain.md](stock-drivetrain.md): the stock formula, the gear table and shifting, that bikes use the hook, and the finding that SA's coast-down is a constant deceleration rather than air drag.

- **Hooks:** `CalculateDriveAcceleration` (as `fastcall`, see phase 1) and `CHud::Draw` (the overlay, drawn after the original HUD and flushed with `CFont::RenderFontBuffer`). Both pass straight through. Every address and struct offset was checked against plugin-sdk and gta-reversed, and the code addresses against the real `gta_sa.exe` (prologues, argument reads).
- **`retour` 0.4.0-alpha.4**, pinned: 0.3.1 doesn't compile on current rustc (it declares an `extern "win64"` ABI on 32-bit), and its `static_detour!` is nightly-only, so `GenericDetour` is used. It builds libudis86 from C, which needs `/FIstring.h` (set by the xtask, only for the plugin build).
- **Log** (`FlywheelSA.log`): a `vehicle ...` line whenever the player's car changes (model, mass, drag multiplier, velocity frequency, gear count, drive/engine type, engine acceleration, inertia, max velocity, the gear table), then a `drive ...` line every 5 game frames with gas, brake, gear, steering, yaw rate, handbrake, speed in km/h, the returned acceleration, the timestep and `accel_ms2`, the mean measured acceleration over that interval.
- **Bikes:** after 100 frames in a vehicle the log gets `verdict model=N drive_hook=fires` or `does_not_fire`, and the overlay says it too.
- **Overlay:** top left, the same values as the log.

What is still open (where the off-throttle deceleration comes from, braking strength) is listed at the end of that file and feeds phase 4.

**Done when:** driving a few cars produces logs that explain how the stock values map to acceleration, written down in `docs/`, and we know whether bikes use the hook.

### Phase 3: Drivetrain simulation (`flywheel-drivetrain`) (done)

Built and tested entirely on Linux, no game needed.

- **Power source**, two kinds behind one interface:
  - combustion engine: torque curve (RPM → Nm, interpolated), flywheel inertia, internal friction and engine braking, idle controller, rev limiter, stalling below a minimum RPM, starter;
  - electric motor: flat torque up to a base speed, then constant power, regenerative braking off throttle, no idle or stall.
- **Clutch:** pedal → engagement curve → torque capacity. Locks when the torque needed to match speeds is within capacity, otherwise slips. This is what makes a manual feel right.
- **Gearbox:** ratios, reverse, neutral, final drive, efficiency. Variants behind one interface:
  - manual H-pattern (any gear from neutral),
  - sequential (up and down only),
  - automatic (shift schedule by RPM and throttle, torque converter instead of a clutch),
  - single-speed (electric).
- **Differential:** split torque for front, rear or all-wheel drive.
- **Stepping:** fixed internal sub-step (around 1 kHz) whatever the game's frame time, to keep the clutch stable.
- **Tests:** idle holds steady, free rev hits the limiter, stalling in gear at zero speed, clutch locks at matching speeds, neutral sends no torque, engine braking off throttle, reverse sends negative torque, automatic shifts at the right RPM.
- Optional: a small `egui` app that plots torque, RPM and speed over a simulated run, for tuning without the game.

Implemented, with no dependencies and `#![forbid(unsafe_code)]`. 33 unit tests, 32 scenario tests and a doctest. What exists:

- **Power sources** behind `PowerSource`: `Engine` (torque curve, inertia, closed-throttle friction that gives the engine braking, an idle controller with feed-forward, rev limiter with hysteresis, stalling, starter) and `ElectricMotor` (flat torque to a base speed, then constant power, regen off throttle that fades to zero at standstill so there is no creep).
- **Coupling:** a trait, like `Gearbox`, with one type per kind: `Clutch` (pedal → capacity curve, with a bite zone), `TorqueConverter` (creeps at idle; with an optional lock-up clutch that the gearbox applies, added in phase 6) and `DirectCoupling` (electric). The drivetrain asks it what it can hold and what it carries while slipping, and nothing else in the crate matches on the kind; a new kind is a new type.
- **Gearboxes** behind `Gearbox`: `HPatternGearbox` (any gear from the gate, needs the clutch pedal in) and `SequentialGearbox` (up and down only, no clutch needed); a manual shift passes through neutral for `shift_time`, `HydraulicAutomaticGearbox` (reverse/neutral/drive, see the next bullet), `SingleSpeedGearbox`. A refused request comes back as `ShiftOutcome::Rejected`, which the game can turn into a grinding noise.
- **Automatic shifting** goes by the speed of the gearbox's input shaft (so converter slip cannot move it) against the throttle pedal, with separate up and down lines and a minimum time between shifts. On top of that is a load check: the box only shifts up into a gear in which the engine, at the pedal the driver is holding, can pull the road load with 25 % to spare, and shifts down ("lugging") when the pedal is well down and the current gear cannot. The constructor refuses a schedule that would shift up and straight back down for the largest ratio step, since the first version of the load check still hunted on a steep hill and that was the cause.
- **Road load** is estimated by the drivetrain itself: it predicts the wheel speed from its own torque over a frame and compares that with what the game reports, and the difference is the torque the road took (slope, drag, brakes), smoothed over half a second. It works with the game reporting nothing; `Output::road_load` exposes it. On a hill the box holds a lower gear that it would otherwise leave. Where no gear can climb at the pedal, it holds first near the rev limiter rather than hunting.
- **Differential:** `DriveLayout` (front, rear, all-wheel with a front share).
- **`Drivetrain::step(dt, &Input) -> Output`:** a game frame is cut into sub-steps of at most 1 ms. The game hands over the wheel speed at the start of the frame and gets the mean wheel torque back. The sim keeps its own copy of the wheel speed inside the frame and moves it with the vehicle's reflected inertia (`reflected_vehicle_inertia(mass, wheel_radius)`), which is what lets a gripping clutch drag the engine along and a stopped car stall it. An optional `external_wheel_torque` (brakes, drag) is only used to decide when the clutch grips.
- **Clutch model:** lock when engine and gearbox speeds match and the torque needed to hold them is within the pedal's capacity, otherwise slip. Slip is solved implicitly, because an explicit step goes unstable with a strong clutch on a light engine (a motorcycle).
- **Tests:** every item of the list above, plus starter and stalling, clutch release under load, shifts cutting torque, reverse, all-wheel-drive split, electric launch and regen, hostile inputs (NaN, infinity, huge `dt`) and frame-rate independence (25 to 120 fps). The reference cars are a 155 hp 1300 kg manual (0 to 100 km/h in 9.9 s with a scripted driver) and an automatic of the same car (8.6 s). A test that lets the clutch go and a mutation check (a clutch that never unlocks) are what found a gap in the first version.
- **Not done:** the `egui` tuning app (skipped, the tests and the in-game overlay cover phase 4), a limited-slip differential, and per-wheel torque (only front and rear axles).

**Done when:** the test suite passes and a simulated 0–100 km/h run looks believable.

### Phase 4: Drive the player's car with the sim (done)

- For the player's car, skip the original function. Feed the sim: wheel speed from `velocity` and wheel radius, throttle from the gas pedal, clutch and gear from Flywheel's own input state.
- Convert wheel torque to SA's units: force = torque / wheel radius, acceleration = force / mass, then into the per-step value the caller expects (timestep, `m_fVelocityFrequency`).
- Flywheel owns the gear: write it back to `m_nCurrentGear` so the game's audio and animations follow.
- Every other car keeps going through the original function.
- SA slows a car by a constant ~5 to 7 m/s² when the gas is released, and that doesn't come from this function (phase 2). Find where, so it doesn't stack on Flywheel's own engine braking, and take the top speed from the sim instead of the stock gear cap.
- A hotkey switches between Flywheel and stock, for comparing.

**Implementation notes**

- `derive.rs` (plugin, host-tested) only reads SA's stock handling (mass, `engineAcceleration` with its boost flags and driven wheels, the per-gear top speeds, drive type, engine type) into a `VehicleSpec`. The engine, ratios and drag are worked out in `flywheel-drivetrain`'s `vehicle.rs` (`Vehicle::build`), which is the first version of what phase 6 replaces with real configuration. Gear ratios are chosen so that each gear tops out at its stock speed at the redline (6500 rpm petrol, 4500 diesel, 10500 bikes). The peak torque is calibrated so that first gear accelerates like stock. Drag is chosen so that the top gear settles at 97% of the stock top speed, held back by power and not by the rev limiter. The engine curve, friction, inertia and clutch capacity are fixed shapes scaled from the peak torque. Cars get an H-pattern box and bikes a sequential one. Electric and diesel engines are treated as petrol for now (diesel has a lower redline). The automatic gearbox came later, as the first step of phase 6.
- `session.rs` (plugin, host-tested) is one vehicle's Flywheel state. Per call: gas and keys to the drivetrain input, wheel torque to a velocity change, divided by the driven wheels on the ground for cars (not for bikes), clamped to a sane limit. It also writes the gear byte (reverse 0, neutral 1, forward n), asks for the game's coast brake to be defeated, and produces the overlay and log lines. The pedals (smoothing, because a keyboard has only two positions, and the stall assist) are `Pedals` in `flywheel-drivetrain`'s `pedals.rs`.
- The hook (`hooks.rs`) builds a session when the player's car changes or Flywheel is switched on, joining a moving car in a suitable gear with the engine speed matching. Any panic or unusable stock data falls back to the original function for that car. Boats, aircraft, trains, trailers and the BMX are left alone.
- **The coast brake** is a per-wheel brake in `ProcessWheel` that applies when `|gas| < 0.01` (see `stock-drivetrain.md`). Flywheel keeps the gas at 0.011 or more while the car is moving, so the only slowdown is the sim's. A stopped car keeps the brake as a parking brake.
- **Throttle**: a positive gas drives forward gears, a negative gas (the reverse key) drives reverse gear, either drives neutral. The game's own brake and handbrake stay as they are.
- **Keys (fixed until phase 5)**: Left Shift is the clutch, PageUp and PageDown shift up and down (through reverse, neutral, 1, 2, ...), End is neutral, F8 is the starter, F9 switches Flywheel and stock. They only react while the game is the foreground window.
- **Stalling** does not clear the car's `bEngineOn` flag, because the game would stop calling the drive function and the starter could never act. The overlay says "STALLED" instead. The engine sound is unchanged (phase 7).
- **Stall assist**: in game, rolling out in 2nd gear with the throttle released stalled the engine at about 5 km/h, because the car was being slowed by more than the idle governor can hold (the log's `game_decel` is the deceleration the game adds that the simulation did not ask for; about 3.6 m/s² there, which is two wheels' worth of the game's coast brake). Until that is understood, a moving vehicle with a gear in whose engine falls below 95% of idle gets its clutch pressed by the simulation, and held until the driver revs the engine above 130% of idle or presses the clutch. Dumping the clutch at a standstill still stalls. The log lines carry `gas`, `assist` and `game_decel` for the investigation.
- Known limits: a parked car on a slope may creep, there is no per-vehicle configuration, and a clutch-less shift on a car is refused with a message on screen.
- Reference results from the host tests (60 fps, a scripted driver): the Broadway reaches 100 km/h in about 5 s and tops out at about 153 km/h (stock 157), the Regina 6.8 s and 136 km/h (stock 140), the HPV1000 5.1 s and 160 km/h (stock 165). First gear launches a little softer than stock because the sim has to spin up the engine.

**Done when:** a manual car can pull away, shift through the gears, reach a sensible top speed, and stall when you get it wrong.

### Phase 5: Input (built; keyboard works, the controller layout is rough and to be revisited)

- Actions: shift up, shift down, neutral, direct gear selection (H-pattern), clutch (button or analog axis), ignition.
- Keyboard and XInput controllers first (`gilrs`), then wheels, pedals and H-shifters through DirectInput or SDL2.
- Decide how the brake pedal behaves: in stock SA, holding brake when stopped reverses. With a manual it should only brake, and reversing means selecting reverse.
- Bindings in a config file.

**Done when:** you can drive a full lap with keyboard, controller and a wheel.

#### Implementation notes

- **Actions** (`input.rs`, portable and host-tested): clutch, gear up, gear down, neutral, reverse, gears 1–6 (direct selection for an H-pattern shifter), starter and the Flywheel on/off switch. Keyboard and wheel actions each take any number of sources: `key:` and `joy:` (button or axis of a wheel, pedals or shifter). The Xbox controller is deliberately not configurable (below).
- **Config:** `FlywheelSA.toml` next to the exe, in TOML (the `toml` crate, parsing only). Each action is a list of source strings, e.g. `clutch = ["key:LShift", "joy:axis3-"]`. The file is written with the defaults the first time the game runs with the plugin, and read at the first frame in a vehicle. A bad entry is skipped and listed as a warning in `FlywheelSA.log`, which also records the resulting bindings. A file that is not valid TOML (with the line number in the log) gives all the defaults. Edit it and restart the game. A `pad:` entry is refused with a note that the controller layout is fixed.
- **Keyboard defaults:** L-Shift clutch, PageUp/PageDown shift, End neutral, Insert reverse, F8 start, F9 switch.
- **Controller (fixed, no config):** hold LB and squeeze LT for the clutch (an analog pedal, so it can be slipped); d-pad up/down shift, right is neutral, left is reverse; Back starts the engine. LT alone stays the brake, as in GInput's layouts, and is ignored while LB is held, so clutching doesn't brake (only with `manual_pedals = true`, since otherwise the game's own pedal logic runs). Letting go of LB with LT still held drops the clutch at once and the trigger is the brake again. The point of fixing the layout is that it can't depend on anyone's GInput or controller mapping; the cost is that the d-pad and Back shadow whatever the game does with them (radio, etc.).
- **Clutch:** an axis (a wheel's pedal, or the controller's trigger with LB held) is used as it is, so slipping the clutch works. A button is eased in and out as before. When several are used, whichever is pressed harder wins.
- **Devices** (`devices.rs`): the keyboard through `GetAsyncKeyState`, only while the game window has focus; XInput loaded dynamically (xinput1_4, 1_3, 9_1_0), reading the buttons and the left trigger only; wheels, pedals and shifters through the winmm joystick API, read only if a `joy:` binding exists. Missing devices are looked for again every 2 s, so plugging one in mid-game works.
- **Pedals** (`pedals.rs`): with `manual_pedals = yes` (the default), the hooks on `CAutomobile::ProcessControlInputs` and `CBike::ProcessControlInputs` run the original, then set the car's gas and brake from the pad's accelerate and brake controls. The brake only brakes, the accelerator drives whichever way the selected gear goes, and reversing means selecting reverse. The game's auto-handbrake at a standstill is left alone. `manual_pedals = no` gives the game's own logic back, where the brake control reverses a stopped car.
- **Deviations from the plan:** XInput is called directly instead of through `gilrs`, and wheels, pedals and H-shifters go through the winmm joystick API rather than DirectInput or SDL2. That avoids two dependencies in a 32-bit injected DLL. It covers any device Windows exposes as a joystick, but not force feedback, and wheels with more than 6 axes or 32 buttons are partly out of reach. DirectInput can come later if needed.
- Steering, accelerator, brake and handbrake stay on the game's own controls. Only the clutch, gears and ignition are Flywheel's.

**To test:** keyboard (as in Phase 4, plus the brake no longer reversing the car), then a controller, then a wheel. Send `FlywheelSA.log`; it lists the parsed bindings and any warnings.

### Phase 6: Per-vehicle configuration (done)

Marked done by the user. What was not built is listed under "Left for later" at the end of this phase.

#### Step 1, done first at the user's request: the automatic gearbox (done)

Built and tested on the host (79 plugin tests, 68 drivetrain tests and 32 scenarios). Marked done by the user; the lock-up clutch was added afterwards (below) and kickdown tuning is left for later.

**What real automatics of the game's era do** (sources at the end; the figures come from forum quotes of service manuals and from tuners, so they are indicative, and calibrations vary a lot by model):

- The shift schedule goes by road speed against throttle, with separate up and down lines about 4 mph apart. At full throttle speed alone decides. A hydraulic box balances a governor pressure (speed) against a throttle pressure; an electronic one such as the 4L60E looks the same up in a table.
- The light-throttle upshifts come early, the full-throttle ones near the redline. For a 700R4: 1-2 at 11-13 mph, 2-3 at 19-26, 3-4 at 41-51 at minimum throttle; 1-2 at 28-41 mph flat out. One owner's 19 % pedal still shifted 1-2 at 12 mph while a full-throttle launch shifted at 37, so the pedal does little until it is well down.
- A lift-off downshifts only near idle: 4-3 coast-down at 37-48 mph and 2-1 at 10-12 mph, which on that box is the engine at about 1000-1300 rpm and near idle. With typical ratios (my arithmetic, not from the sources).
- There was no brake input. Engine braking was the driver's, through the lever (D, 3, 2, 1, which held a gear) and through the lock-up clutch, which applied in 3rd and 4th above about 30 mph and not in 2 or 1.
- Kickdown: flooring the pedal drops to the gear the speed allows.

**What is built**

- **Where the gearbox code lives** (two layers, easy to mix up): `src/gearbox/` is the physics of one gearbox, one file per type: `h_pattern.rs` (`HPatternGearbox`), `sequential.rs` (`SequentialGearbox`), `hydraulic_automatic.rs` (`HydraulicAutomaticGearbox`: its shift schedule, the clutch-to-clutch handover, the lock-up, the torque it takes off through an upshift), `single_speed.rs`, with `mod.rs` holding the `Gearbox` trait and the ratios and `selector.rs` the small piece the manual and single-speed boxes share (which gear, and a shift through neutral). `src/models/` is the driver's side of a kind: the lever, which key does what, how a vehicle is fitted with the parts. `models/hydraulic_automatic.rs` builds a `HydraulicAutomaticGearbox` and its `TorqueConverter` for a vehicle and holds the schedule's numbers; it contains no gearbox physics. A manual is one model (`models/manual.rs`: the clutch, the lever and its controls); how its lever works is a `ManualPattern` the vehicle brings along (`models/h_pattern.rs`, `models/sequential.rs`), picked by `VehicleClass::manual_pattern` (a car's is an H-pattern, a bike's sequential). A new kind of gearbox is a new file in each folder.
- **Gearbox models** (in `flywheel-drivetrain`: `models.rs`, `models/manual.rs`, `models/hydraulic_automatic.rs`): a `GearboxModel` is one kind of gearbox as the driver meets it, and it owns everything that differs: how the parts are built for a vehicle (`build`, from a `Fitting`), how the driver's request and the pedals become a request to the gearbox (`request`, from a `DriverInput`), how the gear is labelled, what is said when a request is refused, whether it has a clutch pedal or picks the direction from the pedals, and the controls it lists (`LeverControl`). Nothing outside the model matches on the kind. `GearboxType` is a copyable handle; `GearboxType::ALL` is the registry that the settings file and the switch key go through. A new kind (a CVT, a dual-clutch) is one file in `models/` and one line there. The models know no game, keys or screens, so another game's plugin gets them for free. The plugin crate only maps SA's pedals and keys onto `DriverInput` and `LeverControl` (`session.rs`, `input.rs`).
- **Automatic physics** (`flywheel-drivetrain`): ranges. An automatic has one range per forward gear (the highest gear it may use); the top is drive. A lower range holds the gear for engine braking: if the box is above it, it goes down a gear as soon as the engine would not be over-revved by it, and otherwise waits for the car to slow. The schedule's pedal is shaped by an exponent so that light-throttle driving stays near the minimum-throttle speeds. `Output::range_limit` and `Gearbox::range_limit` expose the range.
- **Hydraulic automatic model** (`models/hydraulic_automatic.rs`): a torque converter and the schedule above, from shares of the redline (up at 27 % closed to 88 % flat out, down at about idle closed to 55 % flat out, pedal exponent 2), the downshift pulled under what the biggest ratio step allows so it cannot hunt. The lever: gear up/down move along the ranges (down from drive is 3, 2, 1; up goes back; 1 and drive are the ends), neutral and reverse are their own keys, gear keys 1 to 6 pick a range, and with nothing pressed the pedals choose the direction at a standstill as in the stock game (the reverse key selects reverse, the accelerator selects drive again), only below 1 m/s. It keeps the game's own pedals.
- **Choosing:** `transmission = "hydraulic_automatic"` (the default) or `"manual"` in `FlywheelSA.toml`, and the `switch_gearbox` key (F7) cycles through the models for the current and the next vehicles until the game restarts. Settings missing from an older file keep their defaults.
- **Measured on the host** (full throttle, no driver input): Broadway 0 to 100 km/h in 4.9 s, shifting at about 6200 rpm; Regina 7.0 s; HPV1000 4.9 s. At a quarter of the pedal the Broadway upshifts at about 2200 rpm, at half at about 3200. A lift-off in drive holds the top gear until the engine is at about idle rpm (first downshift at about 24 km/h for the Broadway), then goes down the gears without stalling. In range 2 the same lift-off at 70 km/h slows the car noticeably more, and selecting 1 at 140 km/h waits for the speed instead of over-revving.
- **What I got wrong first:** I raised the closed-throttle downshift line to make a lift-off downshift sooner, and proposed downshifting on the brake. The research says neither is what these boxes did, so the first is reverted and the second dropped.
- **Where the simulation lives:** all of it is in `flywheel-drivetrain`: the physics, the gearbox models, `Vehicle` (a vehicle built from a mass, a first-gear acceleration and per-gear top speeds) and `Pedals`. The plugin crate only translates SA's data, pedals and keys to those, and back to the game's velocity change.
- **Lock-up clutch (built):** the converter has a lock-up clutch (`TorqueConverter::with_lockup`, holding 1.1 times the engine's peak torque) that the gearbox applies and the drivetrain treats like a friction clutch in parallel with the fluid, so it locks, carries the engine's torque and slips beyond its capacity. The hydraulic automatic applies it from 3rd gear (or the top gear, on a box with fewer) above 25 % of the redline at the input shaft, 1 s after a shift, with the pedal under 60 %; it lets go over a pedal of 80 % below the top gear (a kickdown gets the converter's slip back; in the top gear it holds), at every shift and below the minimum speed. It applies over 0.5 s and lets go over 0.15 s. The era figure (3rd and 4th above about 30 mph) is the starting point; the numbers are estimates. What it changes: with it applied the engine turns with the wheels (slip is zero), so cruising revs are lower and a lift-off brakes with the engine; it does not make the car quicker (the converter passes the same torque either way). It does not touch the full-throttle behaviour in the lower gears, where it is open by design.
- **Torque handover through a shift (built):** a hydraulic automatic swaps clutches instead of opening one, so between two forward gears it stays connected: `gear()` stays the old gear, `ratio()` blends smoothly from the old gear's to the new one's over `shift_time` (smoothstep), and `target()` is the new gear. Only shifts through neutral or reverse (a range change) open the drive. The converter absorbs the change in input speed, so torque never drops to zero; a manual still has its dead gap, because its clutch really opens. Through an upshift `Gearbox::throttle_limit()` (default 1.0) lets the box retard the engine (`HydraulicAutomaticSpec.shift_throttle`, 0.2 on the hydraulic box, standing for ignition retard), so the engine does not run to its limiter while the input shaft slows; a downshift under power keeps all the pedal. Gain at the report's 0 to 100: about 0.1 s, because the converter was already covering most of the old dead gap.
- **Still to do for automatics:** kickdown tuning, and defaulting buses, vans and big vehicles to automatic once there is per-vehicle configuration.

Sources: [Army ordnance transmission manual](https://armyordnance.tpub.com/OD1710A/OD1710A0057.htm), [ls1tech: shift parameters for 4L60E](https://ls1tech.com/forums/automatic-transmission/1848812-shift-parameters-4l60e.html), [ls1tech: stock 4L60E tables](https://ls1tech.com/forums/pcm-diagnostics-tuning/1951723-stock-4l60e-tables.html), [Corvette Forum: shift points on 700R4/4L60](https://www.corvetteforum.com/forums/c4-tech-performance/468615-shift-points-on-700r4-4l60.html) (read through search results only, the page refused automated access), [Ford A4LD 1993 manual](https://www.fordservicecontent.dealerconnection.com/pubs/content/~WSPB/~MUS~LEN/20/SPB71A09.HTM), [Mazda automatic transaxle manual](https://mazda.ca/en/digital-owners-manual/2019/cx-9/contents/05300302.html).

#### Step 2: vehicle data (done; 138 of the 160 cars and bikes are filled in)

A vehicle is now built in two steps: `resolve` (a spec from the game's stock handling plus a sparse `Tuning`, giving every number) and `Vehicle::build_params`. Engines, archetypes and vehicles are TOML entries (`flywheel-drivetrain`'s `catalog.rs`), keyed by the game's model id, built into the plugin from `crates/flywheel-sa/data/` and extended by `*.toml` files in a `flywheel` folder next to the exe. Format, layers and how to check them: `docs/vehicle-data.md`.

- **Absolute engines:** a torque curve in N·m is used as it is, so a vehicle drives like its engine, not like the stock game. The stock top speed stays a ceiling: the drag is now chosen so that no gear's pull beats it between that speed and the redline (the first version only looked at the top gear, and long gearing ran away to 171 km/h on a car meant to stop at 140).
- **Entries so far:** 138 of the 160 stock cars and bikes (batch 3 covered Los Santos traffic, see `vehicle-data.md`): the first six (Sabre, Regina, Infernus, Picador, Bus, HPV1000), then a second batch by archetype (sedans, coupes, compacts, turbo sport cars, four supercars, 4x4s and pickups, seven bikes), each with a fictional engine and the ratios of the kind of box it had. Archetypes carry an engine and ratios. Bikes set `mass` (bike and rider), because the game's 350 to 800 kg would make a realistic engine crawl.
- **`cargo xtask report`:** 0 to 100 km/h and top speed for every entry against the same vehicle derived from the stock handling, flagging the ones that are far apart. The stock numbers come from the game's `handling.cfg` and `vehicles.ide`, which gives the stock handling of every model on the host.
- **Turbos:** an engine can have a turbo (`[engine.turbo]` in the data), worked out from its size (see *Physical turbo model* in phase 7); the pressure it builds blends an unboosted and a full-boost torque curve. Seven engines use one (the Subari 2.0, the Nissen RB26, the Ferrero 2.9, the twin-turbo rotary and the three truck diesels); the boost and the shaft speed are in the drivetrain output and the log line. The engine sound follows them (phase 7). Superchargers need no model beyond a curve, since their boost follows the revs.
- **Engine response (done; tried in the game and found to work):**
  - *Engine braking* comes from the engine's size (0.7 bar mean pressure at rest, 2.2 bar at the redline; `breathing_litres` where that is not its displacement), no longer from its peak torque, so a turbo 2.0 no longer brakes like a 5 L V8. Stock engines, of unknown size, keep the torque rule.
  - *Intake:* how the pedal becomes torque is its own type (`power/intake.rs`). A throttled engine gives most of its torque on a small pedal at low revs, little more than the pedal's share near the redline, and fills its manifold over two turns; a diesel follows the pedal straight. The automatic's schedule judges a part pedal by the same curve.
  - *Turbo diesels:* the three truck diesels have boost models, now worked out by the physical turbo model (phase 7).
  - *Springy driveline* (`shaft.rs`): the torque to the wheels goes through a damped two-mass spring (3 to 8 Hz, slower in lower gears), so a dumped clutch or a stamp on the gas jolts and shudders. Only what the wheels are given is shaped; engine and wheels stay rigidly joined inside, so it cannot destabilise the game's physics. Off with the clutch open, and through a torque converter until it locks up. To tune by feel: its damping and frequency.
- **To look at later: the Uranus (rotary coupe) is slow at highway speed.** In a Los Santos test it pulled as predicted up to about 80 km/h but stalled near 125 km/h; after the plugin started giving back the game's *extra air resistance zone* drag too (`api::extra_air_resistance`, multiplying the vehicle's air resistance; it is logged as `air=` on the `flywheel rpm=` line) it went on to about 140 km/h, which is still slower than a modern small hatchback feels at that range. The simulation's own top speed (147 km/h, the stock ceiling) was a separate cause of this and is fixed: entries now carry a `top_speed` (see `vehicle-data.md`), 250 km/h for the Uranus. What remains is the loss above, in the game. Things to check: whether the zone drag is fully given back (watch `game_decel` and `air=` on a straight run in a zone and out of one); whether the game's wheel-spin limit (`CVehicle::ProcessWheel`: a friction circle per driven wheel, with a sticky spinning state that cuts the adhesion by the handling's traction loss) clips the thrust of a rear-drive car at speed, since an all-wheel-drive car such as the Turismo shows no such loss; the car's in-game top speed against the 250 km/h it is now set to; and whether the same loss appears on the other rear-drive cars.
- **Not done:** the clutch capacity and the shift times are still the model's; a vehicle cannot choose its gearbox type (the player's setting wins); no reload while driving; the other 22 (quad, karts, mowers, farm, airport and construction vehicles, military, monster trucks, RC vehicles, caddy, bicycles) use the derived numbers.

#### The rest of phase 6

The plan for the whole phase, as written before it was built. How it turned out:

- **Layer 1, derived from the game's data: built, simpler than written.** There is one torque curve shape; a diesel only has a lower redline, and electric cars are treated as petrol. Engine inertia is scaled from the peak torque, not `fEngineInertia`. The gearbox type is the player's setting, not chosen from the flags.
- **Layer 2, archetypes: built** (`crates/flywheel-sa/data/archetypes.toml`).
- **Layer 3, per-model values: built**, keyed by model id, in the plugin's data and in `flywheel/*.toml` next to the exe (not `config/vehicles/` by model name).
- **Reload while driving: not built** (see *Left for later*), so only the first half of *Done when* is met.

`handling.cfg` isn't enough on its own. It has mass (kg), gear count, top speed, drive type (F/R/4), engine type (P/D/E), drag, traction and flags (bike, van, bus, big, street racer, 1st/2nd-gear boost). `fEngineAcceleration` and `fEngineInertia` are abstract tuning values, not physical ones. It has no torque curve, power, idle or redline, gear ratios, final drive, clutch strength, or manual/automatic choice. Wheel radius comes from `vehicles.ide` (wheel scale), not `handling.cfg`.

Configuration therefore comes in three layers, each overriding the one before:

1. **Derived from the game's data**, so every vehicle works, including ones added or changed by other mods:
   - torque curve shape from engine type (petrol peaks high, diesel has strong low-end torque, electric is flat);
   - engine strength chosen so first-gear wheel force matches the stock force (`fEngineAcceleration` × SA's gear multipliers × mass), keeping each car's stock character;
   - gear ratios set so top gear reaches redline at the stock top speed (using the wheel radius), with intermediate gears spaced geometrically;
   - engine inertia scaled from `fEngineInertia`;
   - default gearbox from the flags: bikes get sequential, buses, vans and big vehicles get automatic, everything else manual.
2. **Archetype presets** (`muscle-v8`, `jdm-i4-turbo`, `diesel-truck`, `sportbike`, `ev`, …) that a vehicle can point to for a realistic curve without full tuning.
3. **Per-model files** in `config/vehicles/*.toml`, keyed by model name (`infernus`, `sultan`), overriding any value: torque curve, ratios, final drive, clutch, gearbox type, wheel radius.

- Reload while driving: watch the files with `notify` and apply changes immediately.

**Done when:** every stock car drives sensibly on derived values alone, and editing a TOML file while driving changes the car within a second.

#### Left for later

- **Slope.** The simulation knows nothing about gravity or the grade of the road. Hills already work, because the game applies gravity to the car's body and the speed the plugin reads includes it: the car slows on a climb and the rpm follows. What is missing is only information. The automatic gearbox cannot treat a climb as load, so it does not hold a lower gear up a hill or kick down early (it reacts once the speed has fallen), and the `game_decel` residual in the log reads hills as a loss the simulation did not ask for. Do not add `mass * g * sin(slope)` to the force handed back: the game already applies it, so that would count a hill twice. If the automatic feels wrong on hills, read the car's pitch from its orientation each frame and give it to the gearbox as a load signal (and subtract it in the log residual).
- **Real drag.** The drag is fitted so that the engine's pull equals the resistance at the vehicle's `top_speed` (or the stock one), not worked out from a drag coefficient and a frontal area. A physical `drag_area` per archetype would let the top speed come from engine power against drag.
- **Highway speed in the game.** A rear-drive car (the Uranus) still loses speed in the game above about 120 km/h; see the note in step 2.
- **Reload while driving** (watch the files and apply changes at once), a vehicle choosing its gearbox type, clutch capacity and shift times per vehicle, and the 22 vehicles without an entry (step 2).

### Phase 7: Engine sound (done)

Marked done by the user, and since then the sound was replaced once more (below); the user found it pretty good in the game.

**What plays it.** `GasEngine` (`flywheel-audio`, `gas/`), a port of [Firing Order](https://github.com/Meenic/firing-order) (MIT): each cylinder's gas, valves, combustion and the pressure waves in every pipe, simulated at 96 kHz and heard in stereo at 48 kHz from outside, the engine bay or the cabin. The equations, constants, order of operations and nineteen engine presets are the original's. An engine in `engines.toml` names the preset it starts from (`voice`) and its size (`litres`); the preset then takes the engine's cylinder count, idle, redline and turbo. A vehicle without an entry gets a preset by its cylinder count. The throttle it hears is the one the engine is given (less what an automatic takes off an upshift), and a turbo that the drivetrain models is heard at the drivetrain's boost and shaft speed, so that the sound and the shove agree; a diesel without one in the drivetrain (none of the shipped ones) spools its own. What differs: the game's drivetrain turns the crank, so the original's crankshaft, clutch, gearbox, automatic and car are not ported (nor its tyre and wind noise), its idle governor follows the net torque instead of the revs, and the limiter cuts the spark when the drivetrain says so. It has turbo whistle, blow-off and flutter, superchargers, crackle and pops, gear whine, and starter and stall sounds.

**Cost.** 3 to 13 times faster than real time in a 32-bit build on the development machine, and building an engine's sound takes a moment when the car changes (the log says how long).

**In the plugin.** `sound.rs` plays it through `waveOut` on a thread of its own (about 90 ms of buffer) and fades it out when updates stop (pause, leaving the car). While it plays, the game's own engine note is muted by `audio.rs`; if the device cannot be opened, the game's idle loop is pitched from the simulated revs instead. `[sound]` in `FlywheelSA.toml` has `mic`. `cargo run -p flywheel-audio --example gas_preview --release` writes every preset to WAV, to listen without the game. The licence notice (`crates/flywheel-audio/license-firing-order.txt`) must go with any release.

**Tried before, and removed** (the code is in the git history): the stock idle loop pitched by the revs (one sample played faster, a tone and not an engine); an additive synthesizer (buzzed like a saw); the game's own engine recordings, alone and as texture over the synthesizer (incoherent noise, then worse than the synthesizer alone); and a model of the exhaust pipes alone.

**Done when:** you can hear the revs rise and fall with each shift, and hear a stall.

#### Physical turbo model (done)

A turbo used to be a fitted level following a target with three time constants. It is now worked out from its size (`power/turbo.rs`; the data keys are in `vehicle-data.md`).

- **Scope: only the turbo.** The authored torque curves stay, used as written; the pressure blends the unboosted and full-boost ones.
- **State:** each shaft's kinetic energy and the manifold pressure. Turbine power comes from the exhaust's mass flow, temperature and the expansion through a turbine of a given size; compressor power from the flow and the rim speed; bearing drag takes the rest. A wastegate caps the shaft at the speed for the boost target, and a choke factor takes pressure away at flows too big for the wheel.
- **What the intake decides:** how much the engine breathes, how hot the exhaust leaves and whether there is a blow-off valve (`Intake::exhaust`).
- **Load:** an engine driving nothing sends the turbine 15 % as much. This stands for what an unloaded engine's exhaust lacks, and keeps a rev in neutral from making boost.
- **Matching:** the seven engines' wheel and turbine sizes were fitted to the old model's lag and boost threshold. Measured by `cargo xtask report`, the petrol turbo cars reach 100 km/h within 0.3 s of before and the trucks a few per cent sooner.
- **Not modelled:** sequential turbos, compressor surge, intercooler heat soak. The compressor is a formula, not a measured map.
- **In the game:** tried with the diesel trucks and found really good. Their whistle was distorted on spool-up and spool-down, because the sound's intake pressure jumped once a game frame; it now moves over 0.1 s (`gas/following_turbo.rs`). That fix has not been confirmed in the game yet.

#### Left for later

- Distance, and the game's sound volume sliders (the level is fixed).
- Vehicles without an entry are heard as a preset chosen by their cylinder count, itself a guess.

### Phase 8: HUD (done)

Tried in the game and marked done by the user.

- Tachometer, gear indicator, clutch and shift light. Drawn with an ImGui overlay (`hudhook`, after checking its 32-bit DX9 support) or the game's own 2D drawing.
- Toggle and position in config.

**Done when:** the HUD shows everything needed to drive a manual without guessing.

**What was built.** It is drawn with the game's own 2D drawing (`CSprite2d::Draw2DPolygon` and `CFont`) from the `CHud::Draw` hook, so there is no new dependency and no DirectX hook. A dial has the revs with the redline, the gear, the speed and the kind of gearbox; five lights above it come on from 76 % of the redline and flash from 96 % and on the limiter; bars show the throttle and, for a gearbox with a clutch pedal, the clutch; messages (stalled, stall assist, a refused gear) are written over it. It hides with the game's own HUD (cutscenes, the menu option, mission scripts). `[hud]` in `FlywheelSA.toml` has `show`, `position`, `scale` and `text` (the old lines of numbers and controls, now off unless asked for). The code is `crates/flywheel-sa/src/hud/`, which draws on a `Canvas`; `game_canvas.rs` is the game's, and `cargo run -p flywheel-sa --example hud_preview -- <folder>` writes SVG pictures of it.

**Boost gauge (added after):** a car whose engine has a turbo gets a small dial beside the tachometer, reading in bar (`hud/boost_gauge.rs`).

### Phase 9: Coverage and release

Not started. Some of it is already there from earlier phases: bikes go through the hook with a sequential box, and the cars and bikes met in Los Santos have their own configs (phase 6).

- Bikes: they go through the main hook (phase 2), but need their own handling: lean, wheelies, and a sequential gearbox. Quads and monster trucks already go through the main hook; check they behave.
- Check behaviour with cheats, nitro, damaged engines, water, and cars with special handling (monster trucks, the Vortex).
- Default configs for the most-driven cars.
- Packaging: `FlywheelSA.asi`, config folder, readme, install guide. Releases on GitHub.

### Phase 10: Camera motion (done)

The stock camera sits rigidly behind the car, so a shift, a launch and a hard stop are only heard and seen on the gauges. Racing games move the camera to carry what the body feels: it drops back when the car accelerates, comes forward under braking, and gets a small jolt when the torque cuts out at a shift or comes back. This phase adds that, driven by the simulation.

- **The signal.** The longitudinal acceleration of the car, which the session already has each frame (the net force over the mass), measured against the real velocity change so that brakes, collisions and slopes are included. On top of it, discrete events from the drivetrain: the torque cut and return at a shift, a clutch dump, the rev limiter, the engine starting and stalling.
- **The motion.** A damped spring (a body on a neck) driven by that acceleration, giving a camera offset along its own back axis and a small pitch, clamped. Under-damped enough that a shift reads as a nod rather than a drift. Lateral acceleration (cornering) can use the same spring on the side axis later.
- **Optional:** a field of view that widens a little with speed, as racing games do.
- **How in SA.** Find where the camera's final position is worked out for the car-follow modes (chase, bumper, hood, cinematic) and nudge it after the game has computed it, with the original function called untouched. The addresses are to be found and checked like the others (version check, offset assertions, logging). Only while a Flywheel session is driving the player's car, and never during scripted cameras or cutscenes.
- **Config.** A master strength (0 turns it off, and the default is modest because some players get motion sick), a strength per camera mode, FOV on or off, and a key to toggle it with the rest of Flywheel.

**Status: done.** Marked done by the user after several rounds of tuning in the game. Taken before phase 9 at the user's request, because driving felt slow. `crates/flywheel-camera` (game-agnostic) turns the car's speed and the drivetrain's cues (gear, engine running, limiter) into a nudge: a spring drops the camera back on acceleration and brings it forward under braking, a second one dips and lifts the view, and a gear change, a stall and a start give knocks. For the sense of speed, the field of view widens with speed (18 degrees at 180 km/h, most of it by 100). The camera also trembles from about 60 km/h, growing with speed, which the plan did not ask for. Its first version moved the camera along two sine waves, which made the car itself seesaw and looked very bad in the game; it now swings the camera around the car, so the car holds still and the world shakes, with an irregular fine jitter. The acceleration is measured from the car's real velocity, so brakes and crashes count (a hill only through the speed it costs). The camera answers a change of acceleration in full and then eases to 40 % of it, as a body gets used to a steady push. It never swings against what the car is doing: a first version that went past its resting place on a lift or a stop was nauseating. `camera_hook.rs` hooks `CCamera::Process` (0x52B730), puts the game's own placement back before each frame and nudges it afterwards, only in the chase views and the bumper view, not in widescreen (cutscenes), and only while Flywheel drives the player's car. They also draw further from the car with speed (2.5 m more by 180 km/h; 1.2 m could hardly be seen). The chase views are also raised (0.6 m by default; 1.2 was too high) and tipped down to keep looking at the same point 15 m out, because the stock camera is too low to see the road; the plan did not ask for this. `[camera]` in `FlywheelSA.toml` has `strength`, `height` (both 0 is the stock camera), `chase`, `bumper`, `distance`, `fov` and `shake`. Not done: lateral motion in corners.

**Done when:** a hard launch visibly pulls the camera back and it settles, a shift gives a small dip and recovery, braking pushes the camera forward, nothing moves at idle, it looks the same at 30 and 60 fps, and with it off the camera is exactly the stock one.

## Risks

- **Wrong offsets or addresses** compile fine and crash the game. Guarded by start-up version checks, offset assertions and logging.
- **SA's frame-rate-dependent physics** can make the clutch unstable. Guarded by fixed sub-stepping inside the sim.
- **Mixing with other mods** that hook the same functions (for example handling mods). Test with a clean install first, then with common mod setups.
- **The camera hook** may not be a single clean place: SA has several follow modes, and other camera mods hook the same code. Phase 10 is independent of the rest, so it can slip or be dropped without blocking anything.
- **Engine audio** could take much longer than expected. Phase 7 is independent, so it can slip without blocking the rest.

## Open decisions

- License.
- Default input bindings.
- Scope of the first public release (suggested: cars only, player only, manual and automatic, no custom audio).
