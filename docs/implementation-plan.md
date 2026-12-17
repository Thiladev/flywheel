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
  flywheel-sa/           .asi plugin: game structs, hooks, input, HUD, config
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
- **Bikes:** only `CAutomobile` calls this function in gta-reversed. How bikes and quads get their drive force still needs looking into (phase 9).

## Phases

Each phase ends with something you can check, either in tests or in game.

### Phase 0: Toolchain and dev install

- Choose a Windows linker: `cargo-xwin` (MSVC, gives PDB debug files, requires accepting Microsoft's license) or `mingw-w64-gcc` (GNU). **Decision needed.**
- Set up a clean dev install: SA 1.0 US Compact exe, Ultimate ASI Loader, SilentPatch, nothing else. Keep a separate install for playing.
- Run it under Proton or Wine with the ASI loader's DLL override (for example `WINEDLLOVERRIDES="vorbisFile=n,b"`).
- Add a `justfile` recipe: build `flywheel-sa`, copy it as `FlywheelSA.asi` into the dev install's `scripts/`, launch the game.

**Done when:** an empty `.asi` builds, is copied over and the game starts with it loaded.

### Phase 1: Plugin bootstrap

- `DllMain`: on attach, check the exe version (table above) and do nothing if it's not 1.0 US.
- Log to `FlywheelSA.log` next to the exe with `tracing`. Panic hook that writes the message and backtrace to the log.
- `#[repr(C)]` game structs for only the fields we need, with `const` size and offset assertions.
- Hooking with `retour` (or a hand-written jump patch if `thiscall` support is lacking).

**Done when:** the log shows "loaded, game version 1.0 US Compact" and the game runs normally.

### Phase 2: Observe the stock drivetrain

- Hook `CalculateDriveAcceleration` and pass through to the original.
- For the player's car only, log gas, brake, gear, speed (km/h), returned acceleration, timestep, model ID, mass, and the stock handling values (gear count, max speed, engine acceleration, inertia, drive type).
- A small on-screen debug overlay with the same values.

**Done when:** driving a few cars produces logs that explain how the stock values map to acceleration, written down in `docs/`.

### Phase 3: Drivetrain simulation (`flywheel-drivetrain`)

Built and tested entirely on Linux, no game needed.

- **Engine:** torque curve (RPM → Nm, interpolated), flywheel inertia, internal friction and engine braking, idle controller, rev limiter, stalling below a minimum RPM, starter.
- **Clutch:** pedal → engagement curve → torque capacity. Locks when the torque needed to match speeds is within capacity, otherwise slips. This is what makes a manual feel right.
- **Gearbox:** ratios, reverse, neutral, final drive, efficiency. Variants behind one interface:
  - manual H-pattern (any gear from neutral),
  - sequential (up and down only),
  - automatic (shift schedule by RPM and throttle, torque converter instead of a clutch).
- **Differential:** split torque for front, rear or all-wheel drive.
- **Stepping:** fixed internal sub-step (around 1 kHz) whatever the game's frame time, to keep the clutch stable.
- **Tests:** idle holds steady, free rev hits the limiter, stalling in gear at zero speed, clutch locks at matching speeds, neutral sends no torque, engine braking off throttle, reverse sends negative torque, automatic shifts at the right RPM.
- Optional: a small `egui` app that plots torque, RPM and speed over a simulated run, for tuning without the game.

**Done when:** the test suite passes and a simulated 0–100 km/h run looks believable.

### Phase 4: Drive the player's car with the sim

- For the player's car, skip the original function. Feed the sim: wheel speed from `velocity` and wheel radius, throttle from the gas pedal, clutch and gear from Flywheel's own input state.
- Convert wheel torque to SA's units: force = torque / wheel radius, acceleration = force / mass, then into the per-step value the caller expects (timestep, `m_fVelocityFrequency`).
- Flywheel owns the gear: write it back to `m_nCurrentGear` so the game's audio and animations follow.
- Every other car keeps going through the original function.
- A hotkey switches between Flywheel and stock, for comparing.

**Done when:** a manual car can pull away, shift through the gears, reach a sensible top speed, and stall when you get it wrong.

### Phase 5: Input

- Actions: shift up, shift down, neutral, direct gear selection (H-pattern), clutch (button or analog axis), ignition.
- Keyboard and XInput controllers first (`gilrs`), then wheels, pedals and H-shifters through DirectInput or SDL2.
- Decide how the brake pedal behaves: in stock SA, holding brake when stopped reverses. With a manual it should only brake, and reversing means selecting reverse.
- Bindings in a config file.

**Done when:** you can drive a full lap with keyboard, controller and a wheel.

### Phase 6: Per-vehicle configuration

- `config/vehicles/*.toml`, keyed by model name: torque curve, ratios, final drive, clutch, gearbox type, wheel radius.
- Cars without a file get values derived from their stock handling (gear count, top speed, engine acceleration, mass, engine and drive type), so every car works from day one.
- Reload while driving: watch the files with `notify` and apply changes immediately.

**Done when:** editing a TOML file while driving changes the car within a second.

### Phase 7: Engine sound

Two options; try the first, fall back to the second if it sounds bad:

1. Hook the vehicle audio code (`CAEVehicleAudioEntity`) so engine pitch and volume follow Flywheel's RPM and load.
2. Mute the stock engine sound and generate our own (`cpal` or `kira`), driven directly by the sim.

**Done when:** you can hear the revs rise and fall with each shift, and hear a stall.

### Phase 8: HUD

- Tachometer, gear indicator, clutch and shift light. Drawn with an ImGui overlay (`hudhook`, after checking its 32-bit DX9 support) or the game's own 2D drawing.
- Toggle and position in config.

**Done when:** the HUD shows everything needed to drive a manual without guessing.

### Phase 9: Coverage and release

- Bikes and quads: find their drive-force path and hook it.
- Check behaviour with cheats, nitro, damaged engines, water, and cars with special handling (monster trucks, the Vortex).
- Default configs for the most-driven cars.
- Packaging: `FlywheelSA.asi`, config folder, readme, install guide. Releases on GitHub.

## Risks

- **Wrong offsets or addresses** compile fine and crash the game. Guarded by start-up version checks, offset assertions and logging.
- **SA's frame-rate-dependent physics** can make the clutch unstable. Guarded by fixed sub-stepping inside the sim.
- **Mixing with other mods** that hook the same functions (for example handling mods). Test with a clean install first, then with common mod setups.
- **Engine audio** could take much longer than expected. Phase 7 is independent, so it can slip without blocking the rest.

## Open decisions

- Windows linker: `cargo-xwin` or `mingw-w64-gcc`.
- License.
- Default input bindings.
- Scope of the first public release (suggested: cars only, player only, manual and automatic, no custom audio).
