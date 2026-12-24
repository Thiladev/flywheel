# Vehicle physics plan

How FlywheelSA gets car physics close to GTA IV's: soft suspension, visible lean and dive, tyres that slide progressively, and wheels that really spin and lock. Player's car only, cars only.

This is separate from [implementation-plan.md](implementation-plan.md), which lists the tyre and suspension model as "not a goal for the first release". The physics built here is nonetheless **on by default** since step 3 was marked done, for the cars in `models`.

Each step says where it stands. Statements are marked where they are derived or untested.

## Rules for whoever implements this

1. **One step at a time.** Each step ends with a test drive by the user. Stop there, report, and wait. Do not start the next step on your own.
2. **Never launch the game** (no `bottles-cli run`, no wine). Build, copy, ask the user to drive, then read `FlywheelSA.log`.
3. **Commit or push only when asked.** Branch is `master`. No Claude co-author line or "Generated with Claude Code" in commits or PRs.
4. **Names are lowercase** for files, folders and crates.
5. **Each kind owns its behaviour.** One file per type, and file and type names match. No flags or `match` on a kind in shared code such as `Drivetrain`. A new kind is a new type behind a trait.
6. **Simulation code goes in a game-agnostic crate**, in SI units and `f64`, with `#![forbid(unsafe_code)]`, tested on Linux. `flywheel-sa` only reads game memory, converts units and writes back.
7. **Realism over stock feel.** Being slower or less grippy than stock is wanted. If the user says something is bad, fix it; do not remove it.
8. **Verify before trusting an address.** Those below were checked as described. Anything marked *verify* was not.

Commands:

```
cargo test -p flywheel-chassis -p flywheel-sa     # quick loop
cargo test --workspace                            # before handing over
cargo check -p flywheel-sa --target i686-pc-windows-msvc   # runs the offset assertions
cargo xtask debug:build                           # build and copy FlywheelSA.asi into the game
```

`retour` needs a C build, so if the plain `cargo check` for Windows fails in `libudis86`, use `cargo xtask debug:build`, which sets the needed flag.

## How it fits the existing code

Read these first: [hooks.rs](../crates/flywheel-sa/src/hooks.rs) (hook pattern, `Flywheel` state, F9 switch), [camera_hook.rs](../crates/flywheel-sa/src/camera_hook.rs) (a hook in its own file), [game.rs](../crates/flywheel-sa/src/game.rs) (struct layouts with assertions), [camera/settings.rs](../crates/flywheel-sa/src/camera/settings.rs) (a settings section) and [drivetrain.rs](../crates/flywheel-drivetrain/src/drivetrain.rs).

New code:

```
crates/flywheel-chassis/src/       new crate, no dependencies, no game code
  lib.rs
  vector.rs          small Vec3 (dot, cross, add, scale)
  body.rs            mass, inertia per axis, velocities, applying an impulse at a point
  spring.rs          spring curve and bump stop
  damper.rs          separate bump and rebound damping
  suspension.rs      one frame of four corners, sub-stepped
  steering.rs        speed-dependent steering lock
  tyre.rs            step 2
  wheel.rs           step 3
crates/flywheel-sa/src/
  chassis/settings.rs    the [physics] section, tested on any host
  chassis/derive.rs      stock handling to chassis parameters, tested on any host
  chassis_hook.rs        the two hooks (Windows only)
```

The hooks follow the existing pattern: `GenericDetour`, `thiscall` written as `extern "fastcall"` with a dummy second argument, the detour stored before it is enabled, `catch_unwind` around our code, and the original function whenever anything is not right.

## Game facts

For the 1.0 US exe. Source: gta-reversed (commit 7beed6d). "exe" means also checked in the disassembly of the user's `gta_sa.exe`.

### Units

| Quantity | Game | SI |
|---|---|---|
| Time step (`api::time_step()`) | 1.0 | 1/50 s, so `dt = time_step / 50` |
| Speed (`m_vecMoveSpeed`) | metres per 1/50 s | m/s = value × 50 |
| Turn speed (`m_vecTurnSpeed`) | radians per 1/50 s, world axes | rad/s = value × 50 |
| Acceleration | per step² | m/s² = value × 2500 |
| Gravity | 0.008 per step² | **20 m/s²**, about twice real gravity |

World axes are z up. The car's axes are the matrix rows `right`, `forward`, `up`.

### Functions

| Function | Address | Notes |
|---|---|---|
| `CAutomobile::ProcessSuspension()` | `0x6AFB10` | thiscall, no arguments, virtual. First instruction is 6 bytes. exe |
| `CAutomobile::ProcessCarWheelPair(...)` | `0x6A4EC0` | thiscall, 9 stack arguments, below. exe |
| `CVehicle::ProcessWheelRotation(...)` | `0x6D1230` | thiscall (`this` is the car), 4 stack arguments, `ret 0x10`. exe |
| `CPhysical::GetSpeed(CVector point)` | `0x542CE0` | thiscall. Stack: pointer to the result, then x, y, z. Point is relative to the entity's position. exe |
| `SurfaceInfos_c::GetAdhesiveLimit(CColPoint*)` | `0x55EB50` | thiscall on `0xB79538`, returns f32. Rubber on road is 4.5. exe |
| `SurfaceInfos_c::GetWetMultiplier(u32 surface)` | `0x55E600` | same object, returns f32, 1.0 when dry. exe |

```
ProcessCarWheelPair(this, edx, left: i32, right: i32, steer: f32,
    contact_speeds: *const [[f32; 3]; 4], contact_points: *const [[f32; 3]; 4],
    traction: f32, acceleration: f32, brake: f32, front: u8)
```

- Wheel order everywhere: 0 front left, **1 rear left**, 2 front right, 3 rear right. The front call has (0, 2), the rear call (1, 3).
- Both calls get the full arrays of four, in world axes. Points are relative to the car's position, not its centre of mass.
- `steer` is radians, positive to the left. Below -100 means "this axle does not steer".
- `acceleration` and `brake` are velocity changes for this frame, per wheel.

**Hook risk:** in this Hoodlum exe the function starts `55 8B EC 90 E9 A8 E9 D5 FF`. The 5 bytes a detour overwrites end inside that jump, so `retour` has to relocate it. This should work but is untested. If it fails or crashes, retarget the three `call` instructions in `CAutomobile::ProcessControl` instead (`0x6B2A8B`, `0x6B2AE1`, `0x6B2B28`, exe), after checking each is `E8` and points at `0x6A4EC0`.

### Order inside `CAutomobile::ProcessControl`

1. `ProcessControlInputs` (gas, brake, steering), then friction, gravity, air resistance. Gravity is already in `m_vecMoveSpeed` when the suspension runs. Turn speed is multiplied by 0.99 every frame, whatever the frame rate.
2. Suspension compressions are rescaled, then **`ProcessSuspension`**.
3. Contact points and speeds are computed from the velocities as they are now.
4. The drive hook (`CalculateDriveAcceleration`).
5. The stock steering limiter multiplies `m_fSteerAngle` in place. It is inline and cannot be hooked. **Read `m_fSteerAngle` in the `ProcessSuspension` hook to get the value before the limiter.**
6. **`ProcessCarWheelPair`**, front then rear. The order flips when handling flag `0x800000` is set.
7. Compressions are saved to the "previous" array and reset to 1.0.

### Fields

`CAutomobile` (extends the existing `Vehicle` struct):

| Field | Offset |
|---|---|
| Status, `u8` at `0x36`, shifted right by 3. 0 is the player's car | `0x36` |
| `m_vecMoveSpeed`, `m_vecTurnSpeed` | `0x44`, `0x50` |
| `m_fMass`, `m_fTurnMass` | `0x8C`, `0x90` |
| `m_vecCentreOfMass` (car axes) | `0xA4` |
| Handling flags copy | `0x38C` (exe) |
| `m_fSteerAngle`, `m_f2ndSteerAngle` | `0x494`, `0x498` (exe) |
| Vehicle type, sub type | `0x590`, `0x594` |
| Wheel damage effect `f32`, wheel status `[u8; 4]` (0 ok, 1 burst, 2 missing) | `0x5A0`, `0x5A5` |
| Contact points `[CColPoint; 4]`, `0x2C` bytes each | `0x724` |
| Compression, previous compression `[f32; 4]` | `0x7D4`, `0x7E4` |
| Wheel contact counters `[f32; 4]`, above 0 is "on the ground" | `0x7F4` (exe) |
| Wheel rotation, wheel speed `[f32; 4]` | `0x828`, `0x848` (exe) |
| Spring length, line length `[f32; 4]`, metres | `0x878`, `0x888` |
| Entity under each wheel `[*mut; 4]`, contact position on it `[[f32; 3]; 4]` | `0x8E8`, `0x8F8` |
| Wheel states `[i32; 4]`: 0 normal, 1 spinning, 2 skidding, 3 locked | `0x968` (exe) |

`CColPoint`: point `0x00`, normal `0x10`, surface A `u8` `0x20`, surface B `u8` `0x23`.

`tHandlingData`: turn mass `0x0C`, centre of mass `0x14`, traction multiplier `0x28`, brake deceleration `0x94`, brake bias `0x98`, steering lock in degrees `0xA0`, traction loss `0xA4`, traction bias `0xA8`, suspension force `0xAC`, damping `0xB0`, upper limit `0xB8`, lower limit `0xBC`, suspension bias `0xC0`, anti-dive `0xC4`, handling flags `0xD0`.

Wheel positions in car axes come from the model's collision lines: `*(0xA9B0C8 + 4 * model)` is the model info, its collision model is at `+0x14`, collision data at `+0x2C`, lines at `+0x10`. Each line is start (3 floats), a float, end (3 floats), a float, so `0x20` bytes. **Check at run time** that start z minus end z equals the line length at `0x888`, within 1 mm. If not, log it and leave the car stock. Those lines are shared by every car of the model, so **never write to them**.

Add `offset_of!` assertions for every field, as `game.rs` does.

### What the stock model does

- **Compression** `c` at `ProcessSuspension` runs from 0 (upper limit) to 1 (fully extended), and can go below 0. Metres of compression from full extension: `x = (1 - c) * spring_length`. `c >= 1` means no contact.
- **Spring force** per wheel, in newtons: `40 * mass * force_level * bias * (1 - c)`, with `bias` for the front and `1 - bias` for the rear. So the stock spring is linear and starts from zero.
- **It is stiff.** Derived bounce frequencies: Admiral 2.1 Hz, Sabre 2.3, Infernus 2.6. Real road cars are about 1.0 to 1.5.
- **Roll is hidden twice.** Pitch, roll and yaw share one inertia, about five times too high for roll, and `ProcessWheel` applies only part of the true turning moment.
- **Grip is about 3 g.** Derived, not measured: peak acceleration of all four tyres on a dry road is `45 * traction_multiplier` m/s², so 31 for the Sabre. Measured in step 0, it is about three quarters of that.
- **Grip is a clamp, not a curve.** Sideways speed is cancelled outright up to the limit.

**Consequence: grip and suspension must change together.** In a throwaway prototype of the step 1 formulas, a Sabre-like car stayed upright at 20 m/s² of cornering and rolled over at 25. With honest roll and stock grip, cars will tip over.

## Settings

A `[physics]` section in `FlywheelSA.toml`, parsed like `[camera]`, with warnings for unknown keys and bad values:

```toml
[physics]
enabled = true       # the whole feature
models = [475]       # model numbers it applies to; an empty list means every supported car
grip = 1.0           # scales the tyre grip
stiffness = 1.0      # scales the spring frequency
damping = 1.0        # scales the dampers
anti_roll = 0.0      # extra roll stiffness, as a share of the springs' own
```

The game folder may already have a `FlywheelSA.toml`, which is not rewritten. Tell the user to add the section by hand. Model 475 is the Sabre, the car the user tests with.

The physics runs only when Flywheel is on (F9), `enabled` is true, the car is the player's, its model is allowed and it is **supported**: type 0 and sub type 0, status 0, no hydraulics (handling flag `0x20000`), and not one of 432 (Rhino), 441 and 564 (RC), 539 (Vortex). Otherwise the original functions run.

## Step 0: Measure (done)

Add both hooks as pure pass-through, with a log line for the player's car every 5 frames.

Log, prefixed `chassis`: speed, steering before and after the limiter, lateral and forward acceleration (from the change of velocity, in m/s²), roll and pitch in degrees, yaw rate, the four compressions in metres, the four wheel states, and the `traction`, `acceleration` and `brake` arguments. On a car change, log the derived data: static load, rest compression and stock frequency for each axle, wheelbase and track.

**Ask the user** to drive the Sabre: a hard launch, full braking from 100 km/h, a steady circle at about 60 km/h, a slalom, a kerb and a jump.

**Done when:** the game runs normally with both hooks, the collision line check passes, resting compression matches `spring_length / (4 * force_level)` within 10 %, and peak cornering and braking are written into this file next to the derived 31 m/s². If they disagree, correct the grip scale in step 1 before going on.

### Results

Done on 2026-12-24, driving a Stallion (model 439, traction multiplier 0.8), not the Sabre.

- Both hooks ran with no errors, and the collision line check passed.
- **Resting compression matches:** 0.103 m front and 0.106 m rear, the same as predicted. Taken from steady, level driving: there are no samples of a fully parked car.
- **Grip is lower than derived.** Derived 36 m/s². With all four wheels sliding, the peak was about 27 (90th percentile). Cornering with the front wheels sliding reached 23, and straight braking 23 to 28 with only the rear wheels locked. So stock grip is about `34 * traction_multiplier`, and step 1's grip scale is corrected from 0.29 to 0.38.
- **The stock steering limiter does nothing below about 60 km/h:** full input is 35° of lock there, 13° at 80 to 100 km/h and 8° above.
- **The car loses a lot of speed in hard turns.** At about 42 km/h and 35° of lock, with the front wheels skidding, it lost a median 7.5 m/s² compared with driving straight, at full throttle. The front tyres' cornering force times `tan(steer)`, halved, predicts 6.1, so most of the loss is that force pointing backwards through the turned wheels. Step 1's lower grip and steering limit should cut it to roughly 2 m/s² (estimated, not measured).

## Step 1: Suspension and body motion (done)

Stock tyres stay, with reduced grip. **This step decides whether the project continues.**

### Suspension

For each wheel, with `g = 20`:

- Static load `W`: the axle's share of `mass * g` by the distance of the centre of mass from the *other* axle, halved.
- Rest compression `x0 = spring_length * W / (40 * mass * force_level * bias)`, clamped to 0.03 m and 80 % of the spring length. This keeps the stock ride height exactly.
- Target frequency `hz`: 1.3 to start with, times `stiffness`. Softness `n = (2π * hz)² * x0 / g`, clamped to 0.15 to 1.
- Spring, with `u = x / x0`. It carries exactly `W` at rest, is soft around rest, and falls smoothly to zero at full extension:

```
u < 1:   F = W * (n * u + (1 - n) * (1 - (1 - u)³))
u >= 1:  F = W * (1 + n * (u - 1))
```

- Bump stop from `xs = x0 + 0.8 * (spring_length - x0)`: add `6 * W * ((x - xs) / (spring_length - xs))²`.
- Damper: `c = 2 * ζ * sqrt((W / g) * (n * W / x0))`, with ζ 0.25 in compression and 0.40 in rebound, times `damping`.
- Anti-roll: per axle, `anti_roll * (n * W / x0) * (x_left - x_right)`, added on the more compressed side and taken from the other.
- A wheel can only push, never pull: total force at least 0. No contact, no force.

Inertia: pitch and yaw keep the game's turn mass. Roll uses `0.2 * mass * track²`.

### One frame

`Suspension::step` gets the body's velocities, and per wheel the arm from the centre of mass to the contact, the contact normal, the ground's velocity and the compression. It returns the new velocities and each wheel's mean load.

1. `dt = min(time_step, 3) / 50`.
2. Gravity was already applied for the whole frame, so add `g * dt` back to the vertical speed, then apply gravity inside the sub-steps.
3. Sub-steps of at most 1 ms: forces from the current compressions, then velocities, then advance each compression by the contact's closing speed along the normal. Hold arms and normals fixed.
4. Write back the move speed and turn speed. Keep the loads for the wheel pair hook.

The ground's velocity comes from `CPhysical::GetSpeed` on the entity under the wheel, when there is one.

**Use the original function for the frame** if the car's up vector has z below 0.3, or if speed is under 1 m/s and both wheels of one side are off the ground. The original contains the helper that rolls a car back onto its wheels.

### Wheel pair hook

1. Call the original with `traction` and `brake` both multiplied by `0.38 * grip`. That targets a peak of `13 * traction_multiplier` m/s², about 9 for the Sabre (scale from step 0's measured grip). Leave `acceleration` alone.
2. Before the front call, replace the steering when `steer > -100`: take the angle saved before the stock limiter, limit it to `asin(min(1, a_peak * wheelbase / v²)) + 0.14` rad, and also write it to `m_fSteerAngle` so the drawn wheels match. Do not limit it below 3 m/s, with the handbrake on, or when steering into a slide.
3. Correct the moment. With `Δv` and `Δω` the changes the original made, and `r` the up component only of the mean arm of that axle's grounded wheels, take `T = r × (mass * Δv)`. Replace the pitch part of `Δω` with `T·right / I_pitch` and the roll part with `T·forward / I_roll`. Keep the yaw part.

Known limit of this step: the stock grip formula reads our softer compression, so it exaggerates load transfer. Step 2 removes it.

### Tests

On Linux, in a small rig that copies the game's order (gravity, 0.99 turn damping, suspension, tyre force, then position). The prototype gave these results, so the tests should reproduce them for `mass 1700, turn mass 4000, force 1.3, bias 0.5, spring 0.5, track 1.5, axles ±1.35, centre of mass 0.6 up`:

- At rest it stays within 1 mm of the stock ride height at 20, 30, 60 and 120 fps.
- At a constant 9 m/s² sideways it settles at 6.5 to 7.5° of lean from 30 to 120 fps (prototype: 7.2, 6.7, 6.6).
- At 9 m/s² of braking it settles at 2 to 2.5° of dive.
- After a 1 m drop and after a 12 cm bump it returns to rest and stays finite at every frame rate.
- It stays upright at 15 m/s² sideways.
- Also: the spring is continuous and always rises, carries `W` at `x0`, never pulls; NaN and huge inputs give finite outputs; left and right are mirror images.

### Built

On 2026-12-24, for the Sabre and the Stallion (`models = [475, 439]`), waiting for a test drive.

- The simulated lean at 9 m/s² is 7.4° in static balance, a little more than the prototype's 6.6 to 7.2°. The forces from the tyres act after the suspension, which adds to it at low frame rates: 8.1° at 30 fps, 7.7° at 60. The tests expect these.
- A car the game holds still (physics flags `0x10` to `0x80`, or no gravity) also keeps the original functions.
- The steering counts as "into a slide" when the rear axle's slip angle passes 0.1 rad and the steering points the same way.
- The log line has a `springs` entry: each wheel's load in newtons, or `stock` when the game ran the suspension.

**Done when:** the user has driven it and confirmed the Sabre visibly leans, dives and squats, settles without bouncing, sits still when parked, does not tip over in normal driving, and is exactly stock with F9 or with `enabled = false`.

### Driven

On 2026-12-24 the user drove the Stallion: "for a first implementation it's really good. Not stiff enough and the car is barely controllable when turning." In the log all four wheels were skidding in nearly every turn: the stock tyres have no progressive slip, so step 2 is the fix for that. Tuned at the same time: spring frequency 1.3 to **1.8 Hz**, peak grip 13 to **16** `* traction_multiplier` (grip scale 0.47), `anti_roll` default 0 to **0.3**. The formulas and figures above and below are the first ones.

**Stop here.** Tune `hz`, ζ, `grip` and `anti_roll` with the user. If it still feels wrong because motions are too fast, the next thing to try is reducing gravity for the player's car while it is on its wheels, by scaling `g` in the sub-steps and the matching push-back. That changes jumps, so ask first. If no tuning feels right, the project ends here and the drivetrain is untouched.

## Step 2: Tyres (done)

**Status: done.** Marked done by the user on 2026-12-24 ("this will do for now") after several rounds in the game; the steering delay described last under *Driven* went in just before. Not checked off one by one: holding still when parked, and the Uranus comparison above 120 km/h (it is not in the default `models`). Burnouts still run the original tyre code until step 3.

Replace the original wheel pair function for supported cars.

- **When it runs:** the first of the two calls handles all four wheels and the second does nothing. Reset the "done" mark in the `ProcessSuspension` hook, because the order can flip.
- **Peak grip** of a wheel: `μ0 = 13 * traction_multiplier / 20 * grip`. Multiply by surface (`GetAdhesiveLimit / 4.5`, after setting the point's surface A to 60, `SURFACE_WHEELBASE`, as the stock code does), by the wet multiplier, by axle (`2 * traction_bias` front, `2 - 2 * traction_bias` rear) and by the wheel damage effect if burst. Off-road flags on non-road surfaces: `0x100000` gives 1.15, `0x200000` gives 1.4.
- **Load:** use step 1's load `N`, with `μ = μ0 * (N / W)^-0.15`, clamped to 0.7 to 1.2 of `μ0`. A loaded tyre grips more, but not in proportion, which is what makes weight transfer matter.
- **Curve**, with slip normalised so that 1 is the peak: `2ρ / (1 + ρ²)` up to 1, then falling to `traction_loss` at ρ = 4 as `s + (1 - s) * (1 - (ρ - 1) / 3)²`.
- **Slip:** sideways slip is the angle's tangent over `tan(8°)`. Take the drive or brake demand first, clamp it to the peak, and give sideways force what is left of the friction circle. Step 3 replaces this with true combined slip.
- **Low speed:** never apply more sideways force than stops the contact's sideways motion in that sub-step, so a parked car does not shake or creep.
- **Handbrake** (flag bit 5 at `0x428`) locks the rear: sliding grip straight against the motion.
- **Apply** the forces at the contact points in 1 ms sub-steps, with the per-axis inertia, holding `N` for the frame.
- **Write back** `m_WheelStates` from the slip, since skid marks, smoke and sound read it. Keep the airborne wheel spin and the tyre temperature updates of the original.
- **Burnout** (`m_bDoingBurnout`, `u8` at `0x86A`): call the original for that frame until step 3 (done there: it is simulated now).

**Tests:** the curve's peak, continuity and sliding value; force never exceeds `μN`; force always opposes slip; a parked car on a slope holds; steady cornering near the target acceleration; the same at 30 and 60 fps; more weight on the front gives understeer and more on the rear oversteer.

### Built

On 2026-12-24, waiting for a test drive. Where it differs from the list above:

- **The second call does all four wheels**, the first only holds its arguments. Both steering angles are then known, whichever axle the game processes first. If the tyre step fails, both calls go to the original.
- **One grip for both directions.** Instead of serving drive or brake first, a tyre asked for more than it has gives both ways in proportion. With throttle and brake on keys, serving them first left no sideways grip and the simulated car spun.
- **The front lets go first.** At an even `traction_bias` front grip is 4 % under the mean and rear 4 % over, the handling's bias shifts that by 0.4 of itself, and it stays between 1 and 6 %.
- **Peak grip** is `16 * traction_multiplier / 20 * grip`.
- The game's cheat and mode changes to traction are kept (the ratio of the `traction` argument to stock), as are its rear tyre temperature and rear wheels that steer. Its brake on released pedals is not: it held the car on a slope with nothing holding it, so only the pedal, the handbrake and what the drivetrain gives back slow the car.
- **Stopped means stopped sideways.** Below 0.5 m/s a tyre holds with all its grip, so a car stopped across a slope does not creep (it did, by 3 cm a minute at 60 fps). Along the slope it rolls unless braked.
- **The engine stays on the wheels under braking.** The game drops the thrust while the brake is on; here the brake works against it, so engine braking adds to the brake.
- A burnout frame runs the original with step 1's grip scale and turn correction.
- The log line now has `slide`: the angle between where the car points and where it goes.
- Not done here: tyre temperature from burnouts only decays (the burnout itself is the original's), and a burst tyre keeps its lower grip but loses the stock's random sideways tug.

### Driven

On 2026-12-24: "much better, almost good, but the car is basically a soap cube past 120 km/h". The log and a simulation of it showed three faults, fixed the same day:

- **The Stallion had more grip at the front than at the rear** (`traction_bias` 0.55, more than the 6 % then given to the rear). One tap of a key left it sideways for seconds. 23 of the 210 stock handlings lean to the front this way.
- **A key put the front wheels past their peak** within a tenth of a second (step 1's limit allowed 8° past the angle the grip needs).
- **Counter-steering had the full lock**, which threw the car the other way.

Step 1's limit is replaced. Above 15 m/s the front wheels follow the way the car is going, as a released steering wheel does, and the input adds a tyre slip angle of up to three quarters of the peak one, so a key cannot overdo it and letting go of the keys catches a slide. Below 5 m/s they go where the input puts them, with a blend between. The handbrake changes nothing about it.

On the next drive: "the car can barely turn in city driving. Also the car leaning left and right on turning like GTA IV is gone, which was the main point of this". **The lean is the point of this work: check it on every change to grip or springs.** The first tuning had taken it from 9-15° in the log down to 4°. Changed to:

- **Grip:** peak `22 * traction_multiplier` (was 16), a friction coefficient of 0.88 for the Stallion against 0.64. Burnout frames use 0.65 (was 0.47).
- **Springs:** 1.5 Hz (was 1.8), `anti_roll` 0 (was 0.3).
- **Steering:** the wheels go where the input puts them up to 43 km/h and follow the car from 108 km/h, with the blend between (was 18 to 54).

In the simulator a held key now turns on less than 8 m at 43 km/h and leans 6 to 11°, both kept as a test.

On the drive after: "now you genuinely cannot lose control at high speed, which makes the driving less engaging". **Losing it has to stay possible: check it along with the lean.** The rear had 5.5 % over the mean on the Stallion and a key stopped at three quarters of the front's peak slip. Now the rear has 2 % over and a key goes to 1.1 peak slips. In the simulator at 122 km/h a tap or a held key stays tidy, braking in a turn or a dab of handbrake moves the tail 15 to 45° and it can still be caught, and half a second of handbrake spins it. The first two are kept as a test.

Then: "you can still spam turn at high speed and the car won't budge". The log had the car wagging but the slide staying under 10°: the wheels followed the course at once, so every press started afresh. They now take 0.08 s to follow (a time constant). In the simulator sawing at the keys swings the car 20 to 55° at 122 km/h and it comes back once the keys are let go; town speeds are unchanged. Kept as a test.

**Done when:** the user confirms the car slides progressively, can be caught with counter-steer, and holds still when parked. Compare the Uranus above 120 km/h with and without this: the stock tyre code is a suspect in its speed loss, but that is not proven.

## Step 3: Wheel rotation and drivetrain (done)

**Status: done.** Marked done by the user on 2026-12-24 without a test drive: it has been checked by the tests only. None of the *Done when* list below is confirmed in the game.

Each wheel gets its own speed, so wheelspin, lock-up and differentials become real.

- **Wheel:** inertia about 1.2 kg·m² for a car wheel, scaled by `radius²` and mass class. Slip ratio is `(ω * R - v) / max(|v|, 1 m/s)`, peak at 0.10. Combine it with sideways slip as `ρ = hypot(sx, sy)` and split the force along the two.
- **Stable at 1 ms:** the tyre is stiff at low speed. Solve it implicitly by adding `h * dT/dω` of the tyre to the wheel's inertia for that sub-step.
- **Brakes** are a torque that can stop a wheel but never turn it backwards.
- **Shared sub-steps:** the engine and tyres must step together. `Drivetrain` already does each sub-step as "driveline against an inertia and an external torque". Expose that: a frame start, a sub-step taking the wheel speed, the wheel inertia (with the implicit term) and the tyre's torque, and a frame end. Keep `Drivetrain::step` working for bikes and stock physics, with its tests unchanged.
- **Road load** for the automatic gearbox: today it is inferred from the vehicle's inertia. Here it is the tyre torque minus what accelerates the car.
- **Differential:** a trait with one type per kind: open, limited slip, locked. `DriveLayout` stays for the front and rear split.
- **Drag:** today the session folds its own drag and the give-back for the game's air resistance into the thrust. Here those act on the body directly, not through the tyres. Keep the give-back or it is counted twice.
- **Hook order:** the drive hook runs before the wheel pair hook. In this mode it only stores the pedals, gear request and air resistance, returns 0, and the wheel pair hook does the work and writes the gear.
- **Drawn wheels:** `CAutomobile::PreRender` sets `m_wheelSpeed` from `ProcessWheelRotation` (radians per 1/50 s, negative forward). Hook it and return ours for the player's car. It is called in wheel order 0 to 3 and skips wheels whose contact counter is 0; some modes also skip the rear pair, so *verify* how to tell which wheel a call is for.

**Tests:** the existing drivetrain suite; a launch with too much torque spins the wheels and is slower than one at peak slip; hard braking locks and stops later than threshold braking; an open differential spins the unloaded wheel and a limited slip one does not; a stalled engine drags the wheels; 30 and 60 fps agree.

**Done when:** the user confirms burnouts, lock-up and power oversteer, all three gearboxes still work, and 0 to 100 km/h from `cargo xtask report` still roughly matches the game for a car that does not spin its wheels.

### Built

On 2026-12-24. Where it differs from the list above:

- **Wheels** ([wheel.rs](../crates/flywheel-chassis/src/wheel.rs), [tyre.rs](../crates/flywheel-chassis/src/tyre.rs)): 1.2 kg·m² at 0.33 m and 1500 kg, scaled by radius² and by mass (0.7 to 4). The radius is the drivetrain's, not the drawn wheel's. Near rest the tyre holds with whatever keeps the tread on the road, so cars still do not creep.
- **Brakes** are sized to the tyres. The game asks the handling's deceleration of each wheel, four times what a car could do with it; all four together now ask for 2.2 times the handling's figure. The front share is held between 68 and 80 %, so full pedal can lock the fronts and does not lock the rears first.
- **Differentials** ([differential/](../crates/flywheel-drivetrain/src/differential/)): open unless a vehicle says `differential = "limited_slip"` or `"locked"`. No shipped car says so yet (the Sabre and the Stallion are meant to be open). All-wheel drives have a limited slip one in the middle.
- **Engine and tyres step together** at 1 kHz: `Drivetrain::begin_wheels`, `turn_wheels`, `end_wheels`. `Drivetrain::step` is unchanged and still drives bikes and cars the physics does not take.
- **The springy shaft is not used in this mode.** With the engine following real wheels, a lagged torque fed the rev limiter and engine braking back into itself (15 000 rpm and a stall in a test). Tyres and springs give the jolts.
- **Burnouts** are simulated: the rear brakes are let go while the game says a burnout is on, the fronts hold the car.
- **Drawn wheels:** the hook is on the whole of `PreRender`, which turns the wheels again after the original, so which wheel a `ProcessWheelRotation` call was for does not matter.
- **Without Flywheel's drivetrain** (the engine off, or no session for the car) the game's thrust is put on the wheels as torque: one tyre path for both.
- The `flywheel` log line ends with `rims_kmh`: the slowest and fastest wheel.
- **Stalled in gear:** a stalled engine now holds the car on a slope either way, while the player is in it (once they get out the game drives the car again). It only held it facing up before (down a 10 % slope it rolled 98 m in 20 s), because a stopped engine had almost no resistance to turning forwards. It now takes five times its slow motoring friction to push it over a compression. Facing down, that holds the Sabre to about 11° and the Stallion to about 9.5° in first; steeper still rolls, and the handbrake is for that. This is for every car, with or without the vehicle physics.

## Step 4: Every car

- Set `models` empty by default and check the derived numbers of all supported cars in a host test: no clamped rest compression, frequency in range, no rollover at the car's own peak grip.
- Frequency, damping and roll inertia by vehicle type (sports, saloon, van, truck, bus), then per-vehicle values in the existing TOML data, documented in [vehicle-data.md](vehicle-data.md).
- Go through the special cases: burst tyres, towing and trailers, hydraulics, monster trucks, quads, rear steering, sand, rails and cars standing on other cars.
- Tyre sound, smoke, skid marks and pad shake.
- Ask the user whether to turn it on by default.

## Not in this plan

- **Bikes.** Their main physics function is not reverse-engineered.
- **AI cars.** They keep stock physics and about 3 g of grip, so police cars will out-corner the player. Raise this with the user after step 2.
- Collision response, damage, aircraft and boats.

## Risks

| Risk | What to do |
|---|---|
| Doubled gravity makes motions look too quick | Decided at the end of step 1 |
| Cars tip over | Grip and roll always change together; tested in step 1 |
| `retour` cannot hook `ProcessCarWheelPair` | Retarget the three call sites |
| SilentPatch or another mod touches the same code (not checked) | Compare the first bytes at start-up and log a mismatch |
| Drawn wheels clip into the arches (how the game draws wheel height has not been read) | Look during step 1 |
| Missions and chases balanced for stock grip get harder | `grip` setting, and F9 |
