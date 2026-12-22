# Stock drivetrain observations

How San Andreas's own transmission turns the gas pedal into acceleration, measured with the phase 2 hook on `cTransmission::CalculateDriveAcceleration` and checked against gta-reversed's reimplementation of that function. This is the baseline the simulation replaces.

Sessions: two, about 7,700 samples (10 to 12 per second) from ten vehicles: Picador (600), Greenwood (492), Sabre (475), Camper (483), Broadway (575), Regina (479) and two bikes, Sanchez (468) and HPV1000 (523). Keyboard input, 60 fps.

## The stock model

### Drive acceleration

For the player's car, the hook's return value is a velocity change for this step, in game units (metres per 1/50 s), computed as:

```
returned = speedMultiplier * engineAccel * 0.4 * gas * timestep * inertiaFactor
speedMultiplier = 1 + 3 * (1 - (gear - 1) / (gears - 1))^2     (reverse: 4.5)
```

`engineAccel` is the stored `m_fEngineAcceleration`. `inertiaFactor` is 1.0 when the engine inertia is small and a bit lower for heavy-inertia cars, and it is smoothed (0.1 to 1.0). With the 1G or 2G boost handling flags the `3` becomes `5` or `4`.

In m/s², that is `1000 * engineAccel * speedMultiplier * gas * inertiaFactor`. It was checked against both bikes (engine accel 0.004, 5 gears), measured at full throttle:

| Gear | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Predicted (m/s²) | 16.0 | 10.75 | 7.0 | 4.75 | 4.0 |
| Measured (m/s²) | 16.01 | 10.75 | 7.00 | 4.75 | 4.00 |

Consequences for the sim:

- **There is no power curve.** The drive acceleration depends only on the gear and the gas. It does not change with speed or RPM, except for the cut-off below.
- **Top speed is a hard cap, not a balance of power and drag.** The drive acceleration is faded to zero over the last 0.05 game units (9 km/h) above the top gear's max velocity. Cars plateau exactly at that velocity (Broadway 157.5 against a table value of 157.4 km/h, Regina 139.7 against 139.7). The bikes settle about 1% below it.
- **Gas is linear.** `gas` multiplies the force, so a wheel or pad pedal is proportional.
- **Reverse** is gear 0, with gas -1, and a fixed multiplier of 4.5.
- Nothing in this function reads a clutch or an RPM, and there is no engine braking in it: `returned` is exactly 0 when the gas is released.

### The gear table and automatic shifting

`cTransmission` holds a table for each gear (0 is reverse): max velocity, change-up velocity and change-down velocity. It is built from the top speed and the gear count, and the game shifts on those thresholds only. The logged shift speeds match the table to within about 1 km/h (every upshift and downshift of all vehicles in the log), for example the HPV1000:

| Gear | max | change up | change down |
|---|---|---|---|
| 1 | 46.3 | 30.9 | -1.8 |
| 2 | 76.1 | 66.1 | 19.4 |
| 3 | 105.8 | 95.9 | 58.8 |
| 4 | 135.6 | 125.7 | 88.6 |
| 5 | 165.4 | 165.4 | 118.3 |

(km/h.) Shifting happens inside the function, by changing `m_nCurrentGear`, and the game's audio and animations read that byte.

### Bikes

**Bikes go through the hook**: the Sanchez and the HPV1000 both reported `drive_hook=fires`, and they use the same formula. Bikes are light (500 kg), with a large engine acceleration (0.004) and little inertia. This means the sim's player-car hook covers bikes too, with the vehicle kinds table's "unknown" settled.

### Coasting, braking and the handbrake

- **Correction (later session): the game does apply air resistance to vehicles.** Each frame `CPhysical::ApplyAirResistance` does `speed *= pow(1 - |speed| * m_fAirResistance, time_step)`, with `m_fAirResistance` a per-vehicle field (believed to be at offset 0x98, right after `m_fVelocityFrequency`; not yet confirmed in-game). It is small at city speed and about 1.3 m/s² at 100 km/h. FlywheelSA adds that loss back each frame so the simulation's own drag is not counted twice (`air_resistance_loss` in `session.rs`). The coasting numbers below were fitted before this was known, so read them with that in mind.
- **Coasting is a constant deceleration, not air drag.** With gas, brake and handbrake released and the car going straight (no steering, no yaw), the deceleration is about **5.4 m/s²** for the bikes and **7 m/s²** for the Broadway and Regina. It is almost independent of speed: a linear or quadratic speed term in a fit of the clean segments is within the noise (for example the HPV1000 loses 5.1 m/s² at 158 km/h and 5.4 m/s² at 11 km/h). It does not come from the transmission.
- It only applies off-throttle. Under throttle at the top gear the cars hold their cap with only 0.4 to 1.6 m/s² of drive, which a constant 7 m/s² would overwhelm.
- **The handbrake** (the `0x428` bit 5 flag, confirmed): 19.4 m/s² deceleration against 6.5 without it, in the same straight-line conditions.
- Steering matters: the deceleration with steering on is far more variable, which is why the first session's coast-down fits disagreed.

### Where the coast deceleration comes from, and the per-wheel thrust (phase 4 research)

Read from the gta-reversed source of `CAutomobile::ProcessControl`, `ProcessCarWheelPair` and `CVehicle::ProcessWheel`, and checked against the phase 2 log.

- **The thrust is applied once per driven wheel on the ground.** The value this function returns goes to `ProcessCarWheelPair`, which gives it as `thrust` to each driven wheel in contact, and `ProcessWheel` pushes the car with `mass * thrust` for each. A car's real velocity change per frame is therefore the returned value times the number of driven wheels touching the ground: the Broadway (RWD) and Regina (FWD) measured about 1.8 to 1.9 times what the returned value alone gives in low gears. Bikes go through `ProcessBikeWheel` with one driven wheel and measured about 1.0. The caller also divides the thrust by `m_fVelocityFrequency` (1.0 everywhere).
- **The coast deceleration is a per-wheel brake in `ProcessWheel`.** When a wheel is not driven, not braked, and `|m_GasPedal| < 0.01`, it brakes with `fWheelFriction / mass` (bikes: `fWheelFriction * 0.6 / (mass + 200)`; cars under 500 kg: a tenth). This is applied once per call, without the timestep, so **it scales with the frame rate**. A driven wheel that is being given thrust takes the "driving" path instead and is not braked.
- **Consequence for Flywheel:** with any gas above 0.01 (or any thrust on the driven wheels) the coast brake is off. Flywheel writes a gas of 0.011 into the car while it is moving, so the only deceleration is the simulation's own engine braking and drag. A stopped car keeps the game's coast brake, which acts as a parking brake.
- **Reverse and braking inputs:** `ProcessControlInputs` turns the keys into pedals. Going forward, the reverse key becomes the brake pedal (gas 0). Going backward, the forward key becomes the brake. The reverse key at a standstill, or while going backward, is a negative gas. Flywheel uses a negative gas as the throttle only in reverse gear.

## Implications

- **The stock top speed is a gear cap and its coast-down is a wheel brake.** Flywheel replaces both: the top speed comes from engine power against drag, and the slowdown from engine braking, drag and rolling resistance (see the coast brake note above).
- **Units to hand back:** return a velocity change per step in game units, as above. `m_fVelocityFrequency` is 1.0 for every vehicle logged, so it needs no special handling.
- **Frame rate:** all of this was recorded at 60 fps (timestep 0.833). The `timestep` factor in the formula is why the force scales, but whether the *coast* deceleration (outside this function) scales with the frame rate is unmeasured: the planned 50 fps comparison didn't happen (the game stayed at 60). Worth one clean coast-down at another frame rate before relying on it.

## Open

- The value of `fWheelFriction` (the coast brake's strength), and a coast-down at another frame rate to confirm that it scales with it. The source says it should.
- Braking: no clean full-brake run was recorded, so the brake's strength has no number yet.
- Analog pedals: the keyboard only gives -1, 0 and 1.
