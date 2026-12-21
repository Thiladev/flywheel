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

- **Coasting is a constant deceleration, not air drag.** With gas, brake and handbrake released and the car going straight (no steering, no yaw), the deceleration is about **5.4 m/s²** for the bikes and **7 m/s²** for the Broadway and Regina. It is almost independent of speed: a linear or quadratic speed term in a fit of the clean segments is within the noise (for example the HPV1000 loses 5.1 m/s² at 158 km/h and 5.4 m/s² at 11 km/h). It does not come from the transmission.
- It only applies off-throttle. Under throttle at the top gear the cars hold their cap with only 0.4 to 1.6 m/s² of drive, which a constant 7 m/s² would overwhelm.
- **The handbrake** (the `0x428` bit 5 flag, confirmed): 19.4 m/s² deceleration against 6.5 without it, in the same straight-line conditions.
- Steering matters: the deceleration with steering on is far more variable, which is why the first session's coast-down fits disagreed.

## Implications

- **Phase 4 cannot use "engine power against drag" for the top speed or the slowdown.** SA's top speed is the gear cap, and its coast-down comes from somewhere outside the transmission. When Flywheel produces engine braking itself, SA's constant off-throttle deceleration would add to it, so it has to be found (a candidate is `m_fBrakeDeceleration`, now logged) and replaced or compensated.
- **Units to hand back:** return a velocity change per step in game units, as above. `m_fVelocityFrequency` is 1.0 for every vehicle logged, so it needs no special handling.
- **Frame rate:** all of this was recorded at 60 fps (timestep 0.833). The `timestep` factor in the formula is why the force scales, but whether the *coast* deceleration (outside this function) scales with the frame rate is unmeasured: the planned 50 fps comparison didn't happen (the game stayed at 60). Worth one clean coast-down at another frame rate before relying on it.

## Open

- Where the constant off-throttle deceleration comes from and whether it scales with the frame rate (candidates: `m_fBrakeDeceleration`, which the log now records, and a rolling-resistance term in the vehicle's physics).
- Braking: no clean full-brake run was recorded, so the brake's strength has no number yet.
- Analog pedals: the keyboard only gives -1, 0 and 1.
