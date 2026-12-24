# Flywheel

Realistic engine and drivetrain simulation mods for the GTA games: engine, clutch, and manual and automatic gearboxes.

## Projects

| Project | Game | Status |
|---|---|---|
| [FlywheelSA](crates/flywheel-sa/) | GTA: San Andreas (PC 1.0 US) | Playable, not yet released |

FlywheelSA drives the player's cars and bikes with a simulated drivetrain:

- Engine, clutch or torque converter, manual (H-pattern and sequential) and automatic gearboxes, with engine braking, turbos and a springy driveline.
- Engines and gearing for 138 of the game's 160 cars and bikes; the rest are worked out from the game's own handling data.
- A simulated engine sound, a HUD (tachometer, gear, pedals, shift lights, boost) and camera motion.

Keyboard works; the controller layout is still rough. Coverage and release are what is left: see the [implementation plan](docs/implementation-plan.md).

## Layout

```
crates/
  flywheel-drivetrain/   engine, clutch and gearbox simulation, shared by every game
  flywheel-audio/        engine sound simulation, shared by every game
  flywheel-camera/       camera motion, shared by every game
  flywheel-chassis/      body, suspension, wheel and tyre simulation, shared by every game
  flywheel-sa/           GTA: San Andreas .asi plugin
  xtask/                 build, install and report commands
```

Crates for a game are prefixed with its short name (`flywheel-sa-*`). Shared crates have no game prefix.

## Development

On Linux and macOS you need `clang` and `lld` (the xtask cross-compiles with `cargo-xwin`). On Windows you need the Visual Studio Build Tools.

```
cp .env.example .env   # set GTASA_DIR to the game directory
cargo xtask debug:build   # debug build, then copy FlywheelSA.asi into it
cargo xtask report        # 0 to 100 km/h and top speed of every vehicle with its own data
```

Vehicle data is in plain TOML files: see [docs/vehicle-data.md](docs/vehicle-data.md).

## Credits

The engine sound is a port of [Firing Order](https://github.com/Meenic/firing-order) (MIT). Its [licence notice](crates/flywheel-audio/license-firing-order.txt) must go with any release.
