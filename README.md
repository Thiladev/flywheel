# Flywheel

Realistic engine and drivetrain simulation mods for the GTA games: engine, clutch, and manual and automatic gearboxes.

## Projects

| Project | Game | Status |
|---|---|---|
| [FlywheelSA](crates/flywheel-sa/) | GTA: San Andreas (PC 1.0 US) | Early setup |

## Layout

```
crates/
  flywheel-drivetrain/   engine, clutch and gearbox simulation, shared by every game
  flywheel-sa/           GTA: San Andreas .asi plugin
```

Crates for a game are prefixed with its short name (`flywheel-sa-*`). Shared crates have no game prefix.

## Development

On Linux and macOS you need `clang` and `lld` (the xtask cross-compiles with `cargo-xwin`). On Windows you need the Visual Studio Build Tools.

```
cp .env.example .env   # set GTASA_DIR to the game directory
cargo xtask debug:build   # debug build, then copy FlywheelSA.asi into it
```
