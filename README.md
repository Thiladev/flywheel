# Flywheel

Realistic engine and drivetrain simulation mods for the GTA games: engine, clutch, and manual and automatic gearboxes.

## Projects

| Project | Game | Status |
|---|---|---|
| [FlywheelSA](flywheel-sa/) | GTA: San Andreas (PC 1.0 US) | Early setup |

## Layout

```
core/            game-agnostic crates shared by every game
  drivetrain/    engine, clutch and gearbox simulation (flywheel-drivetrain)
flywheel-sa/     GTA: San Andreas mod
  crates/
    flywheel-sa/ the .asi plugin loaded by the game
```

Each game gets its own `flywheel-<game>/` folder. Shared logic lives in `core/`.
