# FlywheelSA

Flywheel for GTA: San Andreas. Targets the PC **1.0 US** executable (Compact or Hoodlum) and is loaded as an `.asi` plugin by an ASI loader.

## Building

The game is 32-bit Windows, so the plugin is built for `i686-pc-windows-msvc`. From the workspace root:

```bash
cargo xtask debug:build   # build, then copy FlywheelSA.asi into $GTASA_DIR
```

## Layout

- `version.rs`: identifies the exe (1.0 US Compact or Hoodlum). Portable and unit-tested.
- `game.rs`: `#[repr(C)]` views of the game's structs, with offset assertions (32-bit only).
- `stock.rs`: what is logged and shown for the player's car (phase 2). Portable and unit-tested.
- `api.rs`: calls into the game (player's vehicle, timer, `CFont`) at the 1.0 US addresses.
- `hooks.rs`: the `CalculateDriveAcceleration` and `CHud::Draw` hooks, which pass through to the originals.
- `plugin.rs`: `DllMain`, the `FlywheelSA.log` file and the panic hook (Windows only).

## Checking it works

Start the game. `FlywheelSA.log` appears next to the exe and contains `loaded, game version 1.0 US Compact` (or `Hoodlum`). On any other exe the plugin does nothing. Then `hooks installed`, and while you drive, `vehicle ...` and `drive ...` lines plus an overlay at the top left.
