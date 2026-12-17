# FlywheelSA

Flywheel for GTA: San Andreas. Targets the PC **1.0 US** executable (Compact or Hoodlum) and is loaded as an `.asi` plugin by an ASI loader.

## Building

The game is 32-bit Windows, so the plugin is built for `i686-pc-windows-msvc`:

```bash
cargo check -p flywheel-sa --target i686-pc-windows-msvc
```

Producing the actual `.asi` needs a linker for that target (for example `cargo-xwin` on Linux).
