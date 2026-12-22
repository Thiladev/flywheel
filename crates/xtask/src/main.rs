//! Dev tasks, run with `cargo xtask <task>`.
//!
//! - `debug:build`: build `flywheel-sa` for the game (32-bit Windows) and copy it as
//!   `FlywheelSA.asi` into the game directory.
//!
//! - `report [name...]`: how every vehicle that has an entry drives, against how it would with
//!   only the stock handling (0 to 100 km/h and top speed at full throttle, automatic). Name
//!   vehicles to see only those, or `all` for every stock vehicle. Reads the game's data files.
//!
//! The game directory comes from `GTASA_DIR`, set in `.env` (see `.env.example`).

use std::{
    env,
    error::Error,
    fs,
    path::{Path, PathBuf},
};

mod report;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const TARGET: &str = "i686-pc-windows-msvc";

fn main() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    // A missing .env is fine: GTASA_DIR can also come from the real environment.
    let _ = dotenvy::from_path(root.join(".env"));

    match env::args().nth(1).as_deref() {
        Some("debug:build") => debug_build(&root),
        Some("report") => report::run(&env::args().skip(2).collect::<Vec<_>>()),
        _ => Err("usage: cargo xtask debug:build | report [name...|all]".into()),
    }
}

fn debug_build(root: &Path) -> Result<()> {
    let dir = env::var("GTASA_DIR")
        .map_err(|_| "GTASA_DIR is not set: copy .env.example to .env and set it")?;
    let dir = PathBuf::from(dir);
    if !dir.is_dir() {
        return Err(format!("GTASA_DIR is not a directory: {}", dir.display()).into());
    }

    compile(root)?;

    let dll = root
        .join("target")
        .join(TARGET)
        .join("debug/flywheel_sa.dll");
    let asi = dir.join("FlywheelSA.asi");
    fs::copy(&dll, &asi)?;
    println!("copied {}", asi.display());
    Ok(())
}

/// `retour` builds libudis86, whose build script asks for `string.h` with a gcc-only flag that
/// clang-cl and cl ignore, so force-include it. Only for the plugin's build: set globally,
/// it would break the host (gcc) builds of the build tools.
const C_FLAGS: &str = "/FIstring.h";

/// Windows hosts link MSVC targets natively.
#[cfg(windows)]
fn compile(root: &Path) -> Result<()> {
    let status = std::process::Command::new(env::var("CARGO").unwrap_or_else(|_| "cargo".into()))
        .current_dir(root)
        .args(["build", "--target", TARGET, "-p", "flywheel-sa"])
        .env("CFLAGS", C_FLAGS)
        .status()?;
    if !status.success() {
        return Err("build failed".into());
    }
    Ok(())
}

/// Elsewhere, cross-compile with cargo-xwin (same as `cargo xwin build --target ... -p flywheel-sa`).
#[cfg(not(windows))]
fn compile(root: &Path) -> Result<()> {
    let mut build = cargo_xwin::Build::new(None);
    build.target = vec![TARGET.into()];
    build.packages = vec!["flywheel-sa".into()];
    // The game is 32-bit; cargo-xwin only fetches the x86_64 and aarch64 libs by default.
    build.xwin.xwin_arch = vec![cargo_xwin::Arch::X86];
    env::set_current_dir(root)?;
    // SAFETY: the xtask is single-threaded, and the host build tools are already built.
    unsafe { env::set_var("CFLAGS", C_FLAGS) };
    build.execute()?;
    Ok(())
}
