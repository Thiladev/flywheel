//! The Windows side: `DllMain`, the log file and the panic hook.

use std::{
    backtrace::Backtrace,
    ffi::c_void,
    fs::File,
    panic::{self, AssertUnwindSafe},
    ptr,
    sync::Mutex,
};

use crate::version::GameVersion;

const DLL_PROCESS_ATTACH: u32 = 1;
/// Where the game's exe is loaded. Anything else is not the game.
const EXE_BASE: usize = 0x40_0000;
const LOG_FILE: &str = "FlywheelSA.log";

#[link(name = "kernel32")]
unsafe extern "system" {
    fn GetModuleHandleW(module_name: *const u16) -> *mut c_void;
}

#[unsafe(no_mangle)]
pub extern "system" fn DllMain(_module: *mut c_void, reason: u32, _reserved: *mut c_void) -> i32 {
    if reason == DLL_PROCESS_ATTACH {
        // A bug in here must never take the game down with it.
        let _ = panic::catch_unwind(AssertUnwindSafe(attach));
    }
    1
}

fn attach() {
    let Some(version) = detect_version() else {
        return;
    };
    let Some(log) = open_log() else {
        return;
    };
    init_logging(log);
    tracing::info!("loaded, game version {version}");

    match crate::hooks::install() {
        Ok(()) => tracing::info!("hooks installed"),
        Err(e) => tracing::error!("installing hooks failed: {e}"),
    }
    match crate::pedals::install() {
        Ok(()) => tracing::info!("pedal hooks installed"),
        Err(e) => tracing::error!("installing pedal hooks failed: {e}"),
    }
    match crate::audio::install() {
        Ok(()) => tracing::info!("audio hooks installed"),
        Err(e) => tracing::error!("installing audio hooks failed: {e}"),
    }
    match crate::chassis_hook::install() {
        Ok(()) => tracing::info!("chassis hooks installed"),
        Err(e) => tracing::error!("installing chassis hooks failed: {e}"),
    }
}

/// Identify the game from its exe, or `None` if this isn't a supported 1.0 US exe.
fn detect_version() -> Option<GameVersion> {
    // SAFETY: a null name asks for the module of the running exe.
    let exe_base = unsafe { GetModuleHandleW(ptr::null()) } as usize;
    if exe_base != EXE_BASE {
        return None;
    }
    // SAFETY: the exe is mapped at the base the 1.0 exe has, so its first code page is
    // readable. Other exes at that base are not expected to be shorter than one page.
    let word = unsafe { ptr::read_volatile(GameVersion::CODE_START as *const u32) };
    GameVersion::detect(word)
}

/// Create `FlywheelSA.log` next to the game's exe, or `None` if that isn't possible.
fn open_log() -> Option<File> {
    let path = std::env::current_exe().ok()?.with_file_name(LOG_FILE);
    File::create(path).ok()
}

fn init_logging(log: File) {
    let subscriber = tracing_subscriber::fmt()
        .with_writer(Mutex::new(log))
        .with_ansi(false)
        .finish();
    let _ = tracing::subscriber::set_global_default(subscriber);

    panic::set_hook(Box::new(|info| {
        let backtrace = Backtrace::force_capture();
        tracing::error!("panic: {info}\n{backtrace}");
    }));
}
