// This file is part of ReBOX. GPL-3.0-or-later.
//
// rebox-romcopy: copies the ROM sets ReBOX runs from a MAME ROM collection
// (non-merged, split or merged) into the ReBOX roms folder, clrmamepro style.
// No arguments: the window. Any argument: the command line.

// A window app on Windows (no console window on a double-click); with arguments
// it attaches to the console it was started from.
#![cfg_attr(windows, windows_subsystem = "windows")]

mod art;
mod cli;
mod collection;
mod config;
mod engine;
mod fix;
mod gui;
mod meta;
mod romlist;
mod sevenz;
mod update;
mod zipdir;

#[cfg(windows)]
fn attach_console() {
    use std::ffi::c_void;
    extern "system" {
        fn AttachConsole(pid: u32) -> i32;
        fn GetStdHandle(n: u32) -> *mut c_void;
    }
    const STD_OUTPUT_HANDLE: u32 = -11i32 as u32;
    const ATTACH_PARENT_PROCESS: u32 = u32::MAX;
    // SAFETY: plain Win32 calls without pointers passed in.
    unsafe {
        let h = GetStdHandle(STD_OUTPUT_HANDLE);
        // Output redirected to a file or pipe already has a handle: keep it.
        if h.is_null() || h as isize == -1 {
            AttachConsole(ATTACH_PARENT_PROCESS);
        }
    }
}

fn main() {
    // The program an update replaced.
    update::cleanup_old();
    if std::env::args_os().len() > 1 {
        #[cfg(windows)]
        attach_console();
        let code = match cli::run() {
            Ok(()) => 0,
            Err(e) => {
                eprintln!("error: {e}");
                1
            }
        };
        std::process::exit(code);
    }
    if let Err(e) = gui::run() {
        let m = format!(
            "The window cannot open: {e}\nThe command line still works: rebox-romcopy --help"
        );
        eprintln!("{m}");
        #[cfg(windows)]
        {
            rfd::MessageDialog::new()
                .set_title("rebox-romcopy")
                .set_description(&m)
                .set_level(rfd::MessageLevel::Error)
                .show();
        }
        std::process::exit(1);
    }
}
