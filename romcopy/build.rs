// This file is part of ReBOX. GPL-3.0-or-later.
//
// Windows: puts assets/icon.ico (the round ReBOX bubble) and the version into the exe.
fn main() {
    println!("cargo:rerun-if-changed=assets/icon.ico");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        #[cfg(windows)]
        {
            let mut r = winresource::WindowsResource::new();
            r.set_icon("assets/icon.ico");
            r.set("FileDescription", "ReBOX romcopy");
            r.set("ProductName", "ReBOX romcopy");
            if let Err(e) = r.compile() {
                println!("cargo:warning=no exe icon: {e}");
            }
        }
    }
}
