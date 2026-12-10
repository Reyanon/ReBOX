// This file is part of ReBOX. GPL-3.0-or-later.
//
// Self-update: downloads this platform's archive of a newer rebox-romcopy
// release, puts the new program in place of the running one and starts it.
// On Windows the running exe cannot be overwritten, so it is renamed to .old
// first and the .old file is deleted at the next start.
//
// Test hook: RBX_ROMCOPY_UPDATE_TEST=<a local .zip, .tar.gz or program file>
// makes the window offer an update to "romcopy-v99.0.0" that installs that
// file through the same path, without going online.

use crate::engine::Progress;
use crate::romlist::Newer;
use std::fs;
use std::io::{Cursor, Read};
use std::path::{Path, PathBuf};
use std::time::Duration;

pub const TEST_ENV: &str = "RBX_ROMCOPY_UPDATE_TEST";
/// With the test hook, also confirm the update without a click.
pub const TEST_GO_ENV: &str = "RBX_ROMCOPY_UPDATE_TEST_GO";

#[cfg(windows)]
const BIN: &str = "rebox-romcopy.exe";
#[cfg(not(windows))]
const BIN: &str = "rebox-romcopy";

/// This platform's package name and archive type, as the release workflow
/// names them (rebox-romcopy-vX.Y.Z-<pkg>.<ext>).
fn package() -> Option<(&'static str, &'static str)> {
    if cfg!(all(windows, target_arch = "x86_64")) {
        Some(("windows-x64", "zip"))
    } else if cfg!(all(target_os = "macos", target_arch = "aarch64")) {
        Some(("macos-arm64", "tar.gz"))
    } else if cfg!(all(target_os = "macos", target_arch = "x86_64")) {
        Some(("macos-x64", "tar.gz"))
    } else if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        Some(("linux-x64", "tar.gz"))
    } else {
        None
    }
}

/// The local file of the test hook.
fn test_file() -> Option<PathBuf> {
    std::env::var_os(TEST_ENV)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

/// A pretend newer release carrying the test hook's file.
pub fn test_newer() -> Option<Newer> {
    let f = test_file()?;
    let name = f.file_name()?.to_string_lossy().to_string();
    Some(Newer {
        tag: "romcopy-v99.0.0".into(),
        url: "https://github.com/Reyanon/ReBOX/releases".into(),
        assets: vec![(name, f.display().to_string())],
    })
}

/// The release file for this platform: (name, URL). With the test hook, the
/// local file is always taken.
pub fn pick_asset(n: &Newer) -> Option<(String, String)> {
    if test_file().is_some() {
        return n.assets.first().cloned();
    }
    let (pkg, ext) = package()?;
    let ver = n.tag.trim_start_matches("romcopy-");
    let exact = format!("rebox-romcopy-{ver}-{pkg}.{ext}");
    let tail = format!("-{pkg}.{ext}");
    n.assets
        .iter()
        .find(|(a, _)| *a == exact)
        .or_else(|| {
            n.assets
                .iter()
                .find(|(a, _)| a.starts_with("rebox-romcopy") && a.ends_with(&tail))
        })
        .cloned()
}

fn download(url: &str, p: &dyn Progress) -> Result<Vec<u8>, String> {
    let ag = ureq::AgentBuilder::new()
        .timeout_connect(Duration::from_secs(10))
        .timeout_read(Duration::from_secs(60))
        .user_agent(concat!("rebox-romcopy/", env!("CARGO_PKG_VERSION")))
        .build();
    let r = ag.get(url).call().map_err(|e| e.to_string())?;
    let total: u64 = r
        .header("Content-Length")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    p.begin("downloading", total, true);
    let mut rd = r.into_reader().take(256 << 20);
    let mut out = Vec::new();
    let mut buf = vec![0u8; 64 << 10];
    loop {
        if p.cancelled() {
            return Err("stopped".into());
        }
        let n = rd.read(&mut buf).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        out.extend_from_slice(&buf[..n]);
        p.inc(n as u64);
    }
    p.end();
    Ok(out)
}

/// The program inside a downloaded file (a zip, a tar.gz or the program itself).
fn extract(name: &str, data: Vec<u8>) -> Result<Vec<u8>, String> {
    let lower = name.to_lowercase();
    if lower.ends_with(".zip") {
        let mut z = zip::ZipArchive::new(Cursor::new(data)).map_err(|e| format!("{name}: {e}"))?;
        let names: Vec<String> = z.file_names().map(str::to_string).collect();
        let base = |n: &str| n.rsplit(['/', '\\']).next().unwrap_or(n).to_string();
        let pick = names
            .iter()
            .find(|n| base(n).eq_ignore_ascii_case(BIN))
            .or_else(|| {
                // A single program under another name.
                let exes: Vec<&String> = names
                    .iter()
                    .filter(|n| cfg!(windows) && n.to_lowercase().ends_with(".exe"))
                    .collect();
                (exes.len() == 1).then(|| exes[0])
            })
            .ok_or_else(|| format!("{name} has no {BIN}"))?
            .clone();
        let mut f = z.by_name(&pick).map_err(|e| format!("{name}: {e}"))?;
        let mut v = Vec::new();
        f.read_to_end(&mut v).map_err(|e| format!("{name}: {e}"))?;
        Ok(v)
    } else if lower.ends_with(".tar.gz") || lower.ends_with(".tgz") {
        // The system's tar (macOS, Linux and Windows 10 and later have one).
        let dir = crate::romlist::cache_dir().join("update");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let arc = dir.join("package.tar.gz");
        fs::write(&arc, &data).map_err(|e| format!("{}: {e}", arc.display()))?;
        let st = std::process::Command::new("tar")
            .arg("-xzf")
            .arg(&arc)
            .arg("-C")
            .arg(&dir)
            .status()
            .map_err(|e| format!("tar: {e}"))?;
        if !st.success() {
            return Err(format!("tar could not unpack {name}"));
        }
        let exe = dir.join(BIN);
        let v = fs::read(&exe).map_err(|_| format!("{name} has no {BIN}"));
        let _ = fs::remove_dir_all(&dir);
        v
    } else {
        Ok(data)
    }
}

/// A rough check that the bytes are a program for this system.
fn looks_like_program(v: &[u8]) -> bool {
    if v.len() < 64 << 10 {
        return false;
    }
    if cfg!(windows) {
        v.starts_with(b"MZ")
    } else if cfg!(target_os = "macos") {
        v.starts_with(&[0xcf, 0xfa, 0xed, 0xfe]) || v.starts_with(&[0xca, 0xfe, 0xba, 0xbe])
    } else {
        v.starts_with(b"\x7fELF")
    }
}

/// The name the running program is moved to on Windows.
fn old_path(exe: &Path) -> PathBuf {
    let mut n = exe.file_name().unwrap_or_default().to_os_string();
    n.push(".old");
    exe.with_file_name(n)
}

/// Puts `bytes` in place of the running program; returns its path.
fn replace(bytes: &[u8]) -> Result<PathBuf, String> {
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut n = exe.file_name().unwrap_or_default().to_os_string();
    n.push(".new");
    let new = exe.with_file_name(n);
    fs::write(&new, bytes).map_err(|e| format!("{}: {e}", new.display()))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&new, fs::Permissions::from_mode(0o755));
    }
    if cfg!(windows) {
        // A running exe can be renamed but not overwritten.
        let old = old_path(&exe);
        let _ = fs::remove_file(&old);
        if let Err(e) = fs::rename(&exe, &old) {
            let _ = fs::remove_file(&new);
            return Err(format!("{}: {e}", exe.display()));
        }
        if let Err(e) = fs::rename(&new, &exe) {
            let _ = fs::rename(&old, &exe);
            let _ = fs::remove_file(&new);
            return Err(format!("{}: {e}", exe.display()));
        }
    } else if let Err(e) = fs::rename(&new, &exe) {
        let _ = fs::remove_file(&new);
        return Err(format!("{}: {e}", exe.display()));
    }
    Ok(exe)
}

/// Downloads (or, with the test hook, reads) the release file and installs it.
/// Returns the path of the new program.
pub fn install(n: &Newer, p: &dyn Progress) -> Result<PathBuf, String> {
    let (name, url) = pick_asset(n).ok_or("this release has no file for this system")?;
    let data = match test_file() {
        Some(f) => fs::read(&f).map_err(|e| format!("{}: {e}", f.display()))?,
        None => download(&url, p)?,
    };
    let bin = extract(&name, data)?;
    if !looks_like_program(&bin) {
        return Err(format!("{name} does not hold a program for this system"));
    }
    replace(&bin)
}

/// Starts the new program (the window, no arguments), without the test hook.
pub fn restart(exe: &Path) -> Result<(), String> {
    std::process::Command::new(exe)
        .env_remove(TEST_ENV)
        .env_remove(TEST_GO_ENV)
        .spawn()
        .map(|_| ())
        .map_err(|e| format!("{}: {e}", exe.display()))
}

/// Deletes the .old program left by an update (it may stay locked for a
/// moment while the old process exits, so this retries in the background).
pub fn cleanup_old() {
    let Ok(exe) = std::env::current_exe() else {
        return;
    };
    let old = old_path(&exe);
    if !old.exists() {
        return;
    }
    std::thread::spawn(move || {
        for _ in 0..40 {
            if fs::remove_file(&old).is_ok() || !old.exists() {
                return;
            }
            std::thread::sleep(Duration::from_millis(250));
        }
    });
}

/// Opens a file or folder with the system's default program, without waiting.
pub fn open_path(p: &Path) {
    #[cfg(windows)]
    let cmd = "explorer";
    #[cfg(target_os = "macos")]
    let cmd = "open";
    #[cfg(all(unix, not(target_os = "macos")))]
    let cmd = "xdg-open";
    // Explorer wants backslashes.
    #[cfg(windows)]
    let p = &PathBuf::from(p.to_string_lossy().replace('/', "\\"));
    let _ = std::process::Command::new(cmd).arg(p).spawn();
}
