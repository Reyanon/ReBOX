// This file is part of ReBOX. GPL-3.0-or-later.
//
// Writing set zips into the target: a plain copy of a source zip, or a new zip
// whose entries are copied raw (still compressed) from any source zips. Each zip
// is written under a temporary name and renamed when complete.

use crate::engine::Progress;
use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use zip::ZipArchive;

/// One entry of a zip to build: its name in the new zip and where it comes from.
pub struct Part {
    pub name: String,
    pub zip: PathBuf,
    pub entry: String,
    pub csize: u64,
}

fn tmp_path(dest: &Path) -> PathBuf {
    let mut s = dest.as_os_str().to_owned();
    s.push(".tmp");
    PathBuf::from(s)
}

fn finish(tmp: &Path, dest: &Path) -> io::Result<u64> {
    let len = fs::metadata(tmp)?.len();
    fs::rename(tmp, dest)?;
    Ok(len)
}

/// Copies `src` to `dest` as it is. Returns the bytes written.
pub fn copy_zip(src: &Path, dest: &Path, pb: &dyn Progress) -> io::Result<u64> {
    let tmp = tmp_path(dest);
    let r = (|| {
        let mut i = File::open(src)?;
        let mut o = BufWriter::with_capacity(1 << 20, File::create(&tmp)?);
        let mut buf = vec![0u8; 1 << 20];
        loop {
            let n = i.read(&mut buf)?;
            if n == 0 {
                break;
            }
            o.write_all(&buf[..n])?;
            pb.inc(n as u64);
            if pb.cancelled() {
                return Err(stopped());
            }
        }
        o.into_inner().map_err(|e| e.into_error())?.sync_all()?;
        finish(&tmp, dest)
    })();
    if r.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    r
}

fn stopped() -> io::Error {
    io::Error::new(io::ErrorKind::Interrupted, "stopped")
}

fn zerr(e: zip::result::ZipError) -> io::Error {
    io::Error::other(e.to_string())
}

/// Builds `dest` from `parts`, copying the compressed data as it is.
pub fn build_zip(parts: &[Part], dest: &Path, pb: &dyn Progress) -> io::Result<u64> {
    let tmp = tmp_path(dest);
    let r = (|| {
        let mut w = zip::ZipWriter::new(BufWriter::with_capacity(1 << 20, File::create(&tmp)?));
        let mut open: HashMap<&Path, ZipArchive<BufReader<File>>> = HashMap::new();
        for p in parts {
            if pb.cancelled() {
                return Err(stopped());
            }
            if !open.contains_key(p.zip.as_path()) {
                let f = BufReader::new(File::open(&p.zip)?);
                let a = ZipArchive::new(f)
                    .map_err(|e| io::Error::other(format!("{}: {e}", p.zip.display())))?;
                open.insert(p.zip.as_path(), a);
            }
            let a = open.get_mut(p.zip.as_path()).unwrap();
            let idx = a.index_for_name(&p.entry).ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::NotFound,
                    format!("{}: no entry {}", p.zip.display(), p.entry),
                )
            })?;
            let f = a.by_index_raw(idx).map_err(zerr)?;
            w.raw_copy_file_rename(f, &p.name).map_err(zerr)?;
            pb.inc(p.csize);
        }
        // Close the sources before the rename: one of them may be the old dest.
        drop(open);
        let bw = w.finish().map_err(zerr)?;
        bw.into_inner().map_err(|e| e.into_error())?.sync_all()?;
        finish(&tmp, dest)
    })();
    if r.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    r
}

/// Unpacks every entry of `path` and checks that each wanted (CRC, size) is
/// there with data that really has that CRC. Returns the keys not found.
pub fn verify(path: &Path, want: &[(u32, u64)]) -> io::Result<Vec<(u32, u64)>> {
    let mut a = ZipArchive::new(BufReader::new(File::open(path)?)).map_err(zerr)?;
    let mut good = std::collections::HashSet::new();
    let mut buf = vec![0u8; 1 << 16];
    for i in 0..a.len() {
        let Ok(mut f) = a.by_index(i) else { continue };
        let mut h = crc32fast::Hasher::new();
        let mut n = 0u64;
        let mut ok = true;
        loop {
            match f.read(&mut buf) {
                Ok(0) => break,
                Ok(k) => {
                    h.update(&buf[..k]);
                    n += k as u64;
                }
                Err(_) => {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            good.insert((h.finalize(), n));
        }
    }
    Ok(want.iter().copied().filter(|k| !good.contains(k)).collect())
}
