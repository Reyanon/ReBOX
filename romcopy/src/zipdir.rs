// This file is part of ReBOX. GPL-3.0-or-later.
//
// A small reader for a zip's central directory: names, CRCs and sizes of every
// entry, read with one seek and one read (the zip crate's per-entry access reads
// each local header too, which is slow over 40,000 zips).

use std::fs::File;
use std::io::{self, Read, Seek, SeekFrom};
use std::path::Path;

pub struct Entry {
    pub name: String,
    pub crc: u32,
    pub size: u64,
    /// Compressed size.
    pub csize: u64,
}

fn u16le(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn u32le(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn u64le(b: &[u8], o: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[o..o + 8]);
    u64::from_le_bytes(a)
}

fn bad(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.to_string())
}

/// The entries of a zip (its central directory) or of a 7z (its header).
pub fn read_any(path: &Path) -> io::Result<Vec<Entry>> {
    if crate::sevenz::is_7z(path) {
        crate::sevenz::read(path)
    } else {
        read(path)
    }
}

/// Reads the central directory of a zip. Directory entries are left out.
pub fn read(path: &Path) -> io::Result<Vec<Entry>> {
    let mut f = File::open(path)?;
    let len = f.metadata()?.len();
    if len < 22 {
        return Err(bad("too small for a zip"));
    }
    // End of central directory: 22 bytes plus a comment of up to 65535 bytes.
    let tail_len = len.min(22 + 65535 + 20);
    let tail_start = len - tail_len;
    f.seek(SeekFrom::Start(tail_start))?;
    let mut tail = vec![0u8; tail_len as usize];
    f.read_exact(&mut tail)?;
    let mut eocd = None;
    let mut i = tail.len() - 22;
    loop {
        if u32le(&tail, i) == 0x0605_4b50 {
            eocd = Some(i);
            break;
        }
        if i == 0 {
            break;
        }
        i -= 1;
    }
    let e = eocd.ok_or_else(|| bad("no end of central directory"))?;
    let mut count = u16le(&tail, e + 10) as u64;
    let mut cd_size = u32le(&tail, e + 12) as u64;
    let mut cd_off = u32le(&tail, e + 16) as u64;
    if count == 0xffff || cd_size == 0xffff_ffff || cd_off == 0xffff_ffff {
        // Zip64: the locator sits just before the end record.
        if e < 20 || u32le(&tail, e - 20) != 0x0706_4b50 {
            return Err(bad("zip64 locator missing"));
        }
        let z64_off = u64le(&tail, e - 20 + 8);
        f.seek(SeekFrom::Start(z64_off))?;
        let mut z = [0u8; 56];
        f.read_exact(&mut z)?;
        if u32le(&z, 0) != 0x0606_4b50 {
            return Err(bad("bad zip64 end record"));
        }
        count = u64le(&z, 32);
        cd_size = u64le(&z, 40);
        cd_off = u64le(&z, 48);
    }
    if cd_off.checked_add(cd_size).is_none_or(|end| end > len) || cd_size > (1 << 30) {
        return Err(bad("central directory out of range"));
    }
    let mut cd = vec![0u8; cd_size as usize];
    f.seek(SeekFrom::Start(cd_off))?;
    f.read_exact(&mut cd)?;
    let mut out = Vec::with_capacity(count.min(100_000) as usize);
    let mut p = 0usize;
    while p + 46 <= cd.len() {
        if u32le(&cd, p) != 0x0201_4b50 {
            return Err(bad("bad central directory entry"));
        }
        let flags = u16le(&cd, p + 8);
        let crc = u32le(&cd, p + 16);
        let mut size = u32le(&cd, p + 24) as u64;
        let mut csize = u32le(&cd, p + 20) as u64;
        let nlen = u16le(&cd, p + 28) as usize;
        let xlen = u16le(&cd, p + 30) as usize;
        let clen = u16le(&cd, p + 32) as usize;
        let end = p + 46 + nlen + xlen + clen;
        if end > cd.len() {
            return Err(bad("truncated central directory"));
        }
        let name_bytes = &cd[p + 46..p + 46 + nlen];
        if size == 0xffff_ffff || csize == 0xffff_ffff {
            // Zip64 extra field: the sizes that overflowed, uncompressed first.
            let x = &cd[p + 46 + nlen..p + 46 + nlen + xlen];
            let mut q = 0;
            while q + 4 <= x.len() {
                let id = u16le(x, q);
                let dl = u16le(x, q + 2) as usize;
                if id == 1 {
                    let mut o = q + 4;
                    if size == 0xffff_ffff && o + 8 <= x.len() {
                        size = u64le(x, o);
                        o += 8;
                    }
                    if csize == 0xffff_ffff && o + 8 <= x.len() {
                        csize = u64le(x, o);
                    }
                    break;
                }
                q += 4 + dl;
            }
        }
        let name = if flags & 0x800 != 0 {
            String::from_utf8_lossy(name_bytes).into_owned()
        } else {
            // Old zips use CP437; the ROM names are ASCII in practice.
            name_bytes
                .iter()
                .map(|&c| if c < 0x80 { c as char } else { '?' })
                .collect()
        };
        if !name.ends_with('/') {
            out.push(Entry {
                name,
                crc,
                size,
                csize,
            });
        }
        p = end;
    }
    Ok(out)
}
