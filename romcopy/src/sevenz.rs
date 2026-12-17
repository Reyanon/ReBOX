// This file is part of ReBOX. GPL-3.0-or-later.
//
// 7z archives through sevenz-rust2: the entry list from the header (no data
// decoded), whether ReBOX on the Vita can unpack an archive with little memory,
// and the streaming decode of the entries a set needs.

use crate::zipdir::Entry;
use sevenz_rust2::{Archive, ArchiveEntry, ArchiveReader, EncoderMethod, EntryDecision, Password};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::File;
use std::io::{self, BufReader, Read};
use std::path::Path;

/// The largest LZMA / LZMA2 dictionary written, and the largest one a 7z copied
/// as it is may need (the Vita unpacks with a dictionary of this size at most).
pub const DICT_MAX: u32 = 16 << 20;

pub fn is_7z(path: &Path) -> bool {
    path.extension().is_some_and(|x| x.eq_ignore_ascii_case("7z"))
}

pub fn err(e: sevenz_rust2::Error) -> io::Error {
    match e {
        sevenz_rust2::Error::Io(e, _) | sevenz_rust2::Error::FileOpen(e, _) => e,
        e => io::Error::new(io::ErrorKind::InvalidData, e.to_string()),
    }
}

pub fn open(path: &Path) -> io::Result<Archive> {
    let mut f = BufReader::new(File::open(path)?);
    Archive::read(&mut f, &Password::empty()).map_err(err)
}

/// The entries of a 7z, from its header. Directories are left out; files with no
/// CRC (other than empty ones) cannot be matched and are left out too. The
/// compressed size of an entry is its size (a solid block has no per-file size).
pub fn read(path: &Path) -> io::Result<Vec<Entry>> {
    let a = open(path)?;
    Ok(entries(&a))
}

fn entries(a: &Archive) -> Vec<Entry> {
    a.files
        .iter()
        .filter(|f| !f.is_directory && !f.is_anti_item)
        .filter(|f| f.has_crc || f.size == 0)
        .map(|f| Entry {
            name: f.name.replace('\\', "/"),
            crc: if f.has_crc { f.crc as u32 } else { 0 },
            size: f.size,
            csize: f.size,
        })
        .collect()
}

/// The dictionary a coder needs: LZMA's from its five property bytes, LZMA2's from its one.
fn dict_size(id: &[u8], props: &[u8]) -> Option<u64> {
    if id == EncoderMethod::ID_LZMA {
        let p: [u8; 4] = props.get(1..5)?.try_into().ok()?;
        Some(u32::from_le_bytes(p) as u64)
    } else if id == EncoderMethod::ID_LZMA2 {
        let p = *props.first()? as u64;
        match p {
            40 => Some(u32::MAX as u64),
            0..=39 => Some((2 | (p & 1)) << (p / 2 + 11)),
            _ => None,
        }
    } else {
        None
    }
}

/// Every block is stored, LZMA or LZMA2 alone (no filter, no encryption) with a
/// dictionary of at most DICT_MAX: ReBOX unpacks such a 7z in small pieces.
pub fn vita_friendly(path: &Path) -> bool {
    let Ok(a) = open(path) else { return false };
    a.blocks.iter().all(|b| {
        let [c] = b.coders.as_slice() else { return false };
        let id = c.encoder_method_id();
        if id == EncoderMethod::ID_COPY {
            return true;
        }
        dict_size(id, c.properties())
            .is_some_and(|d| d.min(b.get_unpack_size()) <= DICT_MAX as u64)
    })
}

/// The entries wanted from one 7z, decoded in one pass over the archive.
pub struct Wanted {
    archive: Archive,
    path: std::path::PathBuf,
    /// File index -> the callers' ids that want its data.
    by_file: BTreeMap<usize, Vec<usize>>,
    /// Ids of empty files (nothing to decode).
    empty: Vec<usize>,
}

impl Wanted {
    /// `want`: (id, entry name) pairs. An entry name not in the archive is an error.
    pub fn new(path: &Path, want: &[(usize, &str)]) -> io::Result<Wanted> {
        let archive = open(path)?;
        let mut names: HashMap<String, usize> = HashMap::new();
        for (i, f) in archive.files.iter().enumerate() {
            if !f.is_directory && !f.is_anti_item {
                names.entry(f.name.replace('\\', "/")).or_insert(i);
            }
        }
        let mut by_file: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        let mut empty = Vec::new();
        for &(id, name) in want {
            let &i = names.get(name).ok_or_else(|| {
                io::Error::new(io::ErrorKind::NotFound, format!("{}: no entry {name}", path.display()))
            })?;
            if archive.files[i].has_stream && archive.files[i].size > 0 {
                by_file.entry(i).or_default().push(id);
            } else {
                empty.push(id);
            }
        }
        Ok(Wanted {
            archive,
            path: path.to_path_buf(),
            by_file,
            empty,
        })
    }

    /// The ids in the order `run` hands them out.
    pub fn order(&self) -> Vec<usize> {
        self.by_file
            .values()
            .flatten()
            .chain(self.empty.iter())
            .copied()
            .collect()
    }

    /// Decodes the archive once and hands every wanted entry's data to `sink`
    /// (in the order of `order`), skipping the blocks that hold none of them and
    /// stopping after the last one. Data wanted by more than one id is kept in
    /// memory to be handed out again.
    pub fn run(self, sink: &mut dyn FnMut(usize, &mut dyn Read) -> io::Result<()>) -> io::Result<()> {
        let Wanted {
            archive,
            path,
            by_file,
            empty,
        } = self;
        let blocks: HashSet<usize> = by_file
            .keys()
            .filter_map(|&i| archive.stream_map.file_block_index[i])
            .collect();
        let file_block = archive.stream_map.file_block_index.clone();
        let nfiles = archive.files.len();
        let f = BufReader::with_capacity(1 << 16, File::open(&path)?);
        let mut rd = ArchiveReader::from_archive(archive, f, Password::empty());
        // One decoding thread: the dictionary is the only large allocation.
        rd.set_thread_count(1);
        let base = rd.archive().files.as_ptr() as usize;
        let mut left = by_file.len();
        let mut sink_err: Option<io::Error> = None;
        let r = if left == 0 {
            Ok(())
        } else {
            rd.for_each_entries_with_decision(|e, r| {
                // The callback gets the archive's own entries: its index from its address.
                let off = (e as *const ArchiveEntry as usize).wrapping_sub(base);
                let i = off / std::mem::size_of::<ArchiveEntry>();
                if !off.is_multiple_of(std::mem::size_of::<ArchiveEntry>()) || i >= nfiles {
                    return Err(sevenz_rust2::Error::Other("unexpected entry".into()));
                }
                let Some(ids) = by_file.get(&i) else {
                    return Ok(match file_block[i] {
                        Some(b) if !blocks.contains(&b) => EntryDecision::SkipBlock,
                        _ => EntryDecision::Continue,
                    });
                };
                let res = if ids.len() == 1 {
                    sink(ids[0], r)
                } else {
                    let mut buf = Vec::with_capacity(e.size.min(1 << 26) as usize);
                    r.read_to_end(&mut buf)
                        .and_then(|_| ids.iter().try_for_each(|&id| sink(id, &mut buf.as_slice())))
                }
                // To the end: the CRC is checked there (Stop below checks nothing).
                .and_then(|_| io::copy(r, &mut io::sink()).map(|_| ()));
                if let Err(x) = res {
                    let m = x.to_string();
                    sink_err = Some(x);
                    return Err(sevenz_rust2::Error::Other(m.into()));
                }
                left -= 1;
                Ok(if left == 0 {
                    EntryDecision::Stop
                } else {
                    EntryDecision::Continue
                })
            })
        };
        if let Some(e) = sink_err {
            return Err(e);
        }
        r.map_err(|e| {
            let e = err(e);
            io::Error::new(e.kind(), format!("{}: {e}", path.display()))
        })?;
        if left != 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("{}: entries missing from the data", path.display()),
            ));
        }
        for id in empty {
            sink(id, &mut io::empty())?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sevenz_rust2::{ArchiveWriter, SourceReader};

    #[test]
    fn dictionary_sizes() {
        assert_eq!(dict_size(EncoderMethod::ID_LZMA2, &[0]), Some(4096));
        assert_eq!(dict_size(EncoderMethod::ID_LZMA2, &[24]), Some(16 << 20));
        assert_eq!(dict_size(EncoderMethod::ID_LZMA2, &[25]), Some(24 << 20));
        assert_eq!(dict_size(EncoderMethod::ID_LZMA, &[0x5d, 0, 0, 0, 4]), Some(64 << 20));
        assert_eq!(dict_size(EncoderMethod::ID_PPMD, &[6, 0, 0, 0, 1]), None);
    }

    #[test]
    fn read_entries() {
        let dir = std::env::temp_dir().join(format!("rbx_sevenz_read_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("t.7z");
        let a: Vec<u8> = (0..70_000u32).map(|i| (i * 7 % 251) as u8).collect();
        let b: Vec<u8> = (0..1234u32).map(|i| (i % 13) as u8).collect();
        let mut w = ArchiveWriter::create(&path).unwrap();
        w.push_archive_entry::<&[u8]>(ArchiveEntry::new_directory("sub"), None).unwrap();
        let mut empty = ArchiveEntry::new_file("empty.bin");
        empty.has_stream = false;
        w.push_archive_entries(
            vec![ArchiveEntry::new_file("a.bin"), ArchiveEntry::new_file("sub/b.bin"), empty],
            vec![SourceReader::new(&a[..]), SourceReader::new(&b[..]), SourceReader::new(&[][..])],
        )
        .unwrap();
        w.finish().unwrap();
        let mut v = read(&path).unwrap();
        v.sort_by(|x, y| x.name.cmp(&y.name));
        let got: Vec<(&str, u32, u64)> = v.iter().map(|e| (e.name.as_str(), e.crc, e.size)).collect();
        assert_eq!(
            got,
            vec![
                ("a.bin", crc32fast::hash(&a), a.len() as u64),
                ("empty.bin", 0, 0),
                ("sub/b.bin", crc32fast::hash(&b), b.len() as u64),
            ]
        );
        assert!(vita_friendly(&path));
        // The data of two entries, one wanted twice.
        let w = Wanted::new(&path, &[(0, "sub/b.bin"), (1, "a.bin"), (2, "sub/b.bin"), (3, "empty.bin")]).unwrap();
        assert_eq!(w.order(), vec![1, 0, 2, 3]);
        let mut seen = Vec::new();
        w.run(&mut |id, r| {
            let mut d = Vec::new();
            r.read_to_end(&mut d)?;
            seen.push((id, crc32fast::hash(&d), d.len()));
            Ok(())
        })
        .unwrap();
        assert_eq!(
            seen,
            vec![
                (1, crc32fast::hash(&a), a.len()),
                (0, crc32fast::hash(&b), b.len()),
                (2, crc32fast::hash(&b), b.len()),
                (3, 0, 0),
            ]
        );
        assert!(Wanted::new(&path, &[(0, "nope.bin")]).is_err());
        // Not a 7z.
        std::fs::write(dir.join("bad.7z"), b"7z\xbc\xaf\x27\x1c garbage").unwrap();
        assert!(read(&dir.join("bad.7z")).is_err());
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(dir.join("bad.7z"));
        let _ = std::fs::remove_dir(&dir);
    }
}
