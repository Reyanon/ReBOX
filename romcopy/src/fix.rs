// This file is part of ReBOX. GPL-3.0-or-later.
//
// Writing sets into the target: a plain copy of a source archive, a new zip
// whose entries are copied raw (still compressed) from source zips and unpacked
// from source 7z archives, or a new solid 7z (LZMA2). Each file is written under
// a temporary name and renamed when complete.

use crate::engine::Progress;
use crate::sevenz;
use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use zip::ZipArchive;

/// One entry of a set to build: its name in the new archive and where it comes from.
pub struct Part {
    pub name: String,
    /// The source archive (a zip or a 7z).
    pub zip: PathBuf,
    pub entry: String,
    /// The compressed size in a zip, the size in a 7z (the progress counts these).
    pub csize: u64,
    pub crc: u32,
    pub size: u64,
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

/// Copies `r` to `w`, checking that the data has the part's CRC and size.
fn pump(r: &mut dyn Read, w: &mut dyn Write, p: &Part, pb: &dyn Progress) -> io::Result<()> {
    let mut buf = vec![0u8; 1 << 16];
    let mut h = crc32fast::Hasher::new();
    let mut n = 0u64;
    loop {
        if pb.cancelled() {
            return Err(stopped());
        }
        let k = r.read(&mut buf)?;
        if k == 0 {
            break;
        }
        h.update(&buf[..k]);
        n += k as u64;
        w.write_all(&buf[..k])?;
    }
    if (h.finalize(), n) != (p.crc, p.size) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("{}: {} does not have the expected data", p.zip.display(), p.entry),
        ));
    }
    Ok(())
}

/// The unpacked data of some parts: those in zips in their order, then those of
/// each 7z (one pass over each archive) in the archive's order.
struct Feed<'a> {
    parts: &'a [Part],
    zips: Vec<usize>,
    sevens: Vec<sevenz::Wanted>,
}

impl<'a> Feed<'a> {
    fn new(parts: &'a [Part], which: impl Iterator<Item = usize>) -> io::Result<Feed<'a>> {
        let mut zips = Vec::new();
        let mut groups: Vec<(&Path, Vec<(usize, &str)>)> = Vec::new();
        for i in which {
            let p = &parts[i];
            if !sevenz::is_7z(&p.zip) {
                zips.push(i);
            } else if let Some(g) = groups.iter_mut().find(|g| g.0 == p.zip.as_path()) {
                g.1.push((i, p.entry.as_str()));
            } else {
                groups.push((p.zip.as_path(), vec![(i, p.entry.as_str())]));
            }
        }
        let sevens = groups
            .iter()
            .map(|(z, w)| sevenz::Wanted::new(z, w))
            .collect::<io::Result<Vec<_>>>()?;
        Ok(Feed { parts, zips, sevens })
    }

    /// The parts in the order `run` hands them out.
    fn order(&self) -> Vec<usize> {
        let mut v = self.zips.clone();
        for w in &self.sevens {
            v.extend(w.order());
        }
        v
    }

    fn run(self, sink: &mut dyn FnMut(usize, &mut dyn Read) -> io::Result<()>) -> io::Result<()> {
        let mut open: HashMap<&Path, ZipArchive<BufReader<File>>> = HashMap::new();
        for &i in &self.zips {
            let p = &self.parts[i];
            if !open.contains_key(p.zip.as_path()) {
                open.insert(p.zip.as_path(), open_zip(&p.zip)?);
            }
            let a = open.get_mut(p.zip.as_path()).unwrap();
            let idx = entry_index(a, p)?;
            let mut f = a.by_index(idx).map_err(zerr)?;
            sink(i, &mut f)?;
        }
        drop(open);
        for w in self.sevens {
            w.run(sink)?;
        }
        Ok(())
    }
}

fn open_zip(path: &Path) -> io::Result<ZipArchive<BufReader<File>>> {
    ZipArchive::new(BufReader::new(File::open(path)?))
        .map_err(|e| io::Error::other(format!("{}: {e}", path.display())))
}

fn entry_index(a: &ZipArchive<BufReader<File>>, p: &Part) -> io::Result<usize> {
    a.index_for_name(&p.entry).ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::NotFound,
            format!("{}: no entry {}", p.zip.display(), p.entry),
        )
    })
}

/// Builds the zip `dest` from `parts`: entries of source zips are copied as they
/// are (still compressed), entries of source 7z archives are unpacked and deflated.
pub fn build_zip(parts: &[Part], dest: &Path, pb: &dyn Progress) -> io::Result<u64> {
    let tmp = tmp_path(dest);
    let r = (|| {
        let mut w = zip::ZipWriter::new(BufWriter::with_capacity(1 << 20, File::create(&tmp)?));
        let mut open: HashMap<&Path, ZipArchive<BufReader<File>>> = HashMap::new();
        for p in parts.iter().filter(|p| !sevenz::is_7z(&p.zip)) {
            if pb.cancelled() {
                return Err(stopped());
            }
            if !open.contains_key(p.zip.as_path()) {
                open.insert(p.zip.as_path(), open_zip(&p.zip)?);
            }
            let a = open.get_mut(p.zip.as_path()).unwrap();
            let idx = entry_index(a, p)?;
            let f = a.by_index_raw(idx).map_err(zerr)?;
            w.raw_copy_file_rename(f, &p.name).map_err(zerr)?;
            pb.inc(p.csize);
        }
        // Close the sources before the rename: one of them may be the old dest.
        drop(open);
        let seven = (0..parts.len()).filter(|&i| sevenz::is_7z(&parts[i].zip));
        let feed = Feed::new(parts, seven)?;
        let opts = zip::write::SimpleFileOptions::default()
            .compression_method(zip::CompressionMethod::Deflated);
        feed.run(&mut |i, r| {
            let p = &parts[i];
            w.start_file(p.name.as_str(), opts).map_err(zerr)?;
            pump(r, &mut w, p, pb)?;
            pb.inc(p.csize);
            Ok(())
        })?;
        let bw = w.finish().map_err(zerr)?;
        bw.into_inner().map_err(|e| e.into_error())?.sync_all()?;
        finish(&tmp, dest)
    })();
    if r.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    r
}

/// What the unpacking thread sends to the 7z writer.
enum Msg {
    /// The data of this part follows.
    Start(usize),
    Data(Vec<u8>),
    End,
    Fail(io::Error),
}

/// One entry's data for the 7z writer, received from the unpacking thread.
struct ChanReader {
    rx: std::rc::Rc<std::sync::mpsc::Receiver<Msg>>,
    part: usize,
    started: bool,
    done: bool,
    cur: Vec<u8>,
    pos: usize,
}

impl Read for ChanReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        loop {
            if self.done || buf.is_empty() {
                return Ok(0);
            }
            if self.pos < self.cur.len() {
                let n = buf.len().min(self.cur.len() - self.pos);
                buf[..n].copy_from_slice(&self.cur[self.pos..self.pos + n]);
                self.pos += n;
                return Ok(n);
            }
            let m = self.rx.recv().map_err(|_| io::Error::other("the unpacking stopped"))?;
            match m {
                Msg::Start(i) if !self.started && i == self.part => self.started = true,
                Msg::Data(v) if self.started => {
                    self.cur = v;
                    self.pos = 0;
                }
                Msg::End if self.started => self.done = true,
                Msg::Fail(e) => return Err(e),
                _ => return Err(io::Error::other("parts out of order")),
            }
        }
    }
}

/// Builds the 7z `dest` from `parts`: one solid LZMA2 block with a dictionary of
/// at most sevenz::DICT_MAX. The parts are unpacked on a second thread and
/// streamed to the encoder.
pub fn build_7z(parts: &[Part], dest: &Path, pb: &dyn Progress) -> io::Result<u64> {
    use sevenz_rust2::encoder_options::Lzma2Options;
    use sevenz_rust2::{ArchiveEntry, ArchiveWriter, SourceReader};
    let tmp = tmp_path(dest);
    let r = (|| {
        let feed = Feed::new(parts, 0..parts.len())?;
        let order = feed.order();
        let (tx, rx) = std::sync::mpsc::sync_channel::<Msg>(16);
        let rx = std::rc::Rc::new(rx);
        let entries: Vec<ArchiveEntry> = order
            .iter()
            .map(|&i| {
                let mut e = ArchiveEntry::new_file(&parts[i].name);
                e.has_stream = parts[i].size > 0;
                e
            })
            .collect();
        let readers: Vec<SourceReader<ChanReader>> = order
            .iter()
            .map(|&i| {
                SourceReader::new(ChanReader {
                    rx: rx.clone(),
                    part: i,
                    started: false,
                    done: false,
                    cur: Vec::new(),
                    pos: 0,
                })
            })
            .collect();
        let mut opt = Lzma2Options::from_level(7);
        opt.set_dictionary_size(sevenz::DICT_MAX);
        std::thread::scope(|s| {
            let producer = s.spawn(move || {
                let r = feed.run(&mut |i, r| {
                    let p = &parts[i];
                    let send = |m| tx.send(m).map_err(|_| io::Error::other("the 7z writer stopped"));
                    send(Msg::Start(i))?;
                    let mut sent = ChanWriter { send: &send, buf: Vec::new() };
                    pump(r, &mut sent, p, pb)?;
                    sent.flush()?;
                    send(Msg::End)?;
                    pb.inc(p.csize);
                    Ok(())
                });
                if let Err(e) = r {
                    let _ = tx.send(Msg::Fail(e));
                }
            });
            let out = (|| {
                let mut w = ArchiveWriter::new(BufWriter::with_capacity(1 << 20, File::create(&tmp)?))
                    .map_err(sevenz::err)?;
                w.set_content_methods(vec![opt.into()]);
                w.push_archive_entries(entries, readers).map_err(sevenz::err)?;
                let bw = w.finish()?;
                bw.into_inner().map_err(|e| e.into_error())?.sync_all()
            })();
            // The receiver closes with the readers: a waiting sender gives up.
            drop(rx);
            let _ = producer.join();
            out
        })?;
        if pb.cancelled() {
            return Err(stopped());
        }
        finish(&tmp, dest)
    })();
    if r.is_err() {
        let _ = fs::remove_file(&tmp);
        if pb.cancelled() {
            return Err(stopped());
        }
    }
    r
}

/// Collects written bytes into chunks for the 7z writer's thread.
struct ChanWriter<'a, F: Fn(Msg) -> io::Result<()>> {
    send: &'a F,
    buf: Vec<u8>,
}

impl<F: Fn(Msg) -> io::Result<()>> Write for ChanWriter<'_, F> {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.buf.extend_from_slice(b);
        if self.buf.len() >= 1 << 18 {
            self.flush()?;
        }
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        if !self.buf.is_empty() {
            (self.send)(Msg::Data(std::mem::take(&mut self.buf)))?;
        }
        Ok(())
    }
}

/// Unpacks every entry of the zip or 7z `path` and checks that each wanted
/// (CRC, size) is there with data that really has that CRC. Returns the keys not found.
pub fn verify(path: &Path, want: &[(u32, u64)]) -> io::Result<Vec<(u32, u64)>> {
    let mut good = std::collections::HashSet::new();
    let mut buf = vec![0u8; 1 << 16];
    let mut check = |f: &mut dyn Read| {
        let mut h = crc32fast::Hasher::new();
        let mut n = 0u64;
        loop {
            match f.read(&mut buf) {
                Ok(0) => break,
                Ok(k) => {
                    h.update(&buf[..k]);
                    n += k as u64;
                }
                Err(_) => return,
            }
        }
        good.insert((h.finalize(), n));
    };
    if sevenz::is_7z(path) {
        let mut a = sevenz_rust2::ArchiveReader::open(path, sevenz_rust2::Password::empty())
            .map_err(sevenz::err)?;
        a.set_thread_count(1);
        // A damaged block ends the walk; its entries stay unchecked.
        let _ = a.for_each_entries(|e, r| {
            if !e.is_directory {
                check(r);
            }
            Ok(true)
        });
    } else {
        let mut a = ZipArchive::new(BufReader::new(File::open(path)?)).map_err(zerr)?;
        for i in 0..a.len() {
            let Ok(mut f) = a.by_index(i) else { continue };
            check(&mut f);
        }
    }
    Ok(want.iter().copied().filter(|k| !good.contains(k)).collect())
}
