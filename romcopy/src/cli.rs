// This file is part of ReBOX. GPL-3.0-or-later.
//
// The command line: the same scan and fix as the window, with progress bars.

use crate::art;
use crate::config;
use crate::engine::{self, Format, Options, Progress};
use crate::meta;
use crate::romlist;
use clap::Parser;
use indicatif::{ProgressBar, ProgressStyle};
use std::fs;
use std::path::PathBuf;
use std::sync::Mutex;

#[derive(Parser)]
#[command(
    name = "rebox-romcopy",
    version,
    about = "Copies the ROM sets ReBOX runs from your MAME ROM folders to the Vita's ReBOX roms folder.",
    after_help = "With no arguments the window opens. Without --source/--target the folders \
                  remembered from the last run are used.\n\
                  Example: rebox-romcopy -s D:\\mame\\roms -t F:\\data\\rebox\\roms --dry-run"
)]
struct Args {
    /// A folder of MAME ROM zips or 7z archives (non-merged, split or merged); repeat for more. Searched with subfolders.
    #[arg(short, long = "source", value_name = "DIR")]
    sources: Vec<PathBuf>,
    /// The ReBOX roms folder (e.g. the Vita card's data/rebox/roms mounted over USB).
    #[arg(short, long, value_name = "DIR")]
    target: Option<PathBuf>,
    /// Only scan and show what would be done.
    #[arg(short = 'n', long)]
    dry_run: bool,
    /// Only these sets (comma separated).
    #[arg(long, value_delimiter = ',', value_name = "SETS")]
    sets: Vec<String>,
    /// Only the sets of these systems (the Vita app's list tabs, comma separated, e.g. snk,psikyo).
    #[arg(long, value_delimiter = ',', value_name = "SYSTEMS")]
    tabs: Vec<String>,
    /// Also get artwork for the sets in the target: snap, boxart, marquee (comma separated).
    #[arg(long, value_delimiter = ',', value_name = "KINDS")]
    art: Vec<String>,
    /// Save snaps in this folder (default: snap next to the roms folder).
    #[arg(long, value_name = "DIR")]
    snap_dir: Option<PathBuf>,
    /// Save box art in this folder (default: boxart next to the roms folder).
    #[arg(long, value_name = "DIR")]
    boxart_dir: Option<PathBuf>,
    /// Save marquees in this folder (default: marquee next to the roms folder).
    #[arg(long, value_name = "DIR")]
    marquee_dir: Option<PathBuf>,
    /// Parent sets only (no clones).
    #[arg(long)]
    no_clones: bool,
    /// Write the full scan and results to this text file.
    #[arg(long, value_name = "FILE")]
    report: Option<PathBuf>,
    /// Also write sets that stay incomplete (when they gain files).
    #[arg(long)]
    partial: bool,
    /// Unpack each written zip or 7z and check the CRCs.
    #[arg(long)]
    verify: bool,
    /// Write sets as zip or 7z (LZMA2, dictionary of 16 MB at most). Default: the window's setting (zip at first).
    #[arg(long, value_name = "zip|7z", value_parser = ["zip", "7z"], ignore_case = true)]
    format: Option<String>,
    /// Use this rebox_romlist.json instead of the latest release's.
    #[arg(long, value_name = "FILE")]
    romlist: Option<PathBuf>,
    /// Do not go online; use the cached ROM list.
    #[arg(long)]
    offline: bool,
    /// Archives read at the same time while scanning.
    #[arg(short, long, default_value_t = 4)]
    jobs: usize,
    /// Accepted for older scripts; the command line never asks.
    #[arg(short, long, hide = true)]
    yes: bool,
}

/// indicatif bars for the engine's stages.
struct Bars {
    bar: Mutex<Option<ProgressBar>>,
}

impl Progress for Bars {
    fn begin(&self, stage: &str, total: u64, bytes: bool) {
        let pb = ProgressBar::new(total);
        let t = if bytes {
            "{msg:12} [{bar:40}] {bytes}/{total_bytes} {bytes_per_sec} ETA {eta}"
        } else {
            "{msg:12} [{bar:40}] {pos}/{len} ETA {eta}"
        };
        pb.set_style(
            ProgressStyle::with_template(t)
                .unwrap()
                .progress_chars("=> "),
        );
        pb.set_message(stage.to_string());
        *self.bar.lock().unwrap() = Some(pb);
    }
    fn item(&self, name: &str) {
        if let Some(pb) = &*self.bar.lock().unwrap() {
            pb.set_message(name.to_string());
        }
    }
    fn inc(&self, n: u64) {
        if let Some(pb) = &*self.bar.lock().unwrap() {
            pb.inc(n);
        }
    }
    fn warn(&self, msg: String) {
        match &*self.bar.lock().unwrap() {
            Some(pb) if !pb.is_hidden() => pb.println(format!("warning: {msg}")),
            _ => eprintln!("warning: {msg}"),
        }
    }
    fn end(&self) {
        if let Some(pb) = self.bar.lock().unwrap().take() {
            pb.finish_and_clear();
        }
    }
}

fn show(title: &str, v: &[String], has_report: bool) {
    println!("{title}: {}", v.len());
    for l in v.iter().take(15) {
        println!("  {l}");
    }
    if v.len() > 15 {
        println!(
            "  ... ({} more{})",
            v.len() - 15,
            if has_report {
                ", see the report"
            } else {
                "; --report lists all"
            }
        );
    }
}

pub fn run() -> Result<(), String> {
    let args = Args::parse();
    let mut cfg = config::load();
    println!("rebox-romcopy {}", env!("CARGO_PKG_VERSION"));
    let sources = if args.sources.is_empty() {
        cfg.sources.clone()
    } else {
        args.sources.clone()
    };
    let target = args.target.clone().or(cfg.target.clone());
    let (Some(target), false) = (target, sources.is_empty()) else {
        return Err("give --source and --target (see --help)".into());
    };
    if args.sources.is_empty() || args.target.is_none() {
        println!("Using the remembered folders.");
    }
    let mut kinds = Vec::new();
    for a in &args.art {
        match art::Kind::parse(a) {
            Some(k) if !kinds.contains(&k) => kinds.push(k),
            Some(_) => {}
            None => return Err(format!("--art: {a} is not snap, boxart or marquee")),
        }
    }
    let mut o = Options {
        sources,
        target,
        sets: args.sets.clone(),
        no_clones: args.no_clones,
        partial: args.partial,
        verify: args.verify,
        format: match args.format.as_deref().map(str::to_ascii_lowercase).as_deref() {
            Some("7z") => Format::SevenZ,
            Some(_) => Format::Zip,
            None => cfg.format,
        },
        jobs: args.jobs,
    };
    for s in &o.sources {
        if !s.is_dir() {
            return Err(format!("source {} is not a folder", s.display()));
        }
    }
    cfg.sources = o.sources.clone();
    cfg.target = Some(o.target.clone());
    config::save(&cfg);

    let l = romlist::load(args.romlist.as_deref(), args.offline)?;
    println!("ROM list: {}, {} sets.", l.note, l.list.games.len());
    if !args.tabs.is_empty() {
        let groups = l.list.groups();
        for t in &args.tabs {
            let t = t.trim();
            match groups.iter().find(|(n, _)| n.eq_ignore_ascii_case(t)) {
                Some((_, v)) => o
                    .sets
                    .extend(v.iter().map(|&i| l.list.games[i].name.clone())),
                None => {
                    let names: Vec<&str> = groups.iter().map(|(n, _)| n.as_str()).collect();
                    return Err(format!(
                        "--tabs: no system {t}; the list has: {}",
                        names.join(", ")
                    ));
                }
            }
        }
        println!("Systems {}: {} sets.", args.tabs.join(", "), o.sets.len());
    }
    if let Some(n) = &l.newer {
        println!("A newer rebox-romcopy is out: {} ({}).", n.tag, n.url);
    }

    let bars = Bars {
        bar: Mutex::new(None),
    };
    let mut scan = engine::scan(&l.list, &o, &bars)?;
    println!(
        "Target: {} archives, sources: {} archives; scan took {:.1} s.",
        scan.target_zips, scan.source_zips, scan.secs
    );
    let has_report = args.report.is_some();
    let fixed = if args.dry_run {
        for (t, v) in engine::sections(&scan, false) {
            show(&t, &v, has_report);
        }
        None
    } else {
        let f = engine::fix(&mut scan, &o, &bars, None);
        println!();
        if !f.stopped {
            let my = meta::read_my_ratings(&art::art_root(&o.target));
            if !my.is_empty() {
                cfg.ratings.extend(my);   // (set on the Vita: ROM Copy's own from now on)
                config::save(&cfg);
            }
            match meta::write_ratings(&art::art_root(&o.target), &l.list, &cfg.ratings) {
                Ok(p) => {
                    meta::drop_my_ratings(&art::art_root(&o.target));
                    println!("Ratings: {}", p.display())
                }
                Err(e) => eprintln!("ratings: {e}"),
            }
        }
        for (t, v) in engine::sections(&scan, false) {
            show(&t, &v, has_report);
        }
        if !f.errors.is_empty() {
            show("errors", &f.errors, has_report);
        }
        Some(f)
    };
    println!("{}", engine::summary(&scan, fixed.as_ref()));
    if !scan.warnings.is_empty() {
        println!("{} warnings (broken archives skipped).", scan.warnings.len());
    }
    // The artwork of every set now complete in the target.
    let mut art_stats = None;
    if !kinds.is_empty() && !args.dry_run {
        let sets: Vec<String> = scan
            .rows
            .iter()
            .filter(|r| r.in_target())
            .map(|r| r.name.clone())
            .collect();
        // Folders not given come from the window's settings.
        let dirs = art::ArtDirs::new(
            args.snap_dir.clone().or(cfg.snap_dir.clone()),
            args.boxart_dir.clone().or(cfg.boxart_dir.clone()),
            args.marquee_dir.clone().or(cfg.marquee_dir.clone()),
        );
        match art::fetch(&l.list, &sets, &kinds, &o.target, &dirs, &bars) {
            Ok(a) => {
                println!("{}", art::summary(&a));
                for (k, d) in &a.folders {
                    println!("{} folder: {}", k.label(), d.display());
                }
                for (k, s) in &a.kinds {
                    if !s.missing.is_empty() {
                        show(&format!("no {} found", k.label()), &s.missing, has_report);
                    }
                    if !s.errors.is_empty() {
                        show(&format!("{} errors", k.label()), &s.errors, has_report);
                    }
                }
                art_stats = Some(a);
            }
            Err(e) => eprintln!("warning: artwork: {e}"),
        }
    }
    if let Some(p) = &args.report {
        let mut text = engine::report(&scan, fixed.as_ref(), &o);
        if let Some(a) = &art_stats {
            text.push_str(&art::report(a));
        }
        match fs::write(p, text) {
            Ok(()) => println!("Report: {}", p.display()),
            Err(e) => eprintln!("warning: cannot write the report {}: {e}", p.display()),
        }
    }
    if args.dry_run {
        println!("Dry run: nothing written.");
    }
    Ok(())
}
