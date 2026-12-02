// This file is part of ReBOX. GPL-3.0-or-later.
//
// The command line: the same scan and fix as the window, with progress bars.

use crate::config;
use crate::engine::{self, Options, Progress};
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
    /// A folder of MAME ROM zips (non-merged, split or merged); repeat for more. Searched with subfolders.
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
    /// Parent sets only (no clones).
    #[arg(long)]
    no_clones: bool,
    /// Write the full scan and results to this text file.
    #[arg(long, value_name = "FILE")]
    report: Option<PathBuf>,
    /// Delete zips in the target that are no ReBOX set.
    #[arg(long)]
    remove_unknown: bool,
    /// Also write sets that stay incomplete (when they gain files).
    #[arg(long)]
    partial: bool,
    /// Unpack each written zip and check the CRCs.
    #[arg(long)]
    verify: bool,
    /// Use this rebox_romlist.json instead of the latest release's.
    #[arg(long, value_name = "FILE")]
    romlist: Option<PathBuf>,
    /// Do not go online; use the cached ROM list.
    #[arg(long)]
    offline: bool,
    /// Zips read at the same time while scanning.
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
    let o = Options {
        sources,
        target,
        sets: args.sets.clone(),
        no_clones: args.no_clones,
        partial: args.partial,
        verify: args.verify,
        remove_unknown: args.remove_unknown,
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
    if let Some((tag, url)) = &l.newer {
        println!("A newer rebox-romcopy is out: {tag} ({url}).");
    }

    let bars = Bars {
        bar: Mutex::new(None),
    };
    let mut scan = engine::scan(&l.list, &o, &bars)?;
    println!(
        "Target: {} zips, sources: {} zips; scan took {:.1} s.",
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
        for (t, v) in engine::sections(&scan, false) {
            show(&t, &v, has_report);
        }
        if !f.removed.is_empty() {
            show("deleted unknown zips", &f.removed, has_report);
        }
        if !f.errors.is_empty() {
            show("errors", &f.errors, has_report);
        }
        Some(f)
    };
    println!("{}", engine::summary(&scan, fixed.as_ref()));
    if !scan.warnings.is_empty() {
        println!("{} warnings (broken zips skipped).", scan.warnings.len());
    }
    if let Some(p) = &args.report {
        match fs::write(p, engine::report(&scan, fixed.as_ref(), &o)) {
            Ok(()) => println!("Report: {}", p.display()),
            Err(e) => eprintln!("warning: cannot write the report {}: {e}", p.display()),
        }
    }
    if args.dry_run {
        println!("Dry run: nothing written.");
    }
    Ok(())
}
