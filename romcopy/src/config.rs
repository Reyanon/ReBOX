// This file is part of ReBOX. GPL-3.0-or-later.
//
// The remembered folders and options (config.json in the OS config folder).

use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;

#[derive(Serialize, Deserialize, Default, Clone)]
pub struct Config {
    #[serde(default)]
    pub sources: Vec<PathBuf>,
    #[serde(default)]
    pub target: Option<PathBuf>,
    #[serde(default)]
    pub no_clones: bool,
    #[serde(default)]
    pub partial: bool,
    #[serde(default)]
    pub verify: bool,
    /// What sets are written as (zip or 7z).
    #[serde(default)]
    pub format: crate::engine::Format,
    /// The sets ticked in the window.
    #[serde(default)]
    pub checked: Vec<String>,
    /// The user ratings of the sets (set name -> half stars, 1 to 10).
    #[serde(default)]
    pub ratings: HashMap<String, u8>,
    /// The artwork to get with the ROMs.
    #[serde(default)]
    pub art_snap: bool,
    #[serde(default)]
    pub art_boxart: bool,
    #[serde(default)]
    pub art_marquee: bool,
    /// Where each kind of artwork is saved; None keeps the default folder
    /// next to the roms folder.
    #[serde(default)]
    pub snap_dir: Option<PathBuf>,
    #[serde(default)]
    pub boxart_dir: Option<PathBuf>,
    #[serde(default)]
    pub marquee_dir: Option<PathBuf>,
    /// Artwork is off (the kinds above stay chosen).
    #[serde(default)]
    pub art_off: bool,
    /// The sets table's sort column ("" or "system": by system, then set).
    #[serde(default)]
    pub sort_col: String,
    #[serde(default)]
    pub sort_desc: bool,
    /// The set lists saved or opened, the latest first.
    #[serde(default)]
    pub recent_lists: Vec<PathBuf>,
    /// The collection open when the tool closed (opened again at start); None after "New collection".
    #[serde(default)]
    pub open_collection: Option<PathBuf>,
    /// Do not open the latest set list at start.
    #[serde(default)]
    pub no_open_last_list: bool,
    /// The systems table's sort column ("" or "system", "games", "have").
    #[serde(default)]
    pub sys_sort_col: String,
    #[serde(default)]
    pub sys_sort_desc: bool,
}

fn path() -> Option<PathBuf> {
    dirs::config_dir().map(|d| d.join("rebox-romcopy").join("config.json"))
}

pub fn load() -> Config {
    path()
        .and_then(|p| fs::read(p).ok())
        .and_then(|d| serde_json::from_slice(&d).ok())
        .unwrap_or_default()
}

pub fn save(c: &Config) {
    if let Some(p) = path() {
        if let Some(d) = p.parent() {
            let _ = fs::create_dir_all(d);
        }
        if let Ok(s) = serde_json::to_string_pretty(c) {
            let _ = fs::write(p, s);
        }
    }
}
