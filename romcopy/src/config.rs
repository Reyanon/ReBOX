// This file is part of ReBOX. GPL-3.0-or-later.
//
// The remembered folders and options (config.json in the OS config folder).

use serde::{Deserialize, Serialize};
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
    #[serde(default)]
    pub remove_unknown: bool,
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
