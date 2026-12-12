// This file is part of ReBOX. GPL-3.0-or-later.
//
// Genres and ratings for the games of the ROM list: the genre is the Vita
// app's (catver.ini) and the rating is bestgames.ini's band (progettoSNAPS,
// AntoPISA) as half stars. The list carries them (ReBOX 1.1.4 and later); for
// older lists the copy built into the tool (assets/meta.json, made by
// tools/romcopy_meta.py) is used. A rating set by the user in the window
// (config) overrides both, on the same scale.

use crate::romlist::{Game, RomList};
use std::collections::HashMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// The built-in genres and ratings: set name -> (genre, half stars).
fn built_in() -> &'static HashMap<String, (String, u8)> {
    static M: OnceLock<HashMap<String, (String, u8)>> = OnceLock::new();
    M.get_or_init(|| serde_json::from_str(include_str!("../assets/meta.json")).unwrap_or_default())
}

/// The built-in entry of a game: its own, else its parent's.
fn built_in_of(g: &Game) -> Option<&'static (String, u8)> {
    let m = built_in();
    m.get(&g.name.to_lowercase())
        .or_else(|| (!g.parent.is_empty()).then(|| m.get(&g.parent.to_lowercase())).flatten())
}

/// bestgames.ini's bands, from 1 (0 to 10) to 10 (90 to 100): one per half star.
pub const BANDS: [&str; 10] = [
    "Worst",
    "Horrible",
    "Bad",
    "Amendable",
    "Decent",
    "Not Good Enough",
    "Passable",
    "Good",
    "Very Good",
    "Best Games",
];

/// The genre of a game: the one of the ROM list (the Vita app's list, from catver.ini), None when it has none.
pub fn game_genre(g: &Game) -> Option<String> {
    let mut t = g.genre.trim();
    if t.is_empty() {
        t = built_in_of(g).map(|e| e.0.as_str()).unwrap_or("");
    }
    (!t.is_empty() && t != "Other").then(|| t.to_string())
}

/// The rating of a game in half stars (1 to 10), 0 when it has none.
pub fn game_rating(g: &Game) -> u8 {
    if g.rating > 0 {
        return g.rating.min(10);
    }
    built_in_of(g).map(|e| e.1.min(10)).unwrap_or(0)
}

/// The ratings file the Vita app reads, next to its ROM folder (data/rebox/ratings.txt).
pub const RATINGS_FILE: &str = "ratings.txt";

/// The ratings the user set on the Vita (in the app's Info), next to ratings.txt: "set half-stars", 0 = no rating.
pub const MY_RATINGS_FILE: &str = "my_ratings.txt";

/// The ratings set on the Vita in `dir` (empty when there are none): set name -> half stars (0: no rating).
pub fn read_my_ratings(dir: &Path) -> Vec<(String, u8)> {
    let Ok(t) = std::fs::read_to_string(dir.join(MY_RATINGS_FILE)) else {
        return Vec::new();
    };
    t.lines()
        .filter(|l| !l.starts_with('#'))
        .filter_map(|l| {
            let (name, h) = l.trim().split_once(' ')?;
            let h: u8 = h.trim().parse().ok()?;
            (!name.is_empty() && name.len() < 32).then(|| (name.to_string(), h.min(10)))
        })
        .collect()
}

/// Drops the Vita's own ratings file once its ratings are ROM Copy's (written into ratings.txt).
pub fn drop_my_ratings(dir: &Path) {
    let _ = std::fs::remove_file(dir.join(MY_RATINGS_FILE));
}

/// The ratings file's text: a line "set half-stars" (1 to 10) for every rated set of the list, the user's own
/// ratings over the list's (a user rating of 0: not rated, set on the Vita).
pub fn ratings_text(list: &RomList, user: &HashMap<String, u8>) -> String {
    let mut s = String::from("# ReBOX ratings 1: set, rating in half stars (1-10); from bestgames.ini and ROM Copy\n");
    for g in &list.games {
        let h = user.get(&g.name).copied().unwrap_or_else(|| game_rating(g)).min(10);
        if h > 0 {
            let _ = writeln!(s, "{} {h}", g.name);
        }
    }
    s
}

/// Writes the ratings file into `dir` (through a temporary file); its path.
pub fn write_ratings(dir: &Path, list: &RomList, user: &HashMap<String, u8>) -> Result<PathBuf, String> {
    let p = dir.join(RATINGS_FILE);
    let tmp = dir.join(format!("{RATINGS_FILE}.tmp"));
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    std::fs::write(&tmp, ratings_text(list, user)).map_err(|e| format!("{}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, &p).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        format!("{}: {e}", p.display())
    })?;
    Ok(p)
}

/// The band name of a rating in half stars ("" for 0).
pub fn band(half: u8) -> &'static str {
    match half {
        1..=10 => BANDS[half as usize - 1],
        _ => "",
    }
}

/// A rating in half stars as text: "4.5", "4.0".
pub fn stars_text(half: u8) -> String {
    format!("{}.{}", half / 2, if half % 2 == 1 { 5 } else { 0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn game(genre: &str, rating: u8) -> Game {
        named("x_not_a_set", "", genre, rating)
    }

    fn named(name: &str, parent: &str, genre: &str, rating: u8) -> Game {
        serde_json::from_value(serde_json::json!({
            "name": name, "parent": parent, "title": "X", "genre": genre, "rating": rating, "roms": []
        }))
        .unwrap()
    }

    #[test]
    fn built_in_for_old_lists() {
        assert!(built_in().len() > 1000);
        assert_eq!(game_rating(&named("sf2", "", "", 0)), 10);
        assert_eq!(game_genre(&named("sf2", "", "", 0)), Some("Fighter".to_string()));
        // (a clone unknown to the built-in list: its parent's)
        assert_eq!(game_rating(&named("sf2_unknown_clone", "sf2", "", 0)), 10);
        // (the list's own values first)
        assert_eq!(game_rating(&named("sf2", "", "", 3)), 3);
    }

    #[test]
    fn genre_from_list() {
        assert_eq!(game_genre(&game("Fighter", 0)), Some("Fighter".to_string()));
        assert_eq!(game_genre(&game("", 0)), None);
        assert_eq!(game_genre(&game("Other", 0)), None);
    }

    #[test]
    fn rating_from_list() {
        assert_eq!(game_rating(&game("", 9)), 9);
        assert_eq!(game_rating(&game("", 0)), 0);
        assert_eq!(band(10), "Best Games");
        assert_eq!(band(1), "Worst");
        assert_eq!(band(0), "");
        assert_eq!(stars_text(9), "4.5");
        assert_eq!(stars_text(8), "4.0");
    }

    #[test]
    fn ratings_file() {
        let mut a = game("", 7);
        a.name = "aaa".into();
        let mut b = game("", 0);
        b.name = "zzz_none".into();
        let mut c = game("", 4);
        c.name = "ccc".into();
        let list = RomList { format: 1, version: String::new(), games: vec![a, b, c] };
        let user = HashMap::from([("ccc".to_string(), 9u8)]);
        let t = ratings_text(&list, &user);
        assert!(t.contains("\naaa 7\n") && t.contains("\nccc 9\n") && !t.contains("zzz_none"));
        // (0 set on the Vita: not rated, over the list's)
        let user = HashMap::from([("aaa".to_string(), 0u8)]);
        assert!(!ratings_text(&list, &user).contains("aaa"));
    }

    #[test]
    fn my_ratings_file() {
        let dir = std::env::temp_dir().join(format!("romcopy_my_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(MY_RATINGS_FILE), "# head\nsf2 9\nkof98 0\nbad x\n\nbig 12\n").unwrap();
        let m = read_my_ratings(&dir);
        assert_eq!(m, vec![("sf2".to_string(), 9), ("kof98".to_string(), 0), ("big".to_string(), 10)]);
        drop_my_ratings(&dir);
        assert!(read_my_ratings(&dir).is_empty());
        let _ = std::fs::remove_dir(&dir);
    }
}
