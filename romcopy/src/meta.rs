// This file is part of ReBOX. GPL-3.0-or-later.
//
// Genres and ratings for the games of the ROM list: the genre is the Vita
// app's (catver.ini) and the rating is bestgames.ini's band (progettoSNAPS,
// AntoPISA) as half stars. The list carries them (ReBOX 1.1.4 and later); for
// older lists the copy built into the tool (assets/meta.json, made by
// tools/romcopy_meta.py) is used. A rating set by the user in the window
// (config) overrides both, on the same scale.

use crate::romlist::Game;
use std::collections::HashMap;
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
}
