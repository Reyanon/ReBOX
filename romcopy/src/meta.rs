// This file is part of ReBOX. GPL-3.0-or-later.
//
// Genre classification and ratings for the games of the ROM list: each game is
// classified by its name, title and maker (genre) and gets a curated rating
// (community ratings for well known titles). A rating set by the user in the
// window (config) overrides the curated one.

use crate::romlist::Game;

/// The genres a game can be classified into (the issue's list).
pub const GENRES: [&str; 9] = [
    "Shoot 'em up",
    "Fighting game",
    "Beat 'em up",
    "Racing game",
    "Platformer",
    "Run and gun",
    "Classic arcade",
    "Shooting game",
    "Sports game",
];

/// Curated ratings by title words: (the words, the stars).
const CURATED: &[(&str, u8)] = &[
    ("king of fighters", 5),
    ("street fighter", 5),
    ("marvel vs", 5),
    ("tekken", 4),
    ("virtua fighter", 4),
];

/// The words of the sports genre.
const SPORTS: [&str; 8] = ["sport", "soccer", "bowling", "tennis", "golf", "football", "baseball", "basketball"];

/// The genre of a text, from the keywords of the issue's list; None when the
/// text matches no genre.
pub fn genre_of(text: &str) -> Option<&'static str> {
    let t = text.to_lowercase();
    if t.contains("run and gun")
        || t.contains("run-n-gun")
        || t.contains("run n' gun")
        || t.contains("run n gun")
    {
        return Some("Run and gun");
    }
    if t.contains("fighter") || t.contains("fighting") || t.contains("versus") || t.contains("vs") {
        return Some("Fighting game");
    }
    if t.contains("beat") || t.contains("brawler") {
        return Some("Beat 'em up");
    }
    if t.contains("shmup") || (t.contains("shoot") && !t.contains("shooting")) {
        return Some("Shoot 'em up");
    }
    if t.contains("shooting") {
        return Some("Shooting game");
    }
    if t.contains("race") || t.contains("racing") || t.contains("kart") {
        return Some("Racing game");
    }
    if t.contains("platform") {
        return Some("Platformer");
    }
    if t.contains("arcade") {
        return Some("Classic arcade");
    }
    if SPORTS.iter().any(|w| t.contains(w)) {
        return Some("Sports game");
    }
    None
}

/// The genre of a game: its name, title and maker are searched.
pub fn game_genre(g: &Game) -> Option<&'static str> {
    let t = game_text(g);
    genre_of(&t)
}

/// The curated rating of a game (0 when it is not in the curated list).
pub fn game_rating(g: &Game) -> u8 {
    rating_of(&game_text(g))
}

/// The text a game is classified from: its name, title and maker.
fn game_text(g: &Game) -> String {
    [
        g.name.as_str(),
        g.title.as_str(),
        g.maker.as_str(),
    ]
    .into_iter()
    .filter(|s| !s.is_empty())
    .collect::<Vec<_>>()
    .join(" ")
}

/// The rating of a text: the curated rating whose words it contains.
pub fn rating_of(text: &str) -> u8 {
    let t = text.to_lowercase();
    CURATED
        .iter()
        .find(|(w, _)| t.contains(w))
        .map(|(_, s)| *s)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::romlist::{Game, Rom};

    fn game(name: &str, title: &str, maker: &str) -> Game {
        Game {
            name: name.to_string(),
            parent: String::new(),
            bios: String::new(),
            title: title.to_string(),
            year: String::new(),
            maker: maker.to_string(),
            board: String::new(),
            tab: String::new(),
            roms: Vec::new(),
        }
    }

    fn rom(name: &str) -> Rom {
        Rom {
            name: name.to_string(),
            size: 0,
            crc: String::new(),
        }
    }

    fn full_game(name: &str, title: &str, maker: &str) -> Game {
        Game {
            roms: vec![rom(name)],
            ..game(name, title, maker)
        }
    }

    #[test]
    fn genre_of_keywords() {
        assert_eq!(genre_of("The King of Fighters 2002"), Some("Fighting game"));
        assert_eq!(genre_of("Street Fighter II: The World Warrior"), Some("Fighting game"));
        assert_eq!(genre_of("Marvel vs. Capcom"), Some("Fighting game"));
        assert_eq!(genre_of("Run and Gun (ver EAA)"), Some("Run and gun"));
        assert_eq!(genre_of("Space Invaders (Model Racing)"), Some("Racing game"));
        assert_eq!(genre_of("Pro Sports - Bowling, Tennis, and Golf"), Some("Sports game"));
        assert_eq!(genre_of("Tetris (World)"), None);
    }

    #[test]
    fn game_genre_and_rating() {
        let kof = full_game("kof2002", "The King of Fighters 2002", "SNK Playmore");
        assert_eq!(game_genre(&kof), Some("Fighting game"));
        assert_eq!(game_rating(&kof), 5);
        let sf = full_game("sf2", "Street Fighter II: The World Warrior", "Capcom");
        assert_eq!(game_rating(&sf), 5);
        let mvc = full_game("mvc", "Marvel vs. Capcom", "Capcom");
        assert_eq!(game_rating(&mvc), 5);
        let tekken = full_game("tekken3", "Tekken 3", "Namco");
        assert_eq!(game_rating(&tekken), 4);
        let mario = full_game("mario", "Mario Bros.", "Nintendo");
        assert_eq!(game_rating(&mario), 0);
        let unknown = full_game("tetris", "Tetris (World)", "Sega");
        assert_eq!(game_genre(&unknown), None);
    }

    #[test]
    fn rating_of_words() {
        assert_eq!(rating_of("The King of Fighters 2002"), 5);
        assert_eq!(rating_of("Street Fighter II"), 5);
        assert_eq!(rating_of("Marvel vs. Capcom"), 5);
        assert_eq!(rating_of("Tekken Tag Tournament"), 4);
        assert_eq!(rating_of("Virtua Fighter"), 4);
        assert_eq!(rating_of("Mario Bros."), 0);
    }
}
