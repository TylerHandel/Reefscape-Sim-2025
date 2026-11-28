//! The robots, each as its team built it

pub mod r2910;

use crate::robot::Build;

/// The robots there are: key, team, name
pub const ALL: [(&str, &str, &str); 1] = [("2910", "Jack in the Bot", "Spectre")];

pub fn build(key: &str) -> Build {
    match key {
        _ => r2910::build(),
    }
}
