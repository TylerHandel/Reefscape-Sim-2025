//! The robots, each as its team built it

pub mod r2910;
pub mod r5940;

use crate::robot::Build;

/// The robots there are: key, team, name
pub const ALL: [(&str, &str, &str); 2] = [("2910", "Jack in the Bot", "Spectre"), ("5940", "BREAD", "Taiyaki")];

pub fn build(key: &str) -> Build {
    match key {
        "5940" => r5940::build(),
        _ => r2910::build(),
    }
}
