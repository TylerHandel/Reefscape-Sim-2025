//! The robots, each as its team built it

pub mod r1678;
pub mod r1690;
pub mod r2910;
pub mod r5940;

use crate::robot::Build;

/// The robots there are: key, team, name
pub const ALL: [(&str, &str, &str); 4] = [("2910", "Jack in the Bot", "Spectre"), ("5940", "BREAD", "Taiyaki"), ("1678", "Citrus Circuits", "SubLime"), ("1690", "Orbit", "2025")];

pub fn build(key: &str) -> Build {
    match key {
        "5940" => r5940::build(),
        "1678" => r1678::build(),
        "1690" => r1690::build(),
        _ => r2910::build(),
    }
}
