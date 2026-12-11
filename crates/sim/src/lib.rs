//! The REEFSCAPE simulation, without graphics: the field, the pieces, the robots and their
//! mechanisms, the human players and the score, stepped at a fixed rate. The app draws it; tests run
//! it headless.

pub mod algae;
pub mod drive;
pub mod field;
pub mod materials;
pub mod pieces;
pub mod robot;
pub mod robots;
pub mod rollers;
pub mod script;
pub mod world;

pub use rapier3d;
pub use world::World;
