//! For checking without a person at it: REEF_SHOT=<file.png> waits REEF_SHOT_WAIT frames (120 if
//! unset), saves a screenshot and exits. REEF_SCRIPT runs a scripted scene first:
//!   - "intake": a CORAL on the carpet ahead (ANGLE=<deg> turned from lengthwise), the robot drives
//!     at it intaking;
//!   - "station": the robot backs up to its CORAL STATION and intakes;
//!   - "score<L>": holding a CORAL (taken from the carpet as in "intake"), it aligns to the REEF's
//!     left BRANCH, raises to L<L> and scores.
//! REEF_SHOT_EYE=<forward>,<up>,<right> looks at your robot from there (cam.rs). REEF_SWITCH=<robot>
//! switches to that robot a second in (F1-F4 / Select do it when you're playing).

use bevy::prelude::*;
use bevy::render::view::screenshot::{save_to_disk, Screenshot, ScreenshotCaptured};
use sim::rapier3d::math::Vector;
use sim::robot::Command;
use sim::World;

use crate::Sim;

pub struct ShotPlugin;

impl Plugin for ShotPlugin {
    fn build(&self, app: &mut App) {
        if let Ok(s) = std::env::var("REEF_SCRIPT") {
            let angle = std::env::var("ANGLE").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
            app.insert_resource(Script(std::sync::Mutex::new(sim::script::Script::new(&s, angle)))).add_systems(Startup, setup);
        }
        if let Some(path) = std::env::var_os("REEF_SHOT") {
            app.insert_resource(Shot { path: path.into(), frames: 0, taken: false }).add_systems(Update, shoot);
        }
    }
}

/// the scripted scene (sim::script), driving your robot instead of you
#[derive(Resource)]
pub struct Script(pub std::sync::Mutex<sim::script::Script>);

fn setup(script: Res<Script>, mut sim: ResMut<Sim>) {
    script.0.lock().unwrap().setup(&mut sim.0, 0);
}

impl Script {
    pub fn apply(&self, _t: f32, c: &mut Command, w: &World, ri: usize, cam_right: Vector) {
        *c = self.0.lock().unwrap().command(w, ri, cam_right);
    }
}

#[derive(Resource)]
struct Shot { path: std::path::PathBuf, frames: u32, taken: bool }

fn shoot(mut commands: Commands, mut shot: ResMut<Shot>, mut switch: ResMut<crate::Switch>) {
    if shot.taken { return }
    shot.frames += 1;
    // (REEF_SWITCH=<robot>: switch to it after a second, checking the match starts over drawn right)
    if shot.frames == 60 {
        if let Ok(k) = std::env::var("REEF_SWITCH") { switch.0 = sim::robots::ALL.iter().find(|r| r.0 == k).map(|r| r.0); }
    }
    let wait = std::env::var("REEF_SHOT_WAIT").ok().and_then(|v| v.parse().ok()).unwrap_or(120u32);
    if shot.frames < wait { return }
    shot.taken = true;
    commands.spawn(Screenshot::primary_window()).observe(save_to_disk(shot.path.clone())).observe(|_: On<ScreenshotCaptured>, mut exit: MessageWriter<AppExit>| { exit.write(AppExit::Success); });
}
