//! For checking without a person at it: REEF_SHOT=<file.png> waits REEF_SHOT_WAIT frames (120 if
//! unset), saves a screenshot and exits. REEF_SCRIPT runs a scripted scene first:
//!   - "intake": a CORAL on the carpet ahead (ANGLE=<deg> turned from lengthwise), the robot drives
//!     at it intaking;
//!   - "station": the robot backs up to its CORAL STATION and intakes;
//!   - "score<L>": holding a CORAL (taken from the carpet as in "intake"), it aligns to the REEF's
//!     left BRANCH, raises to L<L> and scores. REEF_NOALGAE=1 takes the REEF's ALGAE off first, as
//!     a partner would have: with the face's ALGAE still on its BRANCHES, an L2 or L3 CORAL there
//!     is shoved back off, as on the field.
//! REEF_SHOT_EVERY=<n>[,<from>] saves one every n frames on the way too (<file>-<frame>.png).
//! REEF_SHOT_CAMERA=<driver|follow|chase|overhead|broadcast>, REEF_SHOT_FLIP=1 and REEF_DS=<1-3> pick
//! the camera; REEF_SHOT_EYE=<forward>,<up>,<right> looks at your robot from there (cam.rs);
//! REEF_SHOT_CUT=1 cuts the nearer end wall away, REEF_CUT_LOG=1 logs the cutaway (cutaway.rs).
//! REEF_SWITCH=<robot> switches to that robot a second in (F1-F4 / Select do it when you're playing).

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
    if std::env::var("REEF_NOALGAE").is_ok() {
        let w = &mut sim.0;
        for (i, p) in w.pieces.iter().enumerate() {
            let b = &mut w.physics.bodies[p.body];
            if p.kind == sim::pieces::Kind::Algae && b.translation().y > 0.5 { b.set_translation(Vector::new(40.0 + i as f32, 0.3, 0.0), true); }
        }
    }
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
    // (REEF_SHOT_EVERY=<n>[,<from>]: on the way, one every n frames too (from frame <from>),
    // <file>-<frame>.png: a sequence)
    let every: Vec<u32> = std::env::var("REEF_SHOT_EVERY").unwrap_or_default().split(',').filter_map(|v| v.trim().parse().ok()).collect();
    if let Some(&n) = every.first().filter(|n| **n > 0) {
        if shot.frames < wait && shot.frames % n == 0 && shot.frames >= every.get(1).copied().unwrap_or(0) {
            let p = shot.path.with_file_name(format!("{}-{:04}.png", shot.path.file_stem().and_then(|s| s.to_str()).unwrap_or("shot"), shot.frames));
            commands.spawn(Screenshot::primary_window()).observe(save_to_disk(p));
        }
    }
    if shot.frames < wait { return }
    shot.taken = true;
    commands.spawn(Screenshot::primary_window()).observe(save_to_disk(shot.path.clone())).observe(|_: On<ScreenshotCaptured>, mut exit: MessageWriter<AppExit>| { exit.write(AppExit::Success); });
}
