//! REEFSCAPE sim: the match, drawn and driven.

mod cam;
mod controls;
mod hud;
mod shot;
mod view;

use bevy::prelude::*;
use sim::World;

/// The match
#[derive(Resource)]
pub struct Sim(pub World);

/// Which robot you drive
#[derive(Resource)]
pub struct You(pub usize);

fn main() {
    let robot = std::env::var("REEF_ROBOT").unwrap_or_else(|_| "2910".into());
    let mut w = World::new(vec![sim::robots::build(&robot)], vec![]);
    w.start();
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window { title: "REEFSCAPE sim".into(), resolution: (1600u32, 900u32).into(), ..default() }),
        ..default()
    }))
    .insert_resource(Sim(w))
    .insert_resource(You(0))
    .insert_resource(ClearColor(Color::srgb(0.05, 0.05, 0.07)))
    .add_plugins((view::ViewPlugin, cam::CamPlugin, controls::ControlsPlugin, hud::HudPlugin, shot::ShotPlugin))
    .add_systems(Update, step);
    app.run();
}

/// The physics runs at its fixed rate: as many steps as the frame's time covers (at most 8 a frame,
/// so a slow frame slows the game rather than spiraling). REEF_FIXED=1: exactly 2 steps a frame
/// (screenshots on a slow machine see the same as real time would at 60 fps).
pub fn step(mut sim: ResMut<Sim>, time: Res<Time>, mut acc: Local<f32>) {
    if std::env::var("REEF_FIXED").is_ok() { sim.0.step(); sim.0.step(); return }
    *acc += time.delta_secs().min(0.1);
    let mut n = 0;
    while *acc >= sim::world::DT && n < 8 {
        sim.0.step();
        *acc -= sim::world::DT;
        n += 1;
    }
    if n == 8 { *acc = 0.0; }
}
