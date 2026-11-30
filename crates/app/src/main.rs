//! REEFSCAPE sim: the match, drawn and driven.

mod cam;
mod controls;
mod cutaway;
mod hud;
mod look;
mod shell;
mod shot;
mod spin;
mod squash;
mod view;

use bevy::prelude::*;
use sim::World;

/// The match
#[derive(Resource)]
pub struct Sim(pub World);

/// Which robot you drive
#[derive(Resource)]
pub struct You(pub usize);

/// A robot asked for (its key): the match starts over with it (START / Enter mid-match asks for
/// the robot you have)
#[derive(Resource, Default)]
pub struct Switch(pub Option<&'static str>);

/// The match started over with the robot asked for, and everything drawn again
fn switch(mut commands: Commands, mut want: ResMut<Switch>, mut setup: ResMut<shell::MatchSetup>, mut sim: ResMut<Sim>, drawn: Query<Entity, (Or<(With<Mesh3d>, With<DirectionalLight>, With<view::PartView>)>, Without<ChildOf>)>) {
    let Some(key) = want.0.take() else { return };
    // (on the alliance the menu set; behind the menu it waits in PRE-MATCH)
    let mut w = shell::new_world(key, setup.alliance);
    if !std::mem::take(&mut setup.wait) { w.start(); }
    sim.0 = w;
    for e in &drawn { commands.entity(e).try_despawn(); }
    commands.insert_resource(view::Respawn);
}

fn main() {
    // (an installed release: the installer's and updater's hooks run first, and exit when it's one of
    // theirs)
    #[cfg(feature = "velopack")]
    velopack::VelopackApp::build().run();
    // (the robot and alliance you last chose in the menu: shell/settings.rs)
    let saved = shell::settings::Settings::load();
    let robot = std::env::var("REEF_ROBOT").unwrap_or_else(|_| if shell::bypassed() { "2910".into() } else { saved.robot.clone() });
    let mut w = shell::new_world(&robot, if shell::bypassed() { sim::field::Alliance::Blue } else { saved.alliance() });
    // (it waits for START / Enter; a scripted run, or REEF_START=1, starts at once)
    if std::env::var("REEF_SCRIPT").is_ok() || std::env::var("REEF_START").is_ok() { w.start(); }
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window { title: format!("REEFSCAPE sim {}", shell::VERSION), resolution: (1600u32, 900u32).into(), ..default() }),
        ..default()
    }).set(AssetPlugin { file_path: assets_dir(), ..default() }))
    .insert_resource(Sim(w))
    .insert_resource(You(0))
    .init_resource::<Switch>()
    .insert_resource(ClearColor(Color::srgb(0.05, 0.05, 0.07)))
    .add_plugins((view::ViewPlugin, cam::CamPlugin, cutaway::CutawayPlugin, controls::ControlsPlugin, hud::HudPlugin, shot::ShotPlugin, spin::SpinPlugin, squash::SquashPlugin))
    .add_plugins(shell::ShellPlugin)
    .add_plugins(look::LookPlugin)
    .add_systems(Update, (switch, step.run_if(shell::running)).chain());
    app.run();
}

/// where the assets are: beside the executable (an installed build), or the workspace's (a dev build)
pub fn assets_dir() -> String {
    let exe = std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.to_path_buf()));
    let mut tries = Vec::new();
    if let Some(d) = &exe { tries.push(d.join("assets")); tries.push(d.join("../../assets")); }
    tries.push(std::path::PathBuf::from("assets"));
    tries.into_iter().find(|p| p.is_dir()).and_then(|p| p.canonicalize().ok()).map(|p| p.to_string_lossy().into_owned()).unwrap_or_else(|| "assets".into())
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
    // (REEF_TRACE: your robot's state once a second, for checking the controls without a person)
    if std::env::var_os("REEF_TRACE").is_some() && n > 0 && (sim.0.time % 1.0) < n as f32 * sim::world::DT {
        let w = &sim.0;
        if let Some(r) = w.robots.first() {
            let p = w.physics.bodies[r.body].translation();
            eprintln!("trace t {:.1} phase {:?} enabled {} at ({:.2},{:.2}) cmd ({:.2},{:.2},{:.2})", w.time, w.phase, r.enabled, p.x, p.z, r.cmd.vx, r.cmd.vz, r.cmd.omega);
        }
    }
}
