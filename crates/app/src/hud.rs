//! The HUD: the score and the clock, and your robot's mode, level and what it holds.

use bevy::prelude::*;
use sim::world::Phase;

use crate::controls::Modes;
use crate::{Sim, You};

pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, spawn).add_systems(Update, update);
    }
}

#[derive(Component)]
struct Top;
#[derive(Component)]
struct Mine;

fn spawn(mut commands: Commands) {
    let font = TextFont { font_size: bevy::text::FontSize::Px(26.0), ..default() };
    commands.spawn((Text::new(""), font.clone(), TextColor(Color::WHITE), Node { position_type: PositionType::Absolute, top: px(12.0), left: percent(38.0), ..default() }, Top));
    commands.spawn((Text::new(""), TextFont { font_size: bevy::text::FontSize::Px(20.0), ..default() }, TextColor(Color::srgb(0.9, 0.9, 0.9)), Node { position_type: PositionType::Absolute, bottom: px(14.0), left: px(16.0), ..default() }, Mine));
}

fn update(sim: Res<Sim>, you: Res<You>, modes: Res<Modes>, mut top: Query<&mut Text, (With<Top>, Without<Mine>)>, mut mine: Query<&mut Text, (With<Mine>, Without<Top>)>) {
    let w = &sim.0;
    let left = match w.phase { Phase::Auto => sim::world::AUTO - w.clock, Phase::Teleop => sim::world::TELEOP - w.clock, _ => 0.0 }.max(0.0);
    let phase = match w.phase { Phase::Pre => "PRE", Phase::Auto => "AUTO", Phase::Teleop => "TELEOP", Phase::Done => "DONE" };
    if let Ok(mut t) = top.single_mut() {
        **t = format!("BLUE {}   {} {}:{:02}   {} RED", w.score.blue, phase, (left as i32) / 60, (left as i32) % 60, w.score.red);
    }
    if let (Ok(mut t), Some(r)) = (mine.single_mut(), w.robots.get(you.0)) {
        let (c, a) = r.brain.holding();
        let holding = match (c, a) { (true, true) => "CORAL + ALGAE", (true, false) => "CORAL", (false, true) => "ALGAE", _ => "nothing" };
        let cs = &w.score.coral;
        **t = format!("{} {}   mode {}   level L{}   holding {}\nblue CORAL L1-L4 {:?}  NET {}  PROCESSOR {}", r.team, r.name, if modes.algae { "ALGAE" } else { "CORAL" }, r.brain.level(), holding, cs[0], w.score.algae_net[0], w.score.algae_processor[0]);
    }
}
