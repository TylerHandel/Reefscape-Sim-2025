//! The pause menu and the Controls screen (rebuilt-sim-native ui/overlays.rs). Esc, or the
//! controller's Menu (Start) button while the match is on, pauses it: the physics stops, and the
//! menu offers Resume, Restart match, Controls and Main menu (Esc / B / Menu resume). Before the
//! match starts and after it's over, Menu / Enter still start it (controls.rs), and Esc still pauses.

use bevy::prelude::*;
use sim::world::Phase;

use super::{color, overlay, radius, read_nav, Face, Fonts, MatchSetup, NavRepeat, Screen};
use super::settings::Settings;
use crate::Sim;

pub struct PausePlugin;

impl Plugin for PausePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Choice>()
            .init_resource::<ControlsOpen>()
            .add_systems(OnEnter(Screen::Paused), |mut c: ResMut<Choice>| *c = Choice(0, true, false))
            .add_systems(OnExit(Screen::Paused), despawn::<PauseRoot>)
            .add_systems(Update, pause.run_if(in_state(Screen::Playing)).before(crate::step))
            .add_systems(Update, (pause_input, draw_pause).chain().run_if(in_state(Screen::Paused)))
            .add_systems(Update, (controls, shot_pause));
    }
}

/// The Controls screen is open (over the menu or the pause menu)
#[derive(Resource, Default)]
pub struct ControlsOpen(pub bool);

/// The focused item of the pause menu, whether to redraw, and whether it was clicked
#[derive(Resource, Default)]
struct Choice(usize, bool, bool);

#[derive(Component)]
struct PauseRoot;
#[derive(Component)]
struct ControlsRoot;
#[derive(Component)]
struct Pick(usize);

fn despawn<C: Component>(mut commands: Commands, q: Query<Entity, With<C>>) {
    for e in &q { commands.entity(e).despawn(); }
}

/// Esc, or Menu (Start) while the match is on (before it and after it, Menu starts it: controls.rs)
fn pause(keys: Res<ButtonInput<KeyCode>>, pads: Query<&Gamepad>, sim: Res<Sim>, mut next: ResMut<NextState<Screen>>) {
    let live = matches!(sim.0.phase, Phase::Auto | Phase::Teleop);
    if keys.just_pressed(KeyCode::Escape) || (live && pads.iter().any(|p| p.just_pressed(GamepadButton::Start))) {
        next.set(Screen::Paused);
    }
}

/// REEF_SHELL=pause: a match started, then paused a second in, for a screenshot
fn shot_pause(mut frames: Local<u32>, mut sim: ResMut<Sim>, mut next: ResMut<NextState<Screen>>) {
    if super::shot_screen().as_deref() != Some("pause") || *frames > 60 { return }
    *frames += 1;
    if *frames == 1 { sim.0.start(); }
    if *frames == 60 { next.set(Screen::Paused); }
}

fn heading(b: &mut ChildSpawnerCommands, f: &Fonts, s: &str) {
    b.spawn((f.text(s, Face::Barlow(800), 34.0, color::TEXT), Node { margin: UiRect::bottom(Val::Px(12.0)), ..default() }));
}

/// a list's button: the first is the main one
fn item(b: &mut ChildSpawnerCommands, f: &Fonts, label: &str, i: usize, focused: bool, main: bool) {
    let (bg, fg, size) = if main { (color::ACCENT, color::DARK, 24.0) } else { (color::tint(0.08), color::TEXT, 18.0) };
    b.spawn((
        Node { width: Val::Percent(100.0), justify_content: JustifyContent::Center, padding: UiRect::all(Val::Px(12.0)), border: UiRect::all(Val::Px(3.0)), border_radius: radius(10.0), ..default() },
        BackgroundColor(bg), BorderColor::all(if focused { color::tint(0.9) } else { Color::NONE }), Pick(i),
    )).observe(|ev: On<PointerClick>, q: Query<&Pick>, mut c: ResMut<Choice>| {
        if let Ok(p) = q.get(ev.entity) { c.0 = p.0; c.1 = true; c.2 = true; }
    }).observe(|ev: On<PointerOver>, q: Query<&Pick>, mut c: ResMut<Choice>| {
        if let Ok(p) = q.get(ev.entity) { if c.0 != p.0 { c.0 = p.0; c.1 = true; } }
    }).with_children(|t| { t.spawn(f.text(label, Face::Barlow(800), size, fg)); });
}

const PAUSE: [&str; 4] = ["Resume", "Restart match", "Controls", "Main menu"];

#[allow(clippy::too_many_arguments)]
fn pause_input(
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    time: Res<Time>,
    mut rep: Local<NavRepeat>,
    mut c: ResMut<Choice>,
    mut controls: ResMut<ControlsOpen>,
    mut next: ResMut<NextState<Screen>>,
    (sim, settings, mut switch, mut setup, mut menu): (Res<Sim>, Res<Settings>, ResMut<crate::Switch>, ResMut<MatchSetup>, ResMut<super::menu::Menu>),
) {
    let nav = read_nav(&keys, &pads, &mut rep, time.delta_secs());
    let clicked = std::mem::take(&mut c.2);
    // (and not on the press that closed the Controls)
    if controls.0 || controls.is_changed() { return }
    if nav.up && c.0 > 0 { c.0 -= 1; c.1 = true; }
    if nav.down && c.0 + 1 < PAUSE.len() { c.0 += 1; c.1 = true; }
    let menu_button = pads.iter().any(|p| p.just_pressed(GamepadButton::Start));
    if (nav.back || menu_button) && !keys.just_pressed(KeyCode::Backspace) { next.set(Screen::Playing); return }
    if nav.ok || clicked {
        // (the robot you're driving now: F1-F4 may have switched it)
        let team = sim.0.robots.first().map(|r| r.team).unwrap_or(settings.robot_key());
        let alliance = sim.0.robots.first().map(|r| r.alliance).unwrap_or(settings.alliance());
        match c.0 {
            0 => next.set(Screen::Playing),
            1 => {
                *setup = MatchSetup { alliance, wait: false };
                switch.0 = Some(team);
                next.set(Screen::Playing);
            }
            2 => controls.0 = true,
            _ => {
                // (behind the menu, the robot you chose there, waiting)
                *setup = MatchSetup { alliance: settings.alliance(), wait: true };
                switch.0 = Some(settings.robot_key());
                *menu = super::menu::Menu::default();
                next.set(Screen::Menu);
            }
        }
    }
}

fn draw_pause(mut commands: Commands, mut c: ResMut<Choice>, fonts: Res<Fonts>, roots: Query<Entity, With<PauseRoot>>) {
    if !c.1 { return }
    c.1 = false;
    for e in &roots { commands.entity(e).despawn(); }
    let f = fonts.clone();
    let focus = c.0;
    overlay(&mut commands, PauseRoot, 360.0, 20, |b| {
        heading(b, &f, "Paused");
        b.spawn(Node { flex_direction: FlexDirection::Column, row_gap: Val::Px(8.0), ..default() }).with_children(|l| {
            for (i, label) in PAUSE.iter().enumerate() { item(l, &f, label, i, i == focus, i == 0); }
        });
        b.spawn((f.text("Esc / B / Menu: resume", Face::Inter(400), 13.0, color::MUTED), Node { margin: UiRect::top(Val::Px(12.0)), align_self: AlignSelf::Center, ..default() }));
    });
}

/// DESIGN.md's controls: (action, controller, keyboard)
const CONTROLS: [(&str, &str, &str); 17] = [
    ("Drive (field-relative, as the camera sees it)", "Left stick", "W A S D"),
    ("Rotate", "Right stick X", "Q / E"),
    ("Auto-align to the REEF's left / right BRANCH", "LB / RB", "Z / C"),
    ("L4 (holding ALGAE: NET)", "Y", "4 / U"),
    ("L3 (no CORAL: high ALGAE)", "X", "3 / I"),
    ("L2 (no CORAL: low ALGAE)", "B", "2 / O"),
    ("L1 (holding ALGAE: PROCESSOR)", "A", "1 / P"),
    ("Score", "RT", "Space"),
    ("Intake (CORAL or ALGAE, by the mode)", "LT", "Left Shift"),
    ("CORAL mode / ALGAE mode", "D-pad up / down", "R / F"),
    ("Cycle the camera", "D-pad left", "V"),
    ("Turn the camera around", "Right stick click", "T"),
    ("Climb", "Left stick click", "G"),
    ("Switch robot (the match starts over)", "View (Select): next", "F1-F4"),
    ("Start the match (once it's over: play again)", "Menu (Start)", "Enter"),
    ("Restart the match", "Pause menu", "Enter (in a match)"),
    ("Pause", "Menu (Start), in a match", "Esc"),
];

fn controls(
    mut commands: Commands,
    mut open: ResMut<ControlsOpen>,
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    fonts: Res<Fonts>,
    roots: Query<Entity, With<ControlsRoot>>,
) {
    if !open.0 {
        for e in &roots { commands.entity(e).despawn(); }
        return;
    }
    let close = keys.just_pressed(KeyCode::Escape) || keys.just_pressed(KeyCode::Backspace) || pads.iter().any(|p| p.just_pressed(GamepadButton::East));
    if close && !open.is_changed() { open.0 = false; return }
    if !roots.is_empty() { return }
    let f = fonts.clone();
    overlay(&mut commands, ControlsRoot, 860.0, 30, |b| {
        heading(b, &f, "Controls");
        b.spawn(Node { display: Display::Grid, grid_template_columns: vec![GridTrack::flex(1.7), GridTrack::flex(1.0), GridTrack::flex(0.8)], row_gap: Val::Px(3.0), column_gap: Val::Px(12.0), ..default() })
            .with_children(|g| {
                for h in ["Action", "Xbox controller", "Keyboard"] { g.spawn(f.text(h, Face::Inter(600), 13.0, color::MUTED)); }
                for (a, pad, key) in CONTROLS.iter() {
                    g.spawn(f.text(*a, Face::Inter(400), 13.0, color::TEXT));
                    g.spawn(f.text(*pad, Face::Inter(400), 13.0, color::TEXT));
                    g.spawn(f.text(*key, Face::Inter(600), 13.0, color::TEXT));
                }
            });
        b.spawn((f.text("Menus: D-pad / left stick (or the arrows, WASD) to move, left / right to change, A (Enter) to select, B (Esc) to go back. With a mouse, click a button, a value or a ‹ › arrow.", Face::Inter(400), 13.0, color::MUTED), Node { margin: UiRect::top(Val::Px(12.0)), ..default() }));
        b.spawn((f.text("Press B / Esc to close", Face::Inter(400), 13.0, color::MUTED), Node { margin: UiRect::top(Val::Px(8.0)), align_self: AlignSelf::Center, ..default() }));
    });
}
