//! The controls (DESIGN.md): the left stick drives (relative to the camera), the right stick turns;
//! LB / RB auto-align to the REEF's left / right BRANCH (as the camera sees them); Y / X / B / A pick
//! L4 / L3 / L2 / L1 (with no CORAL, X and B take the high and low ALGAE off the REEF; holding an
//! ALGAE, Y is the NET and A the PROCESSOR); RT scores, LT intakes; D-pad up / down: CORAL / ALGAE
//! mode; D-pad left: the next camera; the left stick's click climbs, the right's turns the camera
//! round. On a keyboard: WASD drive, Q / E turn, 1-4 the levels (or Y X B A keys: U I O P), Space
//! scores, Left Shift intakes, Z / C align left / right, R / F CORAL / ALGAE mode, V the camera, T
//! turns it, G climbs. START (or Enter) starts the match; once it's on, or over, it starts it over.

use bevy::prelude::*;
use sim::robot::Command;

use crate::cam::Rig;
use crate::{Sim, You};

pub struct ControlsPlugin;

impl Plugin for ControlsPlugin {
    fn build(&self, app: &mut App) {
        // (not under the menu or the pause menu: shell)
        app.init_resource::<Modes>().add_systems(Update, read.before(crate::step).run_if(crate::shell::driving));
    }
}

#[derive(Resource, Default)]
pub struct Modes { pub algae: bool }

fn dead(v: f32) -> f32 { if v.abs() < 0.08 { 0.0 } else { (v.abs() - 0.08) / 0.92 * v.signum() } }

fn read(keys: Res<ButtonInput<KeyCode>>, pads: Query<&Gamepad>, mut sim: ResMut<Sim>, you: Res<You>, mut rig: ResMut<Rig>, mut modes: ResMut<Modes>, script: Option<Res<crate::shot::Script>>, mut switch: ResMut<crate::Switch>) {
    let pad = pads.iter().next();
    let held = |b: GamepadButton| pad.is_some_and(|g| g.pressed(b));
    let hit = |b: GamepadButton| pad.is_some_and(|g| g.just_pressed(b));
    let axis = |a: GamepadAxis| pad.and_then(|g| g.get(a)).unwrap_or(0.0);
    let k = |c: KeyCode| keys.pressed(c);
    let kh = |c: KeyCode| keys.just_pressed(c);
    // (the stick: up is away from the camera)
    let (mut fx, mut fy) = (dead(axis(GamepadAxis::LeftStickX)), dead(axis(GamepadAxis::LeftStickY)));
    if k(KeyCode::KeyW) { fy += 1.0; }
    if k(KeyCode::KeyS) { fy -= 1.0; }
    if k(KeyCode::KeyD) { fx += 1.0; }
    if k(KeyCode::KeyA) { fx -= 1.0; }
    let mag = fx.hypot(fy).min(1.0);
    let (fx, fy) = if mag > 0.0 { let n = fx.hypot(fy); (fx / n * mag * mag, fy / n * mag * mag) } else { (0.0, 0.0) };
    let mut turn = -dead(axis(GamepadAxis::RightStickX));
    if k(KeyCode::KeyQ) { turn += 1.0; }
    if k(KeyCode::KeyE) { turn -= 1.0; }
    let turn = turn.clamp(-1.0, 1.0);
    // (the robot: F1-F4, or Select to go on to the next; the match starts over with it)
    let keys_robot = [KeyCode::F1, KeyCode::F2, KeyCode::F3, KeyCode::F4];
    for (i, key) in keys_robot.iter().enumerate() {
        if kh(*key) && i < sim::robots::ALL.len() { switch.0 = Some(sim::robots::ALL[i].0); }
    }
    if hit(GamepadButton::Select) {
        let now = sim.0.robots.get(you.0).map(|r| r.team).unwrap_or("");
        let i = sim::robots::ALL.iter().position(|r| r.0 == now).map(|i| (i + 1) % sim::robots::ALL.len()).unwrap_or(0);
        switch.0 = Some(sim::robots::ALL[i].0);
    }
    // (START / Enter: the match begins; started already, or over, it starts over with the same robot.
    // While it's on, START opens the pause menu instead, which can restart it: shell/pause.rs)
    let live = matches!(sim.0.phase, sim::world::Phase::Auto | sim::world::Phase::Teleop);
    if (hit(GamepadButton::Start) && !live) || kh(KeyCode::Enter) || kh(KeyCode::NumpadEnter) {
        if sim.0.phase == sim::world::Phase::Pre { sim.0.start(); }
        else if let Some(r) = sim.0.robots.get(you.0) { switch.0 = Some(r.team); }
    }
    if hit(GamepadButton::DPadUp) || kh(KeyCode::KeyR) { modes.algae = false; }
    if hit(GamepadButton::DPadDown) || kh(KeyCode::KeyF) { modes.algae = true; }
    if hit(GamepadButton::DPadLeft) || kh(KeyCode::KeyV) { rig.cycle(); }
    if hit(GamepadButton::RightThumb) || kh(KeyCode::KeyT) { rig.flip = !rig.flip; rig.snap = true; }
    let level = if hit(GamepadButton::North) || kh(KeyCode::Digit4) || kh(KeyCode::KeyU) { Some(4) }
        else if hit(GamepadButton::West) || kh(KeyCode::Digit3) || kh(KeyCode::KeyI) { Some(3) }
        else if hit(GamepadButton::East) || kh(KeyCode::Digit2) || kh(KeyCode::KeyO) { Some(2) }
        else if hit(GamepadButton::South) || kh(KeyCode::Digit1) || kh(KeyCode::KeyP) { Some(1) } else { None };
    let trig = |b: GamepadButton| pad.and_then(|g| g.get(b)).unwrap_or(0.0) > 0.35;
    let mut c = Command {
        intake: trig(GamepadButton::LeftTrigger2) || k(KeyCode::ShiftLeft),
        score: trig(GamepadButton::RightTrigger2) || k(KeyCode::Space),
        level,
        algae_mode: modes.algae,
        climb: hit(GamepadButton::LeftThumb) || kh(KeyCode::KeyG),
        ..default()
    };
    let w = &mut sim.0;
    let Some(r) = w.robots.get(you.0) else { return };
    let (f, right) = rig.axes();
    let v = (f * fy + right * fx) * r.max_speed;
    c.vx = v.x;
    c.vz = v.z;
    c.omega = turn * r.max_omega * 0.8;
    // (LB / RB: auto-align; the driver's stick still adds a nudge)
    let left = held(GamepadButton::LeftTrigger) || k(KeyCode::KeyZ);
    let right_b = held(GamepadButton::RightTrigger) || k(KeyCode::KeyC);
    if left || right_b {
        let (ax, az, aw) = w.align(you.0, right, left);
        c.vx = ax + c.vx * 0.2;
        c.vz = az + c.vz * 0.2;
        c.omega = aw;
    }
    // (a scripted run, for checking without a person: crate::shot)
    if let Some(s) = script { s.apply(w.time, &mut c, w, you.0, right); }
    w.robots[you.0].cmd = c;
}
