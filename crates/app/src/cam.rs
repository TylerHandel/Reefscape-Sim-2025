//! The cameras (after REBUILT's camera.rs, itself the browser game's cameras.js CameraRig):
//! - Driver Station: your eyes at the glass of your DRIVER STATION, behind your ALLIANCE WALL,
//!   turning to keep your robot in view. Driving is field-centric, as a real driver's: up on the
//!   stick is always straight downfield, away from your ALLIANCE WALL.
//! - Follow: behind your robot and above it, toward your own wall (it doesn't turn with the robot;
//!   near the wall it rises over it rather than going behind it).
//! - Robot Chase: behind your robot as it faces, turning with it.
//! - Overhead: straight down on the whole field, downfield up the screen.
//! - Broadcast: high in the stands on the field's long side, panning with your robot.
//!
//! In every view but the Driver Station's, up on the stick drives away from the camera (toward your
//! robot); Overhead's up is up the screen. D-pad left (V) cycles them; the right stick's click (T)
//! turns the view round 180 degrees: the same shot from the other side of your robot, and the
//! drive turns with it (the Driver Station's: from straight across the field, at the other
//! ALLIANCE WALL; up on the stick is then toward your own wall).
//!
//! (screenshots: REEF_SHOT_CAMERA=driver|follow|chase|overhead|broadcast starts in that one,
//! REEF_SHOT_FLIP=1 turned round, REEF_DS=1|2|3 the DRIVER STATION; REEF_SHOT_EYE as before)

use bevy::prelude::*;
use sim::field::{Alliance, HL, HW, IN};

use crate::shell::Screen;
use crate::{Sim, You};

pub struct CamPlugin;

impl Plugin for CamPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Rig>()
            .add_systems(Startup, (spawn, from_env))
            .add_systems(Update, name_toast)
            .add_systems(PostUpdate, place.before(TransformSystems::Propagate));
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode { Driver, Follow, Chase, Overhead, Broadcast }
pub const MODES: [Mode; 5] = [Mode::Driver, Mode::Follow, Mode::Chase, Mode::Overhead, Mode::Broadcast];

impl Mode {
    pub fn name(self) -> &'static str {
        match self { Mode::Driver => "Driver Station", Mode::Follow => "Follow", Mode::Chase => "Robot Chase", Mode::Overhead => "Overhead", Mode::Broadcast => "Broadcast" }
    }
    pub fn key(self) -> &'static str {
        match self { Mode::Driver => "driver", Mode::Follow => "follow", Mode::Chase => "chase", Mode::Overhead => "overhead", Mode::Broadcast => "broadcast" }
    }
    pub fn from_key(k: &str) -> Option<Mode> { MODES.into_iter().find(|m| m.key() == k.trim().to_ascii_lowercase()) }
}

/// The DRIVER STATIONS (2025 manual 5.6.1; field CAD): 3 across each ALLIANCE WALL's straight part
/// between its CORAL STATIONS (fy 1.27 m to 6.78 m, where the CORAL STATIONS' faces meet the wall:
/// 216.7 in), so each is 72 in wide (its shelf 69 in) and DS 2's middle is the wall's. DS 1 is the
/// drivers' left. A diamond plate base 3 ft 3/4 in tall, the transparent sheet on it 3 ft 6 in, up
/// to the wall's top rail (sim::field::WALL_H, 78.75 in).
pub const DS_W: f32 = 72.0 * IN;
pub const DS_BASE_H: f32 = 36.75 * IN;
/// m across the field (world z) from the middle of `alliance`'s DS 1, 2, 3
pub fn ds_z(alliance: Alliance, ds: usize) -> f32 {
    let s = if alliance == Alliance::Blue { 1.0 } else { -1.0 };
    // (blue looks down +x: its left, DS 1, is -z)
    s * (ds.clamp(1, 3) as f32 - 2.0) * DS_W
}
/// the driver's eyes: m behind the ALLIANCE WALL's face (its panels 0.1 m thick, then a hand's
/// width to the glass) and over the carpet
const DS_EYE_BACK: f32 = 0.1 + 0.2;
const DS_EYE_H: f32 = 1.65;
/// how far out the Follow camera goes (world |x|): the ALLIANCE WALLS' face
const FOLLOW_X: f32 = HL - 0.05;

#[derive(Resource)]
pub struct Rig {
    pub mode: Mode,
    pub flip: bool,
    /// where the camera is and what it looks at, this frame (smoothed)
    pub pos: Vec3,
    pub look: Vec3,
    pub up: Vec3,
    /// your robot, as the camera last saw it
    pub target: Vec3,
    /// the camera's side: your robot's ALLIANCE
    pub alliance: Alliance,
    /// your DRIVER STATION: 1, 2 or 3
    pub ds: usize,
    pub snap: bool,
    /// each camera's field of view times this (the Field of view setting: shell/settings.rs)
    pub fov_scale: f32,
    /// s since the camera was changed (its name shown a moment)
    changed: f32,
}
impl Default for Rig {
    fn default() -> Self {
        Rig { mode: Mode::Driver, flip: false, pos: Vec3::new(-10.0, 2.0, 0.0), look: Vec3::ZERO, up: Vec3::Y, target: Vec3::ZERO, alliance: Alliance::Blue, ds: 2, snap: true, fov_scale: 1.0, changed: 0.0 }
    }
}
impl Rig {
    /// the next camera (D-pad left / V)
    pub fn cycle(&mut self) { self.cycle_by(1); }
    pub fn cycle_by(&mut self, dir: i32) {
        let i = MODES.iter().position(|m| *m == self.mode).unwrap_or(0) as i32;
        self.mode = MODES[(i + dir).rem_euclid(MODES.len() as i32) as usize];
        self.snap = true;
        self.changed = 0.0;
    }
    /// turned round (the right stick's click / T)
    pub fn toggle_flip(&mut self) { self.flip = !self.flip; self.snap = true; self.changed = 0.0; }

    /// Which way up on the stick drives (a level unit vector in the world), and right of it:
    /// field-centric from your wall in the Driver Station, up the screen Overhead, else away from
    /// the camera toward your robot.
    pub fn axes(&self) -> (Vec3, Vec3) {
        let s = if self.alliance == Alliance::Blue { 1.0 } else { -1.0 };
        let f = match self.mode {
            Mode::Driver => Vec3::new(if self.flip { -s } else { s }, 0.0, 0.0),
            Mode::Overhead => Vec3::new(self.up.x, 0.0, self.up.z),
            _ => {
                let mut d = Vec3::new(self.target.x - self.pos.x, 0.0, self.target.z - self.pos.z);
                // (right under the camera: the way it looks instead)
                if d.length() < 0.6 { d = Vec3::new(self.look.x - self.pos.x, 0.0, self.look.z - self.pos.z); }
                d
            }
        };
        let f = f.normalize_or(Vec3::X);
        (f, Vec3::new(-f.z, 0.0, f.x))
    }

    /// Where the camera wants to be for the robot at `rp` facing `f` (level, unit): its eye, what it
    /// looks at, its fov (vertical, degrees)
    fn aim(&self, rp: Vec3, f: Vec3) -> (Vec3, Vec3, f32) {
        let s = if self.alliance == Alliance::Blue { 1.0f32 } else { -1.0 };
        let (mut p, mut l, fov) = match self.mode {
            Mode::Driver => {
                // (turned round: from straight across the field, behind the other wall)
                let s = if self.flip { -s } else { s };
                let p = Vec3::new(-s * (HL + DS_EYE_BACK), DS_EYE_H, ds_z(self.alliance, self.ds));
                (p, Vec3::new(rp.x + s * 1.0, 0.25, rp.z), 55.0)
            }
            Mode::Follow => (Vec3::new(rp.x - s * 3.4, 2.9, rp.z), Vec3::new(rp.x + s * 1.5, 0.3, rp.z), 60.0),
            Mode::Chase => (rp - f * 2.6 + Vec3::Y * (1.9 - rp.y), rp + f * 2.5 + Vec3::Y * (0.5 - rp.y), 65.0),
            // (high enough for the field's whole length up the screen)
            Mode::Overhead => (Vec3::new(-s * 1.0, 18.0, 0.001), Vec3::ZERO, 55.0),
            Mode::Broadcast => (Vec3::new(rp.x * 0.35, 7.5, HW + 7.5), Vec3::new(rp.x * 0.5, 0.0, rp.z * 0.2), 50.0),
        };
        // turned around: the same shot from the other side of the robot (the Driver Station's done)
        if self.flip && !matches!(self.mode, Mode::Overhead | Mode::Driver) {
            p.x = 2.0 * rp.x - p.x; p.z = 2.0 * rp.z - p.z;
            l.x = 2.0 * rp.x - l.x; l.z = 2.0 * rp.z - l.z;
        }
        // (Follow, up high, stays over the field: past an ALLIANCE WALL it would look down through
        // the team signs over the Driver Stations; near the wall it rises over it instead, like a
        // crane. Robot Chase, lower, goes no further out than a driver's eyes behind the wall, under
        // the signs, or the guardrails, short of the venue round the field (the HUMAN PLAYERS, the
        // stands): the cutaway clears the wall or the CORAL STATION it's then behind)
        if self.mode == Mode::Follow && p.x.abs() > FOLLOW_X {
            let o = p.x.abs() - FOLLOW_X;
            p.x = p.x.signum() * FOLLOW_X;
            p.y += 0.6 * o;
        }
        if self.mode == Mode::Chase {
            p.x = p.x.clamp(-(HL + DS_EYE_BACK), HL + DS_EYE_BACK);
            p.z = p.z.clamp(-(HW + 0.1), HW + 0.1);
        }
        (p, l, fov)
    }
}

#[derive(Component)]
pub struct MainCam;

/// the camera's name, a moment after it's changed
#[derive(Component)]
struct Toast;

fn spawn(mut commands: Commands) {
    commands.spawn((Camera3d::default(), MainCam, Projection::Perspective(PerspectiveProjection { fov: 55f32.to_radians(), near: 0.05, ..default() }), Transform::from_xyz(-10.0, 2.0, 0.0).looking_at(Vec3::ZERO, Vec3::Y)));
    commands.spawn(Node { position_type: PositionType::Absolute, top: Val::Px(64.0), width: Val::Percent(100.0), justify_content: JustifyContent::Center, ..default() }).with_children(|n| {
        n.spawn((Text::new(""), TextFont { font_size: bevy::text::FontSize::Px(18.0), ..default() }, TextColor(Color::srgba(0.92, 0.94, 0.98, 0.0)), Toast));
    });
}

/// (screenshots and checks: the camera to start in)
fn from_env(mut rig: ResMut<Rig>) {
    if let Some(m) = std::env::var("REEF_SHOT_CAMERA").ok().and_then(|k| Mode::from_key(&k)) { rig.mode = m; }
    if std::env::var("REEF_SHOT_FLIP").is_ok_and(|v| v == "1") { rig.flip = true; }
    if let Some(d) = std::env::var("REEF_DS").ok().and_then(|v| v.trim().parse::<usize>().ok()) { rig.ds = d.clamp(1, 3); }
}

fn name_toast(mut rig: ResMut<Rig>, time: Res<Time>, mut toast: Query<(&mut Text, &mut TextColor), With<Toast>>, screen: Res<State<Screen>>) {
    // (not behind the menu: from when the match is on)
    if *screen.get() == Screen::Menu { rig.changed = 0.0; } else { rig.changed += time.delta_secs(); }
    let Ok((mut text, mut color)) = toast.single_mut() else { return };
    let a = if *screen.get() == Screen::Menu { 0.0 } else { (1.0 - (rig.changed - 1.2) / 0.4).clamp(0.0, 1.0) };
    if a > 0.0 {
        let name = if rig.mode == Mode::Driver { format!("{} {}", rig.mode.name(), rig.ds) } else { rig.mode.name().to_string() };
        let s = if rig.flip { format!("{name} (turned round)") } else { name };
        if text.0 != s { text.0 = s; }
    }
    if (color.0.alpha() - a).abs() > 1e-3 { color.0.set_alpha(a); }
}

#[allow(clippy::too_many_arguments)]
pub fn place(mut cams: Query<(&mut Transform, &mut Projection), With<MainCam>>, mut rig: ResMut<Rig>, sim: Res<Sim>, you: Res<You>, time: Res<Time>, screen: Res<State<Screen>>, mut menu_yaw: Local<f32>) {
    let Ok((mut t, mut proj)) = cams.single_mut() else { return };
    // behind the menu: the whole field, circling slowly (REBUILT's camera.rs)
    if *screen.get() == Screen::Menu {
        *menu_yaw += 0.04 * time.delta_secs();
        let eye = Quat::from_euler(EulerRot::YXZ, -0.6 + *menu_yaw, -0.55, 0.0) * Vec3::new(0.0, 0.0, 14.0);
        *t = Transform::from_translation(eye).looking_at(Vec3::ZERO, Vec3::Y);
        rig.snap = true;
        set_fov(&mut proj, 55.0);
        return;
    }
    let w = &sim.0;
    let Some(r) = w.robots.get(you.0) else { return };
    let b = &w.physics.bodies[r.body];
    let rp = b.translation();
    let f = *b.rotation() * Vec3::X;
    let fl = Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::X);
    rig.alliance = r.alliance;
    rig.target = rp;
    let (pos, look, fov) = rig.aim(rp, fl);
    // (REEF_SHOT_EYE=<forward>,<up>,<right>: m from your robot, its frame, looking at it)
    let (pos, look, eye) = match std::env::var("REEF_SHOT_EYE").ok().map(|v| v.split(',').filter_map(|x| x.trim().parse::<f32>().ok()).collect::<Vec<_>>()) {
        Some(k) if k.len() == 3 => {
            let right = Vec3::new(-f.z, 0.0, f.x);
            let at = std::env::var("REEF_SHOT_AT").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.4);
            (rp + f * k[0] + Vec3::Y * k[1] + right * k[2], rp + Vec3::Y * at + f * 0.3, true)
        }
        _ => (pos, look, false),
    };
    let k = if rig.snap || eye { 1.0 } else { 1.0 - (-time.delta_secs() * if rig.mode == Mode::Chase { 8.0 } else { 6.0 }).exp() };
    rig.snap = false;
    rig.pos = rig.pos.lerp(pos, k);
    rig.look = rig.look.lerp(look, k);
    let s = if r.alliance == Alliance::Blue { 1.0f32 } else { -1.0 };
    // (overhead: downfield up the screen)
    rig.up = if rig.mode == Mode::Overhead && !eye { Vec3::new(if rig.flip { -s } else { s }, 0.0, 0.0) } else { Vec3::Y };
    *t = Transform::from_translation(rig.pos).looking_at(rig.look, rig.up);
    set_fov(&mut proj, fov * rig.fov_scale);
}

/// the camera's vertical field of view, degrees
fn set_fov(proj: &mut Projection, deg: f32) {
    if let Projection::Perspective(pp) = proj {
        let f = deg.clamp(20.0, 120.0).to_radians();
        if (pp.fov - f).abs() > 1e-4 { pp.fov = f; }
    }
}
