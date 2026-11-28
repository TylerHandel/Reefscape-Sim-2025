//! The cameras: from your Driver Station, following your robot, over the field, and from the side
//! (D-pad left cycles them; the right stick's click turns the view round).

use bevy::prelude::*;
use sim::field::Alliance;

use crate::{Sim, You};

pub struct CamPlugin;

impl Plugin for CamPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Rig>().add_systems(Startup, spawn).add_systems(PostUpdate, place.before(TransformSystems::Propagate));
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Mode { Driver, Follow, Overhead, Side }
pub const MODES: [Mode; 4] = [Mode::Driver, Mode::Follow, Mode::Overhead, Mode::Side];

#[derive(Resource)]
pub struct Rig { pub mode: Mode, pub flip: bool, pub pos: Vec3, pub look: Vec3, pub snap: bool }
impl Default for Rig { fn default() -> Self { Rig { mode: Mode::Driver, flip: false, pos: Vec3::new(-10.0, 2.0, 0.0), look: Vec3::ZERO, snap: true } } }
impl Rig {
    pub fn cycle(&mut self) { let i = MODES.iter().position(|m| *m == self.mode).unwrap_or(0); self.mode = MODES[(i + 1) % MODES.len()]; self.snap = true; }
    /// the camera's level forward and right
    pub fn axes(&self) -> (Vec3, Vec3) {
        let f = Vec3::new(self.look.x - self.pos.x, 0.0, self.look.z - self.pos.z).normalize_or(Vec3::X);
        (f, Vec3::new(-f.z, 0.0, f.x))
    }
}

#[derive(Component)]
pub struct MainCam;

fn spawn(mut commands: Commands) {
    commands.spawn((Camera3d::default(), MainCam, Projection::Perspective(PerspectiveProjection { fov: 55f32.to_radians(), ..default() }), Transform::from_xyz(-10.0, 2.0, 0.0).looking_at(Vec3::ZERO, Vec3::Y)));
}

fn place(mut cams: Query<&mut Transform, With<MainCam>>, mut rig: ResMut<Rig>, sim: Res<Sim>, you: Res<You>, time: Res<Time>) {
    let Ok(mut t) = cams.single_mut() else { return };
    let w = &sim.0;
    let Some(r) = w.robots.get(you.0) else { return };
    let b = &w.physics.bodies[r.body];
    let rp = b.translation();
    let f = *b.rotation() * Vec3::X;
    let s = if r.alliance == Alliance::Blue { 1.0f32 } else { -1.0 };
    let s = if rig.flip { -s } else { s };
    let (pos, look) = match rig.mode {
        // (behind the ALLIANCE WALL, at a driver's eye)
        Mode::Driver => (Vec3::new(-s * (sim::field::HL + 0.9), 1.75, rp.z * 0.25), Vec3::new(rp.x * 0.6 - s * 2.0, 0.4, rp.z * 0.6)),
        Mode::Follow => {
            let back = if rig.flip { f } else { -f };
            (rp + back * 2.6 + Vec3::Y * 1.9, rp + Vec3::Y * 0.5 - back * 1.2)
        }
        Mode::Overhead => (Vec3::new(rp.x * 0.3, 15.0, 0.01), Vec3::new(rp.x * 0.3, 0.0, 0.0)),
        Mode::Side => (Vec3::new(rp.x * 0.5, 6.5, if rig.flip { -1.0 } else { 1.0 } * (sim::field::HW + 6.0)), Vec3::new(rp.x * 0.5, 0.3, 0.0)),
    };
    // (REEF_SHOT_EYE=<forward>,<up>,<right>: m from your robot, its frame, looking at it)
    let (pos, look) = match std::env::var("REEF_SHOT_EYE").ok().map(|v| v.split(',').filter_map(|x| x.trim().parse::<f32>().ok()).collect::<Vec<_>>()) {
        Some(k) if k.len() == 3 => {
            let right = Vec3::new(-f.z, 0.0, f.x);
            let at = std::env::var("REEF_SHOT_AT").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.4);
            (rp + f * k[0] + Vec3::Y * k[1] + right * k[2], rp + Vec3::Y * at + f * 0.3)
        }
        _ => (pos, look),
    };
    let k = if rig.snap { 1.0 } else { 1.0 - (-time.delta_secs() * 6.0).exp() };
    rig.snap = false;
    rig.pos = rig.pos.lerp(pos, k);
    rig.look = rig.look.lerp(look, k);
    let up = if rig.mode == Mode::Overhead { Vec3::new(s, 0.0, 0.0) } else { Vec3::Y };
    *t = Transform::from_translation(rig.pos).looking_at(rig.look, up);
}
