//! The look (ported and adapted from REBUILT native's app): the arena's light and the graphics
//! presets, the venue round the field, the floors, the field's elements as they are, the robots'
//! materials, bumpers and details, and the hits' dust and sparks. Drawn only: nothing here touches
//! the simulation. view.rs still draws the colliders and the robots' CAD; this dresses them.
//!
//! For screenshots: REEF_SHOT_POS=<x>,<y>,<z> and REEF_SHOT_LOOK=<x>,<y>,<z> put the camera there,
//! looking there (world frame, m), whatever camera mode it's in.

pub mod arena;
pub mod bevel;
pub mod bumpers;
pub mod details;
pub mod dressing;
pub mod effects;
pub mod floor;
pub mod geom;
pub mod gfx;
pub mod materials;
pub mod venue;

use bevy::prelude::*;

/// the preset, for a settings menu to set
#[allow(unused_imports)]
pub use gfx::Gfx;

pub struct LookPlugin;

impl Plugin for LookPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((gfx::GfxPlugin, arena::ArenaPlugin, materials::MaterialsPlugin, bevel::BevelPlugin, floor::FloorPlugin, venue::VenuePlugin, dressing::DressingPlugin, bumpers::BumpersPlugin, details::DetailsPlugin, effects::EffectsPlugin));
        if std::env::var("REEF_SHOT_POS").is_ok() { app.add_systems(PostUpdate, shot_camera.after(TransformSystems::Propagate)); }
    }
}

fn vec3_env(k: &str) -> Option<Vec3> {
    let v: Vec<f32> = std::env::var(k).ok()?.split(',').filter_map(|x| x.trim().parse().ok()).collect();
    (v.len() == 3).then(|| Vec3::new(v[0], v[1], v[2]))
}

/// REEF_SHOT_POS / REEF_SHOT_LOOK: the camera put there (after the camera's own placing, its
/// transform and the one it's drawn from both)
fn shot_camera(mut cams: Query<(&mut Transform, &mut GlobalTransform), With<crate::cam::MainCam>>) {
    let (Some(p), Some(l)) = (vec3_env("REEF_SHOT_POS"), vec3_env("REEF_SHOT_LOOK").or(Some(Vec3::ZERO))) else { return };
    for (mut t, mut g) in &mut cams {
        *t = Transform::from_translation(p).looking_at(l, Vec3::Y);
        *g = GlobalTransform::from(*t);
    }
}
