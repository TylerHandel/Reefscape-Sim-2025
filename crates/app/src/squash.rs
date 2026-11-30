//! The ALGAE drawn as the sim squashes it: each place it's pressed (sim's algae.rs `Patch`: where,
//! which way, how deep, how wide) flattened onto what presses it, the flat's edge eased back into the
//! round, its normals turned with it. A ball nothing presses is the plain sphere. Each ALGAE has its
//! own mesh (view.rs), rewritten only while it's pressed and once more when it's let go.

use bevy::mesh::VertexAttributeValues;
use bevy::prelude::*;
use sim::pieces::{self, Kind};

use crate::view::PieceView;
use crate::Sim;

pub struct SquashPlugin;
impl Plugin for SquashPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(PostUpdate, squash);
    }
}

/// The sphere every ALGAE's mesh is made from: its vertices' directions (unit, ball's frame)
#[derive(Resource)]
pub struct Ball { dirs: Vec<Vec3> }

/// An ALGAE's mesh: drawn squashed last frame
#[derive(Component, Default)]
pub struct Squashed(bool);

/// the ALGAE's mesh: fine enough that a flat's edge reads as a curve (an icosphere: 10242 vertices,
/// about 8 mm apart)
pub fn ball_mesh() -> (Mesh, Ball) {
    let m: Mesh = Sphere::new(pieces::ALGAE_R).mesh().ico(5).expect("icosphere");
    let dirs = match m.attribute(Mesh::ATTRIBUTE_POSITION) {
        Some(VertexAttributeValues::Float32x3(v)) => v.iter().map(|p| Vec3::from_array(*p).normalize()).collect(),
        _ => Vec::new(),
    };
    (m, Ball { dirs })
}

fn squash(sim: Res<Sim>, ball: Option<Res<Ball>>, mut meshes: ResMut<Assets<Mesh>>, mut q: Query<(&PieceView, &Mesh3d, &mut Squashed)>) {
    let Some(ball) = ball else { return };
    let w = &sim.0;
    for (v, mesh, mut was) in &mut q {
        let Some(p) = w.pieces.get(v.0) else { continue };
        if p.kind != Kind::Algae { continue }
        let patches = w.soft.patches(p.body);
        if patches.is_empty() && !was.0 { continue }
        let Some(b) = w.physics.bodies.get(p.body) else { continue };
        // (each patch in the ball's frame: its normal, how far out the flat is, its two ways and
        // half-widths)
        let inv = b.rotation().inverse();
        let flats: Vec<(Vec3, f32, Vec3, Vec3, f32, f32)> = patches.iter().filter(|f| f.depth > 1e-4).map(|f| {
            let n = (inv * f.normal).normalize();
            let a = inv * f.along;
            let a = (a - n * a.dot(n)).normalize_or_zero();
            let c = n.cross(a);
            (n, pieces::ALGAE_R - f.depth, a, c, f.half[0].max(0.005), f.half[1].max(0.005))
        }).collect();
        let Some(mut m) = meshes.get_mut(&mesh.0) else { continue };
        let mut pos = Vec::with_capacity(ball.dirs.len());
        let mut nrm = Vec::with_capacity(ball.dirs.len());
        for d in &ball.dirs {
            let mut x = *d * pieces::ALGAE_R;
            let mut n = *d;
            for &(fn_, h, a, c, ha, hc) in &flats {
                let s = x.dot(fn_);
                if s <= h { continue }
                // (inside the flat's ellipse: pushed onto it; past its edge, eased back to the round
                // (the skin pulled over the edge, as a pressed ball's is))
                let r = x - fn_ * s;
                let e = ((r.dot(a) / ha).powi(2) + (r.dot(c) / hc).powi(2)).sqrt();
                let k = 1.0 - smooth(1.0, 1.35, e);
                if k <= 0.0 { continue }
                x -= fn_ * (s - h) * k;
                n = n.lerp(fn_, k).normalize_or_zero();
            }
            pos.push(x.to_array());
            nrm.push(n.to_array());
        }
        m.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
        m.insert_attribute(Mesh::ATTRIBUTE_NORMAL, nrm);
        was.0 = !flats.is_empty();
    }
}

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
