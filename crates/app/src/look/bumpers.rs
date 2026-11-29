//! The robots' bumpers (after REBUILT native's bumpers.rs and its fabric): drawn as what they are,
//! not view.rs's four boxes: two pool noodles stacked on the frame's plywood, wrapped in cordura in
//! the alliance's color, round the frame's corners, the team's number in white on every side long
//! enough for it (rules: 4 in tall). The cloth has its weave, seams and a season's rubs
//! (assets/shaders/fabric.wesl, from Medium up). Where a robot's hit hard (its speed jerked by a
//! wall), the foam dents in at the side it was hit on, up to a couple of cm, and springs back out
//! over a quarter of a second (drawn only). REEF_COLLIDERS=1 keeps view.rs's boxes.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::pbr::ExtendedMaterial;
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat;
use sim::field::Alliance;
use sim::robot::{BUMPER_T, BUMPER_Y0, BUMPER_Y1};

use super::materials::{Fabric, FabricMaterial, Look};
use crate::view::ColliderView;
use crate::Sim;

pub struct BumpersPlugin;

impl Plugin for BumpersPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(PostUpdate, (wrap, dent.before(TransformSystems::Propagate)));
    }
}

// ------------------------------------------------------------------ numbers

/// A digit's strokes (polylines, in a box 0.62 wide and 1 tall, y down), as a plain bold sans
fn strokes(d: char) -> Vec<Vec<Vec2>> {
    let arc = |c: Vec2, r: Vec2, a0: f32, a1: f32| -> Vec<Vec2> {
        let n = 14;
        (0..=n).map(|k| { let a = (a0 + (a1 - a0) * k as f32 / n as f32).to_radians(); c + Vec2::new(r.x * a.cos(), -r.y * a.sin()) }).collect()
    };
    let w = 0.62;
    let p = |x: f32, y: f32| Vec2::new(x * w, y);
    let sx = |r: f32| Vec2::new(r * w, r);
    match d {
        '0' => vec![arc(p(0.5, 0.5), Vec2::new(0.42 * w, 0.42), 0.0, 360.0)],
        '1' => vec![vec![p(0.2, 0.22), p(0.6, 0.08), p(0.6, 0.92)]],
        '2' => { let mut a = arc(p(0.5, 0.3), sx(0.22) * Vec2::new(1.6, 1.0), 160.0, -30.0); a.extend([p(0.1, 0.92), p(0.92, 0.92)]); vec![a] }
        '3' => vec![arc(p(0.47, 0.29), Vec2::new(0.36 * w, 0.21), 160.0, -90.0), arc(p(0.47, 0.7), Vec2::new(0.42 * w, 0.22), 90.0, -160.0)],
        '4' => vec![vec![p(0.72, 0.92), p(0.72, 0.08), p(0.06, 0.66), p(0.94, 0.66)]],
        '5' => { let mut a = vec![p(0.86, 0.08), p(0.2, 0.08), p(0.14, 0.45)]; a.extend(arc(p(0.47, 0.64), Vec2::new(0.4 * w, 0.28), 135.0, -150.0)); vec![a] }
        '6' => vec![arc(p(0.5, 0.66), Vec2::new(0.4 * w, 0.26), 0.0, 360.0), vec![p(0.78, 0.08), p(0.13, 0.62)]],
        '7' => vec![vec![p(0.06, 0.08), p(0.94, 0.08), p(0.36, 0.92)]],
        '8' => vec![arc(p(0.5, 0.29), Vec2::new(0.34 * w, 0.21), 0.0, 360.0), arc(p(0.5, 0.7), Vec2::new(0.41 * w, 0.22), 0.0, 360.0)],
        '9' => vec![arc(p(0.5, 0.34), Vec2::new(0.4 * w, 0.26), 0.0, 360.0), vec![p(0.87, 0.38), p(0.22, 0.92)]],
        _ => vec![],
    }
}

/// how a digit's strokes are: thickness (of its height), the width a digit takes, the gap between
const STROKE: f32 = 0.16;
const ADVANCE: f32 = 0.62;
const GAP: f32 = 0.14;

/// a number's width, for its height
pub fn text_width(text: &str, h: f32) -> f32 { let n = text.chars().count() as f32; h * (n * ADVANCE + (n - 1.0).max(0.0) * GAP) }

/// A number drawn into an RGBA8 image (w px across) at (x0, y0) px, its top left, h px tall, in fg
/// (antialiased)
pub fn draw_text(px: &mut [u8], w: usize, x0: f32, y0: f32, h: f32, text: &str, fg: [u8; 3]) {
    let rows = px.len() / 4 / w;
    let mut x = x0;
    for ch in text.chars() {
        let segs: Vec<(Vec2, Vec2)> = strokes(ch).iter().flat_map(|l| l.windows(2).map(|s| (s[0], s[1])).collect::<Vec<_>>()).collect();
        let (bx0, bx1) = ((x - 0.1 * h).floor().max(0.0) as usize, ((x + (ADVANCE + 0.1) * h).ceil() as usize).min(w));
        let (by0, by1) = ((y0 - 0.1 * h).floor().max(0.0) as usize, ((y0 + 1.1 * h).ceil() as usize).min(rows));
        for py in by0..by1 { for pxx in bx0..bx1 {
            let q = Vec2::new((pxx as f32 + 0.5 - x) / h, (py as f32 + 0.5 - y0) / h);
            let d = segs.iter().map(|(a, b)| {
                let ab = *b - *a;
                let t = ((q - *a).dot(ab) / ab.length_squared().max(1e-9)).clamp(0.0, 1.0);
                (q - (*a + ab * t)).length()
            }).fold(f32::INFINITY, f32::min);
            let k = ((STROKE / 2.0 - d) * h + 0.5).clamp(0.0, 1.0);
            if k <= 0.0 { continue }
            let i = (py * w + pxx) * 4;
            for c in 0..3 { px[i + c] = (fg[c] as f32 * k + px[i + c] as f32 * (1.0 - k)).round() as u8; }
        } }
        x += (ADVANCE + GAP) * h;
    }
}

// ------------------------------------------------------------------ the bumpers

/// the image's px size (m)
const PX: f32 = 0.0012;
/// the numbers' height (m): the rules' 4 in, a little over
const NUMBER_H: f32 = 0.104;

/// the fabric's colors (sRGB), by alliance
fn cloth(a: Alliance) -> [u8; 3] { if a == Alliance::Blue { [0x14, 0x3c, 0xb4] } else { [0xc0, 0x16, 0x16] } }

/// A bumper's ring round a frame hl x hw (half sizes), in the robot's frame (x forward, y up): its
/// mesh (uvs: along it, round the front of the noodles, and down it), and its image
fn ring(hl: f32, hw: f32, a: Alliance, team: &str) -> (Mesh, Image) {
    let (y0, y1) = (BUMPER_Y0, BUMPER_Y1);
    let hgt = y1 - y0;
    let bt = BUMPER_T;
    // the profile (out from the frame, height): the top's edge rounded over, the two noodles'
    // bulges down the front, the bottom's edge
    let mut prof: Vec<Vec2> = Vec::new();
    let e = 0.012;
    prof.push(Vec2::new(0.0, y1));
    prof.push(Vec2::new(bt - 0.03, y1));
    for k in 0..=4 { let a = std::f32::consts::FRAC_PI_2 * k as f32 / 4.0; prof.push(Vec2::new(bt - 0.03 + 0.03 * a.sin(), y1 - 0.03 * (1.0 - a.cos()))); }
    let n = 24;
    for k in 1..n {
        let t = k as f32 / n as f32;
        let y = y1 - 0.03 - t * (hgt - 0.06);
        // (two noodles: full out at a quarter and three quarters, pulled in between)
        let tt = (y1 - y) / hgt;
        let r = bt - e * (1.0 - (2.0 * std::f32::consts::PI * tt).sin().abs().sqrt());
        prof.push(Vec2::new(r.min(bt), y));
    }
    for k in 0..=4 { let a = std::f32::consts::FRAC_PI_2 * k as f32 / 4.0; prof.push(Vec2::new(bt - 0.03 + 0.03 * a.cos(), y0 + 0.03 * (1.0 - a.sin()))); }
    prof.push(Vec2::new(0.0, y0));
    // (each profile point's normal: across its neighbors, outward)
    let pn: Vec<Vec2> = (0..prof.len()).map(|j| {
        let (a, b) = (prof[j.saturating_sub(1)], prof[(j + 1).min(prof.len() - 1)]);
        let t = (b - a).normalize_or(Vec2::NEG_Y);
        Vec2::new(-t.y, t.x)
    }).collect();
    // the path round the frame (clockwise from above, so the numbers read left to right from
    // outside): base point, outward, arc length round the front
    let mut path: Vec<(Vec3, Vec3, f32)> = Vec::new();
    let mut s = 0.0f32;
    let mut mids = Vec::new();
    let sides = [(Vec3::new(hl, 0.0, hw), Vec3::new(hl, 0.0, -hw), Vec3::X), (Vec3::new(hl, 0.0, -hw), Vec3::new(-hl, 0.0, -hw), -Vec3::Z), (Vec3::new(-hl, 0.0, -hw), Vec3::new(-hl, 0.0, hw), -Vec3::X), (Vec3::new(-hl, 0.0, hw), Vec3::new(hl, 0.0, hw), Vec3::Z)];
    for (i, &(a0, a1, out)) in sides.iter().enumerate() {
        let len = a0.distance(a1);
        path.push((a0, out, s));
        mids.push((s + len / 2.0, len));
        s += len;
        path.push((a1, out, s));
        // (round the corner to the next side)
        let next = sides[(i + 1) % 4].2;
        for k in 1..=8 {
            let t = k as f32 / 8.0 * std::f32::consts::FRAC_PI_2;
            let o = (out * t.cos() + next * t.sin()).normalize();
            s += bt * std::f32::consts::FRAC_PI_2 / 8.0;
            path.push((a1, o, s));
        }
    }
    let perim = s;
    let (mut pos, mut nrm, mut uv, mut idx) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for &(p, o, s) in &path {
        for (j, q) in prof.iter().enumerate() {
            pos.push((p + o * q.x + Vec3::Y * q.y).to_array());
            nrm.push((o * pn[j].x + Vec3::Y * pn[j].y).normalize().to_array());
            uv.push([s / perim, ((y1 - q.y) / hgt).clamp(0.0, 1.0)]);
        }
    }
    let m = prof.len() as u32;
    for i in 0..path.len() as u32 - 1 {
        for j in 0..m - 1 {
            let (a, b, c, d) = (i * m + j, i * m + j + 1, (i + 1) * m + j, (i + 1) * m + j + 1);
            idx.extend([a, b, c, b, d, c]);
        }
    }
    // (wound to face out: checked on the first quad)
    let (p0, p1, p2) = (Vec3::from(pos[idx[0] as usize]), Vec3::from(pos[idx[1] as usize]), Vec3::from(pos[idx[2] as usize]));
    if (p1 - p0).cross(p2 - p0).dot(Vec3::from(nrm[idx[0] as usize])) < 0.0 { for t in idx.chunks_exact_mut(3) { t.swap(1, 2); } }
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, nrm)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
        .with_inserted_indices(Indices::U32(idx));
    // the image: the cloth's color, the number on each side it fits
    let (w, h) = ((perim / PX).round() as usize, (hgt / PX).round() as usize);
    let c = cloth(a);
    let mut px = Vec::with_capacity(w * h * 4);
    for _ in 0..w * h { px.extend([c[0], c[1], c[2], 255]); }
    let nh = NUMBER_H / PX;
    let tw = text_width(team, nh);
    for (mid, len) in mids {
        if tw > len / PX - 0.04 / PX { continue }
        draw_text(&mut px, w, mid / PX - tw / 2.0, (h as f32 - nh) / 2.0, nh, team, [0xf4, 0xf4, 0xf0]);
    }
    (mesh, super::floor::with_mips(w, h, px, TextureFormat::Rgba8UnormSrgb, false))
}

/// a robot's bumper ring: whose, its points at rest
#[derive(Component)]
struct Ring { robot: usize, base: Vec<[f32; 3]>, mesh: Handle<Mesh> }

/// Newly drawn bumpers (view.rs's four boxes round a robot): the boxes emptied, the ring drawn on
/// the first in their place (in the robot's frame), so it goes where they go and when they do
#[allow(clippy::too_many_arguments)]
fn wrap(
    gfx: Res<super::gfx::Gfx>,
    sim: Res<Sim>,
    new: Query<(Entity, &ColliderView), Added<ColliderView>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut fabric: ResMut<Assets<FabricMaterial>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut empty: Local<Option<Handle<Mesh>>>,
    mut commands: Commands,
) {
    if new.is_empty() || std::env::var("REEF_COLLIDERS").is_ok() { return }
    let w = &sim.0;
    let empty = empty.get_or_insert_with(|| meshes.add(super::geom::Builder::default().build())).clone();
    for (e, v) in &new {
        let Some((ri, k)) = w.robots.iter().enumerate().find_map(|(i, r)| r.chassis_colliders.iter().position(|h| *h == v.0).map(|k| (i, k))) else { continue };
        if !(1..=4).contains(&k) { continue }
        commands.entity(e).insert(Mesh3d(empty.clone()));
        if k != 1 { continue }
        let r = &w.robots[ri];
        let Some(off) = w.physics.colliders.get(v.0).and_then(|c| c.position_wrt_parent().copied()) else { continue };
        let (mesh, image) = ring(r.half_l, r.half_w, r.alliance, r.team);
        let base = match mesh.attribute(Mesh::ATTRIBUTE_POSITION) { Some(VertexAttributeValues::Float32x3(p)) => p.clone(), _ => Vec::new() };
        let mesh = meshes.add(mesh);
        let image = images.add(image);
        let plain = StandardMaterial { base_color_texture: Some(image), perceptual_roughness: 0.93, reflectance: 0.2, ..default() };
        // (the collider's offset in the robot's frame undone: the ring's in the robot's)
        let at = Transform::from_translation(off.translation).with_rotation(off.rotation).compute_affine().inverse();
        let t = Transform::from_matrix(Mat4::from(at));
        let mut ring_e = commands.spawn((Mesh3d(mesh.clone()), t, Ring { robot: ri, base, mesh }, Look));
        if gfx.arena() {
            ring_e.insert(MeshMaterial3d(fabric.add(ExtendedMaterial { base: plain, extension: Fabric { fab: Vec4::new(0.8, BUMPER_Y0, BUMPER_Y1, 0.0) } })));
        } else {
            ring_e.insert(MeshMaterial3d(mats.add(plain)));
        }
        let id = ring_e.id();
        commands.entity(e).add_child(id);
    }
}

/// how hard a hit has to be to dent the bumper (m/s its speed jerks by in a step), how deep per m/s
/// past that, at most, how wide (m), and its spring back (Hz, damping)
const DENT_HIT: f32 = 1.2;
const DENT_PER: f32 = 0.006;
const DENT_MAX: f32 = 0.022;
const DENT_R: f32 = 0.2;
const DENT_HZ: f32 = 5.0;
const DENT_DAMP: f32 = 0.6;

/// each robot's dent: where (the robot's frame, unit, outward), how deep, how fast that's changing;
/// its velocity last frame and where it was
#[derive(Default, Clone, Copy)]
struct Dent { n: Vec2, depth: f32, vel: f32, last: Option<(Vec3, Vec3)> }

fn dent(sim: Res<Sim>, time: Res<Time>, mut dents: Local<Vec<Dent>>, rings: Query<&Ring>, mut meshes: ResMut<Assets<Mesh>>) {
    let dt = time.delta_secs().min(0.1);
    let w = &sim.0;
    dents.resize(w.robots.len(), Dent::default());
    let mut moved = vec![false; w.robots.len()];
    for (i, r) in w.robots.iter().enumerate() {
        let Some(b) = w.physics.bodies.get(r.body) else { continue };
        let (v, p) = (b.linvel(), b.translation());
        let d = &mut dents[i];
        if let Some((lv, _)) = d.last.filter(|(_, lp)| lp.distance(p) < 0.5) {
            let dv = Vec3::new(v.x - lv.x, 0.0, v.z - lv.z);
            let hit = dv.length();
            if hit > DENT_HIT {
                // (it's pushed away from where it's hit: that side, in its own frame)
                let local = b.rotation().inverse() * (-dv / hit);
                d.n = Vec2::new(local.x, local.z).normalize_or(Vec2::X);
                d.vel = d.vel.max(((hit - DENT_HIT) * DENT_PER).min(DENT_MAX) * std::f32::consts::TAU * DENT_HZ);
            }
        }
        d.last = Some((v, p));
        let before = d.depth;
        let (k, c) = ((std::f32::consts::TAU * DENT_HZ).powi(2), 2.0 * DENT_DAMP * std::f32::consts::TAU * DENT_HZ);
        let mut left = dt;
        while left > 0.0 {
            let h = left.min(0.003);
            d.vel += (-k * d.depth - c * d.vel) * h;
            d.depth = (d.depth + d.vel * h).clamp(0.0, DENT_MAX);
            if d.depth == 0.0 && d.vel < 0.0 { d.vel = 0.0; }
            left -= h;
        }
        if d.depth < 1e-4 && d.vel.abs() < 1e-3 { d.depth = 0.0; d.vel = 0.0; }
        moved[i] = d.depth != before;
    }
    for ring in &rings {
        if !moved.get(ring.robot).copied().unwrap_or(false) { continue }
        let d = dents[ring.robot];
        let Some(r) = w.robots.get(ring.robot) else { continue };
        // (the hit's point on the bumper: out from the middle along n to the frame's edge, and past)
        let reach = ((r.half_l + 0.04) / d.n.x.abs().max(1e-3)).min((r.half_w + 0.04) / d.n.y.abs().max(1e-3));
        let at = d.n * reach;
        let push = Vec3::new(-d.n.x, 0.0, -d.n.y);
        let Some(mut mesh) = meshes.get_mut(&ring.mesh) else { continue };
        let pos: Vec<[f32; 3]> = ring.base.iter().map(|v| {
            let q = Vec3::from(*v);
            let dist = Vec2::new(q.x, q.z).distance(at);
            let f = (1.0 - dist / DENT_R).clamp(0.0, 1.0);
            let f = f * f * (3.0 - 2.0 * f);
            (q + push * d.depth * f).to_array()
        }).collect();
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, VertexAttributeValues::Float32x3(pos));
    }
}
