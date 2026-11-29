//! What a robot that's been through a season has on it that its CAD doesn't (after REBUILT
//! native's details.rs), placed from the model's own surfaces once it's in (a height map of the
//! chassis, looked down on: where a part can sit on top of it), so nothing sits inside the CAD:
//!   - at each swerve module, the motor's wires: a service loop of power (red, black) and CAN
//!     (yellow, green) up off the motor and over into the robot, zip-tied;
//!   - the motors' status LEDs (on the motor's back end): orange and off by turns while disabled,
//!     orange while enabled and still, flashing green turning forward and red back;
//!   - stickers on its flat tops: a team sticker, a safety stripe, a parts label, a QR inventory tag.
//! (No Robot Signal Light: the teams' CAD has its own where they modeled one.) Small, so cheap: a
//! few hundred triangles a robot, no shadows from the LEDs and stickers. From Medium up.

use bevy::asset::RenderAssetUsages;
use bevy::light::NotShadowCaster;
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use std::collections::HashMap;

use super::materials::Look;
use crate::view::PartView;
use crate::Sim;

pub struct DetailsPlugin;

impl Plugin for DetailsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Update, make).add_systems(PostUpdate, light.before(TransformSystems::Propagate));
    }
}

/// a model whose details are on (or that has none to put on)
#[derive(Component)]
struct Detailed;

/// a module's motor status LED
#[derive(Component)]
struct Led { robot: usize, module: usize }

/// the lights' looks, shared
#[derive(Resource, Clone)]
struct Lamps { off: Handle<StandardMaterial>, orange: Handle<StandardMaterial>, green: Handle<StandardMaterial>, red: Handle<StandardMaterial> }

/// grid cell (m)
const CELL: f32 = 0.01;
/// the map's reach either way from the robot's center (m)
const REACH: f32 = 0.7;
const N: usize = (2.0 * REACH / CELL) as usize;

/// The highest surface over each cell, looked down on (robot frame: x forward, z across)
struct HeightMap { h: Vec<f32>, cap: f32 }

impl HeightMap {
    /// (what's under cap high only)
    fn new(cap: f32) -> Self { HeightMap { h: vec![f32::NEG_INFINITY; N * N], cap } }
    fn idx(x: f32, z: f32) -> Option<usize> {
        let (i, j) = (((x + REACH) / CELL).floor(), ((z + REACH) / CELL).floor());
        if i < 0.0 || j < 0.0 || i >= N as f32 || j >= N as f32 { return None }
        Some(i as usize * N + j as usize)
    }
    fn put(&mut self, p: Vec3) { if p.y > self.cap { return } if let Some(k) = Self::idx(p.x, p.z) { if p.y > self.h[k] { self.h[k] = p.y; } } }
    fn at(&self, x: f32, z: f32) -> f32 { Self::idx(x, z).map(|k| self.h[k]).unwrap_or(f32::NEG_INFINITY) }
    /// the lowest and highest top over a box (half sizes hx, hz)
    fn span(&self, x: f32, z: f32, hx: f32, hz: f32) -> (f32, f32) {
        let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
        let mut u = -hx;
        while u <= hx + 1e-4 {
            let mut v = -hz;
            while v <= hz + 1e-4 {
                let h = self.at(x + u, z + v);
                lo = lo.min(h); hi = hi.max(h);
                v += CELL;
            }
            u += CELL;
        }
        (lo, hi)
    }
    /// every triangle of a mesh (to the robot's frame by `to`), filled in a few mm apart
    fn add(&mut self, mesh: &Mesh, to: &bevy::math::Affine3A) {
        let Some(VertexAttributeValues::Float32x3(p)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return };
        let p: Vec<Vec3> = p.iter().map(|v| to.transform_point3(Vec3::from(*v))).collect();
        let tri: Vec<[usize; 3]> = match mesh.indices() {
            Some(Indices::U32(i)) => i.chunks_exact(3).map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect(),
            Some(Indices::U16(i)) => i.chunks_exact(3).map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect(),
            None => (0..p.len() / 3).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect(),
        };
        for [a, b, c] in tri {
            let (Some(&a), Some(&b), Some(&c)) = (p.get(a), p.get(b), p.get(c)) else { continue };
            let n = ((b - a).length().max((c - a).length()).max((c - b).length()) / (0.6 * CELL)).ceil().clamp(1.0, 200.0) as usize;
            for i in 0..=n {
                for j in 0..=(n - i) {
                    let (u, v) = (i as f32 / n as f32, j as f32 / n as f32);
                    self.put(a + (b - a) * u + (c - a) * v);
                }
            }
        }
    }
}

/// a tube along a path (its points), radius r, `sides` round
fn tube(path: &[Vec3], r: f32, sides: usize) -> Mesh {
    let (mut pos, mut nor, mut idx) = (Vec::new(), Vec::new(), Vec::new());
    let mut prev_n = Vec3::Y;
    for (k, &p) in path.iter().enumerate() {
        let t = if k + 1 < path.len() { path[k + 1] - p } else { p - path[k - 1] }.normalize_or(Vec3::X);
        // (a frame carried along so the tube doesn't twist)
        let mut n = prev_n - t * prev_n.dot(t);
        if n.length_squared() < 1e-8 { n = t.any_orthonormal_vector(); }
        let n = n.normalize();
        prev_n = n;
        let b = t.cross(n);
        for s in 0..sides {
            let a = s as f32 / sides as f32 * std::f32::consts::TAU;
            let d = n * a.cos() + b * a.sin();
            pos.push((p + d * r).to_array());
            nor.push(d.to_array());
        }
    }
    for k in 0..path.len() - 1 {
        for s in 0..sides {
            let (a, b) = ((k * sides + s) as u32, (k * sides + (s + 1) % sides) as u32);
            let (c, d) = (a + sides as u32, b + sides as u32);
            idx.extend([a, c, b, b, c, d]);
        }
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, nor)
        .with_inserted_indices(Indices::U32(idx))
}

fn bezier(p: [Vec3; 4], t: f32) -> Vec3 {
    let u = 1.0 - t;
    p[0] * u * u * u + p[1] * 3.0 * u * u * t + p[2] * 3.0 * u * t * t + p[3] * t * t * t
}

/// a little hash, for each robot's own choices
fn hash(a: u32, b: u32) -> f32 {
    let mut x = a.wrapping_mul(0x9E37_79B9) ^ b.wrapping_mul(0x85EB_CA6B);
    x ^= x >> 15; x = x.wrapping_mul(0x2C1B_3C6D); x ^= x >> 12;
    (x & 0xffff) as f32 / 65535.0
}

/// the stickers' faces: drawn here (made up: no one's real logo); the team sticker with the
/// robot's number on it
fn sticker_images(images: &mut Assets<Image>, team: &str) -> Vec<(Handle<Image>, Vec2)> {
    let make = |w: u32, h: u32, f: &dyn Fn(f32, f32) -> [u8; 4]| {
        let mut px = Vec::with_capacity((w * h * 4) as usize);
        for y in 0..h { for x in 0..w { px.extend(f((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32)); } }
        (w as usize, px)
    };
    let img = |(w, px): (usize, Vec<u8>), images: &mut Assets<Image>| {
        let h = px.len() / 4 / w;
        images.add(Image::new(Extent3d { width: w as u32, height: h as u32, depth_or_array_layers: 1 }, TextureDimension::D2, px, TextureFormat::Rgba8UnormSrgb, RenderAssetUsages::default()))
    };
    let rr = |u: f32, v: f32, r: f32, a: f32| { let (dx, dy) = ((u - 0.5).abs() - (0.5 - r), (v - 0.5).abs() - (0.5 - r * a)); dx.max(0.0).hypot(dy.max(0.0) / a) <= r };
    // a team sticker: white, a colored disk and the team's number
    let (w, mut px) = make(128, 64, &|u, v| {
        if !rr(u, v, 0.08, 2.0) { return [0, 0, 0, 0] }
        if (u - 0.17).hypot((v - 0.5) * 0.5) < 0.11 { return [235, 120, 30, 255] }
        [245, 245, 240, 255]
    });
    let nh = 30.0;
    let tw = super::bumpers::text_width(team, nh);
    super::bumpers::draw_text(&mut px, w, 34.0 + (88.0 - tw) / 2.0, 17.0, nh, team, [30, 30, 40]);
    let team_sticker = img((w, px), images);
    vec![
        (team_sticker, Vec2::new(0.08, 0.04)),
        // a safety stripe
        (img(make(96, 24, &|u, v| if ((u * 96.0 + v * 24.0) / 12.0).floor() as i32 % 2 == 0 { [235, 190, 20, 255] } else { [25, 25, 25, 255] }), images), Vec2::new(0.1, 0.025)),
        // a parts label: white, a black border, lines of small print
        (img(make(64, 40, &|u, v| {
            if !(0.04..0.96).contains(&u) || !(0.06..0.94).contains(&v) { return [20, 20, 20, 255] }
            if ((v * 7.0).fract() < 0.35) && u > 0.12 && u < 0.88 - 0.3 * ((v * 7.0).floor() % 2.0) { return [60, 60, 60, 255] }
            [250, 250, 250, 255]
        }), images), Vec2::new(0.05, 0.03)),
        // an inventory tag: a QR-ish square
        (img(make(32, 32, &|u, v| {
            let (i, j) = ((u * 11.0) as u32, (v * 11.0) as u32);
            let finder = |a: u32, b: u32| a < 3 && b < 3;
            let on = finder(i, j) || finder(10 - i.min(10), j) || finder(i, 10 - j.min(10)) || hash(i * 31 + 7, j) > 0.5;
            if i == 0 || j == 0 || i == 10 || j == 10 { [255, 255, 255, 255] } else if on { [10, 10, 10, 255] } else { [255, 255, 255, 255] }
        }), images), Vec2::new(0.03, 0.03)),
    ]
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn make(
    gfx: Res<super::gfx::Gfx>,
    sim: Res<Sim>,
    models: Query<(Entity, &PartView, &GlobalTransform), Without<Detailed>>,
    children: Query<&Children>,
    parts: Query<(&Mesh3d, &GlobalTransform)>,
    mut wait: Local<HashMap<Entity, (usize, u32)>>,
    lamps: Option<Res<Lamps>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut commands: Commands,
) {
    if !gfx.arena() { return }
    let lamps = match lamps {
        Some(l) => l.clone(),
        None => {
            let lamp = |mats: &mut Assets<StandardMaterial>, c: Color, e: LinearRgba| mats.add(StandardMaterial { base_color: c, emissive: e, perceptual_roughness: 0.35, ..default() });
            let l = Lamps {
                off: mats.add(StandardMaterial { base_color: Color::srgb(0.03, 0.03, 0.03), perceptual_roughness: 0.4, ..default() }),
                orange: lamp(&mut mats, Color::srgb(1.0, 0.5, 0.1), LinearRgba::rgb(18.0, 6.0, 0.4)),
                green: lamp(&mut mats, Color::srgb(0.2, 1.0, 0.3), LinearRgba::rgb(1.0, 20.0, 2.0)),
                red: lamp(&mut mats, Color::srgb(1.0, 0.15, 0.1), LinearRgba::rgb(22.0, 1.0, 0.6)),
            };
            commands.insert_resource(l.clone());
            l
        }
    };
    for (root, pv, root_gt) in &models {
        if pv.link.is_some() { commands.entity(root).insert(Detailed); continue }
        let Some(r) = sim.0.robots.get(pv.robot) else { continue };
        // (once its scene's in, and every mesh of it, and its parts' transforms propagated: its
        // meshes counted the same three frames running)
        let ms: Vec<Entity> = children.iter_descendants(root).filter(|e| parts.contains(*e)).collect();
        let loaded = !ms.is_empty() && ms.iter().all(|e| parts.get(*e).is_ok_and(|(m, _)| meshes.contains(&m.0)));
        let w = wait.entry(root).or_insert((0, 0));
        if !loaded || w.0 != ms.len() { *w = (ms.len(), 0); continue }
        w.1 += 1;
        if w.1 < 3 { continue }
        wait.remove(&root);
        commands.entity(root).insert(Detailed);
        let to_robot = root_gt.affine().inverse();
        // (low: what's up to the swerve modules' motors' tops, under whatever's built over them)
        let (mut low, mut all) = (HeightMap::new(0.24), HeightMap::new(f32::INFINITY));
        for &e in &ms {
            let Ok((mh, gt)) = parts.get(e) else { continue };
            let Some(mesh) = meshes.get(&mh.0) else { continue };
            let to = to_robot * gt.affine();
            low.add(mesh, &to);
            all.add(mesh, &to);
        }
        let (hl, hw) = (r.half_l, r.half_w);
        let seed = r.team.bytes().fold(7u32, |a, b| a.wrapping_mul(31).wrapping_add(b as u32));
        let mut spawn_part = |commands: &mut Commands, mesh: Mesh, mat: Handle<StandardMaterial>, t: Transform, shadow: bool| {
            let mut e = commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(mat), t, Look));
            if !shadow { e.insert(NotShadowCaster); }
            let id = e.id();
            commands.entity(root).add_child(id);
            id
        };

        // ---- each module's wires and its motor's LED
        let wire = |c: Color| StandardMaterial { base_color: c, perceptual_roughness: 0.45, reflectance: 0.35, ..default() };
        let wmats = [mats.add(wire(Color::srgb(0.65, 0.05, 0.04))), mats.add(wire(Color::srgb(0.03, 0.03, 0.03))), mats.add(wire(Color::srgb(0.85, 0.7, 0.05))), mats.add(wire(Color::srgb(0.05, 0.45, 0.12)))];
        let tie = mats.add(StandardMaterial { base_color: Color::srgb(0.02, 0.02, 0.02), perceptual_roughness: 0.55, ..default() });
        let mut loops = 0;
        for (i, m) in r.swerve.pts.iter().enumerate() {
            let c = Vec2::new(m[0] as f32, m[1] as f32);
            // (the motor's top: the highest thing within 3.5 cm of the module's center, up to 24 cm;
            // and nothing over it for 8 cm, so the loop's in the open)
            let (_, top) = low.span(c.x, c.y, 0.035, 0.035);
            let (_, over) = all.span(c.x, c.y, 0.03, 0.03);
            if !top.is_finite() || top < 0.06 || over > top + 0.08 { continue }
            let inward = (-c).normalize_or(Vec2::X);
            let side = Vec2::new(-inward.y, inward.x);
            let p0 = Vec3::new(c.x + inward.x * 0.012, top + 0.003, c.y + inward.y * 0.012);
            let end = Vec2::new(c.x + inward.x * 0.13, c.y + inward.y * 0.13);
            // (it goes down into the robot where there's room: onto whatever's there, not into it)
            let land = all.at(end.x, end.y).max(top - 0.03);
            if land > top + 0.04 { continue }
            let p3 = Vec3::new(end.x, land + 0.004, end.y);
            let lift = 0.045 + 0.02 * hash(seed, i as u32);
            let ctrl = [p0, p0 + Vec3::Y * lift + Vec3::new(inward.x, 0.0, inward.y) * 0.01, p3 + Vec3::Y * (lift + 0.015), p3];
            let path: Vec<Vec3> = (0..=16).map(|k| bezier(ctrl, k as f32 / 16.0)).collect();
            // (four wires twisted loosely round the bundle's middle)
            for (wi, mat) in wmats.iter().enumerate() {
                let rad = if wi < 2 { 0.0017 } else { 0.0011 };
                let ph = wi as f32 * std::f32::consts::FRAC_PI_2;
                let p: Vec<Vec3> = path.iter().enumerate().map(|(k, q)| {
                    let a = ph + k as f32 * 0.35;
                    *q + Vec3::new(side.x, 0.0, side.y) * 0.0022 * a.cos() + Vec3::Y * 0.0022 * a.sin()
                }).collect();
                spawn_part(&mut commands, tube(&p, rad, 6), mat.clone(), Transform::IDENTITY, true);
            }
            // (zip ties round it, a third and two thirds along, each with its cut tail)
            for t in [0.33f32, 0.68] {
                let q = bezier(ctrl, t);
                let d = (bezier(ctrl, t + 0.02) - bezier(ctrl, t - 0.02)).normalize_or(Vec3::Y);
                let ringt = Transform::from_translation(q).with_rotation(Quat::from_rotation_arc(Vec3::Y, d));
                spawn_part(&mut commands, Cylinder::new(0.0052, 0.0028).into(), tie.clone(), ringt, true);
                spawn_part(&mut commands, Cuboid::new(0.0025, 0.0012, 0.006).into(), tie.clone(), ringt * Transform::from_xyz(0.0055, 0.0, 0.0), true);
            }
            // (the status LED: a short strip on the motor's back end, beside the wires)
            let at = Vec3::new(c.x - inward.x * 0.012 + side.x * 0.01, top + 0.0015, c.y - inward.y * 0.012 + side.y * 0.01);
            let led = spawn_part(&mut commands, Cuboid::new(0.004, 0.002, 0.012).into(), lamps.off.clone(), Transform::from_translation(at).with_rotation(Quat::from_rotation_y(-inward.y.atan2(inward.x))), false);
            commands.entity(led).insert(Led { robot: pv.robot, module: i });
            loops += 1;
        }

        // ---- stickers: on flat tops, inside the frame
        let stickers: Vec<(Handle<StandardMaterial>, Vec2)> = sticker_images(&mut images, r.team).into_iter().map(|(img, size)| (mats.add(StandardMaterial {
            base_color_texture: Some(img), alpha_mode: AlphaMode::Mask(0.5), perceptual_roughness: 0.45, ..default()
        }), size)).collect();
        let mut placed: Vec<Vec2> = Vec::new();
        let n = 3 + (hash(seed, 99) * 2.0) as usize;
        let mut tries = 0u32;
        while placed.len() < n && tries < 600 {
            tries += 1;
            // (the team's sticker first)
            let k = if placed.is_empty() { 0 } else { (hash(seed, 1000 + tries) * stickers.len() as f32) as usize % stickers.len() };
            let (mat, size) = stickers[k].clone();
            let x = (hash(seed, 2000 + tries) * 2.0 - 1.0) * (hl - 0.06);
            let z = (hash(seed, 3000 + tries) * 2.0 - 1.0) * (hw - 0.06);
            if placed.iter().any(|p| p.distance(Vec2::new(x, z)) < 0.12) { continue }
            let rr = size.max_element() / 2.0 + 0.004;
            let (lo, hi) = all.span(x, z, rr, rr);
            if !(lo > 0.03 && hi - lo < 0.002 && hi < 1.2) { continue }
            placed.push(Vec2::new(x, z));
            let turn = Quat::from_rotation_y(if hash(seed, 4000 + tries) > 0.5 { 0.0 } else { std::f32::consts::FRAC_PI_2 } + (hash(seed, 5000 + tries) - 0.5) * 0.3);
            spawn_part(&mut commands, Plane3d::new(Vec3::Y, size / 2.0).into(), mat, Transform::from_translation(Vec3::new(x, hi + 0.0008, z)).with_rotation(turn), false);
        }
        info!("robot {}: details on ({loops} module loops, {} stickers)", r.team, placed.len());
    }
}

/// Each frame: the motors' LEDs as the robot's state has them
fn light(sim: Res<Sim>, time: Res<Time>, lamps: Option<Res<Lamps>>, mut leds: Query<(&Led, &mut MeshMaterial3d<StandardMaterial>)>) {
    let Some(l) = lamps else { return };
    let t = time.elapsed_secs();
    for (led, mut m) in &mut leds {
        let h = match sim.0.robots.get(led.robot) {
            Some(r) if r.enabled => {
                let w = r.swerve.modules.get(led.module).map(|md| md.w).unwrap_or(0.0);
                let blink = (t * 5.0).fract() < 0.5;
                if w.abs() < 0.5 { &l.orange } else if !blink { &l.off } else if w > 0.0 { &l.green } else { &l.red }
            }
            // (disabled: orange and off by turns)
            _ => if (t * 1.2).fract() < 0.5 { &l.orange } else { &l.off },
        };
        if m.0 != *h { m.0 = h.clone(); }
    }
}
