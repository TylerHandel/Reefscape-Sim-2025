//! The field's elements as they are, over view.rs's colliders (the physics' shapes stay what they
//! are; this changes how they're drawn, and adds what the field has that the physics doesn't need):
//!   - the guardrails and the ALLIANCE WALLS' upper parts: clear polycarbonate with a season's fine
//!     scratches and smudges, in aluminum frames (posts, caps and kick rails); the ALLIANCE WALLS'
//!     lower part diamond plate under an alliance-colored band;
//!   - the REEFS: their BRANCHES' pipes painted purple and scuffed where CORAL slides, their troughs
//!     white HDPE, their bases and faces gray, the column aluminum;
//!   - the CORAL STATIONS: aluminum walls round the opening, a polycarbonate chute and panel over it;
//!   - the PROCESSORS: aluminum boxes, their tall alliance-colored boards;
//!   - the BARGE: lattice trusses (in place of the physics' solid boxes) on legs past the
//!     guardrails, its NETS alliance-colored netting, its CAGES aluminum hung on their chains;
//!   - the AprilTags where WPILib's 2025 layout puts them (assets/apriltags-2025.json): white
//!     bordered, black framed; their codes drawn as a pattern of their own, not the 36h11 family's,
//!     so they read as tags without being something a vision pipeline should be pointed at.
//! All its materials worn (materials.rs FieldMats), from Medium up; Low keeps view.rs's plain ones.

use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat;
use sim::field::{barge, group, processor, reef, Alliance, HL, HW, RAIL_H, WALL_H};
use sim::rapier3d::prelude::TypedShape;

use super::floor::with_mips;
use super::geom::{truss, Builder};
use super::materials::{FieldMats, Look, WornMaterial};
use crate::view::ColliderView;
use crate::Sim;

pub struct DressingPlugin;

impl Plugin for DressingPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, (make_looks, extras).chain())
            .add_systems(PostUpdate, (dress, chains.before(TransformSystems::Propagate)));
    }
}

/// what a field collider is drawn as
#[derive(Clone, Copy, PartialEq, Debug)]
enum Part { Clear, Alu, Dark, Purple, Hdpe, Gray, Painted(Alliance), Net(Alliance), Hidden, Plain }

/// the field's looks, made once
#[derive(Resource, Clone)]
struct Looks {
    clear: Handle<WornMaterial>, alu: Handle<WornMaterial>, dark: Handle<WornMaterial>, purple: Handle<WornMaterial>, hdpe: Handle<WornMaterial>, gray: Handle<WornMaterial>,
    paint: [Handle<WornMaterial>; 2], net: [Handle<WornMaterial>; 2], diamond: Handle<WornMaterial>, tags: Handle<StandardMaterial>, empty: Handle<Mesh>,
}

fn idx(a: Alliance) -> usize { if a == Alliance::Blue { 0 } else { 1 } }

/// how far apart a NET's cords are (m)
const NET_CELL: f32 = 0.1;
/// a diamond plate's tile (m)
const PLATE_TILE: f32 = 0.06;

/// a NET's cords: a square mesh's lines over nothing (masked), a tile NET_CELL across
fn net_image() -> Image {
    let n = 64usize;
    let mut px = vec![0u8; n * n * 4];
    for y in 0..n { for x in 0..n {
        // (the cords 6 px of 64: about 9 mm, knotted a little thicker where they cross)
        let (dx, dy) = ((x as f32 + 0.5 - n as f32 / 2.0).abs(), (y as f32 + 0.5 - n as f32 / 2.0).abs());
        let cord = dx < 3.0 || dy < 3.0 || (dx < 4.5 && dy < 4.5);
        let i = (y * n + x) * 4;
        px[i..i + 4].copy_from_slice(&if cord { [255, 255, 255, 255] } else { [255, 255, 255, 0] });
    } }
    with_mips(n, n, px, TextureFormat::Rgba8UnormSrgb, true)
}

/// diamond plate's raised lozenges, as a normal map (a tile PLATE_TILE across: two lozenges, at
/// right angles)
fn diamond_normals() -> Image {
    let n = 64usize;
    let height = |x: f32, y: f32| -> f32 {
        // (each lozenge: 4 x 1 of the tile, turned 45 degrees, its ridge rounded)
        let lz = |u: f32, v: f32, turn: bool| {
            let (a, b) = if turn { ((u - v) * 0.707, (u + v) * 0.707) } else { ((u + v) * 0.707, (v - u) * 0.707) };
            let d = (a.abs() / 0.3).powi(2) + (b.abs() / 0.07).powi(2);
            (1.0 - d).max(0.0).sqrt()
        };
        let (u, v) = (x.rem_euclid(1.0) - 0.5, y.rem_euclid(1.0) - 0.5);
        let (u2, v2) = ((x + 0.5).rem_euclid(1.0) - 0.5, (y + 0.5).rem_euclid(1.0) - 0.5);
        lz(u, v, false).max(lz(u2, v2, true))
    };
    let mut px = vec![0u8; n * n * 4];
    for y in 0..n { for x in 0..n {
        let (u, v) = (x as f32 / n as f32, y as f32 / n as f32);
        let e = 1.0 / n as f32;
        let dx = (height(u + e, v) - height(u - e, v)) * 1.5;
        let dy = (height(u, v + e) - height(u, v - e)) * 1.5;
        let nv = Vec3::new(-dx, -dy, 1.0).normalize();
        let i = (y * n + x) * 4;
        px[i..i + 4].copy_from_slice(&[((nv.x * 0.5 + 0.5) * 255.0) as u8, ((nv.y * 0.5 + 0.5) * 255.0) as u8, ((nv.z * 0.5 + 0.5) * 255.0) as u8, 255]);
    } }
    with_mips(n, n, px, TextureFormat::Rgba8Unorm, true)
}

/// the AprilTags' faces, one atlas (6 x 4 tags, each 10 x 10 cells of 8 px): a white border, a
/// black frame, and a 6 x 6 pattern of its own (not 36h11's code)
fn tag_atlas() -> Image {
    use bevy::image::{ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
    let (cols, rows, cell) = (6usize, 4usize, 8usize);
    let (w, h) = (cols * 10 * cell, rows * 10 * cell);
    let mut px = vec![255u8; w * h * 4];
    for id in 1..=22usize {
        let (tx, ty) = ((id - 1) % cols, (id - 1) / cols);
        for j in 0..10 { for i in 0..10 {
            let black = if i == 0 || j == 0 || i == 9 || j == 9 { false } else if i == 1 || j == 1 || i == 8 || j == 8 { true } else { super::arena::hash(id as i32, (j * 10 + i) as i32, 77) < 0.5 };
            if !black { continue }
            for y in 0..cell { for x in 0..cell {
                let p = ((ty * 10 + j) * cell + y) * w + (tx * 10 + i) * cell + x;
                px[p * 4..p * 4 + 3].copy_from_slice(&[12, 12, 12]);
            } }
        } }
    }
    let mut img = with_mips(w, h, px, TextureFormat::Rgba8UnormSrgb, false);
    // (sharp cells close up, smooth far off)
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor { mag_filter: ImageFilterMode::Nearest, min_filter: ImageFilterMode::Linear, mipmap_filter: ImageFilterMode::Linear, anisotropy_clamp: 1, ..default() });
    img
}

#[allow(clippy::too_many_arguments)]
fn make_looks(mut commands: Commands, mut worn: ResMut<Assets<WornMaterial>>, mut mats: ResMut<Assets<StandardMaterial>>, mut images: ResMut<Assets<Image>>, mut meshes: ResMut<Assets<Mesh>>, mut field: ResMut<FieldMats>) {
    let m = |c: Color, rough: f32, metal: f32| StandardMaterial { base_color: c, perceptual_roughness: rough, metallic: metal, ..default() };
    // (clear: a modest reflection, so the arena's light doesn't ring each panel's edges)
    let clear = StandardMaterial { base_color: Color::srgba(0.86, 0.9, 0.95, 0.14), perceptual_roughness: 0.06, reflectance: 0.3, alpha_mode: AlphaMode::Blend, ..default() };
    let net_img = images.add(net_image());
    let net = |c: Color| StandardMaterial {
        base_color: c, base_color_texture: Some(net_img.clone()), alpha_mode: AlphaMode::Mask(0.5), perceptual_roughness: 0.9, double_sided: true, cull_mode: None,
        uv_transform: bevy::math::Affine2::from_scale(Vec2::splat(1.0 / NET_CELL)), ..default()
    };
    let diamond = StandardMaterial {
        base_color: Color::srgb(0.66, 0.67, 0.7), metallic: 0.8, perceptual_roughness: 0.4, normal_map_texture: Some(images.add(diamond_normals())),
        uv_transform: bevy::math::Affine2::from_scale(Vec2::splat(1.0 / PLATE_TILE)), ..default()
    };
    let looks = Looks {
        clear: field.add(&mut worn, clear, 0.0, 0.8),
        alu: field.add(&mut worn, m(Color::srgb(0.74, 0.75, 0.78), 0.36, 0.8), 0.5, 0.0),
        dark: field.add(&mut worn, m(Color::srgb(0.035, 0.035, 0.04), 0.62, 0.0), 0.7, 0.0),
        purple: field.add(&mut worn, m(Color::srgb(0.38, 0.2, 0.56), 0.42, 0.0), 1.4, 0.0),
        hdpe: field.add(&mut worn, m(Color::srgb(0.8, 0.8, 0.78), 0.58, 0.0), 1.2, 0.0),
        gray: field.add(&mut worn, m(Color::srgb(0.24, 0.25, 0.27), 0.55, 0.0), 1.0, 0.0),
        paint: [field.add(&mut worn, m(Color::srgb(0.08, 0.24, 0.78), 0.5, 0.0), 1.0, 0.0), field.add(&mut worn, m(Color::srgb(0.78, 0.1, 0.1), 0.5, 0.0), 1.0, 0.0)],
        net: [field.add(&mut worn, net(Color::srgb(0.1, 0.3, 0.95)), 0.0, 0.0), field.add(&mut worn, net(Color::srgb(0.9, 0.12, 0.1)), 0.0, 0.0)],
        diamond: field.add(&mut worn, diamond, 0.6, 0.0),
        tags: mats.add(StandardMaterial { base_color_texture: Some(images.add(tag_atlas())), perceptual_roughness: 0.75, reflectance: 0.3, ..default() }),
        empty: meshes.add(Builder::default().build()),
    };
    commands.insert_resource(looks);
}

/// what a field collider is (by where it is and what shape: the field's layout, sim::field)
fn part_of(c: &sim::rapier3d::prelude::Collider, w: &sim::World, parent: sim::rapier3d::prelude::RigidBodyHandle) -> Part {
    if w.field.cage_bodies.contains(&parent) { return if c.shape().as_cuboid().is_some() { Part::Dark } else { Part::Alu } }
    if c.collision_groups().memberships.contains(group::REEF) { return Part::Purple }
    let p = c.position();
    let t = p.translation;
    let near_reef = w.field.reefs.iter().any(|r| Vec2::new(t.x - r.1.x, t.z - r.1.z).length() < 1.3);
    match c.shape().as_typed_shape() {
        TypedShape::ConvexPolyhedron(h) => {
            let top = h.points().iter().map(|q| q.y).fold(0.0f32, f32::max);
            if top > 1.0 { Part::Alu } else if top > 0.4 { Part::Gray } else { Part::Gray }
        }
        TypedShape::Cuboid(cb) => {
            let he = cb.half_extents;
            let level = p.rotation.angle_between(Quat::IDENTITY) < 1e-3;
            let yaw_only = (p.rotation * Vec3::Y).y > 0.999;
            if near_reef { return Part::Hdpe }
            // (the ALLIANCE WALLS: the glass over the Driver Stations, dressed below)
            if t.x.abs() > HL - 0.01 && (he.y - WALL_H / 2.0).abs() < 0.01 { return Part::Clear }
            // the BARGE: its NETS, its solid trusses (drawn as lattice, extras), its post and divider
            if t.x.abs() < 1.0 && t.z.abs() < HW + 0.5 {
                if c.restitution() < 0.06 { return Part::Net(if t.z < 0.0 { Alliance::Blue } else { Alliance::Red }) }
                if he.z > HW { return Part::Hidden }
                return Part::Alu;
            }
            // the CORAL STATIONS (turned across the corners): the panel over the opening and the chute
            // clear, the rest aluminum
            if !level {
                if !yaw_only { return Part::Clear }
                return if he.x < 0.02 { Part::Clear } else { Part::Alu };
            }
            // the guardrails (the glass), the PROCESSORS behind them
            if (t.z.abs() - (HW + 0.03)).abs() < 0.005 && he.z < 0.035 {
                let top = t.y + he.y;
                if top > RAIL_H + 0.05 { return Part::Painted(if t.z > 0.0 { Alliance::Blue } else { Alliance::Red }) }
                return Part::Clear;
            }
            if t.z.abs() > HW { return if he.y < 0.04 { Part::Dark } else { Part::Clear } }
            Part::Alu
        }
        _ => Part::Plain,
    }
}

/// A box's mesh with uvs in meters (so a texture's tile is a size on it): for the NETS
fn uv_box(he: Vec3) -> Mesh {
    let mut b = Builder::default();
    b.block(Vec3::ZERO, he, [1.0; 4]);
    b.build()
}

/// Newly drawn field colliders: each drawn as what it is
#[allow(clippy::type_complexity)]
fn dress(gfx: Res<super::gfx::Gfx>, sim: Res<Sim>, looks: Option<Res<Looks>>, new: Query<(Entity, &ColliderView), Added<ColliderView>>, mut meshes: ResMut<Assets<Mesh>>, mut commands: Commands) {
    if !gfx.arena() || new.is_empty() { return }
    let Some(l) = looks else { return };
    let w = &sim.0;
    for (e, v) in &new {
        let Some(c) = w.physics.colliders.get(v.0) else { continue };
        let Some(parent) = c.parent() else { continue };
        if parent != w.field.fixed && !w.field.cage_bodies.contains(&parent) { continue }
        let part = part_of(c, w, parent);
        let h = match part {
            Part::Plain => continue,
            Part::Hidden => { commands.entity(e).insert(Mesh3d(l.empty.clone())); continue }
            Part::Clear => l.clear.clone(),
            Part::Alu => l.alu.clone(),
            Part::Dark => l.dark.clone(),
            Part::Purple => l.purple.clone(),
            Part::Hdpe => l.hdpe.clone(),
            Part::Gray => l.gray.clone(),
            Part::Painted(a) => l.paint[idx(a)].clone(),
            Part::Net(a) => {
                if let Some(cb) = c.shape().as_cuboid() { commands.entity(e).insert(Mesh3d(meshes.add(uv_box(cb.half_extents)))); }
                l.net[idx(a)].clone()
            }
        };
        let mut ec = commands.entity(e);
        ec.remove::<MeshMaterial3d<StandardMaterial>>().insert((MeshMaterial3d(h), Look));
        if matches!(part, Part::Clear | Part::Net(_)) { ec.insert(NotShadowCaster); }
    }
}

/// what the field's extra parts hang on, and the CAGES' chains
#[derive(Component)]
struct DressRoot;
/// a mesh of an ALLIANCE WALL's dressing (its diamond plate, band, posts and cap): for a cutaway of
/// that end to fade with the wall
#[derive(Component)]
#[allow(dead_code)]
pub struct EndPart(pub Alliance);
#[derive(Component)]
struct Chain(usize);

/// The field's parts the physics doesn't need, once
#[allow(clippy::too_many_arguments)]
fn extras(gfx: Res<super::gfx::Gfx>, looks: Res<Looks>, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>, mut commands: Commands) {
    let white = [1.0f32; 4];
    let (mut alu, mut dark, mut gray, mut tags) = (Builder::default(), Builder::default(), Builder::default(), Builder::default());
    let mut paint = [Builder::default(), Builder::default()];
    // ---- the guardrails' frames: a cap along the top, a kick rail along the bottom, a post every
    // panel (50 in), round each PROCESSOR's opening
    for s in [-1.0f32, 1.0] {
        let z = s * (HW + 0.03);
        let (pfx, _) = if s > 0.0 { sim::field::PROCESSORS[0] } else { sim::field::PROCESSORS[1] };
        let px = pfx - HL;
        let (o0, o1) = (px - processor::OPEN_W / 2.0, px + processor::OPEN_W / 2.0);
        for (x0, x1) in [(-HL, o0), (o1, HL)] {
            alu.block(Vec3::new((x0 + x1) / 2.0, RAIL_H + 0.012, z), Vec3::new((x1 - x0) / 2.0, 0.012, 0.04), white);
            alu.block(Vec3::new((x0 + x1) / 2.0, 0.025, z), Vec3::new((x1 - x0) / 2.0, 0.025, 0.036), white);
            let n = ((x1 - x0) / 1.27).ceil().max(1.0) as usize;
            for k in 0..=n {
                let x = x0 + (x1 - x0) * k as f32 / n as f32;
                alu.block(Vec3::new(x, RAIL_H / 2.0, z), Vec3::new(0.025, RAIL_H / 2.0, 0.04), white);
            }
        }
        // (the PROCESSOR's board over its opening, its frame)
        let a = if s > 0.0 { Alliance::Blue } else { Alliance::Red };
        let (b0, b1) = (0.92f32, 1.48f32);
        paint[idx(a)].block(Vec3::new(px, (b0 + b1) / 2.0, z + s * 0.01), Vec3::new(processor::OPEN_W / 2.0 + 0.1, (b1 - b0) / 2.0, 0.012), white);
        for e in [o0 - 0.12, o1 + 0.12] { alu.block(Vec3::new(e, b1 / 2.0, z + s * 0.03), Vec3::new(0.025, b1 / 2.0, 0.025), white); }
        alu.block(Vec3::new(px, b1 + 0.012, z + s * 0.01), Vec3::new(processor::OPEN_W / 2.0 + 0.14, 0.012, 0.03), white);
    }
    // ---- the ALLIANCE WALLS: diamond plate up to the Driver Stations' shelves, an alliance band
    // over it, aluminum posts between the stations and a cap along the top
    // (each end's its own meshes, marked EndPart: what a cutaway of that end fades with it)
    let mut ends: Vec<(Alliance, Builder, Builder, Builder)> = Vec::new();
    for a in [Alliance::Blue, Alliance::Red] {
        let (mut alu, mut diamond, mut paint) = (Builder::default(), Builder::default(), Builder::default());
        let s = if a == Alliance::Blue { -1.0f32 } else { 1.0 };
        let face = s * (HL - 0.004);
        let base = 0.92f32;
        // (as one panel, its face toward the field: uvs in meters, so the plate's tile is its size)
        let mut q = [Vec3::new(face, 0.0, -HW), Vec3::new(face, 0.0, HW), Vec3::new(face, base, HW), Vec3::new(face, base, -HW)];
        let mut uv = [[0.0, 0.0], [2.0 * HW, 0.0], [2.0 * HW, base], [0.0, base]];
        if (q[1] - q[0]).cross(q[2] - q[0]).x * s > 0.0 { q.reverse(); uv.reverse(); }
        diamond.quad(q, uv, white);
        paint.block(Vec3::new(face + s * 0.004, base + 0.03, 0.0), Vec3::new(0.006, 0.03, HW), white);
        // (a post each side of each Driver Station)
        for z in super::venue::DS_Z.iter().flat_map(|z| [z - super::venue::DS_W / 2.0, z + super::venue::DS_W / 2.0]) {
            alu.block(Vec3::new(face, WALL_H / 2.0, z), Vec3::new(0.02, WALL_H / 2.0, 0.025), white);
        }
        alu.block(Vec3::new(s * (HL + 0.05), WALL_H + 0.015, 0.0), Vec3::new(0.06, 0.015, HW + 0.2), white);
        ends.push((a, alu, diamond, paint));
    }
    // ---- each REEF's faces under its troughs (where its tags are)
    for (fx, a) in [(reef::BLUE_FX, Alliance::Blue), (reef::RED_FX, Alliance::Red)] {
        let (x, z) = sim::field::fw(fx, reef::FY);
        let c = Vec3::new(x, 0.0, z);
        let (faces, _) = sim::field::reef_parts(c, a);
        let face_w = 2.0 * reef::APOTHEM * std::f32::consts::FRAC_PI_6.tan();
        for f in &faces {
            let yaw = (-f.out.z).atan2(f.out.x);
            let top = reef::TROUGH_EDGE - 0.08;
            gray.cuboid(f.mid - f.out * 0.012 + Vec3::Y * (top / 2.0), Vec3::new(0.012, top / 2.0, face_w / 2.0 - 0.005), Quat::from_rotation_y(yaw), white);
            // (the trough's aluminum lip along its front edge)
            alu.cuboid(f.mid - f.out * 0.01 + Vec3::Y * (reef::TROUGH_EDGE + 0.004), Vec3::new(0.016, 0.006, face_w / 2.0 - 0.02), Quat::from_rotation_y(yaw), white);
        }
    }
    // ---- the BARGE: two lattice trusses along it over the field where the physics has its solid
    // beams, laced across; its legs past the guardrails; the NETS' frames
    let bxc = barge::FX - HL;
    let ty = barge::TRUSS_LOW + 0.16;
    let zl = HW + 0.42;
    for sx in [-1.0f32, 1.0] {
        let x = bxc + sx * (barge::DEPTH / 2.0 - 0.15);
        truss(&mut alu, Vec3::new(x, ty, -zl), Vec3::new(x, ty, zl), 0.3, Vec3::Y, 0.02, 0.008, white);
        for sz in [-1.0f32, 1.0] {
            truss(&mut alu, Vec3::new(x, 0.0, sz * zl), Vec3::new(x, barge::TOP, sz * zl), 0.25, Vec3::X, 0.02, 0.008, white);
            dark.block(Vec3::new(x, 0.006, sz * zl), Vec3::new(0.2, 0.006, 0.2), white);
        }
        // (the NETS' top rails, at the BARGE's top either side)
        alu.tube(Vec3::new(bxc + sx * (barge::NET_DEPTH / 2.0), barge::TOP - 0.1, -zl), Vec3::new(bxc + sx * (barge::NET_DEPTH / 2.0), barge::TOP - 0.1, zl), 0.022, 8, white);
    }
    let mut z = -zl;
    while z <= zl + 0.01 {
        for y in [ty - 0.15, ty + 0.15] { alu.tube(Vec3::new(bxc - barge::DEPTH / 2.0 + 0.15, y, z), Vec3::new(bxc + barge::DEPTH / 2.0 - 0.15, y, z), 0.01, 4, white); }
        z += 0.6;
    }
    // (the legs' feet joined across, over the carpet past the guardrails)
    for sz in [-1.0f32, 1.0] { truss(&mut alu, Vec3::new(bxc - barge::DEPTH / 2.0 + 0.15, barge::TOP - 0.12, sz * zl), Vec3::new(bxc + barge::DEPTH / 2.0 - 0.15, barge::TOP - 0.12, sz * zl), 0.22, Vec3::Y, 0.018, 0.007, white); }
    // ---- the AprilTags (WPILib's field frame to the world's: x - L/2, z up, -(y - W/2)), each on a
    // backing plate
    if let Some(list) = std::fs::read_to_string(std::path::Path::new(&crate::assets_dir()).join("apriltags-2025.json")).ok().and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok()) {
        let size = 8.125 * sim::field::IN;
        for t in list["tags"].as_array().into_iter().flatten() {
            let id = t["ID"].as_u64().unwrap_or(0) as usize;
            if !(1..=22).contains(&id) { continue }
            let p = &t["pose"]["translation"];
            let q = &t["pose"]["rotation"]["quaternion"];
            let f = |v: &serde_json::Value| v.as_f64().unwrap_or(0.0) as f32;
            let rot = Quat::from_xyzw(f(&q["X"]), f(&q["Y"]), f(&q["Z"]), f(&q["W"]));
            let to_world = |v: Vec3| Vec3::new(v.x, v.z, -v.y);
            let c = Vec3::new(f(&p["x"]) - HL, f(&p["z"]), -(f(&p["y"]) - HW));
            let (n, left, up) = (to_world(rot * Vec3::X), to_world(rot * Vec3::Y), to_world(rot * Vec3::Z));
            let hs = size / 2.0;
            let at = |a: f32, b: f32| c + n * 0.004 + left * a + up * b;
            let (tx, ty) = ((id - 1) % 6, (id - 1) / 6);
            let (u0, v0, du, dv) = (tx as f32 / 6.0, ty as f32 / 4.0, 1.0 / 6.0, 1.0 / 4.0);
            // (seen from in front its left is the viewer's right: the image's left on the tag's right)
            let mut quad = [at(hs, -hs), at(-hs, -hs), at(-hs, hs), at(hs, hs)];
            let mut uv = [[u0, v0 + dv], [u0 + du, v0 + dv], [u0 + du, v0], [u0, v0]];
            if (quad[1] - quad[0]).cross(quad[2] - quad[0]).dot(n) < 0.0 { quad.reverse(); uv.reverse(); }
            tags.quad(quad, uv, white);
            alu.cuboid(c - n * 0.001, Vec3::new(0.004, hs + 0.02, hs + 0.02), Quat::from_mat3(&Mat3::from_cols(n, up, n.cross(up))), white);
        }
    }
    let root = commands.spawn((DressRoot, Name::new("field dressing"), Transform::default(), Visibility::Hidden)).id();
    let mut kids = Vec::new();
    for (b, m) in [(alu, looks.alu.clone()), (dark, looks.dark.clone()), (gray, looks.gray.clone())] {
        if b.is_empty() { continue }
        let mut mesh = b.build();
        let _ = mesh.generate_tangents();
        kids.push(commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(m), Transform::default(), Look)).id());
    }
    for (k, b) in paint.into_iter().enumerate() {
        kids.push(commands.spawn((Mesh3d(meshes.add(b.build())), MeshMaterial3d(looks.paint[k].clone()), Transform::default(), Look)).id());
    }
    for (a, alu, diamond, paint) in ends {
        for (b, m) in [(alu, looks.alu.clone()), (diamond, looks.diamond.clone()), (paint, looks.paint[idx(a)].clone())] {
            let mut mesh = b.build();
            let _ = mesh.generate_tangents();
            kids.push(commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(m), Transform::default(), Look, EndPart(a))).id());
        }
    }
    kids.push(commands.spawn((Mesh3d(meshes.add(tags.build())), MeshMaterial3d(looks.tags.clone()), Transform::default(), Look, NotShadowCaster)).id());
    // (the CAGES' chains: a dark link-ish tube each, from the truss down to its CAGE's top)
    let chain = mats.add(StandardMaterial { base_color: Color::srgb(0.25, 0.25, 0.27), metallic: 0.8, perceptual_roughness: 0.45, ..default() });
    let link = meshes.add(Cylinder::new(0.006, 1.0).mesh().resolution(6));
    for i in 0..6 { kids.push(commands.spawn((Mesh3d(link.clone()), MeshMaterial3d(chain.clone()), Transform::default(), Chain(i), Look)).id()); }
    commands.entity(root).add_children(&kids);
    let _ = gfx;
}

/// Shown from Medium up; the CAGES' chains following them
fn chains(gfx: Res<super::gfx::Gfx>, sim: Res<Sim>, mut root: Query<&mut Visibility, With<DressRoot>>, mut q: Query<(&Chain, &mut Transform)>) {
    let want = if gfx.arena() { Visibility::Inherited } else { Visibility::Hidden };
    for mut v in &mut root { if *v != want { *v = want; } }
    let w = &sim.0;
    let bxc = barge::FX - HL;
    for (c, mut t) in &mut q {
        let Some(&body) = w.field.cage_bodies.get(c.0) else { continue };
        let Some(b) = w.physics.bodies.get(body) else { continue };
        let (k, j) = (c.0 / 3, c.0 % 3);
        let s = if k == 0 { -1.0 } else { 1.0 };
        let top = Vec3::new(bxc, barge::TRUSS_LOW, s * barge::CAGES[j]);
        let end = b.translation() + *b.rotation() * (Vec3::Y * (barge::CAGE_H / 2.0));
        let d = top - end;
        let len = d.length().max(0.01);
        *t = Transform::from_translation((top + end) / 2.0).with_rotation(Quat::from_rotation_arc(Vec3::Y, d / len)).with_scale(Vec3::new(1.0, len, 1.0));
    }
}
