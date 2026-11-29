//! The floors (from REBUILT native's field.rs and contact.rs): the field's carpet and the gym's
//! wood round it; where things meet the carpet; the cable protectors on the arena floor.
//!   - the carpet: gray, its fibers a bumpy normal map, laid in 12 ft rolls (each a shade off its
//!     neighbor, a faint seam where two meet), a season of robots' wear (darker where they run most:
//!     round the REEFS, to the CORAL STATIONS and the PROCESSORS), and its tape: the ROBOT STARTING
//!     LINES and the CORAL MARKS;
//!   - the gym's floor: varnished maple strips;
//!   - under each robot and each piece on the carpet, a soft darkening (the arena's fill doesn't
//!     reach under them), from Medium up;
//!   - the cable protectors from the scoring table round to each end's Driver Stations.
//! Made once at the start, under a root of their own (so the match starting over keeps them).

use bevy::asset::RenderAssetUsages;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use sim::field::{Alliance, HL, HW, IN, L, W};

use super::arena::hash;
use super::materials::Look;
use crate::Sim;

pub struct FloorPlugin;

impl Plugin for FloorPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, ((spawn_floor, spawn_blobs).chain(), cable_protectors))
            .add_systems(PostUpdate, blobs.before(TransformSystems::Propagate));
    }
}

/// what the floors hang on
#[derive(Component)]
pub struct FloorRoot;

/// how far the carpet's fiber texture and the wood floor's repeat (m)
const FIBER_TILE: f32 = 0.5;
const WOOD_TILE: f32 = 2.0;

fn spawn_floor(gfx: Res<super::gfx::Gfx>, mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>, mut images: ResMut<Assets<Image>>) {
    let root = commands.spawn((FloorRoot, Transform::default(), Visibility::default())).id();
    // (the image's top row at -z, its left column at -x)
    let mut m = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    m.insert_attribute(Mesh::ATTRIBUTE_POSITION, vec![[-HL, 0.0, -HW], [HL, 0.0, -HW], [HL, 0.0, HW], [-HL, 0.0, HW]]);
    m.insert_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 1.0, 0.0]; 4]);
    m.insert_attribute(Mesh::ATTRIBUTE_UV_0, vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]);
    let (tu, tv) = (2.0 * HL / FIBER_TILE, 2.0 * HW / FIBER_TILE);
    m.insert_attribute(Mesh::ATTRIBUTE_UV_1, vec![[0.0, 0.0], [tu, 0.0], [tu, tv], [0.0, tv]]);
    m.insert_attribute(Mesh::ATTRIBUTE_TANGENT, vec![[1.0, 0.0, 0.0, 1.0]; 4]);
    m.insert_indices(Indices::U32(vec![0, 2, 1, 0, 3, 2]));
    // (the carpet's texture: 4096 px along from High up, 2048 below: a quarter the memory)
    let w = if gfx.high() { 4096 } else { 2048 };
    let fibers = gfx.arena();
    let carpet = mats.add(StandardMaterial {
        base_color_texture: Some(images.add(carpet_texture(w))),
        normal_map_texture: fibers.then(|| images.add(fiber_normals())),
        normal_map_channel: bevy::mesh::UvChannel::Uv1,
        perceptual_roughness: 0.92,
        reflectance: 0.3,
        ..default()
    });
    let c = commands.spawn((Mesh3d(meshes.add(m)), MeshMaterial3d(carpet), Transform::from_xyz(0.0, 0.001, 0.0), Look)).id();
    // (the gym's floor round the field: varnished maple, its strips along the field)
    let (fx, fz) = (super::arena::GYM_X, 16.0f32);
    let outer = mats.add(StandardMaterial {
        base_color_texture: Some(images.add(wood_texture(if gfx.high() { 1024 } else { 512 }))),
        perceptual_roughness: 0.38,
        reflectance: 0.45,
        clearcoat: if gfx.arena() { 0.5 } else { 0.0 },
        clearcoat_perceptual_roughness: 0.2,
        uv_transform: bevy::math::Affine2::from_scale(Vec2::new(2.0 * fx / WOOD_TILE, 2.0 * fz / WOOD_TILE)),
        ..default()
    });
    let g = commands.spawn((Mesh3d(meshes.add(Plane3d::new(Vec3::Y, Vec2::new(fx, fz)))), MeshMaterial3d(outer), Transform::from_xyz(0.0, -0.004, 0.0), Look)).id();
    commands.entity(root).add_children(&[c, g]);
}

/// A texture's mip chain (RGBA8, each level a 2x2 box filter of the one before) and a sampler that
/// uses it, filtered anisotropically: no shimmer far off, crisp at the low angles the drivers see
/// the carpet at
pub fn with_mips(w: usize, h: usize, px: Vec<u8>, format: TextureFormat, repeat: bool) -> Image {
    use bevy::image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
    let mut data = px.clone();
    let (mut cw, mut ch, mut cur) = (w, h, px);
    let mut levels = 1;
    while cw > 1 || ch > 1 {
        let (nw, nh) = ((cw / 2).max(1), (ch / 2).max(1));
        let mut next = vec![0u8; nw * nh * 4];
        for y in 0..nh { for x in 0..nw { for k in 0..4 {
            let at = |xx: usize, yy: usize| cur[((yy.min(ch - 1)) * cw + xx.min(cw - 1)) * 4 + k] as u32;
            next[(y * nw + x) * 4 + k] = ((at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) + at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1) + 2) / 4) as u8;
        } } }
        data.extend_from_slice(&next);
        (cw, ch, cur) = (nw, nh, next);
        levels += 1;
    }
    // (Image::new checks the data is one level's: the mips go in after)
    let mut img = Image::new_uninit(Extent3d { width: w as u32, height: h as u32, depth_or_array_layers: 1 }, TextureDimension::D2, format, RenderAssetUsages::RENDER_WORLD);
    img.data = Some(data);
    img.texture_descriptor.mip_level_count = levels;
    let mode = if repeat { ImageAddressMode::Repeat } else { ImageAddressMode::ClampToEdge };
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: mode, address_mode_v: mode,
        mag_filter: ImageFilterMode::Linear, min_filter: ImageFilterMode::Linear, mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 16,
        ..default()
    });
    img
}

/// The carpet's fibers: a tileable bumpy normal map (a loop pile's tufts, ~2.5 mm apart)
fn fiber_normals() -> Image {
    let n = 256usize;
    let mut ht = vec![0f32; n * n];
    for y in 0..n { for x in 0..n {
        let (cx, cy) = ((x / 2) as i32, (y / 2) as i32);
        let h = hash(cx, cy, 1) * 0.6 + hash(x as i32, y as i32, 2) * 0.4;
        let tuft = (((x % 2) as f32 - 0.5).abs() + ((y % 2) as f32 - 0.5).abs()) * 0.5;
        ht[y * n + x] = h * (1.0 - tuft);
    } }
    let at = |x: i32, y: i32| ht[((y.rem_euclid(n as i32)) as usize) * n + (x.rem_euclid(n as i32)) as usize];
    let mut px = vec![0u8; n * n * 4];
    let k = 1.2;
    for y in 0..n as i32 { for x in 0..n as i32 {
        let dx = (at(x + 1, y) - at(x - 1, y)) * k;
        let dy = (at(x, y + 1) - at(x, y - 1)) * k;
        let v = Vec3::new(-dx, -dy, 1.0).normalize();
        let i = (y as usize * n + x as usize) * 4;
        px[i] = ((v.x * 0.5 + 0.5) * 255.0) as u8;
        px[i + 1] = ((v.y * 0.5 + 0.5) * 255.0) as u8;
        px[i + 2] = ((v.z * 0.5 + 0.5) * 255.0) as u8;
        px[i + 3] = 255;
    } }
    with_mips(n, n, px, TextureFormat::Rgba8Unorm, true)
}

/// The gym floor: maple strips (2.25 in wide, random lengths) under a varnish, a tile WOOD_TILE m
/// square, n px
fn wood_texture(n: usize) -> Image {
    let ppm = n as f32 / WOOD_TILE;
    let strip = 0.057 * ppm;
    let mut px = vec![0u8; n * n * 4];
    for y in 0..n { for x in 0..n {
        let row = (y as f32 / strip) as i32;
        // (each row's joints at its own offset, every 0.6-1.6 m)
        let off = hash(row, 0, 5) * n as f32;
        let len = (0.6 + hash(row, 1, 5)) * ppm;
        let xs = (x as f32 + off) % n as f32;
        let board = (xs / len) as i32;
        let along = xs - board as f32 * len;
        let tone = hash(row, board, 9);
        let grain = ((y as f32 * 0.9 + (x as f32 * 0.02).sin() * 6.0 + tone * 40.0) * 0.35).sin() * 0.5 + 0.5;
        let fine = hash(x as i32 / 3, y as i32, 4);
        let mut c = [0x9a as f32, 0x6c as f32, 0x42 as f32];
        let k = 0.82 + 0.3 * tone + 0.08 * grain + 0.04 * fine;
        for v in &mut c { *v *= k; }
        // (the seams between strips and boards)
        if (y as f32 % strip) < 1.0 || along < 1.0 { for v in &mut c { *v *= 0.55; } }
        let i = (y * n + x) * 4;
        for j in 0..3 { px[i + j] = c[j].clamp(0.0, 255.0) as u8; }
        px[i + 3] = 255;
    } }
    with_mips(n, n, px, TextureFormat::Rgba8UnormSrgb, true)
}

/// The carpet, w px along the field: gray with a little noise, its rolls and their seams, a
/// season's wear, and its tape
fn carpet_texture(w: usize) -> Image {
    let h = (w as f32 * W / L).round() as usize;
    let mut px = vec![0u8; w * h * 4];
    let mut seed = 0x2025_u32;
    for p in px.chunks_exact_mut(4) {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        let n = ((seed >> 8) as f32 / 16_777_216.0 - 0.5) * 18.0;
        for (i, c) in [0x5eu8, 0x61, 0x67].iter().enumerate() { p[i] = (*c as f32 + n).round().clamp(0.0, 255.0) as u8; }
        p[3] = 255;
    }
    // (world x, z to pixels)
    let (sx, sy) = (w as f32 / L, h as f32 / W);
    let to_px = |x: f32, z: f32| ((x + HL) * sx, (z + HW) * sy);
    // the wear: soft darker smudges where robots run most (round each REEF, the paths from it to
    // its CORAL STATIONS and its PROCESSOR), and a few lighter scuffs
    {
        let mut r = 0x51ee_d00d_u32;
        let mut rnd = || { r = r.wrapping_mul(1664525).wrapping_add(1013904223); (r >> 8) as f32 / 16_777_216.0 };
        let reef = |a: Alliance| { let (x, z) = a.fw(sim::field::reef::BLUE_FX, sim::field::reef::FY); Vec2::new(x, z) };
        let stations: Vec<Vec2> = sim::field::STATIONS.iter().map(|&(fx, fy, _)| { let (x, z) = sim::field::fw(fx, fy); Vec2::new(x, z) }).collect();
        let procs: Vec<Vec2> = sim::field::PROCESSORS.iter().map(|&(fx, fy)| { let (x, z) = sim::field::fw(fx, fy); Vec2::new(x, z) }).collect();
        for i in 0..90 {
            let a = if i % 2 == 0 { Alliance::Blue } else { Alliance::Red };
            let rc = reef(a);
            let c = match i % 5 {
                // (round the REEF, a robot's width off its faces)
                0 | 1 => { let t = rnd() * std::f32::consts::TAU; rc + Vec2::new(t.cos(), t.sin()) * (1.35 + 0.3 * rnd()) }
                // (on the way to a CORAL STATION)
                2 | 3 => { let s = stations[if a == Alliance::Blue { 0 } else { 2 } + (rnd() < 0.5) as usize]; rc.lerp(s, 0.35 + 0.6 * rnd()) }
                // (to the PROCESSOR, and across the field)
                _ => if rnd() < 0.5 { rc.lerp(procs[if a == Alliance::Blue { 0 } else { 1 }], 0.3 + 0.7 * rnd()) } else { Vec2::new((rnd() - 0.5) * 2.0 * HL, (rnd() - 0.5) * 1.6 * HW) },
            };
            let (rx, ry) = ((0.35 + 1.0 * rnd()) * sx, (0.25 + 0.7 * rnd()) * sy);
            let dark = rnd() < 0.8;
            let k = if dark { -5.0 } else { 3.5 } * (0.5 + rnd());
            let (cx, cy) = to_px(c.x, c.y);
            let (x0, x1) = (((cx - 2.0 * rx).max(0.0)) as usize, ((cx + 2.0 * rx) as usize).min(w));
            let (y0, y1) = (((cy - 2.0 * ry).max(0.0)) as usize, ((cy + 2.0 * ry) as usize).min(h));
            for y in y0..y1 { for x in x0..x1 {
                let (dx, dy) = ((x as f32 - cx) / rx, (y as f32 - cy) / ry);
                let f = (-(dx * dx + dy * dy)).exp() * k;
                let i = (y * w + x) * 4;
                for j in 0..3 { px[i + j] = (px[i + j] as f32 + f).round().clamp(0.0, 255.0) as u8; }
            } }
        }
    }
    // (laid in 12 ft rolls along the field: each roll's pile a shade off its neighbor's, and where
    // two meet a faint seam, a little darker, a hair lighter beside it)
    {
        let roll = 12.0 * 12.0 * IN;
        for y in 0..h {
            let fy = y as f32 / sy;
            let k = (fy / roll).floor() as i32;
            let shade = if k % 2 == 0 { 1.5f32 } else { -1.5 };
            let d = (fy - (fy / roll).round() * roll).abs() * sy;
            let seam = if (fy / roll).round() > 0.0 && fy < W - 0.1 { if d < 1.2 { -9.0 } else if d < 2.4 { 3.0 } else { 0.0 } } else { 0.0 };
            for x in 0..w {
                let i = (y * w + x) * 4;
                for c in 0..3 { px[i + c] = (px[i + c] as f32 + shade + seam).round().clamp(0.0, 255.0) as u8; }
            }
        }
    }
    // tape, in world meters
    let mut fill = |x0: f32, z0: f32, x1: f32, z1: f32, c: [u8; 3], a: f32| {
        let ((px0, py0), (px1, py1)) = (to_px(x0.min(x1), z0.min(z1)), to_px(x0.max(x1), z0.max(z1)));
        let (px0, px1) = (px0.round().max(0.0) as usize, (px1.round() as usize).min(w));
        let (py0, py1) = (py0.round().max(0.0) as usize, (py1.round() as usize).min(h));
        for y in py0..py1 { for x in px0..px1 {
            let i = (y * w + x) * 4;
            for k in 0..3 { px[i + k] = (c[k] as f32 * a + px[i + k] as f32 * (1.0 - a)).round() as u8; }
        } }
    };
    let tape = 2.0 * IN;
    // the ROBOT STARTING LINES (black gaffer tape, as view.rs drew them), scuffed where robots
    // start on them
    for a in [Alliance::Blue, Alliance::Red] {
        let (x, _) = a.fw(sim::field::START_FX, 0.0);
        fill(x - tape / 2.0, -HW, x + tape / 2.0, HW, [0x12, 0x12, 0x13], 1.0);
    }
    // the CORAL MARKS: a small ring of the alliance's tape, each
    let (blue, red) = ([0x2f, 0x6f, 0xf0], [0xe0, 0x34, 0x34]);
    for &(fx, fy) in &sim::field::CORAL_MARKS {
        for (a, c) in [(Alliance::Blue, blue), (Alliance::Red, red)] {
            let (x, z) = if a == Alliance::Blue { sim::field::fw(fx, fy) } else { sim::field::fw(L - fx, W - fy) };
            let (cx, cy) = to_px(x, z);
            let (r0, r1) = (3.0 * IN * sx, 5.0 * IN * sx);
            for y in ((cy - r1) as usize)..((cy + r1) as usize + 1).min(h) { for xx in ((cx - r1) as usize)..((cx + r1) as usize + 1).min(w) {
                let d = (xx as f32 - cx).hypot(y as f32 - cy);
                if d < r0 || d > r1 { continue }
                let i = (y * w + xx) * 4;
                for k in 0..3 { px[i + k] = c[k]; }
            } }
        }
    }
    with_mips(w, h, px, TextureFormat::Rgba8UnormSrgb, false)
}

// ------------------------------------------------------------------ where things meet the carpet

/// how dark the carpet is right under a robot's middle, and right under a piece on it (multiplied
/// in: 1 is untouched)
const ROBOT_AO: f32 = 0.5;
const PIECE_AO: f32 = 0.45;

/// all the blobs: one mesh, rebuilt each frame
#[derive(Component)]
struct Blobs(Handle<Mesh>);

/// a soft square (or disk): black, its alpha 1 in the middle falling to 0 at the edges (how much
/// of the darkness: AlphaMode::Multiply gives dst * (1 - alpha), the color being black)
fn blob_image(round: bool) -> Vec<u8> {
    let n = 64u32;
    let mut px = Vec::with_capacity((n * n * 4) as usize);
    for y in 0..n {
        for x in 0..n {
            let (u, v) = ((x as f32 + 0.5) / n as f32 * 2.0 - 1.0, (y as f32 + 0.5) / n as f32 * 2.0 - 1.0);
            let d = if round { u.hypot(v) } else { u.abs().max(v.abs()).max(0.85 * u.hypot(v)) };
            let k = (1.0 - d).clamp(0.0, 1.0);
            let k = k * k * (3.0 - 2.0 * k);
            px.extend([0, 0, 0, (255.0 * k).round() as u8]);
        }
    }
    px
}

fn empty_mesh() -> Mesh {
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, Vec::<[f32; 3]>::new())
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, Vec::<[f32; 2]>::new())
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, Vec::<[f32; 4]>::new())
        .with_inserted_indices(Indices::U32(Vec::new()))
}

fn spawn_blobs(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>, mut images: ResMut<Assets<Image>>, root: Query<Entity, With<FloorRoot>>) {
    // (a robot's square, a piece's round, in one atlas: left, right)
    let (sq, rd) = (blob_image(false), blob_image(true));
    let n = 64usize;
    let mut px = vec![0u8; 2 * n * n * 4];
    for y in 0..n { for x in 0..n {
        let (i, j) = ((y * n + x) * 4, (y * 2 * n + x) * 4);
        px[j..j + 4].copy_from_slice(&sq[i..i + 4]);
        px[j + n * 4..j + n * 4 + 4].copy_from_slice(&rd[i..i + 4]);
    } }
    let atlas = Image::new(Extent3d { width: 2 * n as u32, height: n as u32, depth_or_array_layers: 1 }, TextureDimension::D2, px, TextureFormat::Rgba8Unorm, RenderAssetUsages::default());
    let mesh = meshes.add(empty_mesh());
    let mat = mats.add(StandardMaterial { base_color_texture: Some(images.add(atlas)), unlit: true, alpha_mode: AlphaMode::Multiply, fog_enabled: false, depth_bias: 8.0, ..default() });
    let e = commands.spawn((Blobs(mesh.clone()), Mesh3d(mesh), MeshMaterial3d(mat), Transform::default(), Visibility::Hidden, NotShadowCaster, NotShadowReceiver, Look, bevy::camera::visibility::NoFrustumCulling)).id();
    // (under the floors' root: the match starting over keeps it)
    if let Ok(r) = root.single() { commands.entity(r).add_child(e); }
}

fn blobs(gfx: Res<super::gfx::Gfx>, sim: Res<Sim>, mut q: Query<(&Blobs, &mut Visibility)>, mut meshes: ResMut<Assets<Mesh>>) {
    let Ok((b, mut vis)) = q.single_mut() else { return };
    let on = gfx.arena();
    let want = if on { Visibility::Visible } else { Visibility::Hidden };
    if *vis != want { *vis = want; }
    if !on { return }
    let w = &sim.0;
    let (mut pos, mut uv, mut col, mut idx) = (Vec::<[f32; 3]>::new(), Vec::<[f32; 2]>::new(), Vec::<[f32; 4]>::new(), Vec::<u32>::new());
    // (a quad on the carpet: center, its two half-axes, which half of the atlas, how strong)
    let mut quad = |c: Vec3, a: Vec3, bb: Vec3, round: bool, k: f32| {
        let base = pos.len() as u32;
        for (s, t) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let p = c + a * s + bb * t;
            pos.push([p.x, 0.0025, p.z]);
            let u0 = if round { 0.5 } else { 0.0 };
            uv.push([u0 + 0.5 * (s + 1.0) / 2.0, (t + 1.0) / 2.0]);
            col.push([1.0, 1.0, 1.0, k]);
        }
        idx.extend([base, base + 2, base + 1, base, base + 3, base + 2]);
    };
    for r in &w.robots {
        let Some(body) = w.physics.bodies.get(r.body) else { continue };
        let p = body.translation();
        if p.y > 0.3 { continue }
        let q = *body.rotation();
        // (its footprint, bumpers and all, and a little round it: the dark falls off past the edge)
        let bt = sim::robot::BUMPER_T;
        let (hl, hw) = (r.half_l + bt + 0.12, r.half_w + bt + 0.12);
        let q = Quat::from_rotation_y(q.to_euler(EulerRot::YXZ).0);
        quad(p, q * Vec3::X * hl, q * Vec3::Z * hw, false, ROBOT_AO * (1.0 - p.y.max(0.0) / 0.3));
    }
    for pc in &w.pieces {
        let Some(body) = w.physics.bodies.get(pc.body) else { continue };
        if !body.is_enabled() { continue }
        let p = body.translation();
        let coral = pc.kind == sim::pieces::Kind::Coral;
        let r = if coral { sim::pieces::CORAL_OR } else { sim::pieces::ALGAE_R };
        let up = p.y - r;
        if !(-0.05..0.2).contains(&up) { continue }
        let k = PIECE_AO * (1.0 - up.max(0.0) / 0.2);
        let s = r * (1.3 + 2.0 * up.max(0.0));
        if coral {
            // (a CORAL lying on the carpet: a soft bar along it)
            let ax = *body.rotation() * Vec3::X;
            let along = Vec3::new(ax.x, 0.0, ax.z);
            let len = along.length() * sim::pieces::CORAL_LEN / 2.0;
            let along = along.normalize_or(Vec3::X);
            quad(p, along * (len + s * 0.6), Vec3::new(-along.z, 0.0, along.x) * s, false, k);
        } else {
            quad(p, Vec3::X * s, Vec3::Z * s, true, k);
        }
    }
    if let Some(mut m) = meshes.get_mut(&b.0) {
        m.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
        m.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
        m.insert_attribute(Mesh::ATTRIBUTE_COLOR, col);
        m.insert_indices(Indices::U32(idx));
    }
}

/// The cable protectors on the arena floor: from the scoring table's side of the field round each
/// end to the Driver Stations, where the field's network and power run (yellow lids, black ramps)
fn cable_protectors(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>) {
    let root = commands.spawn((Transform::default(), Visibility::default(), Name::new("cable protectors"))).id();
    let yellow = mats.add(StandardMaterial { base_color: Color::srgb(0.85, 0.66, 0.05), perceptual_roughness: 0.7, ..default() });
    let black = mats.add(StandardMaterial { base_color: Color::srgb(0.03, 0.03, 0.03), perceptual_roughness: 0.85, ..default() });
    let mut kids = Vec::new();
    // (a run: from a to b on the floor; its lid 10 cm wide, 3 cm high, a ramp each side)
    let mut run = |a: Vec2, b: Vec2| {
        let d = b - a;
        let len = d.length();
        let mid = (a + b) / 2.0;
        let rot = Quat::from_rotation_y(-d.y.atan2(d.x));
        let at = |y: f32, side: f32| Transform::from_translation(Vec3::new(mid.x, y, mid.y)).with_rotation(rot) * Transform::from_xyz(0.0, 0.0, side);
        kids.push(commands.spawn((Mesh3d(meshes.add(Cuboid::new(len, 0.03, 0.1))), MeshMaterial3d(yellow.clone()), at(0.015, 0.0), Look, NotShadowCaster)).id());
        for s in [-1.0f32, 1.0] {
            let ramp = at(0.008, s * 0.085) * Transform::from_rotation(Quat::from_rotation_x(s * 0.32));
            kids.push(commands.spawn((Mesh3d(meshes.add(Cuboid::new(len, 0.012, 0.075))), MeshMaterial3d(black.clone()), ramp, Look, NotShadowCaster)).id());
        }
    };
    // (the scoring table's side is +z, venue.rs: along it under the table, then round each end
    // behind the Driver Stations)
    let (zt, xe) = (HW + 1.6, HL + 2.4);
    run(Vec2::new(-xe, zt), Vec2::new(xe, zt));
    for s in [-1.0f32, 1.0] { run(Vec2::new(s * xe, zt), Vec2::new(s * xe, -HW + 0.6)); }
    commands.entity(root).add_children(&kids);
}
