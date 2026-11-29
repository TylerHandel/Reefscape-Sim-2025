//! The arena's light (from REBUILT native's arena.rs, indoors): what the field sits in, for
//! everything to be lit by and to reflect.
//!   - an environment drawn in code (no images): a gym round the field, its high-bay lights in the
//!     ceiling, the trusses' lights, the stands' crowd as a patchwork of shirts, the painted band,
//!     the banners and the big screen. The camera filters it for image-based light (diffuse fill
//!     from every side, reflections in the aluminum and polycarbonate) and shows it as the sky past
//!     the venue (gfx.rs);
//!   - the trusses' lights themselves, aimed down and in at the field (8 spot lights; no shadows,
//!     the key light keeps the one shadowed light).
//! From Medium up (gfx.rs); made once, in the background, at the start.

use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureViewDescriptor, TextureViewDimension};
use sim::field::{HL, HW};

pub struct ArenaPlugin;

impl Plugin for ArenaPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<EnvTask>().add_systems(Startup, spawn_truss_lights).add_systems(Update, (make_env, contact));
    }
}

/// The arena's environment cubemaps
#[derive(Resource)]
pub struct ArenaEnv { pub sky: Handle<Image>, pub diffuse: Handle<Image>, pub specular: Handle<Image> }

/// One of the trusses' lights
#[derive(Component)]
pub struct TrussLight;

/// How bright the environment is (cd/m^2 per unit of its radiance)
pub const ENV_INTENSITY: f32 = 550.0;
/// The trusses: height, how far out from the field's sides (venue.rs draws them)
pub const TRUSS_Y: f32 = 7.2;
pub const TRUSS_OUT: f32 = 1.2;
/// The gym: its walls' x, the back and near walls' z, its ceiling
pub const GYM_X: f32 = 22.0;
pub const GYM_ZB: f32 = -14.4;
pub const GYM_ZN: f32 = 13.0;
pub const GYM_H: f32 = 11.0;
/// where the environment is seen from (about a camera's height, the field's middle)
const EYE: Vec3 = Vec3::new(0.0, 1.6, 0.0);

/// the trusses' lights: (where, which way it points), every other one of the cans venue.rs hangs
pub fn truss_lights() -> Vec<(Vec3, Vec3)> {
    let zt = HW + TRUSS_OUT;
    let mut v = Vec::new();
    for s in [-1.0f32, 1.0] {
        let mut x = -HL + 0.6;
        while x <= HL - 0.5 {
            // (aimed down and in: 0.55 rad off straight down, toward the field)
            v.push((Vec3::new(x, TRUSS_Y - 0.42, s * zt), Vec3::new(0.0, -(0.55f32).cos(), -s * (0.55f32).sin())));
            x += 4.4;
        }
    }
    v
}

fn spawn_truss_lights(mut commands: Commands) {
    for (p, d) in truss_lights() {
        commands.spawn((
            SpotLight { color: Color::srgb(1.0, 0.985, 0.96), intensity: 1_600_000.0, range: 14.0, radius: 0.13, shadow_maps_enabled: false, inner_angle: 0.3, outer_angle: 0.62, ..default() },
            Transform::from_translation(p).looking_to(d, Vec3::Y),
            Visibility::Hidden,
            TrussLight,
        ));
    }
}

/// On Ultra the trusses' lights cast contact shadows too (the camera marches them, gfx.rs)
fn contact(gfx: Res<super::gfx::Gfx>, mut spots: Query<&mut SpotLight, With<TrussLight>>) {
    let on = *gfx == super::gfx::Gfx::Ultra;
    for mut l in &mut spots { if l.contact_shadows_enabled != on { l.contact_shadows_enabled = on; } }
}

// ------------------------------------------------------------------ the environment
/// a hash of a cell (0..1)
pub(crate) fn hash(a: i32, b: i32, c: i32) -> f32 {
    let mut h = (a as u32).wrapping_mul(0x8da6_b343) ^ (b as u32).wrapping_mul(0xd816_3841) ^ (c as u32).wrapping_mul(0xcb1a_b31f);
    h ^= h >> 13;
    h = h.wrapping_mul(0x5bd1_e995);
    h ^= h >> 15;
    (h & 0xff_ffff) as f32 / 16_777_216.0
}
/// the crowd's shirts (sRGB)
pub(crate) const SHIRTS: [u32; 18] = [0x1d4ed8, 0xdc2626, 0x16a34a, 0xf59e0b, 0x7c3aed, 0x0891b2, 0xea580c, 0xdb2777, 0x111827, 0xf3f4f6, 0x65a30d, 0x0f766e, 0xfacc15, 0x9f1239, 0x1e3a8a, 0x6b7280, 0x4338ca, 0xb91c1c];
/// a shirt's color, linear
pub(crate) fn shirt(i: usize) -> Vec3 {
    let s = SHIRTS[i % 18];
    let c = Color::srgb_u8((s >> 16) as u8, (s >> 8) as u8, s as u8).to_linear();
    Vec3::new(c.red, c.green, c.blue)
}

/// What the arena's surfaces send back toward EYE along d (linear, relative units: a lit wall
/// ~0.05, the lights tens): the trusses' lights, the ceiling's high-bay lights, the floor, the
/// walls with the stands, their crowd, the banners and the screen
fn radiance(d: Vec3, lights: &[(Vec3, Vec3)]) -> Vec3 {
    let d = d.normalize();
    // the trusses' lights, seen as small bright discs (brighter seen from in front of the can)
    for &(p, aim) in lights {
        let to = (p - EYE).normalize();
        if d.dot(to) > 0.99993 {
            let face = aim.dot(-to).max(0.0);
            return Vec3::new(1.0, 0.95, 0.85) * (20.0 + 40.0 * face);
        }
    }
    // where the ray meets the gym's box
    let mut t = f32::INFINITY;
    let mut surf = 0;
    if d.y > 1e-4 { let tt = (GYM_H - EYE.y) / d.y; if tt < t { t = tt; surf = 1; } }
    if d.y < -1e-4 { let tt = -EYE.y / d.y; if tt < t { t = tt; surf = 2; } }
    if d.x.abs() > 1e-4 { let tt = ((GYM_X * d.x.signum()) - EYE.x) / d.x; if tt < t { t = tt; surf = 3; } }
    if d.z > 1e-4 { let tt = (GYM_ZN - EYE.z) / d.z; if tt < t { t = tt; surf = 4; } }
    if d.z < -1e-4 { let tt = (GYM_ZB - EYE.z) / d.z; if tt < t { t = tt; surf = 5; } }
    let p = EYE + d * t;
    match surf {
        // the ceiling: a dark steel deck and its rows of high-bay lights
        1 => {
            let (gx, gz) = ((p.x / 4.5).round() * 4.5, (p.z / 4.0).round() * 4.0);
            let r = Vec2::new(p.x - gx, p.z - gz).length();
            if r < 0.32 { Vec3::new(1.0, 0.97, 0.9) * 45.0 }
            else if r < 0.42 { Vec3::splat(0.05) }
            // (the roof's joists, lit from below)
            else if (p.x / 1.5).fract().abs() < 0.04 { Vec3::splat(0.03) }
            else { Vec3::new(0.012, 0.013, 0.016) }
        }
        // the floor: the lit carpet, the gym's wood floor round it in the trusses' spill
        2 => if p.x.abs() < HL && p.z.abs() < HW { Vec3::new(0.13, 0.135, 0.14) } else { Vec3::new(0.05, 0.035, 0.022) },
        // the walls
        _ => {
            let along = if surf == 3 { p.z } else { p.x };
            let y = p.y;
            let back = surf == 5;
            let near = surf == 4;
            // the screen high on the back wall: the score's glow, blue and red either side
            if back && along.abs() < 3.2 && (5.2..8.8).contains(&y) {
                let u = (along + 3.2) / 6.4;
                return if u < 0.3 { Vec3::new(0.05, 0.12, 0.6) } else if u > 0.7 { Vec3::new(0.55, 0.06, 0.05) } else { Vec3::splat(0.25) } * 3.0;
            }
            // the stands and their crowd: a patchwork of shirts, the rows' shadows between
            let stands = (back && along.abs() < 12.5 && y < 4.5) || (near && (4.0..12.5).contains(&along.abs()) && y < 3.0);
            if stands {
                let (cx, cy) = ((along / 0.5).floor() as i32, (y / 0.42).floor() as i32);
                let h = hash(cx, cy, surf);
                let fy = (y / 0.42).fract();
                if fy < 0.18 { return Vec3::splat(0.012); }
                if h > 0.72 { return Vec3::new(0.02, 0.022, 0.026); } // (an empty seat)
                let skin = fy > 0.78;
                let c = if skin { Vec3::new(0.32, 0.18, 0.11) * (0.4 + 0.6 * hash(cx, cy, 7)) } else { shirt((hash(cx, cy, 3) * 18.0) as usize) };
                return c * 0.09;
            }
            // the painted band round the gym (REEFSCAPE's deep blue)
            if (3.35..3.85).contains(&y) { return Vec3::new(0.012, 0.03, 0.09) * 0.6; }
            // banners over the stands
            if (4.9..7.5).contains(&y) && (back || near || surf == 3) {
                let k = ((along + 0.65) / 2.6).floor();
                let off = along + 0.65 - k * 2.6;
                if off < 1.3 && along.abs() < 15.0 {
                    let i = k as i32;
                    let base = shirt((hash(i, surf, 11) * 18.0) as usize);
                    let stripe = ((y - 4.9) / 2.6 * 10.0) as i32 % 5 == 1;
                    return if stripe { shirt((hash(i, surf, 13) * 18.0) as usize) * 0.1 } else { base * 0.1 };
                }
            }
            // the bare wall, lit more toward the floor
            let k = 0.035 - 0.0015 * y;
            Vec3::new(k, k * 1.02, k * 1.08)
        }
    }
}

/// a cubemap texel's direction (wgpu's face order and orientation)
fn face_dir(face: usize, u: f32, v: f32) -> Vec3 {
    match face {
        0 => Vec3::new(1.0, -v, -u),
        1 => Vec3::new(-1.0, -v, u),
        2 => Vec3::new(u, 1.0, v),
        3 => Vec3::new(u, -1.0, -v),
        4 => Vec3::new(u, -v, 1.0),
        _ => Vec3::new(-u, -v, -1.0),
    }
}
/// every texel of an n x n cube: (face, direction, solid angle)
fn texels(n: usize) -> Vec<(usize, Vec3, f32)> {
    let mut v = Vec::with_capacity(n * n * 6);
    for face in 0..6 { for y in 0..n { for x in 0..n {
        let (u, w) = (2.0 * (x as f32 + 0.5) / n as f32 - 1.0, 2.0 * (y as f32 + 0.5) / n as f32 - 1.0);
        let d = face_dir(face, u, w);
        let l2 = d.length_squared();
        // (a texel's solid angle: its area, 4/n^2, over the distance cubed)
        v.push((face, d / l2.sqrt(), 4.0 / (n * n) as f32 / (l2 * l2.sqrt())));
    } } }
    v
}
fn cube(n: u32, mips: u32, data: Vec<u8>) -> Image {
    // (Image::new checks the data is one level's: the mips go in after)
    let mut img = Image::new_uninit(Extent3d { width: n, height: n, depth_or_array_layers: 6 }, TextureDimension::D2, TextureFormat::Rgba16Float, RenderAssetUsages::RENDER_WORLD);
    img.data = Some(data);
    img.texture_descriptor.mip_level_count = mips;
    img.texture_view_descriptor = Some(TextureViewDescriptor { dimension: Some(TextureViewDimension::Cube), ..default() });
    img
}
/// an f32 as IEEE half (round to nearest; the radiance here is never negative, NaN or tiny enough
/// to matter as a subnormal)
fn f16_bits(x: f32) -> u16 {
    let b = x.to_bits();
    let sign = ((b >> 16) & 0x8000) as u16;
    let exp = ((b >> 23) & 0xff) as i32 - 127 + 15;
    let man = b & 0x7f_ffff;
    if exp <= 0 { return sign }
    if exp >= 31 { return sign | 0x7bff }
    let h = ((exp as u32) << 10) | (man >> 13);
    let h = h + ((man >> 12) & 1); // (round half up)
    sign | (h.min(0x7bff) as u16)
}
fn push(data: &mut Vec<u8>, c: Vec3) { for k in [c.x, c.y, c.z, 1.0] { data.extend_from_slice(&f16_bits(k).to_le_bytes()); } }

/// The environment, drawn into cubemaps once: the sky (128 a face), and its light filtered here on
/// the CPU, not by the GPU every frame: the diffuse light from every side (16 a face) and the
/// specular, its mips blurrier for rougher surfaces (64 a face, 7 mips, mip k for perceptual
/// roughness k/6: a Phong lobe of GGX's width)
fn build_env() -> EnvBytes {
    let lights = truss_lights();
    let rad = |d: Vec3| radiance(d, &lights);
    let mut sky = Vec::new();
    for (_, d, _) in texels(128) { push(&mut sky, rad(d)); }
    // the source the filters gather from (32 and 16 a face): direction, radiance, solid angle
    let src = |n: usize| -> Vec<(Vec3, Vec3, f32)> { texels(n).into_iter().map(|(_, d, sa)| (d, rad(d), sa)).collect() };
    let (src32, src16) = (src(32), src(16));
    // (a lobe max(0, n.d)^p's average of the radiance, each texel weighed by its solid angle)
    let gather = |src: &[(Vec3, Vec3, f32)], n: Vec3, p: f32| {
        let (mut c, mut w) = (Vec3::ZERO, 0.0f32);
        for (d, l, sa) in src {
            let k = n.dot(*d);
            if k <= 0.0 { continue }
            let wk = k.powf(p) * sa;
            c += *l * wk;
            w += wk;
        }
        c / w.max(1e-9)
    };
    // the diffuse light: the cosine-weighted average (irradiance over pi)
    let mut diffuse = Vec::new();
    for (_, n, _) in texels(16) { push(&mut diffuse, gather(&src16, n, 1.0)); }
    let mips = 7u32;
    let mut levels: Vec<Vec<Vec3>> = Vec::new();
    for k in 0..mips {
        let n = 64usize >> k;
        let r = k as f32 / (mips - 1) as f32;
        let alpha = (r * r).max(1e-3);
        let p = (2.0 / (alpha * alpha) - 2.0).max(1.0);
        let lv: Vec<Vec3> = texels(n).into_iter().map(|(_, d, _)| {
            if k <= 1 {
                // (sharp: the radiance itself, a few points across the texel)
                let e = 0.5 / n as f32;
                let t = d.any_orthonormal_vector() * e * 2.0;
                let b = d.cross(t);
                (rad(d + t) + rad(d - t) + rad(d + b) + rad(d - b)) * 0.25
            } else if k == 2 { gather(&src32, d, p) } else { gather(&src16, d, p) }
        }).collect();
        levels.push(lv);
    }
    // (wgpu's layer-major order: each face's mips together)
    let mut spec = Vec::new();
    for face in 0..6 {
        for (k, lv) in levels.iter().enumerate() {
            let n = 64usize >> k;
            for c in &lv[face * n * n..(face + 1) * n * n] { push(&mut spec, *c); }
        }
    }
    EnvBytes { sky, diffuse, spec, mips }
}

struct EnvBytes { sky: Vec<u8>, diffuse: Vec<u8>, spec: Vec<u8>, mips: u32 }

/// the environment being made
#[derive(Resource, Default)]
struct EnvTask(Option<bevy::tasks::Task<EnvBytes>>);

/// Made in the background the first time the preset wants it (not on Low), swapped in when it's
/// done (it takes a moment)
fn make_env(gfx: Res<super::gfx::Gfx>, env: Option<Res<ArenaEnv>>, mut task: ResMut<EnvTask>, mut images: ResMut<Assets<Image>>, mut commands: Commands) {
    if env.is_some() { return }
    if task.0.is_none() && gfx.arena() { task.0 = Some(bevy::tasks::AsyncComputeTaskPool::get().spawn(async move { build_env() })); }
    let Some(t) = &mut task.0 else { return };
    let Some(b) = bevy::tasks::block_on(bevy::tasks::futures_lite::future::poll_once(t)) else { return };
    task.0 = None;
    commands.insert_resource(ArenaEnv { sky: images.add(cube(128, 1, b.sky)), diffuse: images.add(cube(16, 1, b.diffuse)), specular: images.add(cube(64, b.mips, b.spec)) });
}
