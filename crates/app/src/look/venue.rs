//! The venue round the field (after REBUILT native's venue.rs, whose model is the browser game's
//! export; here it's built in code, for REEFSCAPE's field): the bleachers and their crowd, the
//! scoring table and its volunteers, the drive teams at their Driver Stations behind each ALLIANCE
//! WALL (with their shelves, laptops, team signs and stack lights) and the HUMAN PLAYERS at the
//! CORAL STATIONS and PROCESSORS, the lighting trusses and their cans, the pipe and drape with its
//! team banners behind each end. Drawn only: nothing here touches the simulation, and nothing casts
//! or takes a shadow. A handful of meshes, one per material (geom.rs), so a handful of draw calls.
//! From Medium up (gfx.rs); the drive team in front of the camera (at the Driver Station view)
//! isn't drawn.

use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::prelude::*;
use sim::field::{Alliance, HL, HW};

use super::arena::{hash, shirt, TRUSS_OUT, TRUSS_Y};
use super::geom::{lin, truss, Builder};
use super::materials::Look;

pub struct VenuePlugin;

impl Plugin for VenuePlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, spawn).add_systems(PostUpdate, (show, drive_teams, stack_lights, signs).after(TransformSystems::Propagate));
    }
}

#[derive(Component)]
struct Venue;
/// a Driver Station's drive team (its alliance, which station), and where it stands
#[derive(Component)]
struct DriveTeam(Vec3);
/// a Driver Station's stack light's alliance-colored lamp
#[derive(Component)]
struct StackLamp(Alliance);
/// a Driver Station's team sign over it (its alliance, which station), its face's image
#[derive(Component)]
struct Sign { alliance: Alliance, ds: usize, image: Handle<Image> }

/// the Driver Stations' middles across the ALLIANCE WALL (world z) and their width: 3 across the
/// wall's straight part between the CORAL STATIONS (216.7 in: cam.rs DS_W), 72 in each, their
/// shelves 69 in
pub const DS_Z: [f32; 3] = [-crate::cam::DS_W, 0.0, crate::cam::DS_W];
pub const DS_W: f32 = crate::cam::DS_W;
/// the scoring table: its middle's z, its half length
const TABLE_Z: f32 = HW + 2.2;
const TABLE_HL: f32 = 1.9;

/// what a person wears
struct Wear { shirt: [f32; 4], pants: [f32; 4], skin: [f32; 4] }

fn wear(i: i32, j: i32, k: i32) -> Wear {
    let s = shirt((hash(i, j, k) * 18.0) as usize);
    let skin = Vec3::new(0.32, 0.18, 0.11) * (0.35 + 0.75 * hash(i, j, k + 7));
    let pants = if hash(i, j, k + 3) < 0.6 { Vec3::new(0.02, 0.03, 0.06) } else { Vec3::new(0.05, 0.045, 0.04) };
    Wear { shirt: [s.x, s.y, s.z, 1.0], pants: [pants.x, pants.y, pants.z, 1.0], skin: [skin.x, skin.y, skin.z, 1.0] }
}

/// A person standing at `at` (their feet), facing `face` (level): legs, body, arms, head; only the
/// faces that can be seen from in front and the sides (none face away or down)
fn standing(b: &mut Builder, at: Vec3, face: Vec3, wr: &Wear, tall: f32) {
    let rot = Quat::from_rotation_arc(Vec3::Z, Vec3::new(face.x, 0.0, face.z).normalize_or(Vec3::Z));
    let seen = |n: Vec3| n != -Vec3::Y && n != -Vec3::Z;
    let k = tall;
    b.cuboid_some(at + Vec3::Y * 0.42 * k, Vec3::new(0.15, 0.42, 0.1) * Vec3::new(1.0, k, 1.0), rot, wr.pants, seen);
    b.cuboid_some(at + Vec3::Y * 1.14 * k, Vec3::new(0.2, 0.3 * k, 0.12), rot, wr.shirt, seen);
    for s in [-1.0f32, 1.0] { b.cuboid_some(at + rot * Vec3::new(s * 0.25, 1.12 * k, 0.0), Vec3::new(0.05, 0.27 * k, 0.06), rot, wr.shirt, seen); }
    b.cuboid_some(at + Vec3::Y * (1.44 * k + 0.12), Vec3::new(0.09, 0.11, 0.1), rot, wr.skin, seen);
}

/// A person sitting on a seat at `at` (the seat's top, under their middle), facing `face`
fn seated(b: &mut Builder, at: Vec3, face: Vec3, wr: &Wear) {
    let f = Vec3::new(face.x, 0.0, face.z).normalize_or(Vec3::Z);
    let rot = Quat::from_rotation_arc(Vec3::Z, f);
    let seen = |n: Vec3| n != -Vec3::Y && n != -Vec3::Z;
    // (thighs forward over the seat's edge, shins down in front of it)
    b.cuboid_some(at + f * 0.22 + Vec3::Y * 0.07, Vec3::new(0.16, 0.07, 0.22), rot, wr.pants, seen);
    b.cuboid_some(at + f * 0.4 - Vec3::Y * 0.2, Vec3::new(0.15, 0.22, 0.07), rot, wr.pants, seen);
    b.cuboid_some(at + Vec3::Y * 0.44, Vec3::new(0.2, 0.3, 0.12), rot, wr.shirt, seen);
    b.cuboid_some(at + Vec3::Y * (0.74 + 0.12), Vec3::new(0.09, 0.11, 0.1), rot, wr.skin, seen);
}

#[allow(clippy::too_many_arguments)]
fn spawn(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>, mut images: ResMut<Assets<Image>>) {
    let (mut matte, mut metal, mut cloth, mut glow, mut lens) = (Builder::default(), Builder::default(), Builder::default(), Builder::default(), Builder::default());
    let mut teams: Vec<(Vec3, Builder)> = Vec::new();
    let mut lamps: Vec<(Alliance, Builder)> = Vec::new();
    let mut signs: Vec<(Alliance, usize, Vec3)> = Vec::new();

    // ---- the bleachers: the back stands (across the field from the scoring table) and the near
    // ones either side of the table; each row a riser and its seat plank, the crowd on them
    let plank = lin(Color::srgb(0.55, 0.57, 0.6));
    let riser = lin(Color::srgb(0.08, 0.085, 0.1));
    let rail = lin(Color::srgb(0.6, 0.62, 0.65));
    let stand = |matte: &mut Builder, metal: &mut Builder, x0: f32, x1: f32, z0: f32, dir: f32, rows: usize, seed: i32| {
        for row in 0..rows {
            let (za, zb) = (z0 + dir * row as f32 * 0.8, z0 + dir * (row as f32 + 1.0) * 0.8);
            let top = 0.45 + 0.4 * row as f32;
            let c = Vec3::new((x0 + x1) / 2.0, top / 2.0, (za + zb) / 2.0);
            // (the riser: its front, top and ends; the plank along its front edge)
            matte.cuboid_some(c, Vec3::new((x1 - x0) / 2.0, top / 2.0, 0.4), Quat::IDENTITY, riser, |n| n.y >= 0.0 && n.z * dir <= 0.0);
            metal.block(Vec3::new(c.x, top + 0.02, za + dir * 0.2), Vec3::new((x1 - x0) / 2.0, 0.02, 0.15), plank);
            // the crowd: two in three seats full
            let mut x = x0 + 0.35;
            let mut i = 0;
            while x < x1 - 0.3 {
                // (an aisle every 6 m)
                let aisle = ((x - x0) % 6.0) < 0.9;
                if !aisle && hash(i, row as i32, seed) < 0.68 {
                    let jit = (hash(i, row as i32, seed + 1) - 0.5) * 0.1;
                    seated(matte, Vec3::new(x + jit, top + 0.04, za + dir * 0.2), Vec3::new(0.0, 0.0, -dir), &wear(i, row as i32, seed));
                }
                x += 0.55;
                i += 1;
            }
        }
        // (the rail along the top row's back)
        let zt = z0 + dir * rows as f32 * 0.8;
        let yt = 0.45 + 0.4 * (rows - 1) as f32;
        metal.tube(Vec3::new(x0, yt + 1.0, zt), Vec3::new(x1, yt + 1.0, zt), 0.025, 6, rail);
        let mut x = x0;
        while x <= x1 + 0.01 { metal.tube(Vec3::new(x, yt, zt), Vec3::new(x, yt + 1.0, zt), 0.02, 6, rail); x += 2.0; }
    };
    stand(&mut matte, &mut metal, -12.5, 12.5, -(HW + 2.5), -1.0, 9, 1);
    stand(&mut matte, &mut metal, -12.5, -4.0, HW + 3.4, 1.0, 5, 2);
    stand(&mut matte, &mut metal, 4.0, 12.5, HW + 3.4, 1.0, 5, 3);

    // ---- the lighting trusses: one along each side of the field, on a tower at each end; their
    // cans hung under them every 2.2 m (every other one lit, arena.rs), aimed down and in
    let steel = lin(Color::srgb(0.62, 0.63, 0.66));
    let black = lin(Color::srgb(0.02, 0.02, 0.022));
    let (xe, zt) = (HL + 2.2, HW + TRUSS_OUT);
    for s in [-1.0f32, 1.0] {
        truss(&mut metal, Vec3::new(-xe, TRUSS_Y, s * zt), Vec3::new(xe, TRUSS_Y, s * zt), 0.3, Vec3::Y, 0.024, 0.009, steel);
        for x in [-xe, xe] {
            truss(&mut metal, Vec3::new(x, 0.0, s * zt), Vec3::new(x, TRUSS_Y - 0.15, s * zt), 0.3, Vec3::X, 0.024, 0.009, steel);
            metal.block(Vec3::new(x, 0.01, s * zt), Vec3::new(0.35, 0.01, 0.35), black);
        }
        let mut x = -HL + 0.6;
        let aim = Vec3::new(0.0, -(0.55f32).cos(), -s * (0.55f32).sin());
        while x <= HL - 0.5 {
            let p = Vec3::new(x, TRUSS_Y - 0.42, s * zt);
            // (the yoke from the truss, the can, its lens facing where it's aimed)
            metal.tube(Vec3::new(x, TRUSS_Y - 0.15, s * zt), p + Vec3::Y * 0.12, 0.012, 4, black);
            matte.tube(p - aim * 0.16, p + aim * 0.1, 0.1, 10, black);
            let n0 = aim.any_orthonormal_vector();
            let n1 = aim.cross(n0);
            let c = p + aim * 0.102;
            let r = 0.085;
            let q = [c + (n0 + n1) * r * 0.707, c + (n0 - n1) * r * 0.707, c - (n0 + n1) * r * 0.707, c - (n0 - n1) * r * 0.707];
            let mut quad = [q[0], q[1], q[2], q[3]];
            if (quad[1] - quad[0]).cross(quad[2] - quad[0]).dot(aim) < 0.0 { quad.reverse(); }
            lens.quad(quad, [[0.0, 0.0]; 4], [1.0; 4]);
            x += 2.2;
        }
    }

    // ---- the pipe and drape behind each end, past the drive teams, and its team banners
    let drape = lin(Color::srgb(0.012, 0.012, 0.016));
    let chrome = lin(Color::srgb(0.8, 0.8, 0.82));
    for s in [-1.0f32, 1.0] {
        let x = s * (HL + 3.4);
        let (z0, z1, top) = (-7.0f32, 7.0f32, 2.45f32);
        // (the cloth hangs in folds: a strip whose x waves along z, 15 cm a fold)
        let n = 280;
        for k in 0..n {
            let (za, zb) = (z0 + (z1 - z0) * k as f32 / n as f32, z0 + (z1 - z0) * (k + 1) as f32 / n as f32);
            let off = |z: f32| s * 0.04 * (z * std::f32::consts::TAU / 0.15).sin();
            let (pa, pb) = (Vec3::new(x + off(za), 0.0, za), Vec3::new(x + off(zb), 0.0, zb));
            let mut q = [pa, pb, pb + Vec3::Y * top, pa + Vec3::Y * top];
            // (facing the field)
            if (q[1] - q[0]).cross(q[2] - q[0]).x * s > 0.0 { q.reverse(); }
            cloth.quad(q, [[0.0, 0.0]; 4], drape);
        }
        let mut z = z0;
        while z <= z1 + 0.01 {
            metal.tube(Vec3::new(x - s * 0.06, 0.0, z), Vec3::new(x - s * 0.06, top + 0.05, z), 0.02, 6, chrome);
            metal.block(Vec3::new(x - s * 0.06, 0.005, z), Vec3::new(0.18, 0.005, 0.18), chrome);
            z += 2.0;
        }
        metal.tube(Vec3::new(x - s * 0.06, top + 0.05, z0), Vec3::new(x - s * 0.06, top + 0.05, z1), 0.018, 6, chrome);
        // (the banners: a team's colors, a stripe, a white panel for its name)
        for (k, bz) in [-6.0f32, -4.0, 4.0, 6.0].into_iter().enumerate() {
            let i = k as i32 + if s > 0.0 { 10 } else { 0 };
            let base = shirt((hash(i, 4, 11) * 18.0) as usize);
            let stripe = shirt((hash(i, 4, 13) * 18.0) as usize);
            let fx = x - s * 0.1;
            let at = |z: f32, y: f32| Vec3::new(fx, y, bz + z);
            let face = |b: &mut Builder, z0: f32, z1: f32, y0: f32, y1: f32, c: Vec3, dx: f32| {
                let mut q = [at(z0, y0) - Vec3::X * s * dx, at(z1, y0) - Vec3::X * s * dx, at(z1, y1) - Vec3::X * s * dx, at(z0, y1) - Vec3::X * s * dx];
                if (q[1] - q[0]).cross(q[2] - q[0]).x * s > 0.0 { q.reverse(); }
                b.quad(q, [[0.0, 0.0]; 4], [c.x, c.y, c.z, 1.0]);
            };
            face(&mut cloth, -0.5, 0.5, 0.6, 2.3, base * 0.9, 0.0);
            face(&mut cloth, -0.5, 0.5, 1.75, 1.9, stripe, 0.003);
            face(&mut cloth, -0.36, 0.36, 1.0, 1.55, Vec3::splat(0.85), 0.003);
        }
    }

    // ---- the scoring table: its top, its skirt toward the field, its monitors, the scorekeepers
    let skirt = lin(Color::srgb(0.015, 0.015, 0.02));
    let top = lin(Color::srgb(0.25, 0.24, 0.22));
    matte.block(Vec3::new(0.0, 0.745, TABLE_Z), Vec3::new(TABLE_HL, 0.015, 0.4), top);
    matte.cuboid_some(Vec3::new(0.0, 0.37, TABLE_Z - 0.39), Vec3::new(TABLE_HL, 0.37, 0.01), Quat::IDENTITY, skirt, |n| n.z < 0.0);
    for (k, x) in [-1.3f32, -0.45, 0.45, 1.3].into_iter().enumerate() {
        // (a monitor on its stand, facing the volunteer behind it, its screen lit)
        matte.block(Vec3::new(x, 0.98, TABLE_Z - 0.1), Vec3::new(0.27, 0.17, 0.02), black);
        matte.block(Vec3::new(x, 0.8, TABLE_Z - 0.1), Vec3::new(0.08, 0.04, 0.06), black);
        let mut q = [Vec3::new(x - 0.25, 0.83, TABLE_Z - 0.078), Vec3::new(x + 0.25, 0.83, TABLE_Z - 0.078), Vec3::new(x + 0.25, 1.13, TABLE_Z - 0.078), Vec3::new(x - 0.25, 1.13, TABLE_Z - 0.078)];
        if (q[1] - q[0]).cross(q[2] - q[0]).z < 0.0 { q.reverse(); }
        let c = if k == 0 { [0.04, 0.09, 0.5, 1.0] } else if k == 3 { [0.45, 0.05, 0.04, 1.0] } else { [0.2, 0.22, 0.25, 1.0] };
        glow.quad(q, [[0.0, 0.0]; 4], c);
        seated(&mut matte, Vec3::new(x, 0.48, TABLE_Z + 0.55), -Vec3::Z, &wear(k as i32, 0, 41));
        matte.block(Vec3::new(x, 0.45, TABLE_Z + 0.6), Vec3::new(0.22, 0.02, 0.22), black);
    }
    // (the referees along the near side, the field reset crew by the BARGE)
    for (k, x) in [-6.0f32, 6.0].into_iter().enumerate() {
        let ref_wear = Wear { shirt: [0.6, 0.6, 0.6, 1.0], pants: [0.01, 0.01, 0.015, 1.0], skin: wear(k as i32, 1, 43).skin };
        standing(&mut matte, Vec3::new(x, 0.0, HW + 0.7), -Vec3::Z, &ref_wear, 1.0);
    }
    for (k, z) in [-(HW + 0.9), HW + 0.9].into_iter().enumerate() {
        standing(&mut matte, Vec3::new(1.5, 0.0, z), Vec3::new(-0.3, 0.0, -z.signum()), &wear(k as i32, 2, 45), 0.97);
    }

    // ---- each ALLIANCE WALL's Driver Stations: the shelf on the drivers' side, its laptop and
    // controller, the team sign and stack light over it, its drive team
    let alu = lin(Color::srgb(0.7, 0.71, 0.74));
    for a in [Alliance::Blue, Alliance::Red] {
        let s = if a == Alliance::Blue { -1.0f32 } else { 1.0 };
        let wall_x = s * (HL + 0.1);
        for (d, &z) in DS_Z.iter().enumerate() {
            // (the shelf: 12 in deep at 3 ft, on its brackets)
            let shelf = Vec3::new(wall_x + s * 0.15, 0.93, z);
            metal.block(shelf, Vec3::new(0.15, 0.012, DS_W / 2.0 - 0.06), alu);
            for e in [-1.0f32, 1.0] { metal.block(Vec3::new(wall_x + s * 0.08, 0.85, z + e * (DS_W / 2.0 - 0.15)), Vec3::new(0.08, 0.07, 0.01), alu); }
            // (a laptop open on it, facing the drivers, and a controller)
            let lz = z + 0.25 * (hash(d as i32, s as i32, 5) - 0.5);
            matte.block(shelf + Vec3::new(s * 0.03, 0.022, lz - z), Vec3::new(0.11, 0.008, 0.16), black);
            let hinge = shelf + Vec3::new(-s * 0.08, 0.03, lz - z);
            let back = Vec3::new(s * 0.03, 0.2, 0.0);
            matte.cuboid(hinge + back / 2.0, Vec3::new(0.006, 0.105, 0.16), Quat::from_rotation_z(s * 0.15), black);
            let mut q = [hinge + Vec3::new(s * 0.01, 0.02, -0.145), hinge + Vec3::new(s * 0.01, 0.02, 0.145), hinge + back + Vec3::new(s * 0.01, -0.01, 0.145), hinge + back + Vec3::new(s * 0.01, -0.01, -0.145)];
            if (q[1] - q[0]).cross(q[2] - q[0]).x * s < 0.0 { q.reverse(); }
            glow.quad(q, [[0.0, 0.0]; 4], [0.12, 0.16, 0.24, 1.0]);
            matte.block(shelf + Vec3::new(s * 0.04, 0.03, lz - z + if lz > z { -0.35 } else { 0.35 }), Vec3::new(0.05, 0.02, 0.08), black);
            // (the team sign over it, on the wall's top, facing the field; its frame)
            signs.push((a, d, Vec3::new(wall_x - s * 0.06, sim::field::WALL_H + 0.2, z)));
            matte.block(Vec3::new(wall_x, sim::field::WALL_H + 0.2, z), Vec3::new(0.05, 0.17, 0.47), black);
            // (the stack light over the station: its alliance's lamp, an amber one, on a post)
            let post = Vec3::new(wall_x, sim::field::WALL_H, z + DS_W / 2.0 - 0.1);
            metal.tube(post, post + Vec3::Y * 0.18, 0.012, 6, black);
            let mut lamp = Builder::default();
            lamp.tube(post + Vec3::Y * 0.18, post + Vec3::Y * 0.26, 0.035, 10, [1.0; 4]);
            lamps.push((a, lamp));
            matte.tube(post + Vec3::Y * 0.26, post + Vec3::Y * 0.32, 0.035, 10, [0.55, 0.3, 0.02, 1.0]);
            matte.block(post + Vec3::Y * 0.33, Vec3::new(0.035, 0.01, 0.035), black);
            // (its drive team: the driver, the operator, the coach behind)
            let mut tb = Builder::default();
            let face = Vec3::new(-s, 0.0, 0.0);
            for (k, (dz, dx, tall)) in [(-0.35f32, 0.55f32, 0.98f32), (0.35, 0.55, 1.02), (0.05, 1.05, 1.05)].into_iter().enumerate() {
                standing(&mut tb, Vec3::new(wall_x + s * dx, 0.0, z + dz), face, &wear(d as i32 + 3 * (s > 0.0) as i32, k as i32, 47), tall);
            }
            teams.push((Vec3::new(wall_x + s * 0.8, 1.5, z), tb));
        }
    }
    // (the HUMAN PLAYERS: behind each CORAL STATION's chute, and at each PROCESSOR)
    for (i, &(fx, fy, deg)) in sim::field::STATIONS.iter().enumerate() {
        let (x, z) = sim::field::fw(fx, fy);
        let a = deg.to_radians();
        let out = Vec3::new(a.cos(), 0.0, -a.sin());
        standing(&mut matte, Vec3::new(x, 0.0, z) - out * 1.0, out, &wear(i as i32, 5, 49), 1.0);
    }
    for (i, &(fx, fy)) in sim::field::PROCESSORS.iter().enumerate() {
        let (x, z) = sim::field::fw(fx, fy);
        let s = z.signum();
        standing(&mut matte, Vec3::new(x + 0.9, 0.0, z + s * 1.2), Vec3::new(0.0, 0.0, -s), &wear(i as i32, 6, 51), 1.0);
    }

    // the materials: plain (the venue's lit by the arena, not shadowed), the trusses' and rails'
    // metal, the drapes' cloth, the screens' and lenses' glow
    let plain = mats.add(StandardMaterial { base_color: Color::WHITE, perceptual_roughness: 0.82, reflectance: 0.3, ..default() });
    let shiny = mats.add(StandardMaterial { base_color: Color::WHITE, perceptual_roughness: 0.38, metallic: 0.75, ..default() });
    let fabric = mats.add(StandardMaterial { base_color: Color::WHITE, perceptual_roughness: 0.97, reflectance: 0.15, double_sided: true, cull_mode: None, ..default() });
    let screen = mats.add(StandardMaterial { base_color: Color::WHITE, unlit: true, ..default() });
    // (the lenses: bright enough to bloom, High and up)
    let lit = mats.add(StandardMaterial { base_color: Color::BLACK, emissive: LinearRgba::rgb(60.0, 57.0, 50.0), ..default() });
    let root = commands.spawn((Venue, Name::new("venue"), Transform::default(), Visibility::Hidden)).id();
    let mut kids = Vec::new();
    for (name, b, m) in [("venue-matte", matte, plain.clone()), ("venue-metal", metal, shiny), ("venue-drape", cloth, fabric), ("venue-screens", glow, screen), ("venue-lens", lens, lit)] {
        if b.is_empty() { continue }
        kids.push(commands.spawn((Name::new(name), Mesh3d(meshes.add(b.build())), MeshMaterial3d(m), Transform::default(), NotShadowCaster, NotShadowReceiver, Look)).id());
    }
    for (at, b) in teams {
        kids.push(commands.spawn((Name::new("venue-driveteam"), DriveTeam(at), Mesh3d(meshes.add(b.build())), MeshMaterial3d(plain.clone()), Transform::default(), Visibility::default(), NotShadowCaster, NotShadowReceiver, Look)).id());
    }
    for (a, b) in lamps {
        let m = mats.add(StandardMaterial { base_color: Color::srgb(0.1, 0.1, 0.1), perceptual_roughness: 0.3, ..default() });
        kids.push(commands.spawn((Name::new("venue-stacklight"), StackLamp(a), Mesh3d(meshes.add(b.build())), MeshMaterial3d(m), Transform::default(), NotShadowCaster, NotShadowReceiver, Look)).id());
    }
    // (the signs' faces: an image each, drawn when the robots are known, `signs`)
    for (a, d, at) in signs {
        let s = if a == Alliance::Blue { -1.0f32 } else { 1.0 };
        let mut b = Builder::default();
        let (hz, hy) = (0.45f32, 0.15f32);
        // (its left as the field sees it: -z at the blue end, +z at the red)
        let mut q = [at + Vec3::new(0.0, -hy, -s * hz), at + Vec3::new(0.0, -hy, s * hz), at + Vec3::new(0.0, hy, s * hz), at + Vec3::new(0.0, hy, -s * hz)];
        let mut uv = [[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
        if (q[1] - q[0]).cross(q[2] - q[0]).x * s > 0.0 { q.reverse(); uv.reverse(); }
        b.quad(q, uv, [1.0; 4]);
        let image = images.add(Image::new_fill(bevy::render::render_resource::Extent3d { width: 4, height: 4, depth_or_array_layers: 1 }, bevy::render::render_resource::TextureDimension::D2, &[0, 0, 0, 255], bevy::render::render_resource::TextureFormat::Rgba8UnormSrgb, bevy::asset::RenderAssetUsages::default()));
        let m = mats.add(StandardMaterial { base_color_texture: Some(image.clone()), unlit: true, ..default() });
        kids.push(commands.spawn((Name::new("venue-sign"), Sign { alliance: a, ds: d, image }, Mesh3d(meshes.add(b.build())), MeshMaterial3d(m), Transform::default(), NotShadowCaster, NotShadowReceiver, Look)).id());
    }
    commands.entity(root).add_children(&kids);
}

/// The team signs: each station's team number, white on its alliance's color (the robots' teams,
/// the first of each alliance at the middle station; the rest dark), again when the robots change
fn signs(sim: Res<crate::Sim>, q: Query<(&Sign, &MeshMaterial3d<StandardMaterial>)>, mut images: ResMut<Assets<Image>>, mut mats: ResMut<Assets<StandardMaterial>>, mut last: Local<Vec<(&'static str, Alliance)>>) {
    let now: Vec<(&'static str, Alliance)> = sim.0.robots.iter().map(|r| (r.team, r.alliance)).collect();
    if *last == now { return }
    *last = now.clone();
    for (sg, mh) in &q {
        // (an alliance's robots at its stations: the middle, then the left, then the right)
        let order = [1usize, 0, 2];
        let mine: Vec<&str> = now.iter().filter(|(_, a)| *a == sg.alliance).map(|(t, _)| *t).collect();
        let team = order.iter().position(|&o| o == sg.ds).and_then(|k| mine.get(k).copied());
        let (w, h) = (300usize, 100usize);
        let bg: [u8; 3] = match (team.is_some(), sg.alliance) { (false, _) => [12, 12, 14], (true, Alliance::Blue) => [0x12, 0x38, 0xb0], (true, Alliance::Red) => [0xb8, 0x14, 0x14] };
        let mut px = Vec::with_capacity(w * h * 4);
        for _ in 0..w * h { px.extend([bg[0], bg[1], bg[2], 255]); }
        if let Some(t) = team {
            let nh = 70.0;
            let tw = super::bumpers::text_width(t, nh);
            super::bumpers::draw_text(&mut px, w, (w as f32 - tw) / 2.0, 15.0, nh, t, [245, 245, 240]);
        }
        let img = super::floor::with_mips(w, h, px, bevy::render::render_resource::TextureFormat::Rgba8UnormSrgb, false);
        if let Some(mut i) = images.get_mut(&sg.image) { *i = img; }
        // (the material told its image changed)
        let _ = mats.get_mut(&mh.0);
    }
}

/// Shown from Medium up
fn show(gfx: Res<super::gfx::Gfx>, mut venue: Query<&mut Visibility, With<Venue>>) {
    let want = if gfx.arena() { Visibility::Inherited } else { Visibility::Hidden };
    for mut v in &mut venue { if *v != want { *v = want; } }
}

/// A drive team isn't drawn when the camera's among them (the Driver Station view)
fn drive_teams(cams: Query<&GlobalTransform, With<crate::cam::MainCam>>, mut teams: Query<(&DriveTeam, &mut Visibility)>) {
    let Ok(c) = cams.single() else { return };
    let c = c.translation();
    for (t, mut v) in &mut teams {
        let near = Vec2::new(c.x - t.0.x, c.z - t.0.z).length() < 1.6 && c.y < 3.0;
        let want = if near { Visibility::Hidden } else { Visibility::Inherited };
        if *v != want { *v = want; }
    }
}

/// The stack lights: an alliance's lit in its color while its robots are enabled (the match on),
/// steady; off before and after
fn stack_lights(sim: Res<crate::Sim>, lamps: Query<(&StackLamp, &MeshMaterial3d<StandardMaterial>)>, mut mats: ResMut<Assets<StandardMaterial>>, mut last: Local<Option<bool>>) {
    let on = sim.0.robots.iter().any(|r| r.enabled);
    if *last == Some(on) { return }
    *last = Some(on);
    for (l, h) in &lamps {
        let Some(mut m) = mats.get_mut(&h.0) else { continue };
        let c = if l.0 == Alliance::Blue { Vec3::new(0.1, 0.3, 1.0) } else { Vec3::new(1.0, 0.1, 0.06) };
        m.base_color = if on { Color::linear_rgb(c.x, c.y, c.z) } else { Color::srgb(0.12, 0.12, 0.13) };
        m.emissive = if on { LinearRgba::rgb(c.x * 12.0, c.y * 12.0, c.z * 12.0) } else { LinearRgba::BLACK };
    }
}
