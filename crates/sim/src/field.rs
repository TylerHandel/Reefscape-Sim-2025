//! The REEFSCAPE field: its dimensions (2025 game manual section 5; WPILib's welded-field AprilTag
//! layout for where each element is), and its colliders, all on the one fixed body.
//!
//! World frame: x along the field (blue ALLIANCE WALL at -L/2), y up, z across (the field's y = 0,
//! where the blue PROCESSOR is, at z = +W/2). `fw(fx, fy)` takes the manual's field coordinates
//! (from the blue wall's right corner, as WPILib has them) to the world.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};
use crate::materials::{Material, WithMaterial};

pub const IN: f32 = 0.0254;
/// the field, inside its walls (m)
pub const L: f32 = 17.548;
pub const W: f32 = 8.052;
pub const HL: f32 = L / 2.0;
pub const HW: f32 = W / 2.0;

/// field coordinates (fx along, fy across, from the blue wall's right corner) to the world's x, z
pub fn fw(fx: f32, fy: f32) -> (f32, f32) { (fx - HL, -(fy - HW)) }
/// a heading in field coordinates (0 = +fx, counterclockwise from above) to the world's yaw about +y
pub fn fyaw(deg: f32) -> f32 { deg.to_radians() }

/// Collision groups
pub mod group {
    use rapier3d::prelude::Group;
    /// the field's structure
    pub const FIELD: Group = Group::GROUP_1;
    /// ALGAE
    pub const PIECE: Group = Group::GROUP_2;
    /// a CORAL's outside (solid: what robots, the field and other pieces meet)
    pub const CORAL: Group = Group::GROUP_7;
    /// a CORAL's wall round its bore (what a BRANCH meets, going inside it)
    pub const BORE: Group = Group::GROUP_8;
    /// a robot's frame, bumpers and wheels
    pub const CHASSIS: Group = Group::GROUP_3;
    /// a robot's mechanisms: they meet the pieces only (and a few field parts robots really hold:
    /// the CAGES)
    pub const MECH: Group = Group::GROUP_4;
    /// the CAGES (a climber meets them)
    pub const CAGE: Group = Group::GROUP_5;
    /// the REEF's pipes and BRANCHES (a CORAL's bore and the ALGAE meet them; a robot's frame
    /// doesn't reach them)
    pub const REEF: Group = Group::GROUP_6;
    /// everything but the BRANCHES (what a CORAL's outside meets)
    pub fn not_branches() -> Group { Group::ALL - REEF - BORE }
}

/// The REEF (2025 manual 5.3, WPILib tags 17-22 / 6-11)
pub mod reef {
    use super::IN;
    /// its center from the blue wall (fx) and across (fy)
    pub const BLUE_FX: f32 = 4.4893;
    pub const RED_FX: f32 = 13.0589;
    pub const FY: f32 = 4.0259;
    /// center to a face (65.5 in across flats)
    pub const APOTHEM: f32 = 65.5 * IN / 2.0;
    /// a BRANCH's tip, out from the center (WPILib/6328 reef geometry), and its pipe's two sides of
    /// a face's middle
    pub const TIP_R: f32 = 30.738 * IN;
    pub const SIDE: f32 = 6.469 * IN;
    /// the pipes: 1-1/4 in Schedule 40 steel (1.66 in outside)
    pub const PIPE_R: f32 = 1.66 * IN / 2.0;
    /// the angled BRANCHES' tips (L2, L3), and L4's top (vertical)
    pub const L2_TIP: f32 = 31.875 * IN;
    pub const L3_TIP: f32 = 47.625 * IN;
    pub const L4_TOP: f32 = 72.0 * IN;
    /// the angled BRANCHES rise at 35 degrees, and each is this long from the pipe it leaves
    pub const ANGLE: f32 = 35.0;
    pub const BRANCH_LEN: f32 = 12.0 * IN;
    /// L4's vertical end, from its top down
    pub const L4_LEN: f32 = 12.0 * IN;
    /// where the pipes rise from the base (out from the center)
    pub const PIPE_R_AT: f32 = TIP_R - BRANCH_LEN * 0.819_152;
    /// the base: its top, the trough's front edge (L1), how deep the trough is
    pub const BASE_TOP: f32 = 11.0 * IN;
    pub const TROUGH_EDGE: f32 = 18.0 * IN;
    pub const TROUGH_DEPTH: f32 = 8.0 * IN;
}

/// The BARGE (manual 5.4)
pub mod barge {
    use super::IN;
    pub const FX: f32 = 17.548 / 2.0;
    pub const DEPTH: f32 = 44.0 * IN;
    pub const TRUSS_LOW: f32 = 62.0 * IN;
    pub const TOP: f32 = 101.0 * IN;
    /// the CAGES' centers from mid-field (across), and their size
    pub const CAGES: [f32; 3] = [41.5 * IN, 84.375 * IN, 127.375 * IN];
    pub const CAGE_H: f32 = 24.0 * IN;
    pub const CAGE_W: f32 = 7.375 * IN;
    /// a CAGE's bottom off the carpet: shallow, deep
    pub const SHALLOW_BOTTOM: f32 = 30.125 * IN;
    pub const DEEP_BOTTOM: f32 = 3.125 * IN;
    /// the NET: its lowest point, its depth (across the BARGE's depth) and length (along it)
    pub const NET_LOW: f32 = 76.0 * IN;
    pub const NET_DEPTH: f32 = 48.0 * IN;
    pub const NET_LEN: f32 = 144.0 * IN;
}

/// The CORAL STATIONS (manual 5.6.2; tags 12, 13 blue, 1, 2 red): each face's middle (fx, fy) and
/// which way it faces (deg, field frame)
pub const STATIONS: [(f32, f32, f32); 4] = [(0.8512, 0.6553, 54.0), (0.8512, 7.3965, -54.0), (16.6972, 0.6553, 126.0), (16.6972, 7.3965, -126.0)];
pub mod station {
    use super::IN;
    /// its opening: width, height, bottom off the carpet; the chute's slope (deg)
    pub const OPEN_W: f32 = 76.0 * IN;
    pub const OPEN_H: f32 = 7.0 * IN;
    pub const OPEN_BOTTOM: f32 = 37.5 * IN;
    pub const CHUTE_DEG: f32 = 55.0;
    /// the chute's length up from the opening
    pub const CHUTE_LEN: f32 = 30.0 * IN;
}

/// The PROCESSORS (tags 16 blue, 3 red): the opening's middle (fx, fy) in the guardrail
pub const PROCESSORS: [(f32, f32); 2] = [(5.9875, 0.0), (11.5608, 8.052)];
pub mod processor {
    use super::IN;
    pub const OPEN_W: f32 = 28.0 * IN;
    pub const OPEN_H: f32 = 20.0 * IN;
    pub const OPEN_BOTTOM: f32 = 7.0 * IN;
}

/// the CORAL MARKS (blue's; red's turned about the middle): 48 in from the wall
pub const CORAL_MARKS: [(f32, f32); 3] = [(48.0 * IN, 86.5 * IN), (48.0 * IN, 158.5 * IN), (48.0 * IN, 230.5 * IN)];
/// the guardrail's height; the ALLIANCE WALL's (the Driver Stations' tops)
pub const RAIL_H: f32 = 20.0 * IN;
pub const WALL_H: f32 = 78.75 * IN;
/// the ROBOT STARTING LINE: 7 ft 4 in from the REEF's face
pub const START_FX: f32 = reef::BLUE_FX + reef::APOTHEM + 88.0 * IN;

/// An alliance
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Alliance { Blue, Red }
impl Alliance {
    /// field coordinates for this alliance: blue's as they are, red's turned half round the middle
    pub fn fw(self, fx: f32, fy: f32) -> (f32, f32) {
        match self { Alliance::Blue => fw(fx, fy), Alliance::Red => fw(L - fx, W - fy) }
    }
    /// a field heading for this alliance (red's turned half round)
    pub fn yaw(self, deg: f32) -> f32 { match self { Alliance::Blue => fyaw(deg), Alliance::Red => fyaw(deg + 180.0) } }
    pub fn other(self) -> Self { match self { Alliance::Blue => Alliance::Red, Alliance::Red => Alliance::Blue } }
}

/// A REEF BRANCH: which face (0-5) and side (0 left, 1 right, facing the REEF), its level (2-4), the
/// segment a CORAL slides over (from the pipe up to the tip), world frame
#[derive(Debug, Clone, Copy)]
pub struct Branch { pub face: usize, pub side: usize, pub level: u8, pub base: Vector, pub tip: Vector }

/// A REEF face: where its middle is on the carpet and which way it faces (outward), world frame
#[derive(Debug, Clone, Copy)]
pub struct Face {
    pub mid: Vector, pub out: Vector,
    /// whether the ALGAE it starts with is the upper one (between its L3 and L4 BRANCHES) or the
    /// lower (on its L2 ones): every other face, as the game sets them, and as a team's code knows
    /// from the face's tag
    pub high: bool,
}

/// What the field is, beyond its colliders: where everything is (for the robots, the human players
/// and the scoring)
pub struct Field {
    pub fixed: RigidBodyHandle,
    /// each alliance's REEF: center, faces, branches
    pub reefs: [(Alliance, Vector, Vec<Face>, Vec<Branch>); 2],
    /// each CORAL STATION: alliance, its opening's middle (world), outward normal, along its face,
    /// and the top of its chute (where a CORAL is dropped in)
    pub stations: Vec<Station>,
    /// the PROCESSORS: alliance, the opening's middle (world), the way into it (out of the field)
    pub processors: Vec<(Alliance, Vector, Vector)>,
    /// each alliance's NET: its middle (world) and half-extents (x, z)
    pub nets: Vec<(Alliance, Vector, [f32; 2])>,
    /// each alliance's CAGES: their middles (world, at the CAGE's middle height) and deep or not
    pub cages: Vec<(Alliance, Vector, bool)>,
    /// the CAGES' bodies (they swing on their chains)
    pub cage_bodies: Vec<RigidBodyHandle>,
}

#[derive(Debug, Clone, Copy)]
pub struct Station { pub alliance: Alliance, pub mid: Vector, pub out: Vector, pub along: Vector, pub drop: Vector }

fn yaw_q(yaw: f32) -> Rotation { Rotation::from_rotation_y(yaw) }

/// A field box: center, half-extents, turned yaw about y
fn bx(c: Vector, h: Vector, rot: Rotation, groups: Group) -> ColliderBuilder {
    ColliderBuilder::cuboid(h.x, h.y, h.z)
        .position(Pose::from_parts(c, rot))
        .friction(0.6)
        .restitution(0.2)
        // (polycarbonate panels on an aluminium frame, as the field's walls and guards are: what a
        // piece meets of it; the rest say otherwise)
        .material(Material::Polycarbonate)
        .collision_groups(InteractionGroups::new(groups, Group::ALL - group::BORE, InteractionTestMode::And))
}

/// a capsule from a to b
pub fn capsule(a: Vector, b: Vector, r: f32) -> ColliderBuilder { ColliderBuilder::capsule_from_endpoints(a, b, r) }

impl Field {
    /// The field's colliders, on one fixed body in `physics`
    pub fn build(physics: &mut PhysicsWorld, deep: [bool; 6]) -> Field {
        let fixed = physics.insert_body(RigidBodyBuilder::fixed());
        let add = |c: ColliderBuilder, p: &mut PhysicsWorld| { p.insert_collider(c, Some(fixed)); };
        let none = Rotation::IDENTITY;
        // the carpet: a thick slab under the floor
        // (low-pile carpet: PVC slides on it, rubber grips: the pieces' own frictions average in)
        add(bx(Vector::new(0.0, -0.1, 0.0), Vector::new(30.0, 0.1, 20.0), none, group::FIELD).friction(0.6).material(Material::Carpet), physics);
        // the guardrails along the sides (with the PROCESSORS' openings), the ALLIANCE WALLS at the ends
        for s in [-1.0f32, 1.0] {
            let z = s * (HW + 0.03);
            // (each side's PROCESSOR: the one on this side)
            let (pfx, pfy) = if s > 0.0 { PROCESSORS[0] } else { PROCESSORS[1] };
            let _ = pfy;
            let px = pfx - HL;
            let (o0, o1) = (px - processor::OPEN_W / 2.0, px + processor::OPEN_W / 2.0);
            for (x0, x1) in [(-HL, o0), (o1, HL)] {
                add(bx(Vector::new((x0 + x1) / 2.0, RAIL_H / 2.0, z), Vector::new((x1 - x0) / 2.0, RAIL_H / 2.0, 0.03), none, group::FIELD), physics);
            }
            // (round the opening: under it, over it, and the PROCESSOR's box behind, its far side open
            // to where scored ALGAE roll out)
            let (b, t) = (processor::OPEN_BOTTOM, processor::OPEN_BOTTOM + processor::OPEN_H);
            add(bx(Vector::new(px, b / 2.0, z), Vector::new(processor::OPEN_W / 2.0, b / 2.0, 0.03), none, group::FIELD), physics);
            add(bx(Vector::new(px, (t + 0.9) / 2.0, z), Vector::new(processor::OPEN_W / 2.0 + 0.1, (0.9 - t) / 2.0, 0.03), none, group::FIELD), physics);
            for e in [o0 - 0.03, o1 + 0.03] {
                add(bx(Vector::new(e, 0.45, z + s * 0.45), Vector::new(0.03, 0.45, 0.45), none, group::FIELD), physics);
            }
            add(bx(Vector::new(px, b - 0.02, z + s * 0.45), Vector::new(processor::OPEN_W / 2.0, 0.02, 0.45), none, group::FIELD), physics);
            add(bx(Vector::new(px, 0.92, z + s * 0.45), Vector::new(processor::OPEN_W / 2.0 + 0.03, 0.03, 0.45), none, group::FIELD), physics);
        }
        for s in [-1.0f32, 1.0] {
            add(bx(Vector::new(s * (HL + 0.05), WALL_H / 2.0, 0.0), Vector::new(0.05, WALL_H / 2.0, HW + 0.2), none, group::FIELD), physics);
        }
        // the CORAL STATIONS: a wall across each corner, its opening, and the chute behind it
        let mut stations = Vec::new();
        for (i, &(fx, fy, deg)) in STATIONS.iter().enumerate() {
            let alliance = if i < 2 { Alliance::Blue } else { Alliance::Red };
            let (x, z) = fw(fx, fy);
            // (the field heading deg is counterclockwise from +fx seen from above; in the world +fy is
            // -z, so the outward normal is (cos, -sin))
            let a = deg.to_radians();
            let out = Vector::new(a.cos(), 0.0, -a.sin());
            let along = Vector::new(-out.z, 0.0, out.x);
            let yaw = (-out.z).atan2(out.x);
            let rot = yaw_q(yaw);
            let len = 2.4f32;
            let mid = Vector::new(x, 0.0, z);
            let back = mid - out * 0.06;
            let (b, t) = (station::OPEN_BOTTOM, station::OPEN_BOTTOM + station::OPEN_H);
            // (the opening is square to the chute, so in the wall's plane it reaches up to where the
            // chute's roof meets the wall: a CORAL sliding down end first fits through)
            let c = station::CHUTE_DEG.to_radians();
            let roof_gap = station::OPEN_H + 0.03;
            let roof_s = roof_gap * c.sin() / c.cos();
            let top = b + roof_gap * c.cos() + roof_s * c.sin();
            // (below the opening, over it, and either side of it)
            add(bx(back + Vector::Y * (b / 2.0), Vector::new(0.06, b / 2.0, len / 2.0), rot, group::FIELD), physics);
            // (over the opening, a thin panel in the wall's plane, so it doesn't overhang the chute)
            add(bx(mid - out * 0.015 + Vector::Y * ((top + WALL_H) / 2.0), Vector::new(0.015, (WALL_H - top) / 2.0, len / 2.0), rot, group::FIELD), physics);
            for s in [-1.0f32, 1.0] {
                let e = station::OPEN_W / 2.0 + (len / 2.0 - station::OPEN_W / 2.0) / 2.0;
                add(bx(back + along * (s * e) + Vector::Y * ((b + top) / 2.0), Vector::new(0.06, (top - b) / 2.0, (len / 2.0 - station::OPEN_W / 2.0) / 2.0), rot, group::FIELD), physics);
            }
            // the chute: a ramp up and back from the opening's bottom at 55 degrees, its sides, its roof
            // (from the wall back)
            let dir = -out * c.cos() + Vector::Y * c.sin();
            let base = mid + Vector::Y * b;
            let floor_mid = base + dir * (station::CHUTE_LEN / 2.0) - (Vector::Y * c.cos() + out * c.sin()) * 0.01;
            let tilt = Rotation::from_axis_angle(along, -c);
            add(bx(floor_mid, Vector::new(station::CHUTE_LEN / 2.0, 0.01, station::OPEN_W / 2.0), tilt * rot, group::FIELD).friction(0.25).material(Material::Polycarbonate), physics);
            let roof_len = station::CHUTE_LEN - roof_s;
            let roof_mid = base + dir * (roof_s + roof_len / 2.0) + (Vector::Y * c.cos() + out * c.sin()) * (roof_gap + 0.01);
            add(bx(roof_mid, Vector::new(roof_len / 2.0, 0.01, station::OPEN_W / 2.0), tilt * rot, group::FIELD), physics);
            for s in [-1.0f32, 1.0] {
                add(bx(floor_mid + along * (s * (station::OPEN_W / 2.0 + 0.01)) + (Vector::Y * c.cos() + out * c.sin()) * (station::OPEN_H / 2.0 + 0.02), Vector::new(station::CHUTE_LEN / 2.0, station::OPEN_H / 2.0 + 0.03, 0.01), tilt * rot, group::FIELD), physics);
            }
            // (a CORAL is dropped in near the chute's top, lying across it)
            let drop = base + dir * (station::CHUTE_LEN - 0.12) + (Vector::Y * c.cos() + out * c.sin()) * (station::OPEN_H / 2.0 + 0.01);
            stations.push(Station { alliance, mid: mid + Vector::Y * ((b + t) / 2.0), out, along, drop });
        }
        // the REEFS
        let mut reefs_v = Vec::new();
        for alliance in [Alliance::Blue, Alliance::Red] {
            let fx = if alliance == Alliance::Blue { reef::BLUE_FX } else { reef::RED_FX };
            let (cx, cz) = fw(fx, reef::FY);
            let c = Vector::new(cx, 0.0, cz);
            let (faces, branches) = reef_parts(c, alliance);
            build_reef(physics, fixed, c, &faces, &branches);
            reefs_v.push((alliance, c, faces, branches));
        }
        let reefs: [_; 2] = [reefs_v.remove(0), reefs_v.remove(0)];
        // the BARGE: its two long trusses over the field, its legs past the guardrails, the post in
        // the middle, the NETS and the CAGES
        let bxc = barge::FX - HL;
        for s in [-1.0f32, 1.0] {
            add(bx(Vector::new(bxc + s * (barge::DEPTH / 2.0 - 0.05), (barge::TRUSS_LOW + 0.3) / 2.0 + 0.85, 0.0), Vector::new(0.05, 0.15, HW + 0.4), none, group::FIELD).material(Material::Aluminium), physics);
        }
        add(bx(Vector::new(bxc, (barge::TRUSS_LOW + barge::TOP) / 2.0, 0.0), Vector::new(barge::DEPTH / 2.0, (barge::TOP - barge::TRUSS_LOW) / 2.0, 0.06), none, group::FIELD).material(Material::Aluminium), physics);
        add(bx(Vector::new(bxc, barge::TRUSS_LOW / 2.0, 0.0), Vector::new(0.08, barge::TRUSS_LOW / 2.0, 0.08), none, group::FIELD).material(Material::Aluminium), physics);
        let truss_y = barge::TRUSS_LOW + 0.15;
        add(bx(Vector::new(bxc, truss_y, 0.0), Vector::new(barge::DEPTH / 2.0, 0.15, HW + 0.4), none, group::FIELD), physics);
        // (each alliance's half: blue's opposite its PROCESSOR, at -z; its NET over it)
        let mut nets = Vec::new();
        let mut cages = Vec::new();
        let mut cage_bodies = Vec::new();
        for (k, alliance) in [Alliance::Blue, Alliance::Red].into_iter().enumerate() {
            let s = if alliance == Alliance::Blue { -1.0f32 } else { 1.0 };
            let zc = s * (barge::CAGES[0] + barge::CAGES[2]) / 2.0;
            let net_mid = Vector::new(bxc, barge::NET_LOW, zc);
            nets.push((alliance, net_mid, [barge::DEPTH / 2.0, barge::NET_LEN / 2.0]));
            // the NET: a shallow sling, its low line along the middle, rising to the BARGE's top at
            // its sides (soft: little bounce)
            let half = barge::NET_DEPTH / 2.0;
            let rise = barge::TOP - barge::NET_LOW - 0.1;
            let ang = (rise / half).atan();
            for side in [-1.0f32, 1.0] {
                let m = net_mid + Vector::new(side * half / 2.0, rise / 2.0, 0.0);
                let r = Rotation::from_rotation_z(side * ang);
                add(ColliderBuilder::cuboid(half.hypot(rise) / 2.0, 0.01, barge::NET_LEN / 2.0).position(Pose::from_parts(m, r)).friction(0.9).restitution(0.05).material(Material::Net)
                    .collision_groups(InteractionGroups::new(group::FIELD, Group::ALL - group::BORE, InteractionTestMode::And)), physics);
            }
            for e in [-1.0f32, 1.0] {
                add(bx(net_mid + Vector::new(0.0, rise / 2.0, e * barge::NET_LEN / 2.0), Vector::new(half, rise / 2.0 + 0.02, 0.01), none, group::FIELD).restitution(0.05), physics);
            }
            for (j, &off) in barge::CAGES.iter().enumerate() {
                let deep = deep[k * 3 + j];
                let bottom = if deep { barge::DEEP_BOTTOM } else { barge::SHALLOW_BOTTOM };
                let mid = Vector::new(bxc, bottom + barge::CAGE_H / 2.0, s * off);
                cages.push((alliance, mid, deep));
                // (a CAGE: 4 pipes, top and bottom plates; on its chain, it swings)
                let body = physics.insert_body(RigidBodyBuilder::dynamic().translation(mid).angular_damping(2.0).linear_damping(0.5).can_sleep(true));
                let hw = barge::CAGE_W / 2.0 - 0.017;
                for (dx, dz) in [(-1.0f32, -1.0f32), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                    physics.insert_collider(ColliderBuilder::capsule_y(barge::CAGE_H / 2.0 - 0.017, 0.0167).translation(Vector::new(dx * hw, 0.0, dz * hw)).density(7800.0 * 0.15).material(Material::Steel)
                        .collision_groups(InteractionGroups::new(group::CAGE, Group::ALL - group::BORE, InteractionTestMode::And)), Some(body));
                }
                for dy in [-1.0f32, 1.0] {
                    physics.insert_collider(ColliderBuilder::cuboid(barge::CAGE_W / 2.0, 0.005, barge::CAGE_W / 2.0).translation(Vector::Y * (dy * barge::CAGE_H / 2.0)).density(7800.0).material(Material::Steel)
                        .collision_groups(InteractionGroups::new(group::CAGE, Group::ALL - group::BORE, InteractionTestMode::And)), Some(body));
                }
                // (hung from the truss by its chain: a spherical joint at the chain's top, the chain a
                // rope as long as it hangs)
                let top = Vector::new(bxc, barge::TRUSS_LOW, s * off);
                let len = (top.y - (mid.y + barge::CAGE_H / 2.0)).max(0.02);
                let j = RopeJointBuilder::new(len).local_anchor1(top).local_anchor2(Vector::Y * (barge::CAGE_H / 2.0));
                physics.impulse_joints.insert(fixed, body, j, true);
                cage_bodies.push(body);
            }
        }
        let processors = vec![
            { let (x, z) = fw(PROCESSORS[0].0, PROCESSORS[0].1); (Alliance::Blue, Vector::new(x, processor::OPEN_BOTTOM + processor::OPEN_H / 2.0, z), Vector::Z) },
            { let (x, z) = fw(PROCESSORS[1].0, PROCESSORS[1].1); (Alliance::Red, Vector::new(x, processor::OPEN_BOTTOM + processor::OPEN_H / 2.0, z), -Vector::Z) },
        ];
        Field { fixed, reefs, stations, processors, nets, cages, cage_bodies }
    }

    pub fn reef(&self, a: Alliance) -> &(Alliance, Vector, Vec<Face>, Vec<Branch>) { if self.reefs[0].0 == a { &self.reefs[0] } else { &self.reefs[1] } }
}

/// A REEF's faces and BRANCHES (center c on the carpet). Face 0 faces its ALLIANCE WALL; the rest go
/// round counterclockwise seen from above.
pub fn reef_parts(c: Vector, alliance: Alliance) -> (Vec<Face>, Vec<Branch>) {
    let toward_wall = if alliance == Alliance::Blue { -Vector::X } else { Vector::X };
    let mut faces = Vec::new();
    let mut branches = Vec::new();
    let a35 = reef::ANGLE.to_radians();
    for f in 0..6 {
        let out = Rotation::from_rotation_y(f as f32 * std::f32::consts::FRAC_PI_3) * toward_wall;
        // (left and right as a robot facing the face sees them: facing -out, its left is up x -out)
        let left = Vector::new(-out.z, 0.0, out.x);
        faces.push(Face { mid: c + out * reef::APOTHEM, out, high: f % 2 == 1 });
        for (side, sgn) in [(0usize, 1.0f32), (1, -1.0)] {
            let lat = left * (sgn * reef::SIDE);
            for level in 2u8..=4 {
                let (base, tip) = if level < 4 {
                    let h = if level == 2 { reef::L2_TIP } else { reef::L3_TIP };
                    let tip = c + out * reef::TIP_R + lat + Vector::Y * h;
                    (tip - (out * a35.cos() + Vector::Y * a35.sin()) * reef::BRANCH_LEN, tip)
                } else {
                    let tip = c + out * reef::TIP_R + lat + Vector::Y * reef::L4_TOP;
                    (tip - Vector::Y * reef::L4_LEN, tip)
                };
                branches.push(Branch { face: f, side, level, base, tip });
            }
        }
    }
    (faces, branches)
}

fn build_reef(physics: &mut PhysicsWorld, fixed: RigidBodyHandle, c: Vector, faces: &[Face], branches: &[Branch]) {
    let fieldg = InteractionGroups::new(group::FIELD, Group::ALL - group::BORE, InteractionTestMode::And);
    let reefg = InteractionGroups::new(group::REEF, group::PIECE | group::BORE | group::MECH, InteractionTestMode::And);
    let troughg = InteractionGroups::new(group::FIELD, Group::ALL - group::BORE, InteractionTestMode::And);
    let hex = |r: f32, y0: f32, y1: f32| {
        let mut pts = Vec::new();
        for k in 0..6 {
            // (corners between faces: the faces' outward normals turned 30 degrees)
            let a = k as f32 * std::f32::consts::FRAC_PI_3 + std::f32::consts::FRAC_PI_6;
            let rr = r / std::f32::consts::FRAC_PI_6.cos();
            for y in [y0, y1] { pts.push(c + Vector::new(a.cos() * rr, y, a.sin() * rr)); }
        }
        ColliderBuilder::convex_hull(&pts).expect("hex")
    };
    // the base under the troughs (over it the REEF is open: its ALGAE rest on a face's pipes and
    // BRANCHES, nothing behind them)
    for (r, top) in [(reef::APOTHEM - reef::TROUGH_DEPTH, reef::TROUGH_EDGE + 0.05), (reef::APOTHEM, reef::BASE_TOP)] {
        for cb in rigid_hulls(hex(r, 0.0, top).collision_groups(fieldg).friction(0.5).material(Material::Polycarbonate)) { physics.insert_collider(cb, Some(fixed)); }
    }
    for f in faces {
        let out = f.out;
        let along = Vector::new(-out.z, 0.0, out.x);
        let yaw = (-out.z).atan2(out.x);
        // the trough (L1): its floor sloping in from the front edge, the front lip at 18 in, its back
        let fl = (reef::TROUGH_DEPTH).hypot(0.06);
        let tilt = (0.06f32 / reef::TROUGH_DEPTH).atan();
        let fm = f.mid - out * (reef::TROUGH_DEPTH / 2.0) + Vector::Y * (reef::TROUGH_EDGE - 0.08);
        let face_w = 2.0 * reef::APOTHEM * std::f32::consts::FRAC_PI_6.tan();
        let rot = Rotation::from_rotation_y(yaw);
        physics.insert_collider(ColliderBuilder::cuboid(fl / 2.0, 0.01, face_w / 2.0 - 0.02).position(Pose::from_parts(fm, rot * Rotation::from_rotation_z(-tilt))).friction(0.5).restitution(0.05).material(Material::Polycarbonate).collision_groups(troughg), Some(fixed));
        physics.insert_collider(ColliderBuilder::cuboid(0.01, 0.04, face_w / 2.0 - 0.02).position(Pose::from_parts(f.mid - out * 0.01 + Vector::Y * (reef::TROUGH_EDGE - 0.04), rot)).friction(0.5).material(Material::Polycarbonate).collision_groups(troughg), Some(fixed));
        let _ = along;
    }
    // the pipes and BRANCHES (steel; a CORAL slides on them)
    let pipe = |a: Vector, b: Vector| ColliderBuilder::capsule_from_endpoints(a, b, reef::PIPE_R).friction(0.35).restitution(0.05).material(Material::Steel).collision_groups(reefg);
    for f in 0..6 {
        for side in 0..2 {
            let bs: Vec<&Branch> = branches.iter().filter(|b| b.face == f && b.side == side).collect();
            let (l2, l3, l4) = (bs[0], bs[1], bs[2]);
            // (the pipe rises from the trough's back up to L4's bend, each angled BRANCH leaving it)
            let foot = Vector::new(l2.base.x, reef::TROUGH_EDGE, l2.base.z);
            let bend = Vector::new(l2.base.x, l4.base.y - 0.12, l2.base.z);
            physics.insert_collider(pipe(foot, bend), Some(fixed));
            physics.insert_collider(pipe(l2.base, l2.tip), Some(fixed));
            physics.insert_collider(pipe(l3.base, l3.tip), Some(fixed));
            physics.insert_collider(pipe(bend, l4.base), Some(fixed));
            physics.insert_collider(pipe(l4.base, l4.tip), Some(fixed));
        }
    }
}

/// A collider that's a convex hull with a face of more than four corners (hull_pieces) as hulls with
/// none, for the rigid contacts; the whole hull kept (massless) for the ALGAE's soft contacts alone,
/// which are found with exact queries, not manifolds, and take a face's size from it: one patch on a
/// face, not one on each piece of it. Which pair meets which is the contact hook's (hull_filter): the
/// whole meets only an ALGAE's shell (its soft contacts' query, algae.rs), the pieces everything
/// else, an ALGAE's rigid core included. Anything else as it is. (Its material, if it says none,
/// aluminium: a robot's plate.)
pub fn rigid_hulls(cb: ColliderBuilder) -> Vec<ColliderBuilder> {
    let pieces = cb.shape.as_convex_polyhedron().filter(|h| h.faces().iter().any(|f| f.num_vertices_or_edges > 4)).map(|h| hull_pieces(h.points()));
    let Some(ps) = pieces.filter(|ps| ps.len() > 1) else { return vec![cb] };
    let g = cb.collision_groups;
    let m = crate::materials::material_of(cb.user_data).unwrap_or(Material::Aluminium);
    let hooks = cb.active_hooks | ActiveHooks::FILTER_CONTACT_PAIRS;
    let mut out = Vec::new();
    // (the whole, for the ALGAE: their group only)
    let mut whole = cb.clone().density(0.0).active_hooks(hooks);
    whole.collision_groups = InteractionGroups::new(g.memberships, g.filter & group::PIECE, g.test_mode);
    whole.user_data = m.tag(crate::materials::HULL_WHOLE);
    out.push(whole);
    for pts in ps {
        let mut c = cb.clone().active_hooks(hooks);
        c.shape = SharedShape::convex_hull(&pts).expect("hull piece");
        c.user_data = m.tag(crate::materials::HULL_PIECE);
        out.push(c);
    }
    out
}

/// The contact hook's filter for hulls split by rigid_hulls: the whole meets only an ALGAE's shell
/// (whose contacts are its soft ones), the pieces everything but a shell; any other pair as Rapier
/// would have it
pub fn hull_filter(ctx: &PairFilterContext) -> Option<SolverFlags> {
    let (a, b) = (&ctx.colliders[ctx.collider1], &ctx.colliders[ctx.collider2]);
    let shell = |c: &Collider| c.user_data == crate::algae::SHELL;
    let f = |c: &Collider| crate::materials::hull_flags(c.user_data);
    for (h, o) in [(a, b), (b, a)] {
        if f(h) & crate::materials::HULL_WHOLE != 0 && !shell(o) { return None }
        if f(h) & crate::materials::HULL_PIECE != 0 && shell(o) { return None }
    }
    Some(SolverFlags::default())
}

/// A convex hull (of `points`) as hulls that together are it, none with a face of more than four
/// corners: Parry's contact manifolds take only a face's first four corners (ConvexPolyhedron's
/// PolygonalFeatureMap), so a CORAL lying on a hexagon's face, off the quad those four make, sank
/// 2-3 cm into it. Each face of more than four is cut along a diagonal (a plane through it square
/// to the face) until none is.
pub fn hull_pieces(points: &[Vector]) -> Vec<Vec<Vector>> {
    fn go(pts: &[Vector], depth: u32, out: &mut Vec<Vec<Vector>>) {
        let Some(h) = rapier3d::parry::shape::ConvexPolyhedron::from_convex_hull(pts) else { out.push(pts.to_vec()); return };
        let (hp, faces, adj) = (h.points(), h.faces(), h.vertices_adj_to_face());
        let Some(f) = faces.iter().find(|f| f.num_vertices_or_edges > 4).filter(|_| depth < 8) else { out.push(hp.to_vec()); return };
        let n = f.num_vertices_or_edges;
        let v = |k: u32| hp[adj[(f.first_vertex_or_edge + k) as usize] as usize];
        let (a, b) = (v(0), v(if n >= 6 { 3 } else { 2 }));
        let p = (b - a).cross(f.normal).normalize();
        let side = |q: Vector| (q - a).dot(p);
        let eps = 1e-6;
        let (mut pos, mut neg) = (Vec::new(), Vec::new());
        for &q in hp {
            let s = side(q);
            if s >= -eps { pos.push(q); }
            if s <= eps { neg.push(q); }
        }
        for (i, &q) in hp.iter().enumerate() {
            for &r in &hp[i + 1..] {
                let (sq, sr) = (side(q), side(r));
                if (sq > eps && sr < -eps) || (sq < -eps && sr > eps) {
                    let x = q + (r - q) * (sq / (sq - sr));
                    pos.push(x);
                    neg.push(x);
                }
            }
        }
        let ok = |s: &[Vector]| rapier3d::parry::shape::ConvexPolyhedron::from_convex_hull(s).is_some();
        if !ok(&pos) || !ok(&neg) { out.push(hp.to_vec()); return }
        go(&pos, depth + 1, out);
        go(&neg, depth + 1, out);
    }
    let mut out = Vec::new();
    go(points, 0, &mut out);
    out
}
