//! Stress scenes for pieces passing through things: each pushes a CORAL or an ALGAE hard and
//! measures how deep anything gets into it, and whether it ends up inside something or through it.
//! ROBOT=<key> CASES=<name,name,..|all> (SECONDS=<s> each, 3 unless the case says). One line a case:
//!   deepest: the deepest any rigid part of the piece was overlapped by something it meets (mm: a
//!     CORAL's outside, an ALGAE's rigid core, against the field, robots and other pieces), and what
//!   wall: how far a REEF pipe got into a CORAL's wall (mm; the wall is 6.4 mm thick: past that, it's
//!     through), its bore met at its sides rather than through its open ends
//!   inside: steps the piece's middle was inside something solid (it can't be, but through it)
//!   through: whether it ended on the far side of the plate or wall it was pushed into or fired at
//!   >10mm: steps anything was over 10 mm into it
//! DETAIL=1 (2: and its contacts at the end) each piece's own line; TRACE=<n> every n steps, each
//! piece, what's in it and how deep; WHERE=1 where the colliders named are; PINDBG=1 (the robot's
//! pins: robot.rs) when a robot is stopped or a joint stalls by a pinned piece.
//! The cases:
//!   restC restA: a piece laid on the REEF's top inside, off its middle and on it, and on the carpet
//!     (REST_AT=<dx,dz> where off its middle)
//!   wallC wallA (railC railA, reefC reefA, bargeC bargeA): a piece on the carpet against the blue
//!     ALLIANCE WALL (the guardrail, the REEF's base, the BARGE's post), the robot driven into it at
//!     full speed, front first (…F) and back first (…B), stowed, and intaking (…I)
//!   robotsC robotsA: a piece between two of the robot, both driven at each other full speed
//!   sweepC sweepA: every joint swung end to end at full speed, pieces on the carpet all round it
//!     (wsweepC wsweepA: backed up to the ALLIANCE WALL, the pieces between)
//!   dropC dropA: pieces dropped from 2 and 3 m onto the BRANCHES, the pipes, the trough's lip and
//!     the NET, and onto the robot
//!   fireC fireA: pieces fired at 8, 15 and 25 m/s at the ALLIANCE WALL, the guardrail, the REEF's
//!     pipes and base, the robot's bumpers, and down onto the NET's sling and a trough's floor
//!   branchC: a CORAL let go over each level's BRANCH as a robot puts one on, off its axis and
//!     tilted: those a pipe got through the wall of
use sim::field::{self, group, Alliance};
use sim::pieces::{self, Kind, Piece, ALGAE_R, CORAL_IR, CORAL_LEN, CORAL_OR};
use sim::rapier3d::math::{Pose, Rotation, Vector};
use sim::rapier3d::parry;
use sim::rapier3d::prelude::*;
use sim::robot::{Brain, Io};
use sim::world::{Scored, World};

/// a brain that swings every joint end to end, as fast as its motor goes, each on its own beat
struct Sweep { t: f32 }
impl Brain for Sweep {
    fn update(&mut self, io: &mut Io) {
        self.t += io.dt;
        for (i, j) in io.joints.iter_mut().enumerate() {
            let period = 1.1 + 0.37 * i as f32;
            j.target = if ((self.t / period) as i32) % 2 == 0 { j.hi } else { j.lo };
            j.slow = 1.0;
        }
    }
}

/// The deepest overlap of anything solid with a piece's rigid parts so far, and what
struct Meter { deepest: f32, what: String, wall: f32, wall_now: f32, walled: usize, inside: usize, over10: usize, through: bool }
impl Meter { fn new() -> Self { Meter { deepest: 0.0, what: "-".into(), wall: 0.0, wall_now: 0.0, walled: 0, inside: 0, over10: 0, through: false } } }

/// What a collider is, for the report
fn what(w: &World, c: ColliderHandle) -> String {
    let Some(col) = w.physics.colliders.get(c) else { return "?".into() };
    let Some(b) = col.parent() else { return "?".into() };
    if b == w.field.fixed { if std::env::var("WHERE").is_ok() { let a = col.compute_aabb(); return format!("field:{:?}#{}[{:.2},{:.2},{:.2}..{:.2},{:.2},{:.2}]", col.shape().shape_type(), c.into_raw_parts().0, a.mins.x, a.mins.y, a.mins.z, a.maxs.x, a.maxs.y, a.maxs.z) } return format!("field:{:?}", col.shape().shape_type()) }
    for (ri, r) in w.robots.iter().enumerate() {
        if r.body == b { if std::env::var("WHERE").is_ok() { let a = col.compute_aabb(); return format!("r{ri}:chassis#{}{:?}[{:.2},{:.2},{:.2}..{:.2},{:.2},{:.2}]", c.into_raw_parts().0, col.shape().shape_type(), a.mins.x, a.mins.y, a.mins.z, a.maxs.x, a.maxs.y, a.maxs.z) } return format!("r{ri}:chassis") }
        if let Some(k) = r.links.iter().position(|l| l.body == b) { return format!("r{ri}:link{k}") }
        if r.wheel_bodies.contains(&b) { return format!("r{ri}:roller") }
    }
    if w.pieces.iter().any(|p| p.body == b) { return "piece".into() }
    "other".into()
}

/// Colliders that `col` meets (by groups), not its own body's, not an ALGAE's soft shell, nor a sensor
fn meets<'a>(w: &'a World, me: RigidBodyHandle, col: &'a Collider) -> impl Iterator<Item = (ColliderHandle, &'a Collider)> + 'a {
    let g = col.collision_groups();
    let aabb = col.compute_aabb();
    w.physics.colliders.iter().filter(move |(_, o)| {
        o.parent() != Some(me) && !o.is_sensor() && o.user_data != sim::algae::SHELL && g.test(o.collision_groups()) && o.compute_aabb().intersects(&aabb)
    })
}

/// the pipes of the REEFS (world segments)
fn pipes(w: &World) -> Vec<(Vector, Vector, f32)> {
    w.physics.colliders.iter().filter(|(_, c)| c.collision_groups().memberships == group::REEF).filter_map(|(_, c)| {
        let cap = c.shape().as_capsule()?;
        let p = c.position();
        Some((*p * cap.segment.a, *p * cap.segment.b, cap.radius))
    }).collect()
}

/// closest points of segments p0-p1 and q0-q1: (s on p, t on q) in [0, 1]
fn seg_seg(p0: Vector, p1: Vector, q0: Vector, q1: Vector) -> (f32, f32) {
    let (d1, d2, r) = (p1 - p0, q1 - q0, p0 - q0);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let c = d1.dot(r);
    let b = d1.dot(d2);
    let den = a * e - b * b;
    let mut s = if den > 1e-9 { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
    let mut t = (b * s + f) / e;
    if t < 0.0 { t = 0.0; s = (-c / a).clamp(0.0, 1.0); } else if t > 1.0 { t = 1.0; s = ((b - c) / a).clamp(0.0, 1.0); }
    (s, t)
}

fn measure(w: &World, p: &Piece, m: &mut Meter, pipes: &[(Vector, Vector, f32)]) {
    let b = &w.physics.bodies[p.body];
    let rigid = match p.kind { Kind::Coral => b.colliders()[0], Kind::Algae => b.colliders()[1] };
    let col = &w.physics.colliders[rigid];
    let mut step_deep = 0.0f32;
    for (h, o) in meets(w, p.body, col) {
        if let Ok(Some(k)) = parry::query::contact(col.position(), col.shape(), o.position(), o.shape(), 0.0) {
            if -k.dist > step_deep { step_deep = -k.dist; }
            if -k.dist > m.deepest { m.deepest = -k.dist; m.what = what(w, h); }
        }
    }
    if step_deep > 0.010 { m.over10 += 1; }
    if let Some(every) = std::env::var("TRACE").ok().and_then(|v| v.parse::<usize>().ok()) {
        let n = (w.time / sim::world::DT).round() as usize;
        if n % every == 0 {
            let q = b.translation();
            let rb = &w.physics.bodies[w.robots[0].body];
            let deep: Vec<String> = meets(w, p.body, col).filter_map(|(h, o)| parry::query::contact(col.position(), col.shape(), o.position(), o.shape(), 0.0).ok().flatten().filter(|k| k.dist < -0.002).map(|k| format!("{}:{:.0}", what(w, h), -k.dist * 1e3))).collect();
            println!("  t {:.2} piece ({:.3},{:.3},{:.3}) v ({:.2},{:.2},{:.2}) robot ({:.3},{:.3}) v ({:.2},{:.2}) joints {:?} deep [{}]", w.time, q.x, q.y, q.z, b.linvel().x, b.linvel().y, b.linvel().z, rb.translation().x, rb.translation().z, rb.linvel().x, rb.linvel().z, w.robots[0].joints.iter().map(|j| (j.q * 100.0).round() / 100.0).collect::<Vec<_>>(), deep.join(" "));
        }
    }
    // (its middle inside anything solid it meets)
    let c = b.translation();
    if meets(w, p.body, col).any(|(_, o)| o.shape().contains_point(o.position(), c)) { m.inside += 1; }
    // (a CORAL: the pipes in its wall)
    if p.kind == Kind::Coral {
        let (ax, mid) = pieces::coral_axis(b);
        let (e0, e1) = (mid - ax * (CORAL_LEN / 2.0), mid + ax * (CORAL_LEN / 2.0));
        let mut now = 0.0f32;
        for &(a, bb, r) in pipes {
            let (s, t) = seg_seg(e0, e1, a, bb);
            // (met at its side, not over its open ends: more than a pipe's radius in from them)
            if s * CORAL_LEN < r + 0.01 || (1.0 - s) * CORAL_LEN < r + 0.01 { continue }
            let d = ((e0 + (e1 - e0) * s) - (a + (bb - a) * t)).length();
            let into = ((CORAL_OR + r) - d).min(d - (CORAL_IR - r));
            if into > m.wall { m.wall = into; }
            now = now.max(into);
        }
        m.wall_now = now;
        if now > CORAL_OR - CORAL_IR { m.walled += 1; }
    }
}

/// Moves a robot (its chassis, links and roller bodies together) to `at`, turned `yaw`
fn place(w: &mut World, ri: usize, at: Vector, yaw: f32) {
    let r = &w.robots[ri];
    let old = *w.physics.bodies[r.body].position();
    let new = Pose::from_parts(Vector::new(at.x, old.translation.y, at.z), Rotation::from_rotation_y(yaw));
    let delta = new * old.inverse();
    let mut bodies = vec![r.body];
    bodies.extend(r.links.iter().map(|l| l.body));
    bodies.extend(r.wheel_bodies.iter().copied());
    for h in bodies {
        let b = &mut w.physics.bodies[h];
        let p = delta * *b.position();
        b.set_position(p, true);
        b.set_linvel(Vector::ZERO, true);
        b.set_angvel(Vector::ZERO, true);
        if b.is_kinematic() { b.set_next_kinematic_position(p); }
    }
}

/// How far a robot's parts reach from its middle (its frame, as it is now): front, back, left (-z), right (+z)
fn extents(w: &World, ri: usize) -> [f32; 4] {
    let r = &w.robots[ri];
    let inv = w.physics.bodies[r.body].position().inverse();
    let mut e = [0.0f32; 4];
    let cols = r.chassis_colliders.iter().chain(r.link_colliders.iter().flatten()).copied().chain(r.wheel_bodies.iter().flat_map(|&b| w.physics.bodies[b].colliders().to_vec()));
    for c in cols {
        let col = &w.physics.colliders[c];
        let a = col.compute_aabb();
        for x in [a.mins.x, a.maxs.x] { for y in [a.mins.y, a.maxs.y] { for z in [a.mins.z, a.maxs.z] {
            let l = inv * Vector::new(x, y, z);
            if y > 0.45 && col.shape().as_ball().is_none() { continue }
            e[0] = e[0].max(l.x); e[1] = e[1].max(-l.x); e[2] = e[2].max(-l.z); e[3] = e[3].max(l.z);
        } } }
    }
    e
}

fn add(w: &mut World, kind: Kind, pose: Pose, v: Vector) -> Piece {
    let body = match kind { Kind::Coral => pieces::coral(&mut w.physics, pose), Kind::Algae => pieces::algae(&mut w.physics, pose.translation) };
    w.physics.bodies[body].set_linvel(v, true);
    let p = Piece { kind, body };
    w.pieces.push(p);
    w.scored.push(Scored::No);
    p
}

/// a piece lying on the carpet at (x, z), a CORAL's axis along `yaw`
fn on_carpet(w: &mut World, kind: Kind, x: f32, z: f32, yaw: f32) -> Piece {
    let y = match kind { Kind::Coral => CORAL_OR + 0.002, Kind::Algae => ALGAE_R + 0.002 };
    add(w, kind, Pose::from_parts(Vector::new(x, y, z), Rotation::from_rotation_y(yaw)), Vector::ZERO)
}

fn radius(kind: Kind) -> f32 { match kind { Kind::Coral => CORAL_OR, Kind::Algae => ALGAE_R } }

/// A world with the robot (and its twin on red, for `two`), the field's own pieces out of the way
fn world(robot: &str, two: bool) -> World {
    let red = if two { vec![sim::robots::build(robot)] } else { vec![] };
    let mut w = World::new(vec![sim::robots::build(robot)], red);
    for (i, p) in w.pieces.iter().enumerate() {
        let b = &mut w.physics.bodies[p.body];
        b.set_translation(Vector::new(-40.0 - i as f32, 0.5, 15.0), true);
        b.set_linvel(Vector::ZERO, true);
    }
    w.start();
    w
}

/// What a case does each step: the command for each robot
type Drive = Box<dyn FnMut(&World, usize) -> sim::robot::Command>;

/// Runs `secs`, measuring `tracked`; `side`: a plane (point, normal) the pieces start on the + side
/// of, and mustn't end up past (by more than `slack`) within `reach` of the point along it
fn run(mut w: World, tracked: Vec<Piece>, secs: f32, mut drive: Drive, side: Option<(Vector, Vector, f32, f32)>) -> Meter {
    let pipes = pipes(&w);
    let mut m = Meter::new();
    let mut each: Vec<Meter> = tracked.iter().map(|_| Meter::new()).collect();
    for _ in 0..(secs / sim::world::DT) as usize {
        for ri in 0..w.robots.len() { let c = drive(&w, ri); w.robots[ri].cmd = c; }
        w.step();
        for (k, p) in tracked.iter().enumerate() { measure(&w, p, &mut m, &pipes); measure(&w, p, &mut each[k], &pipes); }
    }
    if std::env::var("DETAIL").is_ok() {
        for (k, (p, e)) in tracked.iter().zip(&each).enumerate() {
            let q = w.physics.bodies[p.body].translation();
            if std::env::var("DETAIL").as_deref() == Ok("2") {
                let b = &w.physics.bodies[p.body];
                println!("      axis {:?} v {:?} sleeping {}", *b.rotation() * Vector::X, b.linvel(), b.is_sleeping());
                for (ci, &c) in b.colliders().iter().enumerate() {
                    for pair in w.physics.narrow_phase.contact_pairs_with(c) {
                        let other = if pair.collider1 == c { pair.collider2 } else { pair.collider1 };
                        let oc = &w.physics.colliders[other];
                        let q = parry::query::contact(w.physics.colliders[c].position(), w.physics.colliders[c].shape(), oc.position(), oc.shape(), 0.05).ok().flatten();
                        let man: Vec<String> = pair.manifolds().iter().map(|m| format!("n {:.2},{:.2},{:.2} pts {:?}", m.data.normal.x, m.data.normal.y, m.data.normal.z, m.points.iter().map(|p| (p.dist * 1e3).round()).collect::<Vec<_>>())).collect();
                        println!("      col {ci} vs {} active {} query {:?} {}", what(&w, other), pair.has_any_active_contact(), q.map(|k| ((k.dist * 1e3).round(), k.normal1)), man.join(" ; "));
                    }
                }
            }
            println!("    piece {k}: deepest {:.1} mm ({}) wall {:.1} (at the end {:.1}, through it {} steps) inside {} >10mm {} at ({:.3},{:.3},{:.3})", e.deepest * 1e3, e.what, e.wall * 1e3, e.wall_now * 1e3, e.walled, e.inside, e.over10, q.x, q.y, q.z);
        }
    }
    if let Some((at, n, slack, reach)) = side {
        for p in &tracked {
            let q = w.physics.bodies[p.body].translation();
            let off = q - at;
            let along = off - n * off.dot(n);
            if off.dot(n) < -slack && along.length() < reach { m.through = true; }
        }
    }
    m
}

fn full(w: &World, ri: usize, dir: Vector, intake: bool, algae: bool) -> sim::robot::Command {
    let r = &w.robots[ri];
    sim::robot::Command { vx: dir.x * r.max_speed, vz: dir.z * r.max_speed, intake, algae_mode: algae, ..Default::default() }
}

/// a piece pinned against something: on the carpet touching it at `at` (its face's normal `n`, out
/// toward the robot), the robot 2.2 m out driven at it full speed
fn pinned(robot: &str, kind: Kind, at: Vector, n: Vector, back: bool, intake: bool) -> Meter {
    let mut w = world(robot, false);
    let r = radius(kind);
    let along = Vector::new(-n.z, 0.0, n.x);
    let yaw_along = (-along.z).atan2(along.x);
    let p = on_carpet(&mut w, kind, at.x + n.x * (r + 0.003), at.z + n.z * (r + 0.003), yaw_along);
    let start = at + n * 2.2;
    let face = if back { n } else { -n };
    place(&mut w, 0, start, (-face.z).atan2(face.x));
    let algae = kind == Kind::Algae;
    let dir = -n;
    run(w, vec![p], 3.0, Box::new(move |w, ri| full(w, ri, dir, intake, algae)), Some((at, n, 0.0, 1.5)))
}

fn main() {
    let robot = std::env::var("ROBOT").unwrap_or_else(|_| "2910".into());
    let cases = std::env::var("CASES").unwrap_or_else(|_| "all".into());
    let all = ["restC", "restA", "branchC", "wallC", "wallA", "railC", "railA", "reefC", "reefA", "bargeC", "bargeA", "robotsC", "robotsA", "sweepC", "sweepA", "wsweepC", "wsweepA", "dropC", "dropA", "fireC", "fireA"];
    let list: Vec<String> = if cases == "all" { all.iter().map(|s| s.to_string()).collect() } else { cases.split(',').map(|s| s.to_string()).collect() };
    let t0 = std::time::Instant::now();
    for case in list {
        let kind = if case.ends_with('A') { Kind::Algae } else { Kind::Coral };
        let base = &case[..case.len() - 1];
        let mut out: Vec<(String, Meter)> = Vec::new();
        match base {
            "wall" | "rail" | "reef" | "barge" => {
                // (where it's pinned and the way out of what it's against)
                let (at, n) = match base {
                    "wall" => (Vector::new(-field::HL, 0.0, 1.0), Vector::X),
                    "rail" => (Vector::new(-2.0, 0.0, -field::HW), Vector::Z),
                    "reef" => { let f = w0_face(); (f.0, f.1) }
                    _ => (Vector::new(field::barge::FX - field::HL - 0.08, 0.0, 0.0), -Vector::X),
                };
                for (tag, back, intake) in [("F", false, false), ("B", true, false), ("FI", false, true), ("BI", true, true)] {
                    out.push((tag.into(), pinned(&robot, kind, at, n, back, intake)));
                }
            }
            "robots" => {
                let mut w = world(&robot, true);
                let (x, z) = (-2.0, 1.0);
                let p = on_carpet(&mut w, kind, x, z, std::f32::consts::FRAC_PI_2);
                place(&mut w, 0, Vector::new(x - 1.8, 0.0, z), 0.0);
                place(&mut w, 1, Vector::new(x + 1.8, 0.0, z), std::f32::consts::PI);
                let algae = kind == Kind::Algae;
                out.push(("FF".into(), run(w, vec![p], 3.0, Box::new(move |w, ri| full(w, ri, if ri == 0 { Vector::X } else { -Vector::X }, false, algae)), None)));
                let mut w = world(&robot, true);
                let p = on_carpet(&mut w, kind, x, z, std::f32::consts::FRAC_PI_2);
                place(&mut w, 0, Vector::new(x - 1.8, 0.0, z), std::f32::consts::PI);
                place(&mut w, 1, Vector::new(x + 1.8, 0.0, z), 0.0);
                out.push(("BB".into(), run(w, vec![p], 3.0, Box::new(move |w, ri| full(w, ri, if ri == 0 { Vector::X } else { -Vector::X }, false, algae)), None)));
                let mut w = world(&robot, true);
                let p = on_carpet(&mut w, kind, x, z, std::f32::consts::FRAC_PI_2);
                place(&mut w, 0, Vector::new(x - 1.8, 0.0, z), 0.0);
                place(&mut w, 1, Vector::new(x + 1.8, 0.0, z), std::f32::consts::PI);
                out.push(("FFI".into(), run(w, vec![p], 3.0, Box::new(move |w, ri| full(w, ri, if ri == 0 { Vector::X } else { -Vector::X }, true, algae)), None)));
            }
            "sweep" | "wsweep" => {
                let mut w = world(&robot, false);
                let r = radius(kind);
                // (its stowed extents, robot frame at yaw 0: front, back, left (-z), right (+z))
                // (before it's moved: its colliders are where its bodies are until a step)
                let ext = extents(&w, 0);
                if std::env::var("EXT").is_ok() { eprintln!("extents {ext:?}"); }
                let (x0, z0, yaw) = if base == "wsweep" { (-field::HL + ext[0] + 2.0 * r + 0.05, 1.0, std::f32::consts::PI) } else { (-1.5, 2.0, 0.0) };
                place(&mut w, 0, Vector::new(x0, 0.0, z0), yaw);
                w.robots[0].brain = Box::new(Sweep { t: 0.0 });
                let mut ps = Vec::new();
                if base == "wsweep" {
                    for k in -1..=1 { ps.push(on_carpet(&mut w, kind, -field::HL + r + 0.003, z0 + k as f32 * 0.45, std::f32::consts::FRAC_PI_2)); }
                } else {
                    for (dx, dz) in [(1.0f32, 0.0f32), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (1.0, 1.0), (-1.0, -1.0)] {
                        let x = x0 + if dx > 0.0 { ext[0] + r + 0.02 } else if dx < 0.0 { -(ext[1] + r + 0.02) } else { 0.0 };
                        let z = z0 + if dx == 0.0 { if dz > 0.0 { ext[3] + r + 0.02 } else { -(ext[2] + r + 0.02) } } else { dz * (CORAL_LEN.max(2.0 * r) + 0.05) };
                        // (a CORAL lying along the robot's side it's off)
                        ps.push(on_carpet(&mut w, kind, x, z, if dx == 0.0 { 0.0 } else { std::f32::consts::FRAC_PI_2 }));
                    }
                }
                out.push(("".into(), run(w, ps, 8.0, Box::new(|_, _| sim::robot::Command::default()), None)));
            }
            "drop" => {
                let mut w = world(&robot, false);
                place(&mut w, 0, Vector::new(-1.0, 0.0, 2.5), 0.0);
                let (_, _, faces, branches) = w.field.reef(Alliance::Blue).clone();
                let mut ps = Vec::new();
                let mut k = 0;
                // (onto each level's BRANCH, across it and along it (CORAL), from 2 and 3 m over it)
                for level in [2u8, 3, 4] {
                    for h in [2.0f32, 3.0] {
                        for orient in 0..3 {
                            let br = branches.iter().filter(|b| b.level == level).nth(k % 12).copied().unwrap();
                            k += 1;
                            let at = (br.base + br.tip) / 2.0 + Vector::Y * h;
                            let d = (br.tip - br.base).normalize();
                            let rot = match orient { 0 => Rotation::from_rotation_arc(Vector::X, Vector::new(-d.z, 0.0, d.x).normalize()), 1 => Rotation::from_rotation_arc(Vector::X, Vector::new(d.x, 0.0, d.z).normalize()), _ => Rotation::from_rotation_z(0.7) };
                            ps.push(add(&mut w, kind, Pose::from_parts(at, rot), Vector::ZERO));
                        }
                    }
                }
                // (onto a trough's lip, the NET, and the robot)
                for (i, f) in faces.iter().enumerate().take(3) {
                    let at = f.mid - f.out * 0.01 + Vector::Y * (field::reef::TROUGH_EDGE + 2.5 + i as f32 * 0.3);
                    let along = Vector::new(-f.out.z, 0.0, f.out.x);
                    ps.push(add(&mut w, kind, Pose::from_parts(at + along * 0.6 * (i as f32 - 1.0), Rotation::from_rotation_arc(Vector::X, f.out)), Vector::ZERO));
                }
                let (_, net, _) = w.field.nets[0];
                for i in 0..3 { ps.push(add(&mut w, kind, Pose::from_parts(net + Vector::new(0.25 * (i as f32 - 1.0), 3.0, 0.8 * i as f32), Rotation::from_rotation_y(0.4 * i as f32)), Vector::ZERO)); }
                let rp = w.physics.bodies[w.robots[0].body].translation();
                for i in 0..3 { ps.push(add(&mut w, kind, Pose::from_parts(rp + Vector::new(0.15 * (i as f32 - 1.0), 2.5 + 0.6 * i as f32, 0.1 * i as f32), Rotation::from_rotation_y(0.5 * i as f32)), Vector::ZERO)); }
                out.push(("".into(), run(w, ps, std::env::var("DROPSECS").ok().and_then(|v| v.parse().ok()).unwrap_or(3.0), Box::new(|_, _| sim::robot::Command::default()), None)));
            }
            "rest" => {
                // (one piece laid on the REEF's top inside, and on the carpet: where it settles)
                let (c, _, _) = w0_parts();
                let ra: Vec<f32> = std::env::var("REST_AT").unwrap_or("-0.3,-0.2".into()).split(',').map(|v| v.parse().unwrap()).collect();
                for (tag, at) in [("hex", c + Vector::new(ra[0], 0.507 + radius(kind) + 0.05, ra[1])), ("hexmid", c + Vector::new(0.0, 0.507 + radius(kind) + 0.05, 0.0)), ("carpet", Vector::new(3.0, radius(kind) + 0.05, 1.0))] {
                    for yaw in [0.0f32, 1.3] {
                        let mut w = world(&robot, false);
                        let p = add(&mut w, kind, Pose::from_parts(at, Rotation::from_rotation_y(yaw)), Vector::ZERO);
                        let m = run(w, vec![p], 3.0, Box::new(|_, _| sim::robot::Command::default()), None);
                        out.push((format!("{tag}{yaw:.1}"), m));
                    }
                }
            }
            "branch" => {
                // (a CORAL let go over a BRANCH's tip as a robot puts one on: its axis along the
                // BRANCH, its end 3 cm above the tip, off its axis by 0-5 cm and tilted 0-20 degrees,
                // and moving 0-1 m/s along it, onto it): how far a pipe gets into its wall, and
                // whether it ends on the BRANCH
                let (_, _, _, branches) = w0_reef();
                let mut n_on = 0;
                let mut n = 0;
                for level in [2u8, 3, 4] {
                    let br = branches.iter().find(|b| b.level == level).copied().unwrap();
                    let d = (br.tip - br.base).normalize();
                    let side = d.cross(Vector::Y).normalize_or(Vector::X);
                    for off in [0.0f32, 0.015, 0.03, 0.045] {
                        for tilt in [0.0f32, 10.0, 20.0] {
                            for v in [0.0f32, 1.0] {
                                let mut w = world(&robot, false);
                                let ax = (Rotation::from_axis_angle(side, tilt.to_radians()) * d).normalize();
                                let mid = br.tip + ax * (CORAL_LEN / 2.0 + 0.03) + side * off;
                                let p = add(&mut w, Kind::Coral, Pose::from_parts(mid, Rotation::from_rotation_arc(Vector::X, ax)), -ax * v);
                                let m = run(w, vec![p], 1.5, Box::new(|_, _| sim::robot::Command::default()), None);
                                n += 1;
                                let tag = format!("L{level}o{:.0}t{tilt:.0}v{v:.0}", off * 1e3);
                                if m.wall > 0.0064 { out.push((tag, m)); } else { n_on += 1; }
                            }
                        }
                    }
                }
                eprintln!("branch: {} of {} with a pipe through the wall", n - n_on, n);
            }
            "fire" => {
                for v in [8.0f32, 15.0, 25.0] {
                    // (at the ALLIANCE WALL, the guardrail, the NET's sling from under, the REEF's pipes, the REEF's base, a robot's bumpers)
                    let targets: Vec<(&str, Vector, Vector)> = vec![
                        ("wall", Vector::new(-field::HL, 0.5, 1.0), Vector::X),
                        ("rail", Vector::new(-2.0, 0.3, -field::HW), Vector::Z),
                        ("pipe", { let (_, _, _, b) = w0_reef(); let br = b.iter().find(|x| x.level == 2).unwrap(); Vector::new(br.base.x, 0.9, br.base.z) }, w0_face().1),
                        ("base", { let f = w0_face(); f.0 + Vector::Y * (radius(kind) + 0.02).max(0.12) }, w0_face().1),
                        ("bumper", Vector::new(2.0, radius(kind) + 0.02, 1.0), -Vector::X),
                        // (the NET's sling, from over it, and a trough's floor, from over it: thin plates)
                        ("net", Vector::new(field::barge::FX - field::HL, field::barge::NET_LOW, -(field::barge::CAGES[0] + field::barge::CAGES[2]) / 2.0), Vector::Y),
                        ("trough", { let f = w0_face(); f.0 - f.1 * 0.1 + Vector::Y * (field::reef::TROUGH_EDGE - 0.07) }, Vector::new(0.0, 1.0, 0.0)),
                    ];
                    for (name, at, n) in targets {
                        let mut w = world(&robot, false);
                        let hl = w.robots[0].half_l + sim::robot::BUMPER_T; place(&mut w, 0, Vector::new(2.0 + hl, 0.0, 1.0), 0.0);
                        let from = at + n * 1.2 + Vector::Y * radius(kind) * 0.0;
                        let rot = Rotation::from_rotation_arc(Vector::X, Vector::new(-n.z, 0.0, n.x).normalize_or(Vector::Z));
                        // (a little up, so it flies flat at the target)
                        let p = add(&mut w, kind, Pose::from_parts(from, rot), -n * v + Vector::Y * (9.81 * 1.2 / v / 2.0));
                        let side = match name { "pipe" => None, "trough" => Some((at, n, 0.0, 0.25)), "net" => Some((at, n, 0.0, 0.5)), _ => Some((at, n, 0.0, 1.5)) };
                        let m = run(w, vec![p], 1.0, Box::new(|_, _| sim::robot::Command::default()), side);
                        out.push((format!("{name}{v:.0}"), m));
                    }
                }
            }
            _ => { eprintln!("no case {case}"); continue }
        }
        for (tag, m) in out {
            println!("{robot} {case}{tag:<5} deepest {:5.1} mm ({}) wall {:4.1} mm inside {:4} >10mm {:4} through {}", m.deepest * 1e3, m.what, m.wall * 1e3, m.inside, m.over10, if m.through { "YES" } else { "no" });
        }
    }
    eprintln!("{robot} stress took {:.1} s", t0.elapsed().as_secs_f32());
}

/// the blue REEF's face 0 (toward the blue wall): its middle on the carpet and its outward normal
fn w0_face() -> (Vector, Vector) {
    let (_, faces, _) = w0_parts();
    (faces[0].mid, faces[0].out)
}
fn w0_parts() -> (Vector, Vec<field::Face>, Vec<field::Branch>) {
    let (cx, cz) = field::fw(field::reef::BLUE_FX, field::reef::FY);
    let c = Vector::new(cx, 0.0, cz);
    let (f, b) = field::reef_parts(c, Alliance::Blue);
    (c, f, b)
}
fn w0_reef() -> (Alliance, Vector, Vec<field::Face>, Vec<field::Branch>) { let (c, f, b) = w0_parts(); (Alliance::Blue, c, f, b) }
