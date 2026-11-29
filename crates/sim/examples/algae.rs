//! The ALGAE measured against the real ball: TEST=<drop|squash|curve|reef|roll|rollers|all>
//!   drop:    dropped on the carpet from 0.5, 1 and 2 m: its bounce (COR = sqrt(rebound / drop))
//!   squash:  AndyMark's test: a 45 lb plate laid on it (their crosshatch ball, at 16.25 in: 12.56 in
//!            tall under it, +-1/4 in)
//!   curve:   force vs squash, loads on a plate, against the force law worked out statically
//!   reef:    the field's REEF ALGAE after 10 s, and pulled out of one
//!   roll:    rolled on the carpet at 2 m/s
//!   rollers: squeezed between two sprung rollers, then driven through by them (SPEED=<m/s> their
//!            surface speed, 3 unless set; FINE=1 every step as it goes through)
//! HEIGHTS=<m,m,..> the drop heights; SLEEPY=1 with reef: each ALGAE's speed (or z, asleep) as it
//! settles
use sim::algae::{self, Soft};
use sim::field::IN;
use sim::pieces::{self, ALGAE_MASS, ALGAE_R};
use sim::rapier3d::math::{Pose, Rotation, Vector};
use sim::rapier3d::prelude::*;
use sim::rollers::{Roller, Rollers};
use sim::world::{Hooks, DT};

/// A bare world: the carpet, as the field's (friction 0.6), and gravity
struct Bench { physics: PhysicsWorld, rollers: Rollers, soft: Soft, balls: Vec<RigidBodyHandle>, t: f32 }

impl Bench {
    fn new() -> Self {
        let mut physics = PhysicsWorld::default();
        physics.gravity = Vector::new(0.0, -9.81, 0.0);
        physics.integration_parameters.dt = DT;
        physics.integration_parameters.num_solver_iterations = 6;
        physics.integration_parameters.normalized_prediction_distance = 0.02;
        if std::env::var("WSJ").is_ok() { physics.integration_parameters.warmstart_joints = true; }
        if let Some(n) = std::env::var("PGS").ok().and_then(|v| v.parse().ok()) { physics.integration_parameters.num_internal_pgs_iterations = n; }
        let fixed = physics.insert_body(RigidBodyBuilder::fixed());
        physics.insert_collider(ColliderBuilder::cuboid(30.0, 0.1, 20.0).translation(Vector::new(0.0, -0.1, 0.0)).friction(0.6)
            .collision_groups(InteractionGroups::new(sim::field::group::FIELD, Group::ALL - sim::field::group::BORE, InteractionTestMode::And)), Some(fixed));
        Bench { physics, rollers: Rollers::default(), soft: Soft::default(), balls: Vec::new(), t: 0.0 }
    }
    fn ball(&mut self, at: Vector) -> RigidBodyHandle { let b = pieces::algae(&mut self.physics, at); self.balls.push(b); b }
    fn step(&mut self) {
        self.soft.pre_step(&mut self.physics, &self.rollers, &self.balls);
        self.physics.step_with_events(&Hooks(&self.rollers), &());
        self.t += DT;
    }
}

fn drop_test() {
    println!("drop: from (m), rebound (m), COR, deepest squash (mm), contact (ms)");
    for h in std::env::var("HEIGHTS").ok().map(|s| s.split(",").map(|x| x.parse().unwrap()).collect::<Vec<f32>>()).unwrap_or(vec![0.5f32, 1.0, 2.0]) {
        let mut b = Bench::new();
        let ball = b.ball(Vector::new(0.0, ALGAE_R + h, 0.0));
        let (mut peak, mut hit, mut deep, mut t_on, mut t_off) = (0.0f32, false, 0.0f32, 0.0, 0.0);
        for _ in 0..(3.0 / DT) as usize {
            b.step();
            let y = b.physics.bodies[ball].translation().y - ALGAE_R;
            let d = b.soft.patches(ball).first().map(|p| p.depth).unwrap_or(0.0);
            if d > 0.0 && !hit { hit = true; t_on = b.t; }
            if hit && d > deep { deep = d; }
            if hit && d == 0.0 && t_off == 0.0 { t_off = b.t; }
            if t_off > 0.0 { peak = peak.max(y); if b.physics.bodies[ball].linvel().y < 0.0 { break } }
        }
        println!("  {:.1}  {:.3}  {:.3}  {:.0}  {:.0}", h, peak, (peak / h).sqrt(), deep * 1e3, (t_off - t_on) * 1e3);
    }
}

/// a plate of mass m laid on a ball on the carpet: the gap under it once settled (m), the patches
fn plate(m: f32) -> (f32, f32, f32, f32) {
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    for _ in 0..120 { b.step(); }
    // (a 45 lb plate: 17.7 in across, 2 in thick: as a wide flat slab, its weight what counts)
    let pl = b.physics.insert_body(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 2.0 * ALGAE_R + 0.026, 0.0)).linear_damping(2.0).angular_damping(5.0).locked_axes(LockedAxes::ROTATION_LOCKED));
    b.physics.insert_collider(ColliderBuilder::cuboid(0.225, 0.025, 0.225).mass(m).friction(0.6), Some(pl));
    for _ in 0..(6.0 / DT) as usize { b.step(); }
    let gap = b.physics.bodies[pl].translation().y - 0.025;
    let ps = b.soft.patches(ball);
    let top = ps.iter().find(|p| p.normal.y > 0.5).map(|p| p.depth).unwrap_or(0.0);
    let bot = ps.iter().find(|p| p.normal.y < -0.5).map(|p| p.depth).unwrap_or(0.0);
    (gap, top, bot, b.soft.pressure(ball))
}

/// the force law statically: the squash (top, bottom) a load F on top makes, the ball on the carpet
fn statics(f: f32) -> (f32, f32) {
    let area = |d: f32| std::f32::consts::PI * (2.0 * ALGAE_R * d - d * d).max(0.0);
    let w = ALGAE_MASS * 9.81;
    let (mut dt, mut db) = (0.01f32, 0.01f32);
    for _ in 0..400 {
        let p = algae::pressure(algae::ETA * (area(dt) * dt + area(db) * db) / 2.0);
        let inv = |load: f32| { let (mut lo, mut hi) = (0.0f32, ALGAE_R); for _ in 0..60 { let m = (lo + hi) / 2.0; if p * area(m) + algae::K_WALL * m < load { lo = m } else { hi = m } } (lo + hi) / 2.0 };
        dt = 0.5 * dt + 0.5 * inv(f);
        db = 0.5 * db + 0.5 * inv(f + w);
    }
    (dt, db)
}

fn squash_test() {
    let m = 45.0 * 0.4536;
    let (gap, top, bot, p) = plate(m);
    println!("squash: a 45 lb plate on it: {:.2} in tall (AndyMark's crosshatch ball at 16.25 in: 12.56 +-0.25 in); flats {:.1} mm top, {:.1} mm bottom; air {:.0} Pa gauge ({:.2} psi)", gap / IN, top * 1e3, bot * 1e3, p, p / 6895.0);
}

fn curve_test() {
    println!("curve: load (N), squash top+bottom: sim (mm), force law statically (mm)");
    for m in [0.0f32, 1.0, 2.0, 5.0, 10.0, 20.41, 30.0] {
        let f = m * 9.81;
        let (gap, _, _, _) = if m > 0.0 { plate(m) } else { (0.0, 0.0, 0.0, 0.0) };
        let (st, sb) = statics(f.max(1e-4));
        let sim = if m > 0.0 { 2.0 * ALGAE_R - gap } else { f32::NAN };
        println!("  {:6.1}  {:6.1}  {:6.1}", f, sim * 1e3, (st + sb) * 1e3);
    }
}

fn roll_test() {
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    for _ in 0..120 { b.step(); }
    b.physics.bodies[ball].set_linvel(Vector::new(2.0, 0.0, 0.0), true);
    b.physics.bodies[ball].set_angvel(Vector::new(0.0, 0.0, -2.0 / ALGAE_R), true);
    println!("roll: t (s), x (m), v (m/s), slip (m/s: the contact point's speed), squash (mm)");
    let x0 = b.physics.bodies[ball].translation().x;
    for i in 0..(8.0 / DT) as usize {
        b.step();
        if i % 120 == 119 {
            let bb = &b.physics.bodies[ball];
            let v = bb.linvel();
            let slip = (v + bb.angvel().cross(Vector::new(0.0, -ALGAE_R, 0.0))).length();
            let d = b.soft.patches(ball).first().map(|p| p.depth).unwrap_or(0.0);
            println!("  {:.0}  {:.2}  {:.3}  {:.4}  {:.1}", b.t, bb.translation().x - x0, v.x, slip, d * 1e3);
        }
    }
}

fn rollers_test() {
    // two rollers (r 2 in, 6 in long, axes vertical) each side of a ball on the carpet, on sprung
    // slides as robot.rs makes them (k 2500 N/m, 15 mm travel, 0.12 kg), their links closing to a
    // 12 in gap between their treads (the ball squeezed 4.25 in), then run to pull it through
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    for _ in 0..60 { b.step(); }
    let r = 2.0 * IN;
    let y = ALGAE_R;
    let mut links = Vec::new();
    let mut cols = Vec::new();
    for s in [1.0f32, -1.0] {
        let lb = b.physics.insert_body(RigidBodyBuilder::kinematic_position_based().translation(Vector::new(0.0, y, s * (ALGAE_R + r + 0.02))));
        let wb = b.physics.insert_body(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, y, s * (ALGAE_R + r + 0.02))).gravity_scale(0.0).can_sleep(false));
        let press = Vector::Z * s;
        let turn = Rotation::from_rotation_arc(Vector::X, press);
        let (k, m) = (2500.0f32, 0.12f32);
        let j = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES).local_frame1(Pose::from_parts(Vector::ZERO, turn)).local_frame2(Pose::from_parts(Vector::ZERO, turn))
            .limits(JointAxis::LinX, [-0.004, 0.015]).motor_model(JointAxis::LinX, MotorModel::ForceBased).motor_position(JointAxis::LinX, 0.0, k, 2.0 * (k * m).sqrt());
        b.physics.impulse_joints.insert(lb, wb, j, true);
        let c = b.physics.insert_collider(ColliderBuilder::cylinder(3.0 * IN, r).mass(m).friction(1.4).friction_combine_rule(CoefficientCombineRule::Max).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
            .collision_groups(InteractionGroups::new(sim::field::group::MECH, sim::field::group::PIECE | sim::field::group::CORAL, InteractionTestMode::And)), Some(wb));
        b.rollers.set(c, Roller::about(Vector::Y * s, Vector::ZERO, r, 0.0, k).press(press));
        links.push((lb, s));
        cols.push(c);
    }
    println!("rollers: t (s), gap between treads (in), ball z (mm), ball x (m), roller give (mm), each patch's squash (mm) and force (N), ball speed (m/s)");
    let gap0 = 2.0 * ALGAE_R + 0.04;
    for i in 0..(4.0 / DT) as usize {
        let t = b.t;
        // (closing over the first second to 12 in; at 2 s the rollers run at 3 m/s)
        let gap = gap0 + (12.0 * IN - gap0) * (t / 1.0).min(1.0);
        for &(lb, s) in &links { b.physics.bodies[lb].set_next_kinematic_translation(Vector::new(0.0, y, s * (gap / 2.0 + r))); }
        let sp = if t > 2.0 { std::env::var("SPEED").ok().and_then(|v| v.parse().ok()).unwrap_or(3.0) } else { 0.0 };
        for &c in &cols { b.rollers.speed(c, sp); }
        b.step();
        if i % 30 == 29 || (std::env::var("FINE").is_ok() && b.t > 2.0 && b.t < 2.12) {
            let bb = &b.physics.bodies[ball];
            let ps = b.soft.patches(ball);
            let give: Vec<String> = cols.iter().map(|&c| { let wb = b.physics.colliders[c].parent().unwrap(); let lb = links.iter().find(|l| b.physics.impulse_joints.attached_joints(wb).any(|(h1, _, _, _)| h1 == l.0)).unwrap().0; format!("{:.1}", (b.physics.bodies[wb].translation().z - b.physics.bodies[lb].translation().z).abs() * 1e3) }).collect();
            let pp: Vec<String> = ps.iter().map(|p| format!("{:.0}mm/{:.0}N", p.depth * 1e3, p.force)).collect();
            println!("  {:.2}  {:.2}  {:.1}  {:.3}  [{}]  {}  {:.2}", b.t, gap / IN, bb.translation().z * 1e3, bb.translation().x, give.join(" "), pp.join(" "), bb.linvel().length());
        }
    }
}

fn reef_test() {
    let mut w = sim::World::new(vec![], vec![]);
    let reef: Vec<(usize, Vector)> = w.pieces.iter().enumerate().filter(|(_, p)| p.kind == pieces::Kind::Algae && w.physics.bodies[p.body].translation().y > 0.5).map(|(i, p)| (i, w.physics.bodies[p.body].translation())).collect();
    for i in 0..(10.0 / DT) as usize {
        w.step();
        if std::env::var("SLEEPY").is_ok() && i % 60 == 59 {
            let v: Vec<String> = w.pieces.iter().filter(|p| p.kind == pieces::Kind::Algae).map(|p| { let b = &w.physics.bodies[p.body]; if b.is_sleeping() { "z".into() } else { format!("{:.3}/{:.3}", b.linvel().length(), b.angvel().length()) } }).collect();
            println!("t {:.1} {}", w.time, v.join(" "));
        }
    }
    println!("reef: each REEF ALGAE after 10 s: moved (mm), its patches' squash (mm) and force (N)");
    for &(i, at) in &reef {
        let b = w.pieces[i].body;
        let q = w.physics.bodies[b].translation();
        let pp: Vec<String> = w.soft.patches(b).iter().map(|p| format!("{:.0}/{:.0}", p.depth * 1e3, p.force)).collect();
        let c = w.field.reefs.iter().map(|r| r.1).min_by(|a, b| (*a - q).length().total_cmp(&(*b - q).length())).unwrap();
        let rad = Vector::new(q.x - c.x, 0.0, q.z - c.z).length();
        let what: Vec<String> = w.soft.patches(b).iter().map(|p| { let col = &w.physics.colliders[p.other]; format!("{:?}@{:.2}", col.shape().shape_type(), p.point.y) }).collect();
        println!("  {:3}  y {:.3} (staged {:.3})  out from the REEF's center {:.3} (staged {:.3})  moved {:.0}  [{}]  {}", i, q.y, at.y, rad, Vector::new(at.x - c.x, 0.0, at.z - c.z).length(), (q - at).length() * 1e3, pp.join(" "), what.join(" "));
    }
    // and the ones on the CORAL standing on the marks
    for (i, p) in w.pieces.iter().enumerate() {
        if p.kind != pieces::Kind::Algae || reef.iter().any(|r| r.0 == i) { continue }
        let q = w.physics.bodies[p.body].translation();
        let pp: Vec<String> = w.soft.patches(p.body).iter().map(|p| format!("{:.0}/{:.0}", p.depth * 1e3, p.force)).collect();
        println!("  {:3}  on a CORAL on its mark: y {:.3}  [{}]{}", i, q.y, pp.join(" "), if w.physics.bodies[p.body].is_sleeping() { "  asleep" } else { "" });
    }
    let asleep = w.pieces.iter().filter(|p| p.kind == pieces::Kind::Algae && w.physics.bodies[p.body].is_sleeping()).count();
    println!("  ALGAE asleep after 10 s: {} of {}", asleep, w.pieces.iter().filter(|p| p.kind == pieces::Kind::Algae).count());
    // pulled out: one low one, a force straight out from the REEF ramped up until it comes out
    let (i, _) = reef[std::env::var("WHICH").ok().and_then(|v| v.parse().ok()).unwrap_or(0)];
    let b = w.pieces[i].body;
    let c = w.field.reefs[0].1;
    let q0 = w.physics.bodies[b].translation();
    let out = Vector::new(q0.x - c.x, 0.0, q0.z - c.z).normalize();
    let mut came = None;
    for k in 0..(6.0 / DT) as usize {
        let f = k as f32 * DT * 10.0;
        // (as an impulse each step: the world clears the pieces' forces as it steps)
        w.physics.bodies[b].apply_impulse(out * f * DT, true);
        w.step();
        let q = w.physics.bodies[b].translation();
        if came.is_none() && (q - q0).dot(out) > 0.05 { came = Some(f); }
    }
    let q = w.physics.bodies[b].translation();
    println!("  pulled straight out (force ramped 10 N/s): moved 5 cm out at {:?} N; after 6 s {:.2} m out, y {:.2}", came.map(|f| (f * 10.0).round() / 10.0), (q - q0).dot(out), q.y);
}

fn main() {
    let t = std::env::var("TEST").unwrap_or_else(|_| "all".into());
    let all = t == "all";
    if t == "trace" { plate_trace(std::env::var("M").ok().and_then(|v| v.parse().ok()).unwrap_or(20.41)); }
    if all || t == "drop" { drop_test(); }
    if all || t == "squash" { squash_test(); }
    if all || t == "curve" { curve_test(); }
    if all || t == "roll" { roll_test(); }
    if all || t == "rollers" { rollers_test(); }
    if all || t == "reef" { reef_test(); }
}

#[allow(dead_code)]
fn plate_trace(m: f32) {
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    for _ in 0..120 { b.step(); }
    let pl = b.physics.insert_body(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 2.0 * ALGAE_R + 0.026, 0.0)).linear_damping(2.0).angular_damping(5.0).locked_axes(LockedAxes::ROTATION_LOCKED));
    b.physics.insert_collider(ColliderBuilder::cuboid(0.225, 0.025, 0.225).mass(m).friction(0.6), Some(pl));
    for i in 0..(6.0 / DT) as usize {
        b.step(); if i % 12 == 0 { let ps = b.soft.patches(ball); println!("t {:.2} gap {:.4} vy {:.4} ball y {:.4} vy {:.4} patches {:?}", b.t, b.physics.bodies[pl].translation().y - 0.025, b.physics.bodies[pl].linvel().y, b.physics.bodies[ball].translation().y, b.physics.bodies[ball].linvel().y, ps.iter().map(|p| (format!("{:.1}", p.depth*1e3), format!("{:.0}", p.force))).collect::<Vec<_>>()); } }
}
