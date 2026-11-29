//! The ALGAE against what's known of the real ball (algae.rs has the sources; examples/algae.rs
//! prints the full tables): its squash under AndyMark's 45 lb plate, its bounce, its force law, how
//! it sits in the REEF and on a CORAL, rolls, and takes a squeeze between two sprung rollers.
//! `cargo test --release -p sim --test algae`
use sim::field::{group, IN};
use sim::pieces::{self, Kind, ALGAE_R};
use sim::rapier3d::math::{Pose, Rotation, Vector};
use sim::rapier3d::prelude::*;
use sim::rollers::{Roller, Rollers};
use sim::world::{Hooks, DT};

/// The carpet (as the field's) and the ALGAE on it, stepped as the world steps them
struct Bench { physics: PhysicsWorld, rollers: Rollers, soft: sim::algae::Soft, balls: Vec<RigidBodyHandle> }

impl Bench {
    fn new() -> Self {
        let mut physics = PhysicsWorld::default();
        physics.gravity = Vector::new(0.0, -9.81, 0.0);
        physics.integration_parameters.dt = DT;
        physics.integration_parameters.num_solver_iterations = 6;
        let fixed = physics.insert_body(RigidBodyBuilder::fixed());
        physics.insert_collider(ColliderBuilder::cuboid(30.0, 0.1, 20.0).translation(Vector::new(0.0, -0.1, 0.0)).friction(0.6)
            .collision_groups(InteractionGroups::new(group::FIELD, Group::ALL - group::BORE, InteractionTestMode::And)), Some(fixed));
        Bench { physics, rollers: Rollers::default(), soft: Default::default(), balls: Vec::new() }
    }
    fn ball(&mut self, at: Vector) -> RigidBodyHandle { let b = pieces::algae(&mut self.physics, at); self.balls.push(b); b }
    fn step(&mut self) {
        self.soft.pre_step(&mut self.physics, &self.rollers, &self.balls);
        self.physics.step_with_events(&Hooks(&self.rollers), &());
    }
    fn run(&mut self, s: f32) { for _ in 0..(s / DT) as usize { self.step(); } }
}

/// a plate of `kg` laid on a ball on the carpet: how tall the ball is under it, settled (m)
fn under_plate(kg: f32) -> f32 {
    let mut b = Bench::new();
    b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    b.run(1.0);
    let pl = b.physics.insert_body(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 2.0 * ALGAE_R + 0.026, 0.0)).linear_damping(2.0).locked_axes(LockedAxes::ROTATION_LOCKED));
    b.physics.insert_collider(ColliderBuilder::cuboid(0.225, 0.025, 0.225).mass(kg).friction(0.6), Some(pl));
    b.run(5.0);
    b.physics.bodies[pl].translation().y - 0.025
}

#[test]
fn squashed_by_a_45_lb_plate_as_andymarks_was() {
    // (their crosshatch balls: 16.5 in -> 12.75 in, 15.5 in -> 12.00 in, +-1/4 in; at 16.25 in, 12.56)
    let h = under_plate(45.0 * 0.4536) / IN;
    assert!((h - 12.56).abs() < 0.25, "{h:.2} in tall under 45 lb");
}

#[test]
fn force_law_holds_in_the_solver() {
    // (a 5 and a 10 kg plate: the squash the force law gives statically, top and bottom, against
    // what the stepped ball does)
    for (kg, want_mm) in [(5.0f32, 35.9f32), (10.0, 59.9)] {
        let got = (2.0 * ALGAE_R - under_plate(kg)) * 1e3;
        assert!((got - want_mm).abs() < 3.0, "{kg} kg: {got:.1} mm, the law says {want_mm}");
    }
}

#[test]
fn bounces_with_its_cor() {
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R + 1.0, 0.0));
    let (mut hit, mut peak) = (false, 0.0f32);
    for _ in 0..(3.0 / DT) as usize {
        b.step();
        let y = b.physics.bodies[ball].translation().y - ALGAE_R;
        if !b.soft.patches(ball).is_empty() { hit = true; }
        if hit && b.soft.patches(ball).is_empty() { peak = peak.max(y); if b.physics.bodies[ball].linvel().y < 0.0 { break } }
    }
    let cor = peak.sqrt();
    assert!((cor - sim::algae::COR).abs() < 0.06, "COR {cor:.3}");
}

#[test]
fn rolls_on_the_carpet() {
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    b.run(1.0);
    b.physics.bodies[ball].set_linvel(Vector::new(2.0, 0.0, 0.0), true);
    b.physics.bodies[ball].set_angvel(Vector::new(0.0, 0.0, -2.0 / ALGAE_R), true);
    b.run(2.0);
    let bb = &b.physics.bodies[ball];
    let slip = (bb.linvel() + bb.angvel().cross(Vector::new(0.0, -ALGAE_R, 0.0))).length();
    assert!(slip < 0.05, "slipping at {slip:.3} m/s");
    assert!(bb.linvel().x > 1.6 && bb.linvel().x < 2.0, "rolling at {:.2}", bb.linvel().x);
    assert!((bb.translation().y - ALGAE_R).abs() < 0.01);
}

#[test]
fn squeezed_and_driven_by_two_sprung_rollers() {
    // (2 in rollers, 6 in long, on 15 mm sprung slides at 2500 N/m as robot.rs makes them, closing to
    // a 12 in gap: held still between them, then run to shoot it through)
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    b.run(0.5);
    let r = 2.0 * IN;
    let mut links = Vec::new();
    for s in [1.0f32, -1.0] {
        let at = Vector::new(0.0, ALGAE_R, s * (ALGAE_R + r + 0.02));
        let lb = b.physics.insert_body(RigidBodyBuilder::kinematic_position_based().translation(at));
        let wb = b.physics.insert_body(RigidBodyBuilder::dynamic().translation(at).gravity_scale(0.0).can_sleep(false));
        let turn = Rotation::from_rotation_arc(Vector::X, Vector::Z * s);
        let j = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES).local_frame1(Pose::from_parts(Vector::ZERO, turn)).local_frame2(Pose::from_parts(Vector::ZERO, turn))
            .limits(JointAxis::LinX, [-0.004, 0.015]).motor_model(JointAxis::LinX, MotorModel::ForceBased).motor_position(JointAxis::LinX, 0.0, 2500.0, 2.0 * (2500.0f32 * 0.12).sqrt());
        b.physics.impulse_joints.insert(lb, wb, j, true);
        let c = b.physics.insert_collider(ColliderBuilder::cylinder(3.0 * IN, r).mass(0.12).friction(1.4).friction_combine_rule(CoefficientCombineRule::Max).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
            .collision_groups(InteractionGroups::new(group::MECH, group::PIECE | group::CORAL, InteractionTestMode::And)), Some(wb));
        b.rollers.set(c, Roller::about(Vector::Y * s, Vector::ZERO, r, 0.0, 2500.0).press(Vector::Z * s));
        links.push((lb, s, c));
    }
    let gap0 = 2.0 * ALGAE_R + 0.04;
    let mut t = 0.0f32;
    let mut still = 0.0f32;
    while t < 3.0 {
        let gap = gap0 + (12.0 * IN - gap0) * t.min(1.0);
        for &(lb, s, c) in &links {
            b.physics.bodies[lb].set_next_kinematic_translation(Vector::new(0.0, ALGAE_R, s * (gap / 2.0 + r)));
            b.rollers.speed(c, if t > 2.0 { 3.0 } else { 0.0 });
        }
        b.step();
        t += DT;
        if t > 1.5 && t < 2.0 { still = still.max(b.physics.bodies[ball].linvel().length()); }
    }
    let q = b.physics.bodies[ball].translation();
    assert!(still < 0.05, "jittering at {still:.3} m/s while squeezed");
    assert!(q.x.abs() > 1.0, "not driven through: x {:.2}", q.x);
    assert!(q.z.abs() < 0.03, "off to one side: z {:.3}", q.z);
}

#[test]
fn rests_in_the_reef_and_on_the_coral_and_comes_out() {
    let mut w = sim::World::new(vec![], vec![]);
    let algae: Vec<(RigidBodyHandle, Vector)> = w.pieces.iter().filter(|p| p.kind == Kind::Algae).map(|p| (p.body, w.physics.bodies[p.body].translation())).collect();
    for _ in 0..(5.0 / DT) as usize { w.step(); }
    for &(b, at) in &algae {
        let q = w.physics.bodies[b].translation();
        assert!((q - at).length() < 0.03, "an ALGAE staged at {at:?} moved to {q:?}");
    }
    // (a low one pulled straight out of the REEF, the force ramped up: it comes, and not at nothing)
    let (b, q0) = algae.iter().copied().find(|(_, at)| at.y > 0.7 && at.y < 1.0).unwrap();
    let c = w.field.reefs.iter().map(|r| r.1).min_by(|a, b| (*a - q0).length().total_cmp(&(*b - q0).length())).unwrap();
    let out = Vector::new(q0.x - c.x, 0.0, q0.z - c.z).normalize();
    let mut came = None;
    for k in 0..(4.0 / DT) as usize {
        let f = k as f32 * DT * 10.0;
        w.physics.bodies[b].apply_impulse(out * f * DT, true);
        w.step();
        if came.is_none() && (w.physics.bodies[b].translation() - q0).dot(out) > 0.05 { came = Some(f); }
    }
    let f = came.expect("it never came out");
    assert!(f > 2.0 && f < 30.0, "came out at {f:.1} N");
}

#[test]
fn a_sleeping_ball_wakes_when_touched() {
    // (asleep on the carpet: a kinematic plate (a mechanism) comes down on it, and it's squashed)
    let mut b = Bench::new();
    let ball = b.ball(Vector::new(0.0, ALGAE_R, 0.0));
    b.run(6.0);
    assert!(b.physics.bodies[ball].is_sleeping(), "never fell asleep");
    let plate = b.physics.insert_body(RigidBodyBuilder::kinematic_position_based().translation(Vector::new(0.0, 2.0 * ALGAE_R + 0.05, 0.0)));
    b.physics.insert_collider(ColliderBuilder::cuboid(0.2, 0.02, 0.2).collision_groups(InteractionGroups::new(group::MECH, group::PIECE, InteractionTestMode::And)), Some(plate));
    for i in 0..120 {
        let y = 2.0 * ALGAE_R + 0.05 - 0.001 * i as f32;
        b.physics.bodies[plate].set_next_kinematic_translation(Vector::new(0.0, y, 0.0));
        b.step();
    }
    let top = b.soft.patches(ball).iter().find(|p| p.normal.y > 0.5).map(|p| p.depth).unwrap_or(0.0);
    assert!(top > 0.03, "pressed {top:.3} m by the plate");
}

#[test]
fn deterministic() {
    let run = || {
        let mut b = Bench::new();
        let a = b.ball(Vector::new(0.0, ALGAE_R + 0.7, 0.0));
        let c = b.ball(Vector::new(0.1, 3.0 * ALGAE_R + 0.9, 0.05));
        b.run(2.0);
        (b.physics.bodies[a].translation(), b.physics.bodies[c].translation())
    };
    assert_eq!(run(), run());
}
