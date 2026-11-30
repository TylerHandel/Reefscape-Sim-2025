//! A robot: its chassis (frame, bumpers, wheels) driven by its swerve modules, and its mechanisms.
//!
//! A mechanism is a chain of links on joints: an elevator's stages and carriage slide, an arm or a
//! wrist or an intake turns. Each joint follows its motor: toward its target no faster than the
//! motor's top speed allows and with no more than its acceleration (a trapezoidal profile, as the
//! teams' motion-magic loops run). The links are kinematic bodies that carry their colliders where
//! the joints put them, every step, so the pieces meet them exactly as they move. Rollers are
//! colliders on the links whose surfaces move (rollers.rs), compliant (their tread gives: a squeezed
//! piece is pressed by a spring, not shoved out), and what the robot's code knows of the pieces is
//! what its sensors see: zones on its links that report which pieces are in them.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::{DriveCfg, Drivetrain, SwerveDrive};

use crate::field::{group, Alliance, IN};
use crate::pieces::Kind;
use crate::rollers::{Grip, Load, Motor, Roller, Rollers};

/// bumper thickness (frame to outside) and height off the carpet
pub const BUMPER_T: f32 = 3.25 * IN;
pub const BUMPER_Y0: f32 = 0.5 * IN;
pub const BUMPER_Y1: f32 = 5.5 * IN;

/// how hard a mechanism can press a pinned ALGAE before its motors stall (N): a little past what
/// squashes one by a flat plate's worth (AndyMark's 45 lb plate, 200 N, took 94 mm), now that a
/// bar or a wheel pressing it carries the air over its dent too (algae.rs) and reaches that sooner
pub const ALGAE_STALL: f32 = 250.0;

/// What drives a joint
#[derive(Debug, Clone, Copy)]
pub enum JointKind { Slide(Vector), Turn(Vector) }

/// Where a link hangs: the chassis or another link
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Parent { Chassis, Link(usize) }

/// A joint: what it does, what it hangs on and where (its frame in its parent's, at q = 0), its
/// range, and its motor's top speed and acceleration (m or rad, per s)
#[derive(Debug, Clone)]
pub struct Joint {
    pub name: &'static str,
    pub kind: JointKind,
    pub parent: Parent,
    pub origin: Pose,
    pub lo: f32,
    pub hi: f32,
    pub vmax: f32,
    pub amax: f32,
    /// where it is, how fast it's going, where it's told to go
    pub q: f32,
    pub v: f32,
    pub target: f32,
    /// how much of its speed (and its acceleration, squared) its code lets it use now (1: all)
    pub slow: f32,
    /// where it was before this step (a stall puts it back)
    pub prev: f32,
}

impl Joint {
    pub fn new(name: &'static str, kind: JointKind, parent: Parent, origin: Pose, lo: f32, hi: f32, vmax: f32, amax: f32, q0: f32) -> Self {
        Joint { name, kind, parent, origin, lo, hi, vmax, amax, q: q0, v: 0.0, target: q0, slow: 1.0, prev: q0 }
    }
    /// one step of its motion profile toward its target
    fn step(&mut self, dt: f32) {
        self.prev = self.q;
        let goal = self.target.clamp(self.lo, self.hi);
        let err = goal - self.q;
        // (the speed that still stops at the goal, capped; reached with at most amax)
        let (vmax, amax) = (self.vmax * self.slow, self.amax * self.slow * self.slow);
        let stop = (2.0 * amax * err.abs()).sqrt() * err.signum();
        let want = stop.clamp(-vmax, vmax);
        self.v += (want - self.v).clamp(-amax * dt, amax * dt);
        let dq = self.v * dt;
        if dq.abs() >= err.abs() && (want - self.v).abs() < amax * dt * 2.0 { self.q = goal; self.v = 0.0; } else { self.q += dq; }
        self.q = self.q.clamp(self.lo, self.hi);
    }
    /// where it comes to rest if told to stop now: its profile slowing it as hard as it may from the
    /// speed it's at (its code holding it mid-move: a target where it is now it would run past and
    /// come back to)
    pub fn stopping(&self) -> f32 {
        let a = (self.amax * self.slow * self.slow).max(1e-6);
        (self.q + self.v * self.v.abs() / (2.0 * a)).clamp(self.lo, self.hi)
    }
    /// its motion's transform at q
    pub fn motion(&self, q: f32) -> Pose {
        match self.kind {
            JointKind::Slide(a) => Pose::from_parts(a * q, Rotation::IDENTITY),
            JointKind::Turn(a) => Pose::from_parts(Vector::ZERO, Rotation::from_axis_angle(a, q)),
        }
    }
}

/// A link: its kinematic body and the joint that moves it
#[derive(Debug, Clone)]
pub struct Link { pub body: RigidBodyHandle, pub joint: usize }

/// A roller on the robot: its collider, and which group it's in (the code spins a group together)
#[derive(Debug, Clone)]
pub struct RollerPart { pub collider: ColliderHandle, pub group: &'static str }

/// A sensor: a box (half-extents) on a link (or the chassis), its middle in that link's frame
#[derive(Debug, Clone, Copy)]
pub struct Zone {
    pub on: Parent, pub center: Vector, pub half: Vector,
    /// whether a CORAL's ends count too, not only its middle (a sensor that sees one lying across)
    pub ends: bool,
}

/// Where a piece is taken or put, as `Brain::sides` is asked about: the REEF (a CORAL scored on it,
/// or its ALGAE taken), an ALGAE off the carpet, the NET, the PROCESSOR
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum At { Reef, Ground, Net, Processor }

/// An end of the robot
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side { Front, Back }

/// Which ends a robot can do a thing with: one, or either (its mechanism reaching out both ways)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sides { Front, Back, Either }

impl Sides {
    /// The end to use, the robot's front `facing` the target as much as this (the cosine of the
    /// angle between its front and the way to the target): for either, the end already nearer
    /// facing it (the less turning), the front when it's square to it
    pub fn pick(self, facing: f32) -> Side {
        match self { Sides::Front => Side::Front, Sides::Back => Side::Back, Sides::Either => if facing >= 0.0 { Side::Front } else { Side::Back } }
    }
}

/// How much the robot's front faces each place it scores at (the cosine of the angle between its
/// front and the way to it, level): its REEF's nearest face (the way into it), its NET (along the
/// field, toward the BARGE from its side), its PROCESSOR (the way an ALGAE goes through it)
#[derive(Debug, Clone, Copy, Default)]
pub struct Facing { pub reef: f32, pub net: f32, pub processor: f32 }

impl Facing {
    pub fn at(&self, at: At) -> f32 { match at { At::Reef => self.reef, At::Net => self.net, At::Processor => self.processor, At::Ground => 1.0 } }
}

/// What the driver (or an auto) asks for this step
#[derive(Debug, Clone, Copy, Default)]
pub struct Command {
    /// field-frame velocity (world x, z) and turn (rad/s)
    pub vx: f32,
    pub vz: f32,
    pub omega: f32,
    /// LT, RT held
    pub intake: bool,
    pub score: bool,
    /// the level pressed (1-4) this step, if any
    pub level: Option<u8>,
    /// ALGAE mode (else CORAL)
    pub algae_mode: bool,
    /// climb pressed this step
    pub climb: bool,
}

/// What a robot's code sees each step and can do
pub struct Io<'a> {
    pub cmd: Command,
    pub dt: f32,
    pub joints: &'a mut Vec<Joint>,
    /// each roller group's surface speed (m/s), set by the code (for a motor-driven group, the
    /// volts that would give it unloaded, unless its volts are set)
    pub speeds: &'a mut Vec<(&'static str, f32)>,
    /// each zone's pieces now: (kind, piece index)
    pub seen: &'a [Vec<(Kind, usize)>],
    pub enabled: bool,
    /// whether it's at one of its alliance's CORAL STATIONS (backed up to it)
    pub near_station: bool,
    /// how far its bumpers are from the nearest face of its REEF (m)
    pub reef_gap: f32,
    /// how much its front faces each place it scores at
    pub facing: Facing,
    /// the volts each motor-driven roller group is set to, by the code
    pub volts: &'a mut Vec<(&'static str, f32)>,
    /// its roller groups' motors, as of the last step (`Roller::motor`)
    pub motors: &'a mut [Motor],
}
impl Io<'_> {
    /// a motor-driven roller group's volts (-12 to 12: as a motor controller's voltage request)
    pub fn volts(&mut self, group: &'static str, v: f32) {
        if let Some(s) = self.volts.iter_mut().find(|(g, _)| *g == group) { s.1 = v; } else { self.volts.push((group, v)); }
    }
    /// what a motor-driven roller group's motor reports (its speed, how far it's slowed, its
    /// currents), as of the last step: None for a group without a motor
    pub fn load(&self, group: &str) -> Option<Load> { self.motors.iter().find(|m| m.group == group).map(|m| m.load()) }
    /// set a motor-driven roller group's controller current limits (A: stator, and supply), as
    /// code that reconfigures its motor mid-match does; they stay until set again
    pub fn limits(&mut self, group: &str, stator: f32, supply: f32) {
        if let Some(m) = self.motors.iter_mut().find(|m| m.group == group) { m.drive.stator = stator; m.drive.supply = supply; }
    }
    pub fn joint(&mut self, name: &str) -> &mut Joint { self.joints.iter_mut().find(|j| j.name == name).unwrap_or_else(|| panic!("no joint {name}")) }
    pub fn q(&self, name: &str) -> f32 { self.joints.iter().find(|j| j.name == name).map(|j| j.q).unwrap_or(0.0) }
    pub fn go(&mut self, name: &str, target: f32) { self.joint(name).target = target; }
    pub fn there(&self, name: &str) -> bool { self.joints.iter().find(|j| j.name == name).is_some_and(|j| (j.q - j.target.clamp(j.lo, j.hi)).abs() < 0.01) }
    pub fn spin(&mut self, group: &'static str, speed: f32) {
        if let Some(s) = self.speeds.iter_mut().find(|(g, _)| *g == group) { s.1 = speed; } else { self.speeds.push((group, speed)); }
    }
    pub fn has(&self, zone: usize, kind: Kind) -> bool { self.seen.get(zone).is_some_and(|v| v.iter().any(|(k, _)| *k == kind)) }
}

/// A team's robot code: it reads the driver's command and its sensors, and sets its joints' targets
/// and its rollers' speeds. (It never moves a piece: only the mechanisms do.)
pub trait Brain: Send + Sync {
    fn update(&mut self, io: &mut Io);
    /// what it holds, for the HUD (as its sensors see it)
    fn holding(&self) -> (bool, bool) { (false, false) }
    /// the level it's set to (1-4), for the HUD
    fn level(&self) -> u8 { 4 }
    /// whether it wants a CORAL from the human player now
    fn wants_coral(&self) -> bool { false }
    /// which ends it can do `at` with now (as it's set: what it holds, level, mode): one, or either
    /// (a mechanism that reaches out both ways)
    fn sides(&self, _at: At) -> Sides { Sides::Front }
    /// which end it does `at` with now: the one `sides` says, or, for either, the one it's chosen
    /// (as its code does, by how the robot faces the target: `Io::facing`)
    fn side(&self, at: At) -> Side { self.sides(at).pick(1.0) }
    /// how far off a REEF face its bumpers sit to score (m)
    fn standoff(&self) -> f32 { 0.015 }
    /// how far off a CORAL station its bumpers sit to take one from the chute (m): close, for one
    /// that takes it in its top; back, for one that catches it in a ground intake
    fn station_gap(&self) -> f32 { 0.03 }
    /// where across its width it takes a REEF ALGAE: how far to its right (m, its +z) of its middle
    /// the ALGAE is once it has it; auto-align lines that up with the face's middle
    fn algae_side(&self) -> f32 { 0.0 }
    /// how far off the PROCESSOR's wall its bumpers stop to put an ALGAE through it (m)
    fn processor_gap(&self) -> f32 { 0.4 }
    /// where across its width it holds an ALGAE as it puts it into the PROCESSOR: how far to its
    /// right (m, its +z) of its middle; the driver lines that up with the opening's middle
    fn processor_side(&self) -> f32 { 0.0 }
    /// how far off the BARGE (its side, half its depth from the midline) its bumpers stop to shoot
    /// an ALGAE into the NET (m; negative: in under the BARGE's truss, which it clears)
    fn net_gap(&self) -> f32 { 0.25 }
}

/// How a robot is built: its frame, its drive, and its mechanisms (made by a team module)
pub struct Build {
    pub team: &'static str,
    pub name: &'static str,
    /// frame (without bumpers): length (x, forward), width (z), mass with bumpers and battery
    pub frame: [f32; 2],
    pub mass: f32,
    pub drive: DriveCfg,
    pub max_speed: f32,
    pub max_omega: f32,
    pub joints: Vec<Joint>,
    /// each link's colliders (in its frame): a roller (its group and what it is), or a plain part
    pub parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)>,
    pub zones: Vec<Zone>,
    pub brain: Box<dyn Brain>,
}

pub struct Robot {
    pub team: &'static str,
    pub name: &'static str,
    pub alliance: Alliance,
    pub body: RigidBodyHandle,
    pub half_l: f32,
    pub half_w: f32,
    pub swerve: SwerveDrive,
    pub max_speed: f32,
    pub max_omega: f32,
    pub joints: Vec<Joint>,
    pub links: Vec<Link>,
    pub rollers: Vec<RollerPart>,
    pub zones: Vec<Zone>,
    pub seen: Vec<Vec<(Kind, usize)>>,
    pub speeds: Vec<(&'static str, f32)>,
    pub volts: Vec<(&'static str, f32)>,
    /// its roller groups' motors (the groups whose rollers say what turns them)
    pub motors: Vec<Motor>,
    pub brain: Box<dyn Brain>,
    pub cmd: Command,
    pub enabled: bool,
    pub near_station: bool,
    pub reef_gap: f32,
    pub facing: Facing,
    /// how deep a pinned piece was pressed into one of its links last step (m, negative), and how
    /// hard its links pressed a pinned ALGAE (N)
    pub crush: f32,
    pub squeeze: f32,
    /// pieces held to suction cups: the cup, the piece's body, the joint holding it
    pub held: Vec<(ColliderHandle, RigidBodyHandle, ImpulseJointHandle)>,
    /// the colliders of each link (for drawing)
    pub link_colliders: Vec<Vec<ColliderHandle>>,
    pub chassis_colliders: Vec<ColliderHandle>,
    /// the compliant rollers' own bodies
    pub wheel_bodies: Vec<RigidBodyHandle>,
    /// the wheels' contact points (robot frame)
    pub wheels: Vec<[f64; 2]>,
}

impl Robot {
    pub fn new(physics: &mut PhysicsWorld, rollers: &Rollers, b: Build, alliance: Alliance, at: Vector, yaw: f32) -> Robot {
        let (hl, hw) = (b.frame[0] / 2.0, b.frame[1] / 2.0);
        let pose = Pose::from_parts(at + Vector::Y * 0.004, Rotation::from_rotation_y(yaw));
        let body = physics.insert_body(RigidBodyBuilder::dynamic().pose(pose).linear_damping(0.0).angular_damping(0.5).can_sleep(false));
        let chassis_g = InteractionGroups::new(group::CHASSIS, group::FIELD | group::PIECE | group::CORAL | group::CHASSIS | group::CAGE, InteractionTestMode::And);
        let mut chassis_colliders = Vec::new();
        // the frame: a box from just off the carpet to the frame rails' tops (its mass the robot's,
        // low, where the battery and drive are)
        let frame_h = 0.12;
        chassis_colliders.push(physics.insert_collider(ColliderBuilder::cuboid(hl, frame_h / 2.0, hw).translation(Vector::new(0.0, 0.03 + frame_h / 2.0, 0.0))
            .mass(b.mass * 0.8).friction(0.3).collision_groups(chassis_g), Some(body)));
        // the bumpers round it
        let bt = BUMPER_T;
        let by = (BUMPER_Y0 + BUMPER_Y1) / 2.0;
        let bh = (BUMPER_Y1 - BUMPER_Y0) / 2.0;
        for (c, h) in [
            (Vector::new(hl + bt / 2.0, by, 0.0), Vector::new(bt / 2.0, bh, hw + bt)),
            (Vector::new(-hl - bt / 2.0, by, 0.0), Vector::new(bt / 2.0, bh, hw + bt)),
            (Vector::new(0.0, by, hw + bt / 2.0), Vector::new(hl, bh, bt / 2.0)),
            (Vector::new(0.0, by, -hw - bt / 2.0), Vector::new(hl, bh, bt / 2.0)),
        ] {
            chassis_colliders.push(physics.insert_collider(ColliderBuilder::round_cuboid(h.x - 0.01, h.y - 0.01, h.z - 0.01, 0.01).translation(c).mass(b.mass * 0.05)
                .friction(0.5).restitution(0.1).collision_groups(chassis_g), Some(body)));
        }
        // the wheels: what it stands on (frictionless: the swerve's own model pushes it)
        let wx = hl - 0.07;
        let wz = hw - 0.07;
        let wheels = vec![[wx as f64, -wz as f64], [wx as f64, wz as f64], [-wx as f64, -wz as f64], [-wx as f64, wz as f64]];
        for w in &wheels {
            chassis_colliders.push(physics.insert_collider(ColliderBuilder::ball(0.03).translation(Vector::new(w[0] as f32, 0.03, w[1] as f32)).friction(0.0).mass(0.5)
                .collision_groups(InteractionGroups::new(group::CHASSIS, group::FIELD, InteractionTestMode::And)), Some(body)));
        }
        // the mechanisms: kinematic links where their joints put them
        let mut joints = b.joints;
        let mut links = Vec::new();
        let mut poses: Vec<Pose> = Vec::new();
        for (i, j) in joints.iter_mut().enumerate() {
            let parent = match j.parent { Parent::Chassis => pose, Parent::Link(k) => poses[k] };
            let p = parent * j.origin * j.motion(j.q);
            poses.push(p);
            let lb = physics.insert_body(RigidBodyBuilder::kinematic_position_based().pose(p));
            links.push(Link { body: lb, joint: i });
        }
        let mech_g = InteractionGroups::new(group::MECH, group::PIECE | group::CORAL | group::CAGE | group::REEF, InteractionTestMode::And);
        let mut rollers_v = Vec::new();
        let mut motors: Vec<Motor> = Vec::new();
        let mut link_colliders = vec![Vec::new(); links.len()];
        let mut wheel_bodies = Vec::new();
        for (on, cb, roller) in b.parts {
            let mut cb = cb.collision_groups(mech_g);
            // (rollers: grippy treads, their grip what counts against whatever they touch)
            // (a roller on a mechanism rides on its own sprung body: like the mechanism it's on (which
            // moves regardless of the field), it meets only the pieces)
            if let Some((_, r)) = &roller {
                cb = cb.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS).friction(r.grip).friction_combine_rule(CoefficientCombineRule::Max);
                cb = cb.collision_groups(InteractionGroups::new(group::MECH, group::PIECE | group::CORAL, InteractionTestMode::And));
            }
            let target = match on { Parent::Chassis => body, Parent::Link(k) => links[k].body };
            // (a roller's axis and center are given in its link's frame: the hook reads them in the
            // collider's own)
            let local = cb.position;
            let roller = roller.map(|(g, mut r)| {
                let inv = local.inverse();
                r.axis = (inv.rotation * r.axis).normalize();
                r.center = inv * r.center;
                if let Some(d) = r.belt { r.belt = Some((inv.rotation * d).normalize()); }
                (g, r)
            });
            // a roller with a compliant tread rides on its own light body, held to its link by a
            // soft joint (k: its spring, N/m): squeezed against a piece, it gives and presses back as
            // the tread would, and the solver sees that press, so its grip is real friction
            let compliant = roller.as_ref().is_some_and(|(_, r)| r.k > 0.0);
            let h = if compliant {
                let (_, r) = roller.as_ref().unwrap();
                let m = 0.12f32;
                let lp = match on { Parent::Link(k) => poses[k], Parent::Chassis => pose };
                // (its body at the roller itself, so the joint's give is the tread's, not a swing
                // about the link's origin)
                let wb = physics.insert_body(RigidBodyBuilder::dynamic().pose(lp * local).gravity_scale(0.0).can_sleep(false));
                // (a slide along `press`: the frames' x that way, the roller's own frame kept)
                let press = if r.press.length_squared() > 0.5 { r.press } else { Vector::X };
                let turn = Rotation::from_rotation_arc(Vector::X, press);
                let f1 = Pose::from_parts(local.translation, turn);
                let f2 = Pose::from_parts(Vector::ZERO, local.rotation.inverse() * turn);
                let mut j = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES).local_frame1(f1).local_frame2(f2);
                if r.press.length_squared() > 0.5 {
                    j = j.limits(JointAxis::LinX, [-0.004, r.travel]).motor_model(JointAxis::LinX, MotorModel::ForceBased).motor_position(JointAxis::LinX, 0.0, r.k, 2.0 * (r.k * m).sqrt());
                } else {
                    j = j.limits(JointAxis::LinX, [0.0, 0.0]);
                }
                physics.impulse_joints.insert(target, wb, j, true);
                wheel_bodies.push(wb);
                physics.insert_collider(cb.position(Pose::IDENTITY).mass(m), Some(wb))
            } else {
                physics.insert_collider(cb.density(if on == Parent::Chassis { 0.0 } else { 1.0 }), Some(target))
            };
            match on { Parent::Link(k) => link_colliders[k].push(h), Parent::Chassis => chassis_colliders.push(h) }
            if let Some((g, r)) = roller {
                rollers.set(h, r);
                rollers_v.push(RollerPart { collider: h, group: g });
                // (a roller its robot says the motor of: its group's motor, shared)
                if let Some(d) = r.drive {
                    let m = match motors.iter_mut().position(|m| m.group == g) { Some(i) => &mut motors[i], None => { motors.push(Motor::new(g, d)); motors.last_mut().unwrap() } };
                    m.members.push((h, d.ratio, r.radius));
                }
            }
        }
        let dt = Drivetrain::new(&b.drive, b.mass as f64, (hl.hypot(hw)) as f64);
        let swerve = SwerveDrive::new(dt, wheels.clone());
        let n = b.zones.len();
        Robot {
            team: b.team, name: b.name, alliance, body, half_l: hl, half_w: hw, swerve, max_speed: b.max_speed, max_omega: b.max_omega,
            joints, links, rollers: rollers_v, zones: b.zones, seen: vec![Vec::new(); n], speeds: Vec::new(), volts: Vec::new(), motors, brain: b.brain,
            cmd: Command::default(), enabled: false, near_station: false, reef_gap: 9.0, facing: Facing::default(), crush: 0.0, squeeze: 0.0, held: Vec::new(), link_colliders, chassis_colliders, wheel_bodies, wheels,
        }
    }

    /// The chassis's pose
    pub fn pose(&self, physics: &PhysicsWorld) -> Pose { *physics.bodies[self.body].position() }

    /// Its suction cups, after the step: one switched on (run over 0.5) that a piece touches holds
    /// it where it is against it (a joint keeping the piece where it is to the cup's link); one
    /// switched off lets go
    pub fn suction(&mut self, physics: &mut PhysicsWorld, rollers: &crate::rollers::Rollers, pieces: &[crate::pieces::Piece]) {
        for rp in &self.rollers {
            let Some(r) = rollers.get(rp.collider) else { continue };
            if !r.suction { continue }
            let on = self.speeds.iter().find(|(g, _)| *g == rp.group).is_some_and(|(_, s)| *s > 0.5);
            let holding = self.held.iter().position(|(c, _, _)| *c == rp.collider);
            match (on, holding) {
                (false, Some(i)) => {
                    let (_, _, j) = self.held.remove(i);
                    physics.impulse_joints.remove(j, true);
                }
                (true, None) => {
                    let Some(link) = physics.colliders[rp.collider].parent() else { continue };
                    let touching = physics.narrow_phase.contact_pairs_with(rp.collider).find_map(|pair| {
                        if !pair.has_any_active_contact() { return None }
                        let other = if pair.collider1 == rp.collider { pair.collider2 } else { pair.collider1 };
                        let ob = physics.colliders.get(other)?.parent()?;
                        pieces.iter().any(|p| p.body == ob).then_some(ob)
                    });
                    if let Some(pb) = touching {
                        let rel = physics.bodies[link].position().inverse() * *physics.bodies[pb].position();
                        let j = FixedJointBuilder::new().local_frame1(rel).local_frame2(Pose::IDENTITY);
                        let h = physics.impulse_joints.insert(link, pb, j, true);
                        self.held.push((rp.collider, pb, h));
                    }
                }
                _ => {}
            }
        }
    }

    /// A mechanism stalls rather than crush a piece: its motors can only push so hard, so where
    /// a link would drive a piece deep into it (pinned against the field or the robot), the joints
    /// stop where they were this step. A CORAL is rigid: how deep it's pressed into the link says
    /// how hard. An ALGAE is soft (algae.rs): it's how hard its patches against the link's rigid
    /// parts press it, past ALGAE_STALL; its rigid core, once a link reaches it, as a CORAL.
    pub fn stall(&mut self, physics: &PhysicsWorld, pieces: &[crate::pieces::Piece], soft: &crate::algae::Soft) {
        let mut crush = false;
        let mut deepest = 0.0f32;
        let mut hardest = 0.0f32;
        let rigid = |c: ColliderHandle| !self.rollers.iter().any(|r| r.collider == c);
        let fixed = |c: ColliderHandle| physics.colliders.get(c).and_then(|o| o.parent()).is_some_and(|b| physics.bodies[b].is_fixed());
        // (an ALGAE: pinned when it's pressed on the field too; how hard the links press it, all
        // their rigid parts' patches on it together)
        for p in pieces.iter().filter(|p| p.kind == crate::pieces::Kind::Algae) {
            let patches = soft.patches(p.body);
            if !patches.iter().any(|q| q.force > 1.0 && fixed(q.other)) { continue }
            let press: f32 = patches.iter().filter(|q| rigid(q.other) && self.link_colliders.iter().any(|cs| cs.contains(&q.other))).map(|q| q.force).sum();
            hardest = hardest.max(press);
            // (pressing it harder than last step: backing off, or holding, is free)
            if press > ALGAE_STALL && press > self.squeeze + 0.5 {
                if std::env::var("STALLDBG").is_ok() { eprintln!("stall: ALGAE {:?} pressed {:.0} N by the links", p.body.into_raw_parts().0, press); }
                crush = true;
            }
        }
        'all: for cols in &self.link_colliders {
            for &c in cols {
                // (its rigid parts: a roller gives on its own spring)
                if !rigid(c) { continue }
                for pair in physics.narrow_phase.contact_pairs_with(c) {
                    if !pair.has_any_active_contact() { continue }
                    let other = if pair.collider1 == c { pair.collider2 } else { pair.collider1 };
                    let Some(oc) = physics.colliders.get(other) else { continue };
                    // (an ALGAE's shell is soft, its press counted above: only its core is rigid)
                    if oc.user_data == crate::algae::SHELL { continue }
                    let Some(ob) = oc.parent() else { continue };
                    if !pieces.iter().any(|p| p.body == ob) { continue }
                    // (pinned: the piece is also against the field)
                    let pinned = physics.bodies[ob].colliders().iter().any(|&pc| physics.narrow_phase.contact_pairs_with(pc).any(|q| {
                        let o = if q.collider1 == pc { q.collider2 } else { q.collider1 };
                        q.has_any_active_contact() && fixed(o)
                    })) || soft.patches(ob).iter().any(|q| q.force > 1.0 && fixed(q.other));
                    if !pinned { continue }
                    let depth = pair.manifolds().iter().flat_map(|m| m.points.iter().map(|p| p.dist)).fold(0.0f32, f32::min);
                    deepest = deepest.min(depth);
                    // (driving it deeper than last step: backing off, or holding, is free)
                    if depth < -0.012 && depth < self.crush - 0.0005 {
                        if std::env::var("STALLDBG").is_ok() { let cc = &physics.colliders[c]; eprintln!("stall: link collider {:?} ({:?} at {:?} on its link) piece {:?} depth {:.3}", c.into_raw_parts().0, cc.shape().shape_type(), cc.position_wrt_parent().map(|p| p.translation), ob.into_raw_parts().0, depth); }
                        crush = true; break 'all;
                    }
                }
            }
        }
        self.crush = deepest;
        self.squeeze = hardest;
        if crush { for j in &mut self.joints { j.q = j.prev; j.v = 0.0; } }
    }

    /// After the world's step: what each motor's rollers are touching, how hard each touch can grip
    /// and how fast the piece there moves along the roller (for the motor's next step): a piece's
    /// contacts (their normal impulses over the step, times the friction), an ALGAE's patches
    /// (their friction's caps, algae.rs)
    pub fn grips(&mut self, physics: &PhysicsWorld, rollers: &Rollers, soft: &crate::algae::Soft) {
        let dt = physics.integration_parameters.dt;
        for m in &mut self.motors {
            m.grips.clear();
            for &(c, _, _) in &m.members {
                let (Some(r), Some(col)) = (rollers.get(c), physics.colliders.get(c)) else { continue };
                let Some(rb) = col.parent() else { continue };
                let rbody = &physics.bodies[rb];
                for pair in physics.narrow_phase.contact_pairs_with(c) {
                    if !pair.has_any_active_contact() { continue }
                    let first = pair.collider1 == c;
                    let other = if first { pair.collider2 } else { pair.collider1 };
                    let Some(oc) = physics.colliders.get(other) else { continue };
                    if oc.user_data == crate::algae::SHELL { continue }
                    let Some(ob) = oc.parent() else { continue };
                    let obody = &physics.bodies[ob];
                    // (an ALGAE's core: the roller's grip on an ALGAE)
                    let g = if oc.user_data == crate::algae::CORE { r.grip_algae.unwrap_or(r.grip) } else { r.grip };
                    let mu = CoefficientCombineRule::combine(g, oc.friction(), CoefficientCombineRule::Max, oc.friction_combine_rule());
                    for man in pair.manifolds() {
                        for pt in &man.points {
                            if pt.data.impulse <= 0.0 { continue }
                            let p = if first { col.position() * pt.local_p1 } else { oc.position() * pt.local_p2 };
                            let u = r.dir(col, p);
                            if u.length_squared() < 0.5 { continue }
                            let v = (obody.velocity_at_point(p) - rbody.velocity_at_point(p)).dot(u);
                            let cap = mu * pt.data.impulse / dt;
                            // (a rigid touch sticks hard: saturated at 5 mm/s of slip)
                            m.grips.push(Grip { collider: c, cap, v, stiff: cap / 0.005 });
                        }
                    }
                }
                for g in soft.grips(physics, rollers, c) { m.grips.push(g); }
            }
        }
    }

    /// Each link's pose for the chassis at `chassis` (world)
    pub fn link_poses(&self, chassis: Pose) -> Vec<Pose> {
        let mut out: Vec<Pose> = Vec::with_capacity(self.joints.len());
        for j in &self.joints {
            let parent = match j.parent { Parent::Chassis => chassis, Parent::Link(k) => out[k] };
            out.push(parent * j.origin * j.motion(j.q));
        }
        out
    }

    /// Before the world's step: the code runs, the joints move, the links go where they'll be at
    /// the step's end, the rollers spin, the drive pushes
    pub fn pre_step(&mut self, physics: &mut PhysicsWorld, rollers: &Rollers, dt: f32) {
        // the code
        {
            let mut io = Io { cmd: self.cmd, dt, joints: &mut self.joints, speeds: &mut self.speeds, seen: &self.seen, enabled: self.enabled, near_station: self.near_station, reef_gap: self.reef_gap, facing: self.facing, volts: &mut self.volts, motors: &mut self.motors };
            self.brain.update(&mut io);
        }
        // the motors: each at the volts its group's set to (or that give the speed asked of it
        // unloaded), turning against what its rollers touched last step (off when disabled)
        for m in &mut self.motors {
            let v = if !self.enabled { 0.0 } else if let Some(&(_, v)) = self.volts.iter().find(|(g, _)| *g == m.group) { v } else {
                let s = self.speeds.iter().find(|(g, _)| *g == m.group).map(|(_, s)| *s).unwrap_or(0.0);
                let (_, ratio, r) = m.members[0];
                let free = m.free_at(crate::rollers::BATTERY) / ratio * r;
                if free.abs() > 1e-6 { crate::rollers::BATTERY * s / free } else { 0.0 }
            };
            m.step(v, dt);
        }
        for j in &mut self.joints { j.step(dt); }
        // the drive: the swerve pushes on the chassis
        let b = &mut physics.bodies[self.body];
        let q = *b.rotation();
        let yaw = {
            let f = q * Vector::X;
            (-f.z).atan2(f.x)
        };
        let mut c = self.cmd;
        if !self.enabled { c.vx = 0.0; c.vz = 0.0; c.omega = 0.0; }
        let sp = c.vx.hypot(c.vz);
        if sp > self.max_speed { c.vx *= self.max_speed / sp; c.vz *= self.max_speed / sp; }
        let w = c.omega.clamp(-self.max_omega, self.max_omega);
        // (the swerve's frame: its x forward and z right, as the browser game's; the world's yaw is
        // about +y, counterclockwise from above, which turns +x toward -z)
        let down = vec![b.translation().y < 0.08; self.wheels.len()];
        self.swerve.step(b, yaw as f64, c.vx as f64, c.vz as f64, w as f64, down, dt as f64);
        // where the chassis will be after the step (its velocity as the drive leaves it)
        let m = b.mass().max(1e-3);
        let v = b.linvel() + b.user_force() / m * dt;
        let iy = b.mass_properties().local_mprops.principal_inertia().y.max(1e-4);
        let av = b.angvel() + b.user_torque() / iy * dt;
        let next = Pose::from_parts(b.translation() + v * dt, Rotation::from_scaled_axis(av * dt) * q);
        let poses = self.link_poses(next);
        for (l, p) in self.links.iter().zip(poses) {
            physics.bodies[l.body].set_next_kinematic_position(p);
        }
        // the rollers' surfaces as the code has them running (m/s)
        for r in &self.rollers {
            let motor = self.motors.iter().find_map(|m| m.members.iter().find(|x| x.0 == r.collider).map(|x| m.w / x.1 * x.2));
            let sp = motor.unwrap_or_else(|| self.speeds.iter().find(|(g, _)| *g == r.group).map(|(_, s)| *s).unwrap_or(0.0));
            rollers.speed(r.collider, sp);
        }
    }
}
