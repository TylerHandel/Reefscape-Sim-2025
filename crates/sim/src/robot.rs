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
//!
//! A piece a gripper has hold of isn't kept there by those contacts. Real compliant wheels squeeze a
//! piece hard enough that it doesn't move in them as the arm swings; a few rigid contact points,
//! solved a handful of times a step against a link that goes where it's put, don't hold it at an
//! arm's real speeds. So once a piece is in among a gripper's wheels (it has to be driven there, by
//! the contacts, as ever) the wheels' hold on it is their sum (`Hold`): each step it's pushed toward
//! where the wheels would have it at the step's end, sideways no harder than their squeeze, and
//! along the way they roll it, at their surface speed, no harder than their grip. The piece is let
//! go where the wheels' reach ends, or when it's pulled out of them. An indexer's wheels hold the
//! same way, and give the piece up to the gripper's, or a cup, that takes it. (Not a joint of the physics
//! engine's: its solver holds a kinematic link still while it works a step out, so a piece jointed
//! to a fast arm trails it by most of a step's travel, and a motor along the joint lets it creep.)
//!
//! A kinematic link goes where it's put whatever's in the way, and a light piece between a heavy
//! chassis and a wall is more than the solver can hold out in a step: a piece pinned against the
//! field (or, by a mechanism, against its own chassis, or between two robots) would be driven
//! through. So before each step a robot finds the pieces it's pressing against something that
//! doesn't give (Robot::pins), and stops as it would against the wall itself: its chassis no
//! faster into them than the room left (Robot::pin), and a mechanism's joints stalled where they'd
//! drive a part further in, as its motors would.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::{DriveCfg, Drivetrain, SwerveDrive};

use crate::field::{group, Alliance, IN};
use crate::materials::{Material, WithMaterial};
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

/// A piece pinned against something that doesn't give, where a part of a robot presses it (Robot::pins)
#[derive(Debug, Clone, Copy)]
struct Pin { link: Option<usize>, point: Vector, n: Vector, room: f32, anvil_chassis: bool, floor: bool, other: Option<(RigidBodyHandle, Vector)> }

/// how nearly a part must press a piece straight at what it's against for it to be pinned there (the
/// cosine of the angle between them): past about 25 degrees, a CORAL rolls or slides out along it
/// (the carpet's grip on PVC, about 0.5, is tan 27 degrees); an ALGAE's rubber grips harder (1.0:
/// 45 degrees)
const PIN_COS: [f32; 2] = [0.9, 0.7];

/// how far a mechanism may press a part into a pinned piece before its joints stall (m: as the stall
/// after the step, Robot::stall, has it)
const PIN_TOL: f32 = 0.012;
/// how far the chassis may drive its frame or bumpers into one before it stops (m): a real robot's
/// bumpers are foam that squashes an inch or so
const DRIVE_TOL: f32 = 0.03;
/// and a part of a mechanism: further (m). The intakes press a CORAL against the REEF's base or a
/// wall a good way to take it in, their rollers' treads and plates giving where these don't (5940's
/// takes one it's pushed to the REEF only past 6 cm)
const LINK_DRIVE_TOL: f32 = 0.08;

/// how far, for a piece pinned on the carpet alone, under the part (an intake biting into a CORAL
/// it's taking off the carpet presses it a good deal further than PIN_TOL)
const FLOOR_TOL: f32 = 0.03;

/// What a pinned piece is against: the field, the robot's own chassis, or another robot's
#[derive(Debug, Clone, Copy, PartialEq)]
enum Behind { Field, Chassis, Robot(RigidBodyHandle) }
#[derive(Debug, Clone, Copy)]
struct Anvil { n: Vector, gap: f32, what: Behind, at: Vector }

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

/// What a gripper's wheels do to a piece they have hold of, as one push on it each step
/// (Robot::hold_step, Robot::holds). The piece is taken hold of only where the wheels would have
/// it: touching them, in line with them, and not while they're putting one out. From then the
/// gripper's own parts don't collide with it (the hold is their sum); everything else still does.
#[derive(Debug, Clone)]
pub struct Hold {
    pub kind: Kind,
    /// the link the gripper's on
    pub on: Parent,
    /// where a held piece's middle is, seated (its link's frame), and the way the wheels roll it
    /// out of the gripper's mouth (unit; a CORAL lies along it)
    pub seat: Vector,
    pub out: Vector,
    /// a stop it can't be driven in past (m in from the seat), if the gripper has one
    pub stop: Option<f32>,
    /// how far the wheels squeeze it in at its seat (m; 0: not at all): a ball's skin pushes it back
    /// out with nearly all their grip there (HOLD_SPRING of it: they stall pulling it in onto
    /// the stop), and less as it comes out, none once it's this far out; so let go of, or thrown,
    /// it springs out
    pub squeeze: f32,
    /// the wheels that have it, each while the piece's middle is where they reach it. Its speed
    /// out is the mean, by their shares, of the surface speeds of those on it now, times `gain` (a
    /// piece rolling on something that doesn't turn goes at half its wheel's speed). With none on
    /// it, it's let go
    pub drive: Vec<Driver>,
    pub gain: f32,
    /// taken hold of when it touches a roller of each group of any one of these sets (none: without
    /// touching)...
    pub touch: Vec<Vec<&'static str>>,
    /// ...with its middle within this of the seat's line (m), and (a CORAL) lying within this of
    /// along it (rad): what's between the wheels far enough for them to draw it in...
    pub accept: [f32; 2],
    /// ...or (a CORAL) lying any way at all, if its wheels turn one lying across them end first, as
    /// fast as this (rad/s; 0: they don't): while they're running in, it's turned into line where
    /// it is, and only then rolled in
    pub turn: f32,
    /// ...and held until it's pulled this far off the line (m): out of them
    pub lose: f32,
    /// it passes its piece on (an indexer's wheels): another of the robot's holds that would take
    /// the piece takes it from this one, as a cup does
    pub gives: bool,
    /// sideways: the most the wheels hold before it's pulled out of them (N)
    pub hold: f32,
    /// along: what the wheels can drive it with, their friction on it times their squeeze (N on the
    /// piece; at the wheels' surface, `gain` times it)
    pub grip: f32,
}

/// A roller group that has hold of a piece (`Hold::drive`): the way its forward turning moves the
/// piece (+1 out of the mouth, -1 in), its share of the grip, how far along the hold, from the
/// seat (m, + out), the piece's middle can be with these wheels still on it, and how fast these
/// wheels' surface runs against the group's first roller's (where its speed is read: other than 1
/// for wheels geared differently off the same motor). `take`: how much further out than `to` they
/// reach a piece while they're rolling it in (m): wheels that bear on a piece lying on the carpet
/// ahead of where they could hold one up
#[derive(Debug, Clone, Copy)]
pub struct Driver { pub group: &'static str, pub way: f32, pub share: f32, pub from: f32, pub to: f32, pub ratio: f32, pub take: f32 }

impl Driver {
    pub fn new(group: &'static str, way: f32, from: f32, to: f32) -> Self { Driver { group, way, share: 1.0, from, to, ratio: 1.0, take: 0.0 } }
    pub fn share(mut self, share: f32) -> Self { self.share = share; self }
    pub fn ratio(mut self, ratio: f32) -> Self { self.ratio = ratio; self }
    pub fn take(mut self, take: f32) -> Self { self.take = take; self }
}

impl Hold {
    /// a CORAL between wheels on `on`, seated at `seat`, rolled out along `out`
    pub fn coral(on: Parent, seat: Vector, out: Vector, drive: Vec<Driver>) -> Self {
        Hold { kind: Kind::Coral, on, seat, out: out.normalize(), stop: None, squeeze: 0.0, drive, gain: 1.0, touch: Vec::new(), accept: [0.08, 0.6], turn: 0.0, lose: 0.12, gives: false, hold: 300.0, grip: 150.0 }
    }
    /// an ALGAE against rollers on `on`, seated at `seat` (where they stop it), rolled out along `out`
    pub fn algae(on: Parent, seat: Vector, out: Vector, drive: Vec<Driver>) -> Self {
        Hold { kind: Kind::Algae, on, seat, out: out.normalize(), stop: Some(0.0), squeeze: 0.0, drive, gain: 1.0, touch: Vec::new(), accept: [0.07, 0.0], turn: 0.0, lose: 0.15, gives: false, hold: 250.0, grip: 450.0 }
    }
    /// A piece's place against the hold's line, from where its middle is in the link's frame: how
    /// far along it from the seat, and how it's off the line
    fn place(&self, at: Vector) -> (f32, Vector) {
        let l = at - self.seat;
        let s = l.dot(self.out);
        (s, l - self.out * s)
    }
    /// what a piece `s` along it is pushed out with by its own squeeze (N)
    fn spring(&self, s: f32) -> f32 { if self.squeeze > 0.0 { HOLD_SPRING * self.grip * (1.0 - s / self.squeeze).clamp(0.0, 1.0) } else { 0.0 } }
}

/// A piece a gripper has hold of: which `Hold`, the piece, and the joints that do nothing but keep
/// the gripper's link and its sprung rollers from colliding with it
#[derive(Debug, Clone)]
pub struct Gripped {
    pub hold: usize, pub piece: RigidBodyHandle, filters: Vec<ImpulseJointHandle>, ccd: bool,
    /// whether the wheels slipped on it last step: it was on its stop, or wanted more than their grip
    slip: bool,
    dbg: (Vector, Vector, Pose),
}

/// how quickly a hold brings a piece into line (s: what's left of its being off it falls to a third
/// in this long): the wheels drawing it in, not a jump
const HOLD_TAU: f32 = 0.04;
/// HOLDDBG=<n>, read once: what the holds print as they go (1: each piece taken and let go; 2: each
/// step's push too; 3: how far each missed where it was sent; 4: what each hold sees near it)
fn hold_dbg() -> u8 {
    static LEVEL: std::sync::OnceLock<u8> = std::sync::OnceLock::new();
    *LEVEL.get_or_init(|| std::env::var("HOLDDBG").ok().map(|v| v.parse().unwrap_or(1)).unwrap_or(0))
}

/// how hard a gripper's stop pushes back on a piece pressed in past it (N), and how fast one taken
/// hold of in past it comes out to it (m/s)
const HOLD_STOP: f32 = 3000.0;
const HOLD_OUT: f32 = 0.5;
/// how much of the wheels' grip a squeezed piece pushes back out with at its seat
const HOLD_SPRING: f32 = 0.9;
/// how near a cup's lip must be to a piece to seal on it (m)
const CUP_SEAL: f32 = 0.002;
/// how far a piece on a cup can be forced off its place on it, its lip giving, before the mechanism
/// driving it there stalls (m); and how far before the cup has lost it
const CUP_GIVE: f32 = 0.006;
const CUP_LOSE: f32 = 0.03;

/// A piece on a suction cup (Robot::suction): the vacuum's hold is a joint keeping it where it was
/// against the cup when it sealed
#[derive(Debug, Clone)]
pub struct Sealed {
    pub cup: ColliderHandle, pub piece: RigidBodyHandle, joint: ImpulseJointHandle,
    /// whether the piece was swept for what it might hit at speed before: on the cup it isn't, as in
    /// a gripper (that sweep, meeting the cup it's against, stopped the piece short of it and left
    /// the joint holding nothing: an ALGAE lifted at 5 m/s went on up through the cup)
    ccd: bool,
    /// how far it was forced off its place on the cup, as of the step before (m)
    off: f32,
}
/// further than this from a hold's seat (m), a piece isn't looked at: past any gripper's reach
const HOLD_NEAR: f32 = 1.5;
/// how fast wheels must be set to roll a piece in to count as run in (m/s)
const HOLD_RUNNING: f32 = 0.3;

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
    /// whether the nearest face of its REEF starts with its ALGAE high (`field::Face::high`: what
    /// a team's code reads off the face's tag)
    pub reef_algae_high: bool,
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
    /// its grippers' holds on the pieces they take
    pub holds: Vec<Hold>,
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
    pub reef_algae_high: bool,
    /// how deep a pinned piece was pressed into one of its links last step (m, negative), and how
    /// hard its links pressed a pinned ALGAE (N)
    pub crush: f32,
    pub squeeze: f32,
    /// pieces held to suction cups
    pub held: Vec<Sealed>,
    /// its grippers' holds, and the pieces they have hold of
    pub holds: Vec<Hold>,
    pub gripped: Vec<Gripped>,
    /// the colliders of each link (for drawing)
    pub link_colliders: Vec<Vec<ColliderHandle>>,
    pub chassis_colliders: Vec<ColliderHandle>,
    /// the compliant rollers' own bodies, and what each is on
    pub wheel_bodies: Vec<RigidBodyHandle>,
    pub wheel_on: Vec<Parent>,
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
            .mass(b.mass * 0.8).friction(0.3).material(Material::Aluminium).collision_groups(chassis_g), Some(body)));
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
                .friction(0.5).restitution(0.1).material(Material::Bumper).collision_groups(chassis_g), Some(body)));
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
        let mut wheel_on = Vec::new();
        for (on, cb, roller) in b.parts {
            let mut cb = cb.collision_groups(mech_g);
            // (a part that doesn't say what it is: aluminium, as a robot's plates and tubes are)
            if crate::materials::material_of(cb.user_data).is_none() { cb = cb.material(Material::Aluminium); }
            // (rollers: their treads, whose friction on each piece is the table's (materials.rs))
            // (a roller on a mechanism rides on its own sprung body: like the mechanism it's on (which
            // moves regardless of the field), it meets only the pieces)
            if let Some((_, r)) = &roller {
                cb = cb.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS).material(r.tread).friction(crate::materials::on_pvc(r.tread));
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
                wheel_on.push(on);
                physics.insert_collider(cb.position(Pose::IDENTITY).mass(m), Some(wb))
            } else if roller.is_some() {
                physics.insert_collider(cb.density(if on == Parent::Chassis { 0.0 } else { 1.0 }), Some(target))
            } else {
                // (a hull with a face of more than four corners, as pieces with none, for its rigid
                // contacts (Parry's manifolds take only a face's first four), and whole for the
                // ALGAE's soft ones: field::rigid_hulls)
                let mut hs = crate::field::rigid_hulls(cb.density(if on == Parent::Chassis { 0.0 } else { 1.0 })).into_iter().map(|c| physics.insert_collider(c, Some(target))).collect::<Vec<_>>();
                let last = hs.pop().expect("a part");
                for x in hs { match on { Parent::Link(k) => link_colliders[k].push(x), Parent::Chassis => chassis_colliders.push(x) } }
                last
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
            cmd: Command::default(), enabled: false, near_station: false, reef_gap: 9.0, facing: Facing::default(), reef_algae_high: false, crush: 0.0, squeeze: 0.0, held: Vec::new(), holds: b.holds, gripped: Vec::new(), link_colliders, chassis_colliders, wheel_bodies, wheel_on, wheels,
        }
    }

    /// The chassis's pose
    pub fn pose(&self, physics: &PhysicsWorld) -> Pose { *physics.bodies[self.body].position() }

    /// How far a piece on a cup is forced off its place on it (m): carried, not at all; pressed
    /// against the robot or the field by the cup's link, as far as that's driven it
    fn sealed_off(&self, physics: &PhysicsWorld, h: &Sealed) -> f32 {
        let (Some(link), Some(joint), Some(b)) = (physics.colliders.get(h.cup).and_then(|c| c.parent()), physics.impulse_joints.get(h.joint), physics.bodies.get(h.piece)) else { return 0.0 };
        (b.translation() - (*physics.bodies[link].position() * joint.data.local_frame1).translation).length()
    }

    /// Its suction cups, after the step: one switched on (run over 0.5) whose lip is on a piece
    /// holds it where it is against it (a joint keeping the piece where it is to the cup's link);
    /// one switched off lets go, and one whose piece is forced further off it than its lip can
    /// follow (CUP_LOSE) has lost it
    pub fn suction(&mut self, physics: &mut PhysicsWorld, rollers: &crate::rollers::Rollers, pieces: &[crate::pieces::Piece]) {
        let mut k = 0;
        while k < self.held.len() {
            let h = &self.held[k];
            let on = rollers.get(h.cup).is_some() && self.rollers.iter().find(|rp| rp.collider == h.cup).is_some_and(|rp| self.speeds.iter().any(|(g, s)| *g == rp.group && *s > 0.5));
            if on && self.sealed_off(physics, h) <= CUP_LOSE { k += 1; continue }
            let h = self.held.remove(k);
            physics.impulse_joints.remove(h.joint, true);
            if let Some(b) = physics.bodies.get_mut(h.piece) { b.enable_ccd(h.ccd); }
        }
        for rp in &self.rollers {
            let Some(r) = rollers.get(rp.collider) else { continue };
            if !r.suction || self.held.iter().any(|h| h.cup == rp.collider) { continue }
            if !self.speeds.iter().find(|(g, _)| *g == rp.group).is_some_and(|(_, s)| *s > 0.5) { continue }
            let Some(link) = physics.colliders[rp.collider].parent() else { continue };
            // (on it: its lip within CUP_SEAL of the piece, not the 2 cm ahead of a contact at which
            // the engine already has the pair: sealed from there, with the wand still coming down,
            // every CORAL taken was driven 12 mm into the tray under it, and one in thirty was shot
            // out from under the cup hard enough to throw the robot across the field)
            let touching = physics.narrow_phase.contact_pairs_with(rp.collider).find_map(|pair| {
                if !pair.has_any_active_contact() || !pair.manifolds().iter().any(|m| m.points.iter().any(|p| p.dist <= CUP_SEAL)) { return None }
                let other = if pair.collider1 == rp.collider { pair.collider2 } else { pair.collider1 };
                let ob = physics.colliders.get(other)?.parent()?;
                pieces.iter().any(|p| p.body == ob).then_some(ob)
            });
            let Some(pb) = touching else { continue };
            let rel = physics.bodies[link].position().inverse() * *physics.bodies[pb].position();
            let joint = physics.impulse_joints.insert(link, pb, FixedJointBuilder::new().local_frame1(rel).local_frame2(Pose::IDENTITY), true);
            let ccd = physics.bodies[pb].is_ccd_enabled();
            physics.bodies[pb].enable_ccd(false);
            self.held.push(Sealed { cup: rp.collider, piece: pb, joint, ccd, off: 0.0 });
        }
    }

    /// A roller group's surface speed now (m/s): its motor's, through its first roller's gearing, or
    /// what its code set
    fn surface(&self, group: &str) -> f32 {
        if let Some(m) = self.motors.iter().find(|m| m.group == group) { let (_, ratio, r) = m.members[0]; return m.w / ratio * r; }
        self.speeds.iter().find(|(g, _)| *g == group).map(|(_, s)| *s).unwrap_or(0.0)
    }

    /// A roller group's surface speed as its code has set it (m/s): what its motor would turn it at
    /// unloaded at the volts it's given, or its set speed. Whether wheels are being run in or out,
    /// whatever a piece jammed against them has slowed them to
    fn driven(&self, group: &str) -> f32 {
        if let Some(m) = self.motors.iter().find(|m| m.group == group) { let (_, ratio, r) = m.members[0]; return m.free_at(m.volts) / ratio * r; }
        self.speeds.iter().find(|(g, _)| *g == group).map(|(_, s)| *s).unwrap_or(0.0)
    }

    /// The wheels of a hold that are on a piece whose middle is `s` along it from its seat: within
    /// their reach, which for those run in now is a little further out (`Driver::take`)
    fn on(&self, h: &Hold, s: f32) -> Vec<Driver> {
        h.drive.iter().filter(|d| s >= d.from && s <= d.to + if d.take > 0.0 && d.way * d.ratio * self.driven(d.group) < -HOLD_RUNNING { d.take } else { 0.0 }).copied().collect()
    }

    /// How fast a hold's wheels are set to roll a piece `s` along it out of the gripper (m/s;
    /// negative: in), as `hold_out` is how fast they are rolling it
    fn hold_driven(&self, h: &Hold, s: f32) -> f32 {
        let (mut v, mut n) = (0.0f32, 0.0f32);
        for d in self.on(h, s) { v += d.share * d.way * d.ratio * self.driven(d.group); n += d.share; }
        if n > 0.0 { h.gain * v / n } else { 0.0 }
    }

    /// How fast a hold's wheels are rolling a piece `s` along it out of the gripper now (m/s;
    /// negative: in): those on it there, by their shares
    fn hold_out(&self, h: &Hold, s: f32) -> f32 {
        let (mut v, mut n) = (0.0f32, 0.0f32);
        for d in self.on(h, s) { v += d.share * d.way * d.ratio * self.surface(d.group); n += d.share; }
        if n > 0.0 { h.gain * v / n } else { 0.0 }
    }

    /// The bodies a held ALGAE's soft contacts leave out (algae.rs finds what it overlaps by itself):
    /// the gripper's link and its sprung rollers, for each ALGAE held; and, for one on a cup, the
    /// cup's link: the vacuum's hold is its joint, and its skin on the cup presses nothing (a patch
    /// there, with its own joints between the same two bodies, left the cup's joint holding nothing:
    /// the ball went on up through the cup when the elevator stopped)
    pub fn soft_skips(&self) -> Vec<(RigidBodyHandle, RigidBodyHandle)> {
        let mut out = Vec::new();
        for h in &self.held {
            if let Some(k) = self.link_colliders.iter().position(|cs| cs.contains(&h.cup)) { out.push((h.piece, self.links[k].body)); }
            else if self.chassis_colliders.contains(&h.cup) { out.push((h.piece, self.body)); }
        }
        for g in &self.gripped {
            let h = &self.holds[g.hold];
            if h.kind != Kind::Algae { continue }
            out.push((g.piece, match h.on { Parent::Chassis => self.body, Parent::Link(k) => self.links[k].body }));
            for (wb, on) in self.wheel_bodies.iter().zip(&self.wheel_on) { if *on == h.on { out.push((g.piece, *wb)); } }
        }
        out
    }

    /// Before the step: each hold pushes its piece toward where the wheels would have it at the
    /// step's end (`next`, `poses`: where the chassis and the links will be then): carried with the
    /// gripper, rolled along the wheels at their surface speed now, and drawn in toward their line.
    /// Along the wheels it's pushed no harder than their grip (they slip); across them no harder
    /// than their squeeze holds. What else it touches then has its say in the step.
    fn hold_step(&mut self, physics: &mut PhysicsWorld, next: Pose, poses: &[Pose], dt: f32) {
        // (gravity's pull over the step, as the solver takes it: in its sub-steps, each falling a
        // little further than the last, (n + 1) / 2n of a whole step's fall at the end's speed)
        let n = physics.integration_parameters.num_solver_iterations as f32;
        let gravity = physics.gravity * (n + 1.0) / (2.0 * n);
        for gi in 0..self.gripped.len() {
            let g = &self.gripped[gi];
            let h = &self.holds[g.hold];
            let (lb, x1) = match h.on { Parent::Chassis => (self.body, next), Parent::Link(k) => (self.links[k].body, poses[k]) };
            let x0 = *physics.bodies[lb].position();
            let Some(p) = physics.bodies.get(g.piece).map(|b| b.translation()) else { continue };
            let (s, across) = h.place(x0.inverse() * p);
            let v_out = self.hold_out(h, s);
            let b = &mut physics.bodies[g.piece];
            b.wake_up(true);
            let keep = 1.0 - (dt / HOLD_TAU).min(1.0);
            // (a CORAL's axis, the way round nearer the hold's line, in the link's frame, and how far
            // off the line it lies)
            let axis = (h.kind == Kind::Coral).then(|| {
                let a = x0.rotation.inverse() * (*b.rotation() * Vector::X);
                if a.dot(h.out) < 0.0 { -a } else { a }
            });
            let off = axis.map(|a| a.dot(h.out).clamp(-1.0, 1.0).acos()).unwrap_or(0.0);
            // (rolled along; one lying across the wheels not until they've turned it into line)
            let s1 = if off > h.accept[1] { s } else { s + v_out * dt };
            let target = x1 * (h.seat + h.out * s1 + across * keep);
            let m = b.mass();
            // (the change of velocity that puts it there by the step's end, gravity's pull over the
            // step allowed for)
            let dv = (target - p) / dt - b.linvel() - gravity * dt;
            let out = x1.rotation * h.out;
            let along = dv.dot(out);
            let side = dv - out * along;
            // (what the wheels must give it for that, its own squeeze pushing it out too: no more
            // than their grip, past which they slip on it)
            let spring = h.spring(s) * dt;
            let want = m * along - spring;
            let cap = h.grip * dt;
            let slip = want.abs() > cap;
            let mut ja = want.clamp(-cap, cap) + spring;
            // (a stop holds it from being driven, or pressed, in past it, with what that takes; one
            // found in past it is put out to it at no more than HOLD_OUT)
            if let Some(stop) = h.stop {
                let floor = (-stop).min(s + HOLD_OUT * dt);
                let end = s1 + (ja / m - along) * dt;
                if end < floor { ja += (m * (floor - end) / dt).min(HOLD_STOP * dt); }
            }
            let js = (side * m).clamp_length_max(h.hold * dt);
            if hold_dbg() == 2 { eprintln!("  hold {}: s {:.4} v_out {:.2} across {:.4} | dv along {:.3} side {:.3} (caps {:.2} {:.2}) given {:.3} slip {} vel {:.2}", g.hold, s, v_out, across.length(), along, side.length(), cap / m, h.hold * dt / m, ja / m, slip, b.linvel().length()); }
            b.apply_impulse(out * ja + js, true);
            let dbg = (target, b.linvel(), x1);
            if let Some(al) = axis {
                // (a CORAL brought to lie along the wheels' line, free to turn about its own axis:
                // turned by what takes its axis there by the step's end, drawn in as its middle is,
                // and no faster than wheels that turn one turn it)
                let a = x0.rotation * al;
                let to = if h.turn > 0.0 { (off * keep).max(off - h.turn * dt) } else { off * keep };
                let side = (al - h.out * al.dot(h.out)).normalize_or_zero();
                let want = x1.rotation * (h.out * to.cos() + side * to.sin());
                let turn = a.cross(want);
                let (sin, cos) = (turn.length(), a.dot(want));
                let w_want = if sin > 1e-6 { turn / sin * sin.atan2(cos) / dt } else { Vector::ZERO };
                let w = b.angvel();
                let w_perp = w - a * w.dot(a);
                // (its inertia about an axis across it)
                let i = b.mass_properties().local_mprops.principal_inertia().y.max(1e-5);
                let jt = ((w_want - w_perp) * i).clamp_length_max(h.hold * 0.1 * dt);
                b.apply_torque_impulse(jt, true);
            }
            self.gripped[gi].dbg = dbg;
            self.gripped[gi].slip = slip;
        }
    }

    /// Its grippers' holds, after the step. A piece a hold has is let go once it's past the wheels'
    /// reach (driven out, either end) or pulled out of them sideways. A piece is taken hold of when
    /// it's among a gripper's wheels: touching a roller of each of the hold's groups, its middle
    /// near the seat's line, a CORAL lying along it, and the wheels not putting one out. It's taken
    /// where it is (nothing jumps): from there it's drawn into line and the wheels roll it to its
    /// seat (hold_step). What a held piece takes from the wheels' motors goes to them as a touch
    /// (`taken`: the pieces other robots, or this one's cups, have)
    pub fn holds(&mut self, physics: &mut PhysicsWorld, pieces: &[crate::pieces::Piece], soft: &crate::algae::Soft, taken: &[RigidBodyHandle]) {
        if self.holds.is_empty() { return }
        let frame = |physics: &PhysicsWorld, on: Parent| *physics.bodies[match on { Parent::Chassis => self.body, Parent::Link(k) => self.links[k].body }].position();
        if hold_dbg() == 3 {
            for g in &self.gripped {
                let h = &self.holds[g.hold];
                let lb = match h.on { Parent::Chassis => self.body, Parent::Link(k) => self.links[k].body };
                let (Some(b), Some(l)) = (physics.bodies.get(g.piece), physics.bodies.get(lb)) else { continue };
                let miss = b.translation() - g.dbg.0;
                let lm = l.translation() - g.dbg.2.translation;
                eprintln!("  after: piece missed its target by ({:.4},{:.4},{:.4}); velocity set {:?} now {:?}; link missed by ({:.4},{:.4},{:.4}) turn {:.4}", miss.x, miss.y, miss.z, g.dbg.1, b.linvel(), lm.x, lm.y, lm.z, l.rotation().angle_between(g.dbg.2.rotation));
            }
        }
        // let go
        let mut k = 0;
        while k < self.gripped.len() {
            let g = &self.gripped[k];
            let h = &self.holds[g.hold];
            // (kept while some of its wheels are on it and it's not pulled out of them; and until a
            // cup, or another robot, has it)
            let keep = !taken.contains(&g.piece) && physics.bodies.get(g.piece).is_some_and(|b| {
                let (s, off) = h.place(frame(physics, h.on).inverse() * b.translation());
                !self.on(h, s).is_empty() && off.length() <= h.lose
            });
            if keep { k += 1; continue }
            if hold_dbg() > 0 {
                if let Some(b) = physics.bodies.get(g.piece) { let (s, off) = h.place(frame(physics, h.on).inverse() * b.translation()); eprintln!("hold {}: let go at {:.3} along, {:.3} off its line", g.hold, s, off.length()); }
            }
            let g = self.gripped.remove(k);
            for f in g.filters { physics.impulse_joints.remove(f, true); }
            if let Some(b) = physics.bodies.get_mut(g.piece) { b.enable_ccd(g.ccd); }
        }
        // take hold
        for hi in 0..self.holds.len() {
            if self.gripped.iter().any(|g| g.hold == hi) { continue }
            let h = &self.holds[hi];
            let lb = match h.on { Parent::Chassis => self.body, Parent::Link(k) => self.links[k].body };
            let lf = *physics.bodies[lb].position();
            let touching = |piece: RigidBodyHandle, c: ColliderHandle| {
                soft.patches(piece).iter().any(|q| q.other == c && q.depth > 0.0) || physics.narrow_phase.contact_pairs_with(c).any(|pair| {
                    let o = if pair.collider1 == c { pair.collider2 } else { pair.collider1 };
                    pair.has_any_active_contact() && physics.colliders.get(o).and_then(|x| x.parent()) == Some(piece)
                })
            };
            // (not one another of its holds has, unless that one passes its piece on and this one
            // doesn't)
            let found = pieces.iter().filter(|p| p.kind == h.kind && !taken.contains(&p.body) && !self.gripped.iter().any(|g| g.piece == p.body && (h.gives || !self.holds[g.hold].gives))).find(|p| {
                let b = &physics.bodies[p.body];
                // (nowhere near it: most of the field's pieces, most of the time)
                if (b.translation() - lf * h.seat).length_squared() > HOLD_NEAR * HOLD_NEAR { return false }
                let (s, off) = h.place(lf.inverse() * b.translation());
                let lying = (lf.rotation.inverse() * (*b.rotation() * Vector::X)).dot(h.out);
                if hold_dbg() == 4 && (lf.inverse() * b.translation() - h.seat).length() < 0.4 {
                    eprintln!("  hold {hi} sees one: s {:.3} off {:.3} ({:.3},{:.3},{:.3}) lying {:.2} out {:.2} touching {:?}", s, off.length(), off.x, off.y, off.z, lying, self.hold_out(h, s), h.touch.iter().map(|set| set.iter().map(|grp| self.rollers.iter().filter(|r| r.group == *grp).any(|r| touching(p.body, r.collider))).collect::<Vec<_>>()).collect::<Vec<_>>());
                }
                // (where some of its wheels reach it, and those not putting one out)
                if self.on(h, s).is_empty() || self.hold_driven(h, s) > 0.05 || off.length() > h.accept[0] { return false }
                // (a CORAL lined up; or lying any way, where the wheels turn one and are run in)
                let lined = lying.abs() >= h.accept[1].cos();
                if h.kind == Kind::Coral && !lined && !(h.turn > 0.0 && self.hold_driven(h, s) < -HOLD_RUNNING) { return false }
                h.touch.is_empty() || h.touch.iter().any(|set| set.iter().all(|grp| self.rollers.iter().filter(|r| r.group == *grp).any(|r| touching(p.body, r.collider))))
            }).map(|p| p.body);
            let Some(piece) = found else { continue };
            // (the gripper's link, and its sprung rollers, which ride on bodies of their own: a joint
            // to each that does nothing but keep it from colliding with the piece)
            let along = (lf.rotation.inverse() * (*physics.bodies[piece].rotation() * Vector::X)).dot(h.out);
            let mut filters = vec![physics.impulse_joints.insert(lb, piece, GenericJointBuilder::new(JointAxesMask::empty()).contacts_enabled(false), true)];
            for (wb, on) in self.wheel_bodies.iter().zip(&self.wheel_on) {
                if *on == h.on { filters.push(physics.impulse_joints.insert(*wb, piece, GenericJointBuilder::new(JointAxesMask::empty()).contacts_enabled(false), true)); }
            }
            if hold_dbg() > 0 { let (s, off) = h.place(lf.inverse() * physics.bodies[piece].translation()); eprintln!("hold {hi}: taken at {:.3} along, {:.3} off its line, lying {:.2} along it", s, off.length(), along); }
            // (held, it isn't swept for what it might hit at speed: that sweep doesn't know the gripper's
            // parts round it are let through, and stops it short of them a step at a time; let go, it
            // is again)
            let mut ccd = physics.bodies[piece].is_ccd_enabled();
            // (passed on from another of its holds: that one lets go)
            if let Some(k) = self.gripped.iter().position(|g| g.piece == piece) {
                let g = self.gripped.remove(k);
                for f in g.filters { physics.impulse_joints.remove(f, true); }
                ccd = g.ccd;
            }
            physics.bodies[piece].enable_ccd(false);
            self.gripped.push(Gripped { hold: hi, piece, filters, ccd, slip: false, dbg: (Vector::ZERO, Vector::ZERO, Pose::IDENTITY) });
        }
        // what each held piece takes from the motors of the wheels that drive it: a touch that grips
        // as the hold does and moves as the piece does along the wheels. Rolling it, the motor turns
        // the piece's own mass with its rotor (what changing its speed over a step takes, through
        // the hold's gain twice: its speed, and the force back), and a squeezed one pushes it round
        // as it comes out; slipping on it (the piece on its stop, or held back by more than their
        // grip), it's their grip the motor turns against
        let dt = physics.integration_parameters.dt;
        for g in &self.gripped {
            let h = &self.holds[g.hold];
            let lb = match h.on { Parent::Chassis => self.body, Parent::Link(k) => self.links[k].body };
            let (Some(pb), Some(link)) = (physics.bodies.get(g.piece), physics.bodies.get(lb)) else { continue };
            let p = pb.translation();
            let out = link.rotation() * h.out;
            let v = (pb.velocity_at_point(p) - link.velocity_at_point(p)).dot(out);
            let s = (link.position().inverse() * p - h.seat).dot(h.out);
            let on = self.on(h, s);
            let n: f32 = on.iter().map(|d| d.share).sum::<f32>().max(1e-3);
            for d in on {
                let Some(m) = self.motors.iter_mut().find(|m| m.group == d.group) else { continue };
                // (the piece's speed over the group's first roller's surface speed: the hold's gain
                // and these wheels' own gearing)
                let gain = (h.gain * d.ratio).max(0.05);
                let cap = h.grip * gain * d.share / n;
                let collider = m.members[0].0;
                let (stiff, push) = if g.slip { (cap / 0.005, 0.0) } else { (pb.mass() * gain * gain / dt * d.share / n, h.spring(s) * gain * d.way * d.share / n) };
                m.grips.push(Grip { collider, cap, v: d.way * v / gain, stiff, push });
            }
        }
    }

    /// A mechanism stalls rather than crush a piece: its motors can only push so hard, so where
    /// a link would drive a piece deep into it (pinned against the field or the robot), the joints
    /// stop where they were this step. A CORAL is rigid: how deep it's pressed into the link says
    /// how hard. An ALGAE is soft (algae.rs): it's how hard its patches against the link's rigid
    /// parts press it, past ALGAE_STALL; its rigid core, once a link reaches it, as a CORAL. One on
    /// a cup: how far it's forced off its place there.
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
        // (a piece on a cup forced off its place on it: the cup's link is driving it into something,
        // the robot's own tray or the field, and a joint to a link gives it all the force there is.
        // Driving it further than last step stalls; backing off, or holding, is free)
        for k in 0..self.held.len() {
            let off = self.sealed_off(physics, &self.held[k]);
            if off > CUP_GIVE && off > self.held[k].off + 0.0005 {
                if std::env::var("STALLDBG").is_ok() { eprintln!("stall: the piece on a cup forced {:.4} m off its place, its skin pressed {:.0} N in all", off, soft.patches(self.held[k].piece).iter().map(|q| q.force).sum::<f32>()); }
                crush = true;
            }
            self.held[k].off = off;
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
                    // (the tread's friction on the piece: the two materials')
                    let mu = crate::materials::friction(col, oc);
                    for man in pair.manifolds() {
                        for pt in &man.points {
                            if pt.data.impulse <= 0.0 { continue }
                            let p = if first { col.position() * pt.local_p1 } else { oc.position() * pt.local_p2 };
                            let u = r.dir(col, p);
                            if u.length_squared() < 0.5 { continue }
                            let v = (obody.velocity_at_point(p) - rbody.velocity_at_point(p)).dot(u);
                            let cap = mu * pt.data.impulse / dt;
                            // (a rigid touch sticks hard: saturated at 5 mm/s of slip)
                            m.grips.push(Grip { collider: c, cap, v, stiff: cap / 0.005, push: 0.0 });
                        }
                    }
                }
                for g in soft.grips(physics, rollers, c) { m.grips.push(g); }
            }
        }
    }

    /// The pieces it's pressing against something that doesn't give: a piece (a CORAL's outside, an
    /// ALGAE's rigid core) its rigid parts touch (or will this step) that's against the field the
    /// way they press it, or for a part on a mechanism, against its own chassis. Each where it's
    /// touched, the way it's pressed (from the part into the piece), and how much further the part
    /// can go before the piece is crushed (m: the gap to it and from it to what's behind it).
    fn pins(&self, physics: &PhysicsWorld, rollers: &Rollers, pieces: &[crate::pieces::Piece], soft: &crate::algae::Soft, dt: f32) -> Vec<Pin> {
        let mut out = Vec::new();
        let b = &physics.bodies[self.body];
        let margin = 0.02 + b.linvel().length() * dt * 2.0;
        // (its parts: rigid ones, and its rollers, each sprung one with how much further its tread can
        // give, and which way)
        let give = |c: ColliderHandle| -> (f32, Vector) {
            let Some(wb) = physics.colliders.get(c).and_then(|o| o.parent()).filter(|b| self.wheel_bodies.contains(b)) else { return (0.0, Vector::ZERO) };
            let Some(r) = rollers.get(c) else { return (0.0, Vector::ZERO) };
            for (h1, h2, _, j) in physics.impulse_joints.attached_joints(wb) {
                if h2 != wb || j.data.locked_axes != JointAxesMask::LOCKED_PRISMATIC_AXES { continue }
                let f1 = physics.bodies[h1].position() * j.data.local_frame1;
                let f2 = physics.bodies[h2].position() * j.data.local_frame2;
                let d = (f1.inverse() * f2.translation).x;
                return ((r.travel - d).max(0.0), f1.rotation * Vector::X);
            }
            (0.0, Vector::ZERO)
        };
        let parts: Vec<(ColliderHandle, Option<usize>, (f32, Vector))> = self.chassis_colliders.iter().map(|&c| (c, None, give(c)))
            .chain(self.link_colliders.iter().enumerate().flat_map(|(k, cs)| cs.iter().map(move |&c| (c, Some(k))).collect::<Vec<_>>()).map(|(c, k)| (c, k, give(c)))).collect();
        let Some(reach) = parts.iter().filter_map(|(c, _, _)| physics.colliders.get(*c)).map(|c| c.compute_aabb()).reduce(|a, b| a.merged(&b)) else { return out };
        let reach = reach.loosened(margin);
        for p in pieces {
            let pb = &physics.bodies[p.body];
            let Some(&rc) = pb.colliders().get(match p.kind { crate::pieces::Kind::Coral => 0, crate::pieces::Kind::Algae => 1 }) else { continue };
            let pc = &physics.colliders[rc];
            let pa = pc.compute_aabb();
            if !pa.intersects(&reach) { continue }
            // what it's against: the field, this robot's chassis, or another robot's (normal from
            // the piece into it, the gap, which, and where)
            let filter = QueryFilter::default().exclude_rigid_body(p.body).exclude_sensors().groups(pc.collision_groups());
            let mut anvils: Vec<Anvil> = physics.intersect_aabb_conservative(pa.loosened(margin), filter).filter_map(|(_, o)| {
                if o.user_data == crate::algae::SHELL { return None }
                let ob = o.parent()?;
                let what = if ob == self.body { Behind::Chassis } else if physics.bodies[ob].is_fixed() { Behind::Field }
                    else if o.collision_groups().memberships.contains(crate::field::group::CHASSIS) && physics.bodies[ob].is_dynamic() { Behind::Robot(ob) } else { return None };
                let k = rapier3d::parry::query::contact(pc.position(), pc.shape(), o.position(), o.shape(), margin).ok().flatten()?;
                Some(Anvil { n: k.normal1, gap: k.dist, what, at: k.point2 })
            }).collect();
            // (an ALGAE also against what its shell's pressed flat on: its rigid core, which a part
            // reaches only through its dent, is then as good as pinned)
            if p.kind == crate::pieces::Kind::Algae {
                for q in soft.patches(p.body) {
                    if q.force < 1.0 { continue }
                    let Some(ob) = physics.colliders.get(q.other).and_then(|o| o.parent()) else { continue };
                    let what = if ob == self.body { Behind::Chassis } else if physics.bodies[ob].is_fixed() { Behind::Field } else { continue };
                    anvils.push(Anvil { n: q.normal, gap: 0.0, what, at: q.point });
                }
            }
            if anvils.is_empty() { continue }
            for &(c, link, (left, press)) in &parts {
                let Some(col) = physics.colliders.get(c) else { continue };
                if !col.collision_groups().test(pc.collision_groups()) || !col.compute_aabb().loosened(margin).intersects(&pa) { continue }
                let Ok(Some(k)) = rapier3d::parry::query::contact(col.position(), col.shape(), pc.position(), pc.shape(), margin) else { continue };
                // (behind it the way it's pressed; its own chassis is an anvil only to a mechanism,
                // another robot only to its chassis)
                let tread = left * press.dot(k.normal1).abs();
                let ok = |a: &&Anvil| match a.what { Behind::Field => true, Behind::Chassis => link.is_some(), Behind::Robot(_) => link.is_none() };
                let cos = PIN_COS[(p.kind == crate::pieces::Kind::Algae) as usize];
                let n = k.normal1;
                // (pinned against one, pressed nearly straight at it; or in a corner of two, pressed
                // into it: the way it's pressed nearly between theirs)
                let mut behind: Vec<&Anvil> = anvils.iter().filter(ok).filter(|a| a.n.dot(n) > cos).collect();
                if behind.is_empty() {
                    let cand: Vec<&Anvil> = anvils.iter().filter(ok).filter(|a| a.n.dot(n) > 0.0).collect();
                    'pairs: for (i, a) in cand.iter().enumerate() {
                        for b2 in &cand[i + 1..] {
                            // (n as a a.n + b b.n, both a and b positive, near enough to n)
                            let g = a.n.dot(b2.n);
                            let det = 1.0 - g * g;
                            if det < 1e-3 { continue }
                            let (pa_, pb_) = (n.dot(a.n), n.dot(b2.n));
                            let (x, y) = ((pa_ - g * pb_) / det, (pb_ - g * pa_) / det);
                            if x < 0.0 || y < 0.0 { continue }
                            let fit = (a.n * x + b2.n * y).normalize_or(n).dot(n);
                            if fit > cos { behind.push(a); behind.push(b2); break 'pairs; }
                        }
                    }
                }
                if !behind.is_empty() {
                    // (the piece pressed into what it's against counts: the crush is both)
                    let gap = behind.iter().map(|a| a.gap).fold(f32::MAX, f32::min);
                    let room = k.dist + gap + tread;
                    let what = behind.iter().map(|a| a.what).find(|w| *w != Behind::Field).unwrap_or(Behind::Field);
                    // (pinned on the carpet alone: under the part, what the chassis drives over)
                    let floor = behind.iter().all(|a| a.what == Behind::Field && a.n.y < -0.8);
                    out.push(Pin { link, point: k.point1, n, room, anvil_chassis: what == Behind::Chassis, floor, other: match what { Behind::Robot(b) => Some((b, behind[0].at)), _ => None } });
                }
            }
        }
        out
    }

    /// The chassis kept from driving any part further into a pinned piece than its room allows this
    /// step (its velocity, as the drive leaves it, with what that takes off it at those points, as a
    /// contact with the field there would: a rigid piece pinned against the field is the field to
    /// it), and a mechanism's joints stopped (stalled) where they'd take a part on it further in;
    /// returns where the chassis will be after the step
    fn pin(&mut self, physics: &mut PhysicsWorld, pins: &[Pin], dt: f32) -> Pose {
        let tol = PIN_TOL;
        let b = &physics.bodies[self.body];
        let m = b.mass().max(1e-3);
        let inv_i = b.mass_properties().effective_world_inv_inertia;
        let com = b.mass_properties().world_com;
        let (mut v, mut w) = (b.linvel() + b.user_force() / m * dt, b.angvel() + inv_i * b.user_torque() * dt);
        let (v0, w0) = (v, w);
        // (not one on the carpet alone, under a part: the chassis drives over that, or a part on it
        // wedges it out ahead; the mechanism's joints still stall on it. And held back level: the
        // drive's on the carpet, it doesn't lift the robot off it)
        let rows: Vec<&Pin> = pins.iter().filter(|p| !p.anvil_chassis && !p.floor && Vector::new(p.n.x, 0.0, p.n.z).length() > 0.3).collect();
        // (another robot behind the piece moves too: its velocity, its mass, as the drive leaves it,
        // and what the piece between them takes off both)
        let mut others: Vec<(RigidBodyHandle, Vector, Vector, f32, rapier3d::math::AngularInertia, Vector)> = Vec::new();
        for p in &rows {
            if let Some((ob, _)) = p.other { if !others.iter().any(|o| o.0 == ob) {
                let o = &physics.bodies[ob];
                let mo = o.mass().max(1e-3);
                let ii = o.mass_properties().effective_world_inv_inertia;
                others.push((ob, o.linvel() + o.user_force() / mo * dt, o.angvel() + ii * o.user_torque() * dt, mo, ii, o.mass_properties().world_com));
            } }
        }
        let others0: Vec<(Vector, Vector)> = others.iter().map(|o| (o.1, o.2)).collect();
        let mut lam = vec![0.0f32; rows.len()];
        for _ in 0..12 {
            for (i, p) in rows.iter().enumerate() {
                // (held back along d, level: what it takes off the approach along n)
                let d = Vector::new(p.n.x, 0.0, p.n.z).normalize();
                let r = p.point - com;
                let (rn, rd) = (r.cross(p.n), r.cross(d));
                let mut vn = (v + w.cross(r)).dot(p.n);
                let mut k = d.dot(p.n) / m + rd.dot(inv_i * rn);
                let o = p.other.and_then(|(ob, at)| others.iter().position(|o| o.0 == ob).map(|j| (j, at)));
                if let Some((j, at)) = o {
                    let (_, ov, ow, om, oi, oc) = others[j];
                    let ro = at - oc;
                    vn -= (ov + ow.cross(ro)).dot(p.n);
                    k += d.dot(p.n) / om + ro.cross(d).dot(oi * ro.cross(p.n));
                }
                if k < 1e-6 { continue }
                let c = vn - (p.room + if p.link.is_some() { LINK_DRIVE_TOL } else { DRIVE_TOL }).max(0.0) / dt;
                let new = (lam[i] + c / k).max(0.0);
                let dl = new - lam[i];
                lam[i] = new;
                v -= d * (dl / m);
                w -= inv_i * rd * dl;
                if let Some((j, at)) = o {
                    let (_, ov, ow, om, oi, oc) = others[j];
                    others[j].1 = ov + d * (dl / om);
                    others[j].2 = ow + oi * (at - oc).cross(d) * dl;
                }
            }
        }
        for (o, (v0o, w0o)) in others.iter().zip(&others0) {
            let ob = &mut physics.bodies[o.0];
            ob.set_linvel(ob.linvel() + (o.1 - *v0o), true);
            ob.set_angvel(ob.angvel() + (o.2 - *w0o), true);
        }
        let b = &mut physics.bodies[self.body];
        if lam.iter().any(|&l| l > 0.0) && std::env::var("PINDBG").is_ok() {
            eprintln!("pin: {} rows, impulse {:.1} N s, v {:?} -> {:?}", rows.len(), lam.iter().sum::<f32>(), v0, v);
            let inv = b.position().inverse();
            for p in &rows { eprintln!("     row on {:?} at {:?} (robot frame) n {:?} room {:.3}", p.link, inv * p.point, inv.rotation * p.n, p.room); }
        }
        b.set_linvel(b.linvel() + (v - v0), true);
        b.set_angvel(b.angvel() + (w - w0), true);
        let q = *b.rotation();
        let iy = b.mass_properties().local_mprops.principal_inertia().y.max(1e-4);
        let vv = b.linvel() + b.user_force() / m * dt;
        let av = b.angvel() + b.user_torque() / iy * dt;
        let now = *b.position();
        let next = Pose::from_parts(b.translation() + vv * dt, Rotation::from_scaled_axis(av * dt) * q);
        // the joints: what each moves a pinned part toward its piece this step (where the chassis is
        // now), against its room
        let new_poses = self.link_poses(now);
        for p in pins {
            let Some(k) = p.link else { continue };
            let old = *physics.bodies[self.links[k].body].position();
            let adv = (new_poses[k] * (old.inverse() * p.point) - p.point).dot(p.n);
            // (one on the carpet under it: an intake bites into one there, its tread and the
            // carpet giving, so further)
            let tol = if p.floor { FLOOR_TOL } else { tol };
            if adv > 0.0 && adv > p.room + tol {
                // (its chain, from the link back to the chassis, stalls where it was)
                let mut j = Some(self.links[k].joint);
                while let Some(ji) = j {
                    let jt = &mut self.joints[ji];
                    if std::env::var("PINDBG").is_ok() { eprintln!("pin: joint {} stalled ({:.3} into a piece with {:.3} room)", jt.name, adv, p.room); }
                    jt.q = jt.prev;
                    jt.v = 0.0;
                    j = match jt.parent { Parent::Link(pk) => Some(self.links[pk].joint), Parent::Chassis => None };
                }
            }
        }
        next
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
    pub fn pre_step(&mut self, physics: &mut PhysicsWorld, rollers: &Rollers, pieces: &[crate::pieces::Piece], soft: &crate::algae::Soft, dt: f32) {
        // the code
        {
            let mut io = Io { cmd: self.cmd, dt, joints: &mut self.joints, speeds: &mut self.speeds, seen: &self.seen, enabled: self.enabled, near_station: self.near_station, reef_gap: self.reef_gap, facing: self.facing, reef_algae_high: self.reef_algae_high, volts: &mut self.volts, motors: &mut self.motors };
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
        let mut next = Pose::from_parts(b.translation() + v * dt, Rotation::from_scaled_axis(av * dt) * q);
        // a piece it's pressing against something that doesn't give (pinned): the robot stops
        // rather than drive its parts through it (pin())
        let pins = self.pins(physics, rollers, pieces, soft, dt);
        if !pins.is_empty() {
            next = self.pin(physics, &pins, dt);
        }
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
        let poses = self.link_poses(next);
        self.hold_step(physics, next, &poses, dt);
    }
}
