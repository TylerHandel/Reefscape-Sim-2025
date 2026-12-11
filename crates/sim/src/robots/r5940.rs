//! 5940 BREAD, Taiyaki (2025), from their technical binder and their public CAD release (Onshape;
//! the joints, wheels and plates below are where that CAD puts them) and their public code
//! (github.com/BREAD5940/2025-Public: the angles it scores L2-L4 at, its sensing and jam clearing):
//!   - a full-width ground intake that deploys over the front bumper (65:1): a free-pivoting 3 in
//!     silicone-wrapped roller in front and a 2 in one under it take a CORAL at any angle, 5 in
//!     compliant stars (60A) over a row of 2 in flex wheels carry it up, 4 in squish wheels over the
//!     bumper put it on the tray, polycarbonate wedges center it;
//!   - an indexer down the middle of the robot that turns a CORAL end-first (their asymmetric star
//!     wheels, modeled as what they do: a belt in the tray's right half and funnel walls that are
//!     belts) and 2 in flex wheels that feed it back along a bent polycarbonate tray to the robot's
//!     back;
//!   - a two-stage cascade elevator (2 Kraken X60, 7:1, to full height in about half a second) at the
//!     back, its carriage carrying a pivot (52:1, on a 3.5 in ID bearing);
//!   - the end effector on that pivot: an H frame, one Kraken X60 driving the CORAL flex wheels at its
//!     head and the ALGAE squish wheels on its arms. It holds a CORAL across its arm against a plate.
//!     Pointing down, its flex wheel comes up through the tray's slot under a CORAL the indexer has
//!     fed back; pointing straight back over a REEF face it hangs the CORAL straight down over L4.
//! The CORAL goes intake to indexer to end effector by its wheels' contacts alone; once it's on the
//! end effector's wheels, what they do to it is their hold (build()'s `holds`, robot.rs `Hold`), and
//! an ALGAE between the squish wheels the same.
//!
//! ALGAE, as their code (Superstructure, EndEffector, Constants) does it: the end effector's one
//! motor (a Kraken X60, 60 A stator limit: a real motor here, whose wheels slow and stall under
//! load) runs the squish wheels backward of its CORAL direction (6.66:1: in at full, held at 8%,
//! out at 30% at the PROCESSOR, 7.5 V at the NET, 80% otherwise); their algae CANrange (seen within
//! 10 cm through a 0.15 s debounce, lost past 24 cm) says whether it has one, and, taking one, their
//! stall check on that motor (over 20 A, under 50 rps, for 0.25 s) that it's in. Its poses are theirs
//! (their pivot angles as turns from the handoff, as for the CORAL; their elevator's inches, about
//! half the carriage's travel, as 2 H + 4 cm, as their L2-L4 heights come out against ours):
//! GRABBING_ALGAE (-39 deg, 19.8 in for L3, 12 in for L2), then POST_ALGAE_IDLE (-90 deg up, 16 / 10.5
//! in) till it's backed off, IDLE_HAS_ALGAE (-90 deg, 1 in); GRABBING_ALGAE_GROUND (4.5 deg, 6 in:
//! straight back, low); SCORE_PROCESSOR (-74 deg, 1 in); the NET: PRE_PLACE_NET (-140 deg, 10.4 in),
//! a whip there, then SCORE_NET (-130 deg, 28 in), spat once the elevator's past 13 in. Holding
//! an ALGAE it can still take a CORAL into its indexer (IDLE_HAS_ALGAE's intake), which waits there.
//! The ALGAE's held on its end effector's +y side, the same as a CORAL's mouth: over the robot's
//! back, so (as in their code, whose robot's front is this one's back) it faces the REEF, the NET
//! and the PROCESSOR with its back.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::reef;
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{Brain, Build, Driver, Hold, Io, Joint, JointKind, Parent, Zone};
use crate::materials::{Material, WithMaterial};
use crate::rollers::{MotorKind, Roller};

/// the frame's half length (29.5 in square)
const HALF: f32 = 0.375;
/// the intake's pivot (robot frame; its CAD pose is deployed)
const INTAKE_PIVOT: [f32; 2] = [0.31, 0.311];
/// the end effector's pivot with the elevator all the way down (robot frame); each stage's travel
const PIVOT: [f32; 2] = [-0.19, 0.248];
const STAGE: f32 = 0.85;
/// a held CORAL's middle in the end effector's frame (x out along its arm, y square to it; the
/// CORAL lies along y, its mouth end +y)
const HELD: [f32; 2] = [0.316, -0.08];
/// the indexer's floor
const TRAY: f32 = 0.153;
/// the end effector's angle (its arm from forward, up +) taking a CORAL off the tray: straight down
const HANDOFF: f32 = 1.5 * std::f32::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose5940 { Stow, Intake, Level(u8), AlgaeReef(bool), AlgaeGround, PostAlgae(bool), AlgaeHold, Net, Processor }

pub struct Taiyaki { pose: Pose5940, level: u8, eject: f32, coral: bool, indexed: bool, gone: f32, deb: [f32; 2], jam: f32, clear: f32, unseated: f32,
    /// an ALGAE held (their algae CANrange); scoring one: how long it's been at it (the NET's whip,
    /// throw and spit; the PROCESSOR's spit)
    algae: bool, adeb: f32, ascore: f32, stall: f32 }

fn debounce(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.06) || (!now && *t > 0.25) { *t = 0.0; now } else { was }
}

/// A held CORAL's middle (robot frame, the elevator down) with the end effector at angle q
fn held_at(q: f32) -> (f32, f32) {
    let (c, s) = (q.cos(), q.sin());
    (PIVOT[0] + HELD[0] * c - HELD[1] * s, PIVOT[1] + HELD[0] * s + HELD[1] * c)
}

/// The elevator's height putting a held CORAL's middle at height y with the end effector at q
fn lift(q: f32, y: f32) -> f32 { (y - held_at(q).1).clamp(0.0, 2.0 * STAGE) }

/// The end effector's angle for a level, and where (robot frame) a CORAL's middle wants to be over
/// that level's BRANCH, its bumpers on the REEF's face. Its arm straight back hangs a held CORAL
/// straight down right over the BRANCHES' tips: L4's post goes up into it. There's no room above
/// L2's and L3's tips for a CORAL hanging straight (the next BRANCH is right over them): the arm
/// tips up, slanting the CORAL down toward the tip, which goes in its mouth. L1: over the trough.
fn level_aim(l: u8) -> (f32, f32, f32) {
    if l >= 2 { return code_aim(l); }
    // (L1: the arm tipped up 30° off straight back, the bumpers on the face: the CORAL slants down
    // toward the REEF, its lower end over the trough's lip, and runs out down into the trough. Their
    // code's L1 (171° from the handoff) swings a CORAL round so far it twists out here)
    let q = 150.0 * std::f32::consts::PI / 180.0;
    (q, held_at(q).0, 0.75)
}

/// Their ALGAE poses (Superstructure: elevator inches, pivot degrees), as ours (their angle a is our
/// q = HANDOFF - (93 - a); their elevator's inches, measured on its first stage, are about half the
/// carriage's travel: h = 2 H + 4 cm, as their L2-L4 heights come out against ours)
fn their(inches: f32, deg: f32) -> (f32, f32) {
    let d = std::f32::consts::PI / 180.0;
    (HANDOFF - (93.0 - deg) * d, (2.0 * inches * crate::field::IN + 0.04).clamp(0.0, 2.0 * STAGE))
}
/// The end effector's one motor, turning its CORAL wheels and its ALGAE squish wheels both: a
/// Kraken X60 on a Talon FX (EndEffector.java: `new TalonFX(17, "rio")`), without FOC (their code
/// asks for none: it runs even its swerve's closed loops as Voltage, not the Pro-only
/// TorqueCurrentFOC), its stator current limited to 60 A (EndEffector.configureMotors:
/// `StatorCurrentLimit = 60`) and its supply to Phoenix 6's default 70 A (the CurrentLimitsConfigs
/// they apply leaves the supply limit as constructed). The 3 in squish wheels 6.66:1 off it; the 2 in
/// CORAL wheels about 3.14:1 (no ratio for them in their code or CAD: what gives the 5 m/s at full
/// these wheels had before, their 0.6 spit about 3 m/s)
const EE_MOTOR: MotorKind = MotorKind::KRAKEN_X60;
const EE_STATOR: f32 = 60.0;
const EE_SUPPLY: f32 = 70.0;
/// their stator limit for the NET throw (Superstructure.java, NET_ALGAE_CURRENT_LIMIT)
const NET_STATOR: f32 = 100.0;
const ALGAE_RATIO: f32 = 6.66;
const CORAL_RATIO: f32 = 3.14;
const CORAL_WHEEL: f32 = 0.025;
/// the CORAL wheels' surface speed with the motor turning free at the battery's volts (m/s)
fn coral_free() -> f32 { let k = EE_MOTOR; k.kv() * (crate::rollers::BATTERY - k.r() * k.free_a) / CORAL_RATIO * CORAL_WHEEL }
/// their EndEffector.detectPieceStall: a piece is in when the motor's stator current is over 20 A
/// with it turning slower than 50 rps, for 0.25 s (CURRENT_THRESHOLD, VELOCITY_THRESHOLD,
/// DETECTION_TIME)
const STALL_A: f32 = 20.0;
const STALL_RPS: f32 = 50.0;
const STALL_T: f32 = 0.25;
/// their EndEffector's ALGAE duty cycles (+: in): taking one, holding it, the PROCESSOR, the NET
/// (7.5 V), any other spit
const ALGAE_IN: f32 = 1.0;
const ALGAE_IDLE: f32 = 0.08;
const ALGAE_PROCESSOR: f32 = -0.3;
const ALGAE_NET: f32 = -7.5 / 12.0;
/// where an ALGAE sits between the squish wheels (the end effector's frame), off to the side the
/// wheels are on
const ALGAE_AT: [f32; 3] = [0.27, 0.30, -0.15];
/// where the squish wheels hold an ALGAE (its middle's y in the end effector's frame): pulled in
/// onto the frame's top, squashed a centimeter into it; and how far out from there it's off them
/// (its middle past where it just touches both pairs)
const ALGAE_SEAT: f32 = 0.225;
const ALGAE_REACH: f32 = 0.10;
/// the squish wheels' surface speed over the CORAL wheels' (3 in wheels 6.66:1, 2 in wheels 3.14:1)
const SQUISH: f32 = (0.038 / ALGAE_RATIO) / (CORAL_WHEEL / CORAL_RATIO);
/// The indexer's hold: where its flex wheels are along the tray (robot frame) and where a CORAL's
/// middle is as its front end leaves them, fed back; half a CORAL's length; how far off the tray's
/// middle it takes one (the funnel's mouth); and how fast it turns one lying across end first
/// (rad/s: an estimate, a quarter turn in a quarter second)
const FEED_AT: f32 = 0.02;
const CORAL_HALF: f32 = crate::pieces::CORAL_LEN / 2.0;
const INDEX_BACK: f32 = FEED_AT - 0.036 - CORAL_HALF;
const INDEX_WIDE: f32 = 0.13;
const INDEX_TURN: f32 = 6.0;
/// how far out of where it's held a CORAL's middle is as its inner end comes onto, or leaves, the
/// flex wheels (0.035 m toward the mouth from its middle, held)
const CORAL_REACH: f32 = 0.185;
/// How long the end effector runs out to let a CORAL go
const EJECT_T: f32 = 0.35;
/// how far the elevator lifts the end effector off a CORAL it's put in the trough (m)
const L1_CLEAR: f32 = 0.15;
/// The least the elevator lifts a CORAL being swung round
const SWING: f32 = 0.45;
/// How long a CORAL can sit in the indexer before it counts as jammed
const JAM_T: f32 = 2.0;
/// How long it waits for a CORAL to go in all the way before lifting it anyway
const SEAT_T: f32 = 1.5;
/// The end effector's side guides: how far each stands off a CORAL held centered
const GUIDE: f32 = 0.014;

/// Their code's aims (2025-Public, Superstructure: L1 -78°, L2/L3 -59°, L4 -45°, from a handoff
/// at 93°; here as turns from the handoff): the end effector tipped back so the CORAL slants down
/// toward the REEF, its axis through the BRANCH's tip (the trough's middle, for L1), the robot's
/// bumpers on the face; scoring spits it out along its axis onto the tip
fn code_aim(l: u8) -> (f32, f32, f32) {
    let d = std::f32::consts::PI / 180.0;
    let env = |k: &str, v: f32| std::env::var(k).ok().and_then(|x| x.parse().ok()).unwrap_or(v);
    let tip = -(HALF + crate::robot::BUMPER_T + 0.051);
    let (turn, at) = match l {
        4 => (env("T4", 138.0), (tip, reef::L4_TOP)),
        3 => (env("T3", 152.0), (tip, reef::L3_TIP)),
        2 => (env("T2", 152.0), (tip, reef::L2_TIP)),
        _ => (env("T1", 171.0), (tip + env("X1", 0.0), reef::TROUGH_EDGE + env("Y1", 0.08))),
    };
    let q = HANDOFF - turn * d;
    let a = (-q.sin(), q.cos());
    let (mx, _) = held_at(q);
    // (along its axis from its middle to the tip, and so how high its middle is)
    let s = ((at.0 - mx) / a.0).max(0.0);
    (q, mx, at.1 - a.1 * s + env("DY", if l == 4 { 0.05 } else { 0.0 }))
}

impl Taiyaki {
    /// intake angle, elevator height, pivot angle
    fn joints_for(&self, p: Pose5940) -> [f32; 3] {
        let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
        match p {
            // (ready for one: the end effector down at the tray's end)
            Pose5940::Stow => [1.4, hand, HANDOFF],
            Pose5940::Intake => [0.0, hand, HANDOFF],
            Pose5940::Level(l) => { let (q, _, y) = level_aim(l); [1.4, lift(q, y), q] }
            // (GRABBING_ALGAE: -39° at 19.8 in (L3), 12 in (L2); POST_ALGAE_IDLE: -90° at 16 in, 10.5 in;
            // GRABBING_ALGAE_GROUND: 4.5° at 6 in; IDLE_HAS_ALGAE: -90° at 1 in; the PROCESSOR: -74° at
            // 1 in; PRE_PLACE_NET: -140° at 10.4 in, its throw -130° at 28 in)
            Pose5940::AlgaeReef(high) => { let (q, h) = their(if high { 19.78 } else { 12.0 }, -39.0); [1.4, h, q] }
            Pose5940::PostAlgae(high) => { let (q, h) = their(if high { 16.0 } else { 10.5 }, -90.0); [1.4, h, q] }
            // (their 6 in sat the end effector's wheels just over the top of an ALGAE on the carpet
            // here (our elevator's inches are theirs only roughly, 2 H + 4 cm): 5 in brings them down
            // onto it, as theirs must)
            Pose5940::AlgaeGround => { let (q, h) = their(5.0, 4.48); [1.4, h, q] }
            Pose5940::AlgaeHold => { let (q, h) = their(1.0, -90.0); [1.4, h, q] }
            Pose5940::Processor => { let (q, h) = their(1.0, -74.0); [1.4, h, q] }
            Pose5940::Net => { let (q, h) = if self.ascore > NET_WHIP { their(28.0, -130.0) } else { their(10.4, -140.0) }; [1.4, h, q] }
        }
    }
}

/// The NET's whip: how long it waits at its pre-place before the throw (their NET_PRE_DELAY and
/// WHIP_DELAY)
const NET_WHIP: f32 = 0.25;

/// their algae CANrange's debounce (0.15 s) seeing one; losing one, at once once it's past 24 cm
fn debounce_algae(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.15) || (!now && *t > 0.05) { *t = 0.0; now } else { was }
}

/// zones: a CORAL held in the end effector; one in the indexer
const Z_HELD: usize = 0;
const Z_INDEX: usize = 1;
const Z_ACROSS: usize = 2;
const Z_SEATED: usize = 3;
/// (their algae CANrange, between the squish wheels looking out at an ALGAE: one within 10 cm, one
/// still within 24 cm)
const Z_ALGAE: usize = 4;
const Z_ALGAE_HELD: usize = 5;

impl Brain for Taiyaki {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        self.coral = debounce(io.has(Z_HELD, Kind::Coral), self.coral, &mut self.deb[0], io.dt);
        self.indexed = debounce(io.has(Z_INDEX, Kind::Coral), self.indexed, &mut self.deb[1], io.dt);
        // (their algae CANrange: an ALGAE's seen once it's within 10 cm, lost once it's past 24 cm,
        // through their 0.15 s debounce)
        // (and taking one, as their detectPieceStall sees a piece in, by the motor's current and speed
        // (Io::load): the ALGAE pulled in till it stalls the wheels, not let go to the hold as soon
        // as it's in front of the sensor, half in. Their code has that check but its ALGAE states
        // read only the CANrange)
        let mut seen = io.has(if self.algae { Z_ALGAE_HELD } else { Z_ALGAE }, Kind::Algae);
        if let Some(l) = io.load("ee") {
            if l.stator.abs() > STALL_A && l.rps.abs() < STALL_RPS { self.stall += io.dt; } else { self.stall = 0.0; }
            if !self.algae { seen = seen && self.stall > STALL_T; }
        }
        self.algae = debounce_algae(seen, self.algae, &mut self.adeb, io.dt);
        if let Some(l) = c.level {
            self.level = l;
            if self.algae {
                // (holding an ALGAE: the NET (PRE_PLACE_NET), the PROCESSOR (SCORE_PROCESSOR))
                if l == 4 { self.pose = Pose5940::Net; self.ascore = 0.0; } else if l == 1 { self.pose = Pose5940::Processor; self.ascore = 0.0; }
            } else if self.coral { self.pose = Pose5940::Level(l); }
            // (a REEF ALGAE: at the level the face's is at, whichever was pressed, as their code takes
            // the level from the face's angle round the REEF)
            else if l == 2 || l == 3 { self.pose = Pose5940::AlgaeReef(io.reef_algae_high); }
        }
        // (and the face it's nearest now, until it's in at one)
        if matches!(self.pose, Pose5940::AlgaeReef(_)) && !self.algae && io.reef_gap > 0.5 { self.pose = Pose5940::AlgaeReef(io.reef_algae_high); }
        // (from the carpet (GRABBING_ALGAE_GROUND), held while asked)
        if c.intake && c.algae_mode && !self.algae && !self.coral { self.pose = Pose5940::AlgaeGround; }
        if self.pose == Pose5940::AlgaeGround && !c.intake && !self.algae { self.pose = Pose5940::Stow; }
        let algae_pose = matches!(self.pose, Pose5940::AlgaeReef(_) | Pose5940::AlgaeGround | Pose5940::PostAlgae(_) | Pose5940::AlgaeHold | Pose5940::Net | Pose5940::Processor);
        // (an ALGAE taken: off the REEF (POST_ALGAE_IDLE, the end effector up) till it's backed away;
        // then held low (IDLE_HAS_ALGAE))
        if self.algae {
            if let Pose5940::AlgaeReef(high) = self.pose { self.pose = Pose5940::PostAlgae(high); }
            if self.pose == Pose5940::AlgaeGround { self.pose = Pose5940::AlgaeHold; }
            if matches!(self.pose, Pose5940::PostAlgae(_)) && io.reef_gap > 0.6 { self.pose = Pose5940::AlgaeHold; }
            if self.pose == Pose5940::Stow { self.pose = Pose5940::AlgaeHold; }
        }
        let mut algae_duty: Option<f32> = None;
        if algae_pose && !self.coral {
            algae_duty = Some(match self.pose {
                Pose5940::AlgaeReef(_) | Pose5940::AlgaeGround if !self.algae => ALGAE_IN,
                Pose5940::Net | Pose5940::Processor if c.score || self.ascore > 0.0 => {
                    // (scoring: at the PROCESSOR spat out softly; at the NET whipped (a moment at
                    // its pre-place), then thrown, the elevator shooting up, spat out at 7.5 V once
                    // it's past 13 in)
                    self.ascore += io.dt;
                    // (their SCORE_NET raises the end effector's stator limit to 100 A for the
                    // throw (Superstructure.java, NET_ALGAE_CURRENT_LIMIT via setAlgaeCurrentLimit),
                    // and never sets it back)
                    if self.pose == Pose5940::Net { io.limits("ee", NET_STATOR, EE_SUPPLY); }
                    if self.pose == Pose5940::Processor { ALGAE_PROCESSOR }
                    else if self.ascore > NET_WHIP && io.q("stage") + io.q("carriage") >= their(13.0, 0.0).1 { ALGAE_NET } else { ALGAE_IDLE }
                }
                _ => ALGAE_IDLE,
            });
            // (scored: once it's gone, a moment on, back to stowed)
            if !self.algae && self.ascore > 0.0 && matches!(self.pose, Pose5940::Net | Pose5940::Processor) {
                if self.ascore > 0.5 { self.pose = Pose5940::Stow; self.ascore = 0.0; }
            }
            if !self.algae && matches!(self.pose, Pose5940::AlgaeHold | Pose5940::PostAlgae(_)) { self.pose = Pose5940::Stow; }
        }
        // the rollers: intake, indexer, end effector (+: CORAL out of its mouth; ALGAE in)
        let (mut intake_w, mut index_w, mut ee_w) = (0.0f32, 0.0f32, 0.0f32);
        if c.score && self.eject <= 0.0 && algae_duty.is_none() { self.eject = EJECT_T; }
        if let Some(duty) = algae_duty {
            // (the one motor: the CORAL wheels turn with the ALGAE wheels, idle)
            ee_w = duty * coral_free();
            // (holding an ALGAE it can still take a CORAL into its indexer (IDLE_HAS_ALGAE), where it
            // waits)
            if c.intake && !c.algae_mode && self.algae && !self.indexed { intake_w = 4.0; index_w = 3.0; }
        } else if self.eject > 0.0 {
            self.eject -= io.dt;
            ee_w = 3.0;
            // (let go: once it's out of the end effector it's gone, not still held for the sensor's
            // debounce, its wheel pulling it back in off the BRANCH or out of the trough)
            if self.eject <= 0.0 && !io.has(Z_HELD, Kind::Coral) { self.coral = false; self.deb[0] = 0.0; }
        } else if self.clear > 0.0 {
            // (jammed: as their code does, everything runs backward a moment, spitting it back out
            // the intake to be taken again)
            self.clear -= io.dt;
            self.pose = Pose5940::Intake;
            intake_w = -4.0;
            index_w = -3.0;
            // (the end effector too: one jammed nose down in its mouth is pushed back out to fall flat)
            ee_w = 1.5;
        } else if !self.coral && (c.intake && !c.algae_mode || self.indexed) {
            // (taking one in: the intake down while asked, the indexer and end effector running until
            // it's in the end effector)
            if c.intake && !c.algae_mode { self.pose = Pose5940::Intake; intake_w = 4.0; }
            index_w = 3.0;
            ee_w = -1.2;
        } else if self.coral {
            // (one not yet in all the way is pulled on in)
            ee_w = if io.has(Z_SEATED, Kind::Coral) { -1.0 } else { -1.2 };
        }
        // (a CORAL in the indexer that hasn't reached the end effector in a second and a half is
        // jammed)
        if self.indexed && !self.coral && self.clear <= 0.0 && algae_duty.is_none() { self.jam += io.dt; } else { self.jam = 0.0; }
        if self.jam > JAM_T { self.jam = 0.0; self.clear = 0.25; }
        if self.pose == Pose5940::Intake && (!c.intake || self.coral) && self.clear <= 0.0 { self.pose = Pose5940::Stow; }
        // (holding an ALGAE, taking a CORAL into the indexer, the intake goes down; the end effector
        // stays as it is)
        let take = algae_duty.is_some() && self.algae && c.intake && !c.algae_mode && !self.indexed;
        if !self.coral && self.eject <= 0.0 && matches!(self.pose, Pose5940::Level(_)) {
            self.gone += io.dt;
            if self.gone > 0.3 && (io.reef_gap > 0.6 || self.gone > 4.0) { self.pose = Pose5940::Stow; }
        } else { self.gone = 0.0; }
        let [mut i, mut h, mut p] = self.joints_for(self.pose);
        if take { i = 0.0; }
        // (L1 let go: the end effector lifted clear of the CORAL before it backs off, its tail,
        // still in the mouth over the trough's lip, dropped in, not dragged back out with it)
        if self.pose == Pose5940::Level(1) && !self.coral && self.eject <= 0.0 && self.gone > 0.0 { h += L1_CLEAR; }
        // (a CORAL in the end effector down at the tray stays down there, in the tray's walls,
        // while the robot's spinning: lifted out and flung, it would fly out)
        let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
        let down = io.q("stage") + io.q("carriage") < hand + 0.05 && (io.q("pivot") - HANDOFF).abs() < 0.3;
        if self.coral && c.omega.abs() > 1.5 && down { h = hand; p = HANDOFF; }
        // (nor is it lifted till it's in all the way: lifted half in, crooked, it twists out. A second
        // and a half on, it goes as it is)
        if self.coral && down && !io.has(Z_SEATED, Kind::Coral) { self.unseated += io.dt; } else { self.unseated = 0.0; }
        if self.unseated > 0.0 && self.unseated < SEAT_T { h = hand; p = HANDOFF; }
        // (going up, the end effector turns once the elevator has lifted it clear of the robot;
        // coming down, the elevator waits on the end effector)
        let now = io.q("stage") + io.q("carriage");
        // (swinging a CORAL round, the elevator up enough that its end clears the bumpers)
        if self.coral && (io.q("pivot") - p).abs() > 0.25 { h = h.max(SWING); }
        // (a joint held mid-move stopped where its profile brings it to rest, not turned back to
        // where it is now)
        let p = if h > now + 0.15 { io.joint("pivot").stopping() } else { p };
        let h = if h < now - 0.05 && (io.q("pivot") - p).abs() > 0.3 { io.joint("stage").stopping() + io.joint("carriage").stopping() } else { h };
        // (every move on their MotionMagic profiles: SPEEDS, as build() gives the joints)
        io.go("intake", i);
        io.go("stage", h / 2.0);
        io.go("carriage", h / 2.0);
        io.go("pivot", p);
        if std::env::var("DBG5940").is_ok() { eprintln!("pose {:?} coral {} indexed {} jam {:.2} clear {:.2} w {:.1} {:.1} {:.1}", self.pose, self.coral, self.indexed, self.jam, self.clear, intake_w, index_w, ee_w); }
        io.spin("intake", intake_w);
        io.spin("feed", index_w);
        io.spin("belt", index_w * 0.8);
        io.spin("funnel_r", index_w * 1.2);
        // (one lying across (its end seen out at the left side) can stall on the feed wheels, dragged
        // back at both ends: the left one runs out, its end going forward while the right one's goes
        // back, turning it)
        let across = io.has(Z_ACROSS, Kind::Coral) && !io.has(Z_HELD, Kind::Coral);
        io.spin("funnel_l", if across && index_w > 0.0 { -index_w * 0.8 } else { index_w });
        // (the end effector's one motor: an ALGAE duty as their DutyCycleOut gives it, the duty times
        // the battery's volts (the NET's 7.5 V a VoltageOut); a CORAL wheel speed as the volts that
        // give it unloaded)
        io.volts("ee", ee_w / coral_free() * crate::rollers::BATTERY);
        if std::env::var("DBG5940").is_ok() { eprintln!("  algae {} seen {} {} pose {:?} ascore {:.2} h {:.2} q {:.0}", self.algae, io.has(Z_ALGAE, Kind::Algae), io.has(Z_ALGAE_HELD, Kind::Algae), self.pose, self.ascore, now, io.q("pivot").to_degrees()); }
    }
    fn holding(&self) -> (bool, bool) { (self.coral, self.algae) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.indexed }
    // (the REEF, and the ALGAE off the carpet, into the NET and the PROCESSOR, all with its back:
    // their code's score angles are all on the one side (SuperstructureConstants L1-L4_ANGLE,
    // PIVOT_PROCESSOR_ANGLE, the NET's), its useAlternateRotation only the same angle a turn round)
    fn sides(&self, _at: crate::robot::At) -> crate::robot::Sides { crate::robot::Sides::Back }
    // (the squish wheels off to the side of its end effector: the ALGAE that far off its middle)
    fn algae_side(&self) -> f32 { ALGAE_AT[2] }
    // (backed right up to the PROCESSOR's wall, the ALGAE held over its opening, as they score it)
    fn processor_gap(&self) -> f32 { 0.03 }
    fn standoff(&self) -> f32 {
        // (for a REEF ALGAE, their pickup pose: the robot's middle 21.5 in out from the face (and, in
        // their code, 15 in to the side of a BRANCH, the squish wheels being off to the side of its
        // end effector: algae_side))
        if !self.coral && matches!(self.pose, Pose5940::AlgaeReef(_)) { return (21.5 * crate::field::IN - HALF - crate::robot::BUMPER_T).max(0.0); }
        // (its pivot is where it is: the robot stands off the face as far as puts the CORAL there)
        let (q, x, _) = level_aim(self.level);
        (x - held_at(q).0).max(0.0)
    }
}

/// Each joint's top speed and acceleration (rad or m, per s): the intake, the elevator's two stages,
/// the end effector's pivot. Their MotionMagicVoltage profiles' accelerations, and their cruise
/// velocities only where the motors reach them (none does: each at 90% of its Kraken X60's free
/// speed (6000 rpm, without FOC) through its gearing):
///   - the intake: Intake.PIVOT_GEAR_RATIO 65.33 rotor to sensor, 0.917 sensor to mechanism (59.9:1);
///     IntakePivot/motionCruiseVelocity 4 turns/s (of 1.67 free): 9.4 rad/s; motionAcceleration 8
///     turns/s/s, 50 rad/s/s;
///   - the elevator: ElevatorPivot.ELEVATOR_GEAR_RATIO 7:1 to ELEVATOR_INCHES_PER_REV 4.523 in (its
///     first stage; a two-stage cascade, the carriage twice it), in motor turns: motionCruiseVelocity
///     800 turns/s (of 100 free): 1.48 m/s a stage; motionAcceleration 800 turns/s/s: 13.1 m/s/s a
///     stage (its 4100 turns/s/s/s jerk ramps that in 0.2 s);
///   - the pivot: PIVOT_GEAR_RATIO 52.08; motionCruiseVelocity 5 turns/s (of 1.92 free): 10.9 rad/s;
///     motionAcceleration 7 turns/s/s, 44 rad/s/s
const SPEEDS: [(f32, f32); 4] = {
    const TAU: f32 = std::f32::consts::TAU;
    const X60: f32 = 0.9 * 6000.0 / 60.0;
    const STAGE_V: f32 = X60 / 7.0 * 4.52281755 * 0.0254;
    const STAGE_A: f32 = 800.0 / 7.0 * 4.52281755 * 0.0254;
    [
        (X60 / (65.33333333 * 0.91666666666) * TAU, 8.0 * TAU),
        (STAGE_V, STAGE_A),
        (STAGE_V, STAGE_A),
        (X60 / 52.08333333 * TAU, 7.0 * TAU),
    ]
};

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
    let joints = vec![
        Joint::new("intake", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(INTAKE_PIVOT[0], INTAKE_PIVOT[1], 0.0), Rotation::IDENTITY), -0.05, 1.45, SPEEDS[0].0, SPEEDS[0].1, 1.4),
        Joint::new("stage", JointKind::Slide(Vector::Y), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], 0.0, 0.0), Rotation::IDENTITY), 0.0, STAGE, SPEEDS[1].0, SPEEDS[1].1, hand / 2.0),
        Joint::new("carriage", JointKind::Slide(Vector::Y), Parent::Link(1), Pose::IDENTITY, 0.0, STAGE, SPEEDS[2].0, SPEEDS[2].1, hand / 2.0),
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Link(2), Pose::from_parts(Vector::new(0.0, PIVOT[1], 0.0), Rotation::IDENTITY), -20.0 * d, 280.0 * d, SPEEDS[3].0, SPEEDS[3].1, HANDOFF),
    ];
    let mut parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)> = Vec::new();
    let roll = |axis: Vector, c: Vector, r: f32, k: f32| Roller::about(axis, c, r, 0.0, k);
    let cyl_z = |half: f32, r: f32, c: Vector| ColliderBuilder::cylinder(half, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2)));
    // the intake (its link's frame: the robot's, from the pivot, deployed): a CORAL comes in under the
    // star roller, over the low roller and the flex wheels, under the squish wheels, onto the tray
    let at = |x: f32, y: f32| Vector::new(x - INTAKE_PIVOT[0], y - INTAKE_PIVOT[1], 0.0);
    {
        // (bottom rollers: axis +z, positive carries a CORAL in along their tops: the 2 in
        // silicone-wrapped roller, the row of 2 in flex wheels)
        let c = at(0.553, 0.038);
        parts.push((Parent::Link(0), cyl_z(0.30, 0.027, c), Some(("intake", roll(Vector::Z, c, 0.027, 0.0).tread(Material::Silicone)))));
        let c = at(0.485, 0.114);
        parts.push((Parent::Link(0), cyl_z(0.27, 0.025, c), Some(("intake", roll(Vector::Z, c, 0.025, 6000.0).press(-Vector::Y).travel(0.006).tread(Material::Tpe(45))))));
        // (top rollers: axis -z, positive carries it in along their undersides. The 3 in front roller
        // swings free on its arms, up over a CORAL; the 5 in stars (60A, but a star's spokes bend:
        // far softer than a 60A wheel) and the 4 in squish wheels are sprung by their own give)
        let c = at(0.655, 0.14);
        parts.push((Parent::Link(0), cyl_z(0.30, 0.054, c), Some(("intake", roll(-Vector::Z, c, 0.054, 250.0).press(Vector::Y).travel(0.08).tread(Material::Silicone)))));
        let c = at(0.586, 0.276);
        parts.push((Parent::Link(0), cyl_z(0.24, 0.061, c), Some(("intake", roll(-Vector::Z, c, 0.061, 600.0).press(Vector::Y).travel(0.035).tread(Material::Tpe(60))))));
        for (x, y) in [(0.449, 0.305), (0.309, 0.311)] {
            let c = at(x, y);
            parts.push((Parent::Link(0), cyl_z(0.14, 0.051, c), Some(("intake", roll(-Vector::Z, c, 0.051, 2500.0).press(Vector::Y).travel(0.02).tread(Material::Squish)))));
        }
        // (the plate from the flex wheels onto the tray; the side plates; the wedges to the indexer)
        // (a ramp from among the flex wheels up over the bumper to the tray: its front edge behind
        // their tops' middle and below where a CORAL sinks into their treads, so a CORAL's end
        // riding up the wheels' fronts never finds an edge standing proud of them to butt into:
        // with the edge 6 mm under their tops and ahead of their middle, one coming in end first
        // was stopped dead by it one time in three)
        let (x0, y0, x1, y1) = (0.478f32, 0.124f32, 0.37f32, TRAY);
        let mut ramp = Vec::new();
        for z in [-0.30f32, 0.30] {
            for (x, y) in [(x0, y0), (x1, y1), (x1, y1 - 0.012), (x0 - 0.01, y0 - 0.010)] { ramp.push(at(x, y) + Vector::new(0.0, 0.0, z)); }
        }
        parts.push((Parent::Link(0), ColliderBuilder::convex_hull(&ramp).unwrap().material(Material::Polycarbonate), None));
        for s in [1.0f32, -1.0] {
            parts.push((Parent::Link(0), ColliderBuilder::cuboid(0.19, 0.17, 0.006).translation(at(0.47, 0.17) + Vector::new(0.0, 0.0, s * 0.345)), None));
            let (a, b) = (Vector::new(0.47, 0.0, s * 0.34), Vector::new(0.38, 0.0, s * 0.18));
            let m = (a + b) * 0.5;
            let len = (b - a).length();
            let yaw = (-(b - a).z).atan2((b - a).x);
            parts.push((Parent::Link(0), ColliderBuilder::cuboid(len / 2.0, 0.07, 0.004).position(Pose::from_parts(at(m.x, 0.22) + Vector::new(0.0, 0.0, m.z), Rotation::from_rotation_y(yaw))), None));
        }
    }
    // the indexer (on the chassis): its tray, its star wheels (vertical: the right one's inner side
    // runs back fast, the left one's slower, turning a CORAL that comes in across end first), its
    // walls narrowing to a CORAL's width, its flex wheels feeding it back into the end effector
    let cy = TRAY + CORAL_OR;
    // (the tray: its right half a belt running back, its left half slick: a CORAL lying across has its
    // right end dragged back and turns end first; one lying along it rides the belt back)
    // (only in front, where their star wheels are: further back, past where it's turned, it would
    // go on twisting a CORAL that's already end first)
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.13, 0.006, 0.085).translation(Vector::new(0.24, TRAY - 0.006, 0.085)), Some(("belt", Roller::belt(-Vector::X, 0.0, 0.0).tread(Material::Tpe(60))))));
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.13, 0.006, 0.085).translation(Vector::new(0.24, TRAY - 0.006, -0.085)).material(Material::Polycarbonate), None));
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.17, 0.006, 0.17).translation(Vector::new(-0.06, TRAY - 0.006, 0.0)).material(Material::Polycarbonate), None));
    for s in [1.0f32, -1.0] {
        // (the funnel walls: belts running in toward the flex wheels, the right one reaching further
        // forward, so a CORAL coming in across has its right end caught first and dragged round)
        let (a, b) = if s > 0.0 { (Vector::new(0.36, 0.0, 0.21), Vector::new(0.045, 0.0, 0.10)) } else { (Vector::new(0.22, 0.0, -0.16), Vector::new(0.045, 0.0, -0.10)) };
        let m = (a + b) * 0.5;
        let dir = (b - a).normalize();
        let len = (b - a).length();
        let yaw = (-dir.z).atan2(dir.x);
        let out = Vector::new(-dir.z, 0.0, dir.x) * if s > 0.0 { -1.0 } else { 1.0 };
        let out = if out.z * s < 0.0 { -out } else { out };
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(len / 2.0, 0.06, 0.006).position(Pose::from_parts(Vector::new(m.x, cy + 0.02, m.z), Rotation::from_rotation_y(yaw))), Some((if s > 0.0 { "funnel_r" } else { "funnel_l" }, Roller::belt(dir, 0.0, 2000.0).press(out).tread(Material::Tpe(60))))));
        // (no walls between the flex wheels: they're the guide, and a wall's edge is something for a
        // crooked CORAL's end to catch on)
        // (the first pair bigger and softer, so a CORAL's end pushes in between them)
        // (the first pair big and soft on long swings: a CORAL's end, even coming in crooked, is
        // caught between them and pulled in by it, which straightens it)
        for (x, r, k, t) in [(0.02f32, 0.036f32, 4000.0f32, 0.015f32)] {
            let c = Vector::new(x, cy, s * (CORAL_OR - 0.003 + r));
            parts.push((Parent::Chassis, ColliderBuilder::cylinder(0.045, r).translation(c), Some(("feed", roll(Vector::Y * s, c, r, k).press(Vector::Z * s).travel(t).tread(Material::Tpe(45))))));
        }
    }
    // (clear lids over the indexer's sides, 3 cm over a CORAL lying in it: one turning round can't
    // climb a wall and flip out; from the squish wheels back to the elevator. Open down the middle,
    // where one from the station drops in)
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.125, 0.004, 0.05).translation(Vector::new(0.125, TRAY + 2.0 * CORAL_OR + 0.03 + 0.004, s * 0.15)).material(Material::Polycarbonate), None));
    }
    // (the bent polycarbonate tray on back to the robot's back: a slick floor (its front edge tucked
    // under the tray's, so a CORAL's end can't catch on it), low walls; the end effector's flex
    // wheel comes up through its slot)
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.12, 0.006, 0.09).translation(Vector::new(-0.31, TRAY - 0.0075, 0.0)).material(Material::Polycarbonate), None));
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.215, 0.05, 0.003).translation(Vector::new(-0.215, TRAY + 0.05, s * 0.093)).material(Material::Polycarbonate), None));
    }
    // the elevator: its fixed uprights (stage 0, on the chassis), stage 1 and the carriage, at the
    // robot's right; nothing of them in a CORAL's way
    for z in [0.13f32, 0.25] {
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.02, 0.8, 0.02).translation(Vector::new(PIVOT[0] - 0.03, 0.85, z)), None));
        // (stage 1's uprights end over a CORAL on the tray, the elevator down)
        parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.015, 0.4, 0.015).translation(Vector::new(0.01, 0.55, z - 0.03)), None));
    }
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.05, 0.1, 0.07).translation(Vector::new(0.03, PIVOT[1], 0.19)), None));
    // the end effector (its frame: the pivot's, x out along its arm): a CORAL lying across the arm
    // between the head's 2 in flex wheels (40A) and a plate, between its frame's rails, against a stop at
    // its inner end; the ALGAE squish wheels on its arms; all on one motor (+: CORAL out of its
    // mouth, ALGAE in)
    {
        let (hx, hy) = (HELD[0], HELD[1]);
        let _mouth = hy + 0.15;
        // (the wheel sprung up into the CORAL: it rides 4 mm proud of the tray's floor through its
        // slot, so a CORAL's end coming back climbs onto it, and squeezes it against the plate)
        for (x, k) in [(0.392f32, 2500.0f32), (0.444, 2500.0)] {
            let c = Vector::new(x, -0.045, 0.0);
            let w = roll(-Vector::Z, c, CORAL_WHEEL, k).press(Vector::X).travel(0.012).tread(Material::Tpe(40)).motor(EE_MOTOR, CORAL_RATIO, 1.0).limits(EE_STATOR, EE_SUPPLY);
            parts.push((Parent::Link(3), cyl_z(0.045, CORAL_WHEEL, c), Some(("ee", w))));
        }
        // (the far side: in the CAD a plate. Modeled as a belt run with the wheel (a heuristic: one
        // wheel against a plate grips a CORAL by friction the wheel's motor works against, which
        // this gives without the drag of a plate a CORAL comes in along). Sprung, resting 3 mm into
        // a CORAL's way, pushed back by one coming in)
        let px = hx - CORAL_OR + 0.003;
        let (y0, y1) = (hy - 0.156, 0.0);
        // (on the motor as the wheel is, at its surface speed)
        let plate = Roller::belt(Vector::Y, 0.0, 4000.0).press(-Vector::X).travel(0.03).tread(Material::Polycarbonate).pulley(CORAL_WHEEL).motor(EE_MOTOR, CORAL_RATIO, 1.0).limits(EE_STATOR, EE_SUPPLY);
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.006, (y1 - y0) / 2.0, 0.05).translation(Vector::new(px - 0.006, (y0 + y1) / 2.0, 0.0)), Some(("ee", plate))));
        // (no flare bent back off its end at the mouth: the CAD's plate ends there, at the frame's
        // top (nothing of the end effector stands above it there), and a flare would stand up into
        // the side of an ALGAE held between the squish wheels, shoving it off them sideways)
        // (side guides at its inner end only, flared where it comes in: they keep it from twisting as
        // the arm swings; the flare turns a CORAL coming in a little crooked straight)
        for s in [1.0f32, -1.0] {
            let (ya, yb) = (hy - 0.156, hy - 0.04);
            parts.push((Parent::Link(3), ColliderBuilder::round_cuboid(0.046, (yb - ya) / 2.0 - 0.004, 0.0005, 0.0035).translation(Vector::new(hx + 0.01, (ya + yb) / 2.0, s * (CORAL_OR + GUIDE))).material(Material::Polycarbonate), None));
            // (the flare a wedge whose inner edge starts just inside the guide's face, so nothing
            // square faces a CORAL coming in)
            let zin = CORAL_OR + GUIDE - 0.004;
            let mut wedge = Vec::new();
            for x in [hx + 0.01 - 0.046, hx + 0.01 + 0.046] {
                for (y, z) in [(yb - 0.012, zin - 0.002), (yb + 0.05, zin + 0.035), (yb - 0.012, zin + 0.006), (yb + 0.05, zin + 0.043)] { wedge.push(Vector::new(x, y, s * z)); }
            }
            parts.push((Parent::Link(3), ColliderBuilder::convex_hull(&wedge).unwrap().material(Material::Polycarbonate), None));
        }
        // (the hood's floor on the wheel's side, along the CORAL's inner part: at the handoff it lies
        // just under the tray's floor, through its slot; lifted, the CORAL rests on it and the wheel)
        // (its end toward the mouth a ramp, a CORAL's end coming back riding up onto it)
        {
            let (t0, ya, yb) = (hx + CORAL_OR + 0.002, hy - 0.156, hy - 0.016);
            let mut floor = Vec::new();
            for z in [-0.055f32, 0.055] {
                for (x, y) in [(t0, ya), (t0, yb - 0.035), (t0 + 0.009, yb), (t0 + 0.012, ya), (t0 + 0.012, yb)] { floor.push(Vector::new(x, y, z)); }
            }
            parts.push((Parent::Link(3), ColliderBuilder::convex_hull(&floor).unwrap().material(Material::Polycarbonate), None));
        }
        // (the stop at its inner end)
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.07, 0.006, 0.05).translation(Vector::new(hx + 0.02, hy - 0.156, 0.0)), None));
        for s in [1.0f32, -1.0] {
            // (the H frame's rails, out along the arm: they're what keeps a CORAL from sliding out
            // sideways, as wide apart as the tray's walls)
            // (round tube: a CORAL coming in a little crooked has its corner turned in off it)
            // (on the squish wheels' side, the frame's top as the CAD has it: flat from the wheels'
            // outer side (-0.19; -0.196 in the CAD) in to the CORAL's way (-0.09 here: it's -0.05 in the CAD, but this
            // CORAL is held 3 cm further in than the CAD's), the tube's rounding at its edges. An
            // ALGAE between the wheels seats on it with its middle over it, so it's pushed straight
            // back: the round tube it was (and a narrow seat of its own beside it) stood off its
            // middle, and the ALGAE pressed into it was shoved off sideways, out over the wheels)
            if s < 0.0 {
                let (z0, z1) = (-0.19f32, -0.09f32);
                parts.push((Parent::Link(3), ColliderBuilder::round_cuboid(0.245 - 0.006, 0.006, (z1 - z0) / 2.0 - 0.006, 0.006).translation(Vector::new(0.175, 0.01, (z0 + z1) / 2.0)).material(Material::Aluminium), None));
                continue;
            }
            parts.push((Parent::Link(3), ColliderBuilder::capsule_x(0.245, 0.012).translation(Vector::new(0.175, 0.01, s * 0.107)).material(Material::Aluminium), None));
        }
        // (the ALGAE squish wheels, 3 in, a pair at the end of each of its two arms (one by the pivot,
        // one at the head), beside the CORAL's way: they turn against each other, an ALGAE between
        // them pulled in toward the frame (on the motor's other side, 6.66:1); sprung by their squish)
        for (x, y, axis) in [(0.069f32, 0.186f32, -1.0f32), (0.433, 0.135, 1.0)] {
            let press = (Vector::new(x, y, 0.0) - Vector::new(ALGAE_AT[0], ALGAE_AT[1], 0.0)).normalize();
            // (each arm's pair: two 1 in wide wheels side by side (the CAD's, at z -0.188 and
            // -0.117), an ALGAE squashed into the gap between them)
            for z in [-0.188f32, -0.117] {
                let c = Vector::new(x, y, z);
                parts.push((Parent::Link(3), cyl_z(0.0125, 0.038, c), Some(("ee", roll(Vector::Z * axis, c, 0.038, 1500.0).press(press).travel(0.03).tread(Material::Squish)
                    .motor(EE_MOTOR, ALGAE_RATIO, 1.0).limits(EE_STATOR, EE_SUPPLY)))));
            }
        }
        // (what else an ALGAE pulled in between them seats against (from the CAD): beside the frame's
        // top (above), the plates each pair hangs on, by the pivot and at the head; all clear of a
        // CORAL's way)
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.025, 0.065, 0.018).translation(Vector::new(0.03, 0.07, -0.163)).material(Material::Aluminium), None));
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.025, 0.045, 0.018).translation(Vector::new(0.42, 0.045, -0.163)).material(Material::Aluminium), None));
    }
    // (every part's contacts worked out afresh each step: Rapier 0.36 otherwise keeps a pair's
    // contact points while the two have moved less than 5 cm against each other since it last
    // looked ("contact recycling"), and a CORAL sliding in along the end effector's 1 cm side
    // guides, the robot spinning round to score, went 4 cm into one on points that stale and was
    // squeezed out sideways past its sensor. Pairs whose contacts a hook sees are never recycled;
    // the rollers' hook leaves these as they are)
    for p in parts.iter_mut() { p.1 = p.1.clone().active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS); }
    let zones = vec![
        Zone { on: Parent::Link(3), center: Vector::new(HELD[0], HELD[1] + 0.03, 0.0), half: Vector::new(0.04, 0.08, 0.04), ends: false },
        // (high enough to see one wedged nose down in the end effector's mouth)
        Zone { on: Parent::Chassis, center: Vector::new(0.12, cy + 0.04, 0.0), half: Vector::new(0.3, 0.1, 0.2), ends: false },
        // (a CORAL's end out at the tray's left side: one lying across)
        Zone { on: Parent::Chassis, center: Vector::new(0.2, cy, -0.135), half: Vector::new(0.18, 0.06, 0.065), ends: true },
        // (in all the way, against the stop: its middle within 3 cm of where it's held)
        Zone { on: Parent::Link(3), center: Vector::new(HELD[0], HELD[1], 0.0), half: Vector::new(0.04, 0.03, 0.04), ends: false },
        // (the CANrange under the frame between the wheels (the plate at y -0.04 in the CAD), looking
        // out along +y: it sees a distance, so anything nearer counts too. An ALGAE's surface within
        // 10 cm of it, its middle within R + 10 cm (seated on the rail, all but in); lost past R + 24
        // cm. Its cone wide enough to see one off to the side of it, as one on the REEF is)
        Zone { on: Parent::Link(3), center: Vector::new(ALGAE_AT[0], 0.13, ALGAE_AT[2]), half: Vector::new(0.08, 0.13, 0.12), ends: false },
        Zone { on: Parent::Link(3), center: Vector::new(ALGAE_AT[0], 0.20, ALGAE_AT[2]), half: Vector::new(0.14, 0.20, 0.2), ends: false },
    ];
    Build {
        team: "5940",
        name: "Taiyaki",
        frame: [2.0 * HALF, 2.0 * HALF],
        mass: 58.0,
        // (their GammaTunerConstants: Kraken X60 drive motors (without FOC), kDriveGearRatio 6.821,
        // 1.971 in wheels, kSlipCurrent 200 A (Phoenix 6's swerve sets it as the drive motors' stator
        // limit; their driveInitialConfigs say 200 A too) and a 100 A supply limit; Constants
        // .driveConfig: 15.7 ft/s and 13.15 rad/s)
        drive: DriveCfg { motor: "krakenX60Trap".into(), ratio: 6.821052631578947, wheel: 2.0 * 1.9707538227855248 * 0.0254, stator: 200.0, supply: 100.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 15.7 * 0.3048,
        max_omega: 13.15,
        joints,
        parts,
        zones,
        holds: vec![
            // (a CORAL in the indexer: its belt and its flex wheels have one that's come onto the
            // tray, turn it end first, center it and feed it back along the tray until the end
            // effector's wheels, at the tray's back end, take it from them)
            Hold { touch: vec![vec!["feed"], vec!["belt"], vec!["funnel_r"], vec!["funnel_l"]], accept: [INDEX_WIDE, 0.6], turn: INDEX_TURN, gives: true,
                ..Hold::coral(Parent::Chassis, Vector::new(INDEX_BACK, cy, 0.0), Vector::X,
                    vec![Driver::new("feed", -1.0, 0.0, FEED_AT + 0.036 + CORAL_HALF - INDEX_BACK), Driver::new("belt", -1.0, 0.11 - CORAL_HALF - INDEX_BACK, 0.50 - INDEX_BACK)]) },
            // (a CORAL across the end effector's arm: its flex wheels have it against the plate from
            // where its inner end comes onto them (its middle CORAL_REACH out past where it's held;
            // rolling it in, from where that end first meets their rims, a wheel's radius sooner)
            // in to the stop, and roll it out of the mouth the same way)
            Hold { touch: vec![vec!["ee"]], stop: Some(0.0), ..Hold::coral(Parent::Link(3), Vector::new(HELD[0], HELD[1], 0.0), Vector::Y,
                vec![Driver::new("ee", 1.0, -0.03, CORAL_REACH).take(0.04)]) },
            // (an ALGAE between the squish wheels: they pull it in onto the frame's top and stall
            // on it there (their stall check: over 20 A, under 50 rps; the motor's 60 A is 200 N at
            // the wheels, less than they grip a ball squashed between them with), and roll it back
            // out until it's off them (ALGAE_REACH). They turn slower than the CORAL wheels off the
            // one motor (SQUISH), and the ball, wedged between the two pairs, goes a little faster
            // than their surface)
            Hold { touch: vec![vec!["ee"]], gain: 1.1, grip: 260.0, accept: [0.10, 0.0], ..Hold::algae(Parent::Link(3), Vector::new(ALGAE_AT[0], ALGAE_SEAT, ALGAE_AT[2]), Vector::Y,
                vec![Driver::new("ee", -1.0, -0.06, ALGAE_REACH).ratio(SQUISH)]) },
        ],
        brain: Box::new(Taiyaki { pose: Pose5940::Stow, level: 4, eject: 0.0, coral: false, indexed: false, gone: 0.0, deb: [0.0; 2], jam: 0.0, clear: 0.0, unseated: 0.0, algae: false, adeb: 0.0, ascore: 0.0, stall: 0.0 }),
    }
}
