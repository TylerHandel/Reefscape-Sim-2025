//! 1678 Citrus Circuits, SubLime (2025), from their public CAD release (Onshape): the intake, indexer,
//! elevator and end effector's pivot where that CAD puts them; and from their public code
//! (github.com/frc1678/C2025-Public: the end effector's angles and the elevator's clear heights, the
//! order it moves them in, its sensing, its rollers' speeds, how it scores and tucks after):
//!   - a full-width ground intake on a chain-driven pivot: a row of 5 in compliant stars in front over
//!     a 2 in roller, 5 in stars and 2.25 in compliant wheels over the ramp up onto the indexer;
//!   - an indexer ("Orbit" style) whose 3 in compliant wheels, on vertical shafts, close in to a
//!     CORAL's width and feed it back end first;
//!   - an elevator off to the robot's right at its back, its carriage carrying the end effector's
//!     pivot;
//!   - the end effector: a claw at the end of an arm that grips a CORAL by its inner end, square to
//!     the arm, the rest of it sticking out past the claw (as their robot's photo shows, and as their
//!     angles and heights put it: from a handoff straight down, 60° holding it, 100.75° at L2/L3,
//!     140° at L4, the same way round as here). How the claw grips it is a heuristic (wheels and a
//!     sprung plate, against a stop); once a CORAL's on those wheels, what they do to it is their
//!     hold (build()'s `holds`, robot.rs `Hold`), and an ALGAE in the mouth the same;
//!   - their ALGAE intake at the back, out over the bumper at L1 as their code puts it.
//!
//! ALGAE, as their code (Superstructure, MotionPlanner, Pivot/Elevator/AlgaeDeploy/EndEffector/
//! AlgaeRollers constants) does it: the end effector's motor (a Kraken X44, 6:1 to its 3 in ALGAE
//! wheels) runs them at 12 V taking one in, from the REEF and fed from the ground, 1 V holding it,
//! -9 V at the NET, -3 V at the PROCESSOR; it has one when its algae beam break (0.09 s debounce) sees
//! it, or its rollers slow below their velocity dip (allAlgae). From the REEF: out at REEF_PREP
//! (-60 deg) while the elevator goes to 21.91 in (L2) or 37.91 in (L3), then in (`REEF_REACH`), the
//! robot's middle on the face's (as their auto-align puts it); taken, lifted 2 in, 1 V after 0.2 s,
//! and once backed off, to ALGAE_HOLD (-120 deg, 19.41 in). The wheels meet it on their side of the
//! mouth and roll it in across them. From the ground: the ground intake deployed (23 deg) at the back,
//! its rollers in (8 V), the end effector down (-90 deg) at 2 in to be fed it, then (once the end
//! effector's at its hold) the ground intake stowed. The NET: round the back to -218 deg at 30 in, up
//! to 62.17 in, spat forward over the robot's front. The PROCESSOR: the ground intake clear (40 deg),
//! the end effector down (-90 deg), the intake to 70 deg; backed up to the wall (their processor pose
//! has the robot's middle 0.394 m off it: bumpers on it), spat out the back with the intake's rollers
//! out (-5 V).
//! The end effector's ALGAE side is their CAD's (see `claw`): a mouth on its other side from a
//! CORAL, between two open C-shaped polycarbonate plates, a shaft of 3 in wheels at its lower lip and
//! a bar at its upper one, at the plates' tips; the ALGAE sits with its middle level with the lips,
//! the plates' arms wrapping its sides, and to the robot's right of its middle (`ALGAE_Z`). The
//! CAD's end effector is at their 60 deg. The frame (26.5 in) and the elevator's travel (62.17 in)
//! are their CAD's and code's.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::{reef, IN};
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{Brain, Build, Command, Driver, Hold, Io, Joint, JointKind, Parent, Zone};
use crate::materials::{Material, WithMaterial};
use crate::rollers::{MotorKind, Roller};

/// the frame's half length: 26.5 in square, as their CAD's frame rails are (±0.337 m) and as their
/// code puts its swerve modules (GeneratedConstants: kFrontLeftXPos/YPos 10.5 in, the wheels' 2.75 in in
/// from the frame's edge)
const HALF: f32 = 13.25 * 0.0254;
/// the intake's pivot (robot frame; its CAD pose is deployed)
const INTAKE_PIVOT: [f32; 2] = [0.141, 0.236];
/// the end effector's pivot with the elevator all the way down (robot frame); each stage's travel
const PIVOT: [f32; 2] = [-0.173, 0.524];
/// (their elevator reaches 62.17 in: ElevatorConstants.kNetHeight, its forward soft limit)
const STAGE: f32 = 62.17 * 0.0254 / 2.0;
/// a held CORAL's middle in the end effector's frame (x out along its arm, y square to it; the
/// CORAL lies along y, its mouth end +y): its inner end in the claw at the arm's end, the rest of it
/// out past the claw (where their code's angles and heights put it: at their elevator heights, 140°
/// puts its end on L4's post from where they stand off, 100.75° just over L2's and L3's tips)
const HELD: [f32; 2] = [0.316, 0.25];
/// their ALGAE intake's pivot (their code's: 0.303 m back of the middle, 0.178 m up), its arms out
/// to its roller (their CAD's: 0.452 m; their code's sim takes 16.5 in) and the roller (a 1.6 in tube)
const ALGAE_PIVOT: [f32; 2] = [-0.303, 0.178];
const ALGAE_ARM: f32 = 0.452;
const ALGAE_ROLLER_R: f32 = 0.020;
/// how much of a CORAL the claw takes, from its inner end
const CLAW: f32 = 0.16;
/// the indexer's floor (their CAD's is 0.148, level with the frame rails' tops; here 5 mm over the
/// frame's box, 0.15, so a CORAL rides the tray's belt and slick floors, not the frame box)
const TRAY: f32 = 0.155;
/// the end effector's angle (its arm from forward, up +; their code's, the same way round) taking a
/// CORAL off the tray: straight down, the claw at the tray's back, a CORAL's mouth end forward
const HANDOFF: f32 = -0.5 * std::f32::consts::PI;
/// their code's angles (degrees): holding a CORAL (mouth up and back), L1, L2/L3, L4
const HOLD_Q: f32 = 60.0;
const L1_Q: f32 = 102.0;
const L23_Q: f32 = 100.75;
const L4_Q: f32 = 140.0;
/// their elevator's heights (12 in, 18.6 in: clear of the robot, low and high, for the end effector to
/// swing round; 13.21 in, holding a CORAL; 28.25 in, L4's: high enough for it to turn out to L4)
const CLEAR_LOW: f32 = 12.0 * 0.0254;
const CLEAR_HIGH: f32 = 18.608 * 0.0254;
const HOLD_H: f32 = 13.21 * 0.0254;
const L4_CLEAR: f32 = 28.25 * 0.0254;
/// The ALGAE (their PivotConstants, ElevatorConstants, AlgaeDeployConstants: degrees, inches):
/// REEF_PREP -60, REEF_INTAKE -100 at 21.91 in (L2) / 37.91 in (L3), lifted 2 in once it's in;
/// ALGAE_HOLD -120 at 19.41 in; ALGAE_INTAKE -90 at 2 in (fed from the ground intake, deployed at
/// 23 deg); NET_SCORE -218 (round the back) at 30 in, then 62.17 in; PROCESSOR -90 at 2 in, the ground
/// intake to 40 deg, then 70
const REEF_PREP: f32 = -60.0;
const REEF_INTAKE: f32 = -100.0;
const L2_ALGAE: f32 = 21.91;
const L3_ALGAE: f32 = 37.91;
const ALGAE_LIFT: f32 = 2.0;
const ALGAE_HOLD_Q: f32 = -120.0;
const ALGAE_HOLD_H: f32 = 19.41;
const ALGAE_FEED_Q: f32 = -90.0;
const ALGAE_FEED_H: f32 = 2.0;
const NET_Q: f32 = -218.0;
const NET_PREP_H: f32 = 30.0;
const NET_H: f32 = 62.17;
const PROC_Q: f32 = -90.0;
const PROC_H: f32 = 2.0;
const DEPLOY: f32 = 23.0;
/// (here: REEF_INTAKE's -100 deg leaves its wheels 1.5 cm short of a REEF ALGAE, its bumpers on the
/// REEF's base (their auto-align aims 2 cm into it: FieldLayout.algaeInOutDistance 32 in, plus
/// SuperstructureConstants.kElevatorCenterOffset 12.5 in and kAlgaeOffsetFactor 10 cm, to the
/// robot's middle); 10 deg further round, the lower wheel and the shaft press 3 cm into it)
const REEF_REACH: f32 = REEF_INTAKE - 10.0;
/// (here: the PROCESSOR at 4 in, not their 2 in: at 2 in the ALGAE's middle, squashed in the mouth,
/// sits a few mm over the least that clears the opening's 7 in sill, and spat slowly it drops onto
/// it)
const PROC_H_HERE: f32 = PROC_H + 2.0;
const DEPLOY_CLEAR: f32 = 40.0;
/// (the ALGAE intake's clear position, out of the end effector's way as it swings round:
/// AlgaeDeployConstants.kClearPosition, 65 deg, MotionPlanner's ensureAlgaeDeployClearOut)
const PLANNER_CLEAR: f32 = 65.0;
const DEPLOY_PROC: f32 = 70.0;
/// their end effector's ALGAE volts (EndEffectorConstants, +: in): taking one (12 V, from the REEF and
/// fed from the ground), holding it (1 V), the NET (-9 V), the PROCESSOR (-3 V); and the ground
/// intake's rollers (AlgaeRollerConstants: 8 V in, -5 V out)
const EE_ALGAE_IN: f32 = 12.0;
const EE_ALGAE_HOLD: f32 = 1.0;
const EE_ALGAE_NET: f32 = -9.0;
const EE_ALGAE_PROC: f32 = -3.0;
/// the end effector's motor: a Kraken X44 (their sim's DCMotor: 7530 rpm, 4.05 N m, 275 A), 6:1 to the
/// ALGAE wheels (EndEffectorConstants.kAlgaeRollerGearing), 80 A stator, 60 A supply
const EE_ALGAE_RATIO: f32 = 6.0;
/// their velocity dip (kEndEffectorVelocityDip 2000 deg/s, read through the CORAL rollers' 7.5:1
/// SensorToMechanismRatio): in rotor turns a second
const DIP_RPS: f32 = 2000.0 / 360.0 * 7.5;
const ROLLERS_IN: f32 = 8.0;
const ROLLERS_OUT: f32 = -5.0;
const ROLLERS_FULL: f32 = 7758.0 / 60.0 / ROLLERS_RATIO * std::f32::consts::TAU * ALGAE_ROLLER_R;
/// (their AlgaeRollers: a Kraken X44 (their sim's DCMotor), 18:12 (AlgaeRollerConstants.kGearing), 80 A
/// stator, 40 A supply)
const ROLLERS_RATIO: f32 = 18.0 / 12.0;
/// how long a NET or PROCESSOR score runs (their 0.3 s and 0.5 s)
const NET_T: f32 = 0.3;
const PROC_T: f32 = 0.5;
/// (and then, its rollers idle, it stays where it is a moment, as theirs does till its driver drives
/// off, while the ALGAE rolls on through)
const PROC_STAY: f32 = 1.0;
/// The end effector's ALGAE side, from their CAD (End Effector, "Rembrandts style"), in the end
/// effector's frame: the CAD has it at their 60 deg (holding a CORAL: at their REEF heights, -100 deg
/// then puts the ALGAE's seat at the REEF's two ALGAE, within 1.3 cm; at -90 deg and 2 in, just
/// over the ground intake's roller deployed at 23 deg and under it at 70 deg; at -218 deg over the
/// robot, its mouth up and forward). Its parts lie along the claw's wheel shaft (`SHAFT` from the
/// arm), out of its mouth (-n) and across the robot (z): `claw(d, n, z)`
const SHAFT: f32 = 12.0 * std::f32::consts::PI / 180.0;
fn claw(d: f32, n: f32, z: f32) -> Vector {
    let (c, s) = (SHAFT.cos(), SHAFT.sin());
    Vector::new(d * c - n * s, d * s + n * c, z)
}
/// the ALGAE wheels (3 in, 40A) on their shaft: the first's d, the shaft's n and z, the second's d
/// further on
const WHEELS: [f32; 3] = [0.050, -0.170, -0.019];
const WHEEL_GAP: f32 = 0.200;
const ALGAE_WHEEL_R: f32 = 1.5 * 0.0254;
/// their shaft's spacer tube, between the wheels
const HUB_R: f32 = 0.0143;
/// the bars across the plates' ends (n, z): the far one, the ALGAE's other side; the near one
const BAR_FAR: (f32, f32) = (-0.183, 0.297);
/// the far bar rides at the ends of the plates' polycarbonate C's (clear in their robot's photo,
/// 1/8 in plates some 0.3 m long): an ALGAE pressed between it and the wheels bends them open. Their
/// give (N/m, and how far): an estimate
const BAR_K: f32 = 1500.0;
const BAR_GIVE: f32 = 0.06;
const BAR_NEAR: (f32, f32) = (0.005, 0.234);
/// each plate's C (n0, n1, z0, z1: its bottom arm, its back, its top arm), as their CAD's plates' inner
/// edges run: the bottom arm out to the wheels' shaft, its top edge level with it (z 0); the back at
/// n 0.01; the top arm's lower edge at z 0.28, out to the far bar
/// (the back from z 0.06 up: below that, the claw here (a heuristic, not the CAD's) holds a CORAL's
/// inner end there)
const PLATE: [(f32, f32, f32, f32); 3] = [(-0.20, -0.03, -0.035, 0.0), (0.01, 0.07, 0.06, 0.32), (-0.20, 0.07, 0.28, 0.32)];
/// where the ALGAE sits in the mouth (d, n), and how far across (z): its middle about level with the
/// lips (the wheels' shaft, the far bar), squeezed between them (the C is smaller than it), the
/// plates' open C's either side of its middle wrapping its sides (their arms reach past where it's
/// widest at the plates), the near bar and the end effector's body behind it. The wheels, run in,
/// pull it in this deep (`ALGAE_SEAT` is also where the wheels' and the far bar's give points)
const ALGAE_SEAT: [f32; 2] = [0.150, -0.165];
const ALGAE_Z: f32 = 0.14;
/// their algae beam break, across the mouth: an ALGAE's middle anywhere in it past its lips
const BEAM_N: f32 = -0.14;
/// an ALGAE in the mouth moves at this much of its wheels' surface speed. Driven on one side by the
/// wheels, it would roll on a bar that gripped its other side, at half their speed; but from where
/// their code throws it (-218 deg at 62.17 in, 34 in off the midline, -9 V: 3.8 m/s at the wheels,
/// up at 64 degrees) it needs 3 m/s or more to come down in the NET, so their far bar must let it
/// slide: nearly the wheels' speed. An inference from their numbers, not a measurement
const ALGAE_GAIN: f32 = 0.9;
/// how far out of its seat an ALGAE's middle is where it just touches both lips, 0.316 m apart (m)
const ALGAE_REACH: f32 = 0.145;
/// how far out of where it's held a CORAL's middle is as its inner end comes onto, or leaves, the
/// claw's first wheel
const CORAL_REACH: f32 = 0.14;
/// how far off a REEF face the bumpers stand to take its ALGAE: theirs drives to 32 in + 12.5 in +
/// 10 cm from the REEF's middle (FieldLayout, SuperstructureConstants), 6 cm into the face; here
/// against it (its base stops the bumpers there)
const ALGAE_STANDOFF: f32 = 0.0;
/// how high the elevator lifts the claw clear of the tray at a CORAL STATION
const STATION_H: f32 = 0.65;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose1678 { Stow, Intake, Level(u8), AlgaeReef(bool), AlgaeGround, AlgaeHold, Net, Processor }

pub struct Citrus { pose: Pose1678, level: u8, eject: f32, out: f32, spit: bool, exhaust: f32, coral: bool, indexed: bool, deb: [f32; 2], jam: f32, clear: f32, l1: f32,
    /// an ALGAE in the end effector (its algae beam break); how long since it was taken; scoring one
    algae: bool, adeb: f32, since: f32, ascore: f32,
    /// (its beam break, debounced; how long its rollers have been slowed below their dip, and run in
    /// at 12 V; how long its beam break hasn't seen the one it has)
    beam: bool, dip: f32, spun: f32, lost: f32,
    /// (at the PROCESSOR: the end effector down at its score, so it backs in to the wall)
    proc_in: bool,
    /// (one just taken off the ground: the ground intake stays deployed till it's up at its hold)
    lifting: bool }

/// their algae beam break's debounce (0.09 s)
fn debounce_algae(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if *t > 0.09 { *t = 0.0; now } else { was }
}

/// their beam breaks' debounce (40 ms) seeing one; letting go of one is the scoring's to say
fn debounce(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.04) || (!now && *t > 0.25) { *t = 0.0; now } else { was }
}

/// A held CORAL's middle (robot frame, the elevator down) with the end effector at angle q
fn held_at(q: f32) -> (f32, f32) {
    let (c, s) = (q.cos(), q.sin());
    (PIVOT[0] + HELD[0] * c - HELD[1] * s, PIVOT[1] + HELD[0] * s + HELD[1] * c)
}

/// The elevator's height putting a held CORAL's middle at height y with the end effector at q
fn lift(q: f32, y: f32) -> f32 { (y - held_at(q).1).clamp(0.0, 2.0 * STAGE) }

/// The end effector's angle for a level (their code's), and where (robot frame) a CORAL's middle
/// wants to be for it, the robot standing off the REEF as far as puts it there (their auto-align
/// stands off for each level as far as its CORAL needs)
fn level_aim(l: u8) -> (f32, f32, f32) {
    let d = std::f32::consts::PI / 180.0;
    let tip = -(HALF + crate::robot::BUMPER_T + 0.051);
    let q = match l { 4 => L4_Q, 1 => L1_Q, _ => L23_Q } * d;
    // (its axis, inner end to mouth end, and square to that, up)
    let a = (-q.sin(), q.cos());
    let n = (a.1, -a.0);
    match l {
        // (slanting 50° down at the post, its top just inside its mouth: spat out fast along its axis)
        4 => { let s = 0.19; (q, tip - s * a.0, reef::L4_TOP - s * a.1) }
        // (the elevator down, as theirs is, lying all but level, its mouth end over the trough's lip:
        // let out softly it drops into the trough)
        1 => { let face = -(HALF + crate::robot::BUMPER_T); (q, face - 0.15 * a.0, held_at(q).1) }
        _ => {
            // (lying all but level, its axis just over the tip, its mouth end at the tip: let out slowly
            // it slides out over the tip, tips down onto it and drops onto the BRANCH)
            let h = if l == 2 { reef::L2_TIP } else { reef::L3_TIP };
            let over = 0.02;
            (q, tip + over * n.0 - 0.15 * a.0, h + over * n.1 - 0.15 * a.1)
        }
    }
}

/// Their end effector's speeds (volts, here surface speeds, m/s, about 0.25 a volt): taking a CORAL in
/// (6 V), letting it go at L2/L3 (3 V) and L4 (10 V). Holding one they run it in at 1 V;
/// here it stands still: a stalled roller grips as hard as one turning in, and one turning in drove a
/// CORAL held by its end round past its stop as the arm swung
const EE_IN: f32 = 1.4;
const EE_HOLD: f32 = 0.0;
/// Letting one go at L1 (m/s): not theirs. Their 2 V (kCoralOuttakeVoltageL1) is 0.45 m/s through
/// their gearing, and from this claw, which isn't their inside grip, a CORAL let out that slowly is
/// left perched on the trough's lip and their ALGAE roller, and slides off the lip when the robot
/// backs away (3 of 20 stayed). From 0.7 to 1.1 m/s it's laid in the trough every time (40 of 40
/// at each); past 1.2 it's thrown over it
const L1_OUT: f32 = 0.9;
fn ee_out(l: u8) -> f32 { match l { 1 => L1_OUT, 4 => 2.5, _ => 0.75 } }
/// How long after the claw's let one go their code waits before it's done (L2/L3, the rest)
/// (coralScore: 0.18 s at L2/L3, 0.05 s at L4; L1's softCoralScore 0.4 s)
fn let_go(l: u8) -> f32 { match l { 2 | 3 => 0.18, 1 => 0.4, _ => 0.05 } }
/// How long it keeps on letting one go before it gives up
const EJECT_T: f32 = 1.5;
/// How long, a CORAL in, the intake and indexer run backward (their code's exhaust: one more on the
/// carpet under it isn't taken too)
const EXHAUST_T: f32 = 1.0;
/// How long a CORAL can sit in the indexer before it counts as jammed
const JAM_T: f32 = 2.0;
/// The end effector's side guides: how far each stands off a CORAL held centered (wide: a guide
/// close to a CORAL coming in crooked catches its end)
const GUIDE: f32 = 0.03;

impl Citrus {
    /// intake angle, elevator height, pivot angle
    fn joints_for(&self, p: Pose1678) -> [f32; 3] {
        let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
        let d = std::f32::consts::PI / 180.0;
        match p {
            // (holding one: up out of the robot, its mouth up, as their code holds it; ready for one:
            // the claw down at the tray's back)
            Pose1678::Stow if self.coral => [1.4, HOLD_H, HOLD_Q * d],
            Pose1678::Stow => [1.4, hand, HANDOFF],
            Pose1678::Intake => [0.0, hand, HANDOFF],
            Pose1678::Level(l) => { let (q, _, y) = level_aim(l); [1.4, lift(q, y), q] }
            Pose1678::AlgaeReef(high) => {
                // (the end effector out at REEF_PREP till the elevator's there, then in to REEF_INTAKE;
                // in, lifted 2 in)
                let h = if high { L3_ALGAE } else { L2_ALGAE } + if self.algae { ALGAE_LIFT } else { 0.0 };
                [1.4, h * IN, REEF_REACH * d]
            }
            Pose1678::AlgaeGround => [1.4, ALGAE_FEED_H * IN, ALGAE_FEED_Q * d],
            Pose1678::AlgaeHold => [1.4, ALGAE_HOLD_H * IN, ALGAE_HOLD_Q * d],
            Pose1678::Net => [1.4, if self.ascore > 0.0 || self.since > 0.0 { NET_H } else { NET_PREP_H } * IN, NET_Q * d],
            Pose1678::Processor => [1.4, PROC_H_HERE * IN, PROC_Q * d],
        }
    }
}

/// zones: a CORAL held in the claw (in against its stop); one in the indexer; one lying across the
/// tray; one where the claw comes down to the tray; any of one still in the claw (their end
/// effector's beam break)
const Z_HELD: usize = 0;
const Z_INDEX: usize = 1;
const Z_ACROSS: usize = 2;
const Z_SWEEP: usize = 3;
const Z_CLAW: usize = 4;
/// (their end effector's algae beam break; and, reaching for one on the REEF (at -100 deg), where
/// one a level up or down would be: their code knows a face's ALGAE's level from the face; here, by
/// seeing it)
const Z_ALGAE: usize = 5;

impl Brain for Citrus {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        let d = std::f32::consts::PI / 180.0;
        let was = self.coral;
        // (their end effector's beam break: one held in against the claw's stop is taken; once it's
        // held, it's still held while any of it is in the claw (Z_CLAW: the beam), as theirs reads
        // its one beam. A CORAL shifting a little in the claw as the arm swings, out from in against
        // the stop, read as lost, sent the arm back down to the handoff and, seen again, up: up and
        // down while it carried it)
        let held_now = if self.coral { io.has(Z_CLAW, Kind::Coral) } else { io.has(Z_HELD, Kind::Coral) };
        self.coral = debounce(held_now, self.coral, &mut self.deb[0], io.dt);
        self.indexed = debounce(io.has(Z_INDEX, Kind::Coral), self.indexed, &mut self.deb[1], io.dt);
        if self.coral && !was { self.exhaust = EXHAUST_T; }
        // (their algae beam break, through its 0.09 s debounce)
        let had = self.algae;
        self.beam = debounce_algae(io.has(Z_ALGAE, Kind::Algae), self.beam, &mut self.adeb, io.dt);
        // (their allAlgae: the beam break, or the end effector's rollers slowed below 2000 deg/s
        // (SuperstructureConstants.kEndEffectorVelocityDip, through the 7.5:1 its encoder reports in:
        // 41.7 rotor turns a second) for 0.05 s, while it's taking one in at 12 V)
        let taking = matches!(self.pose, Pose1678::AlgaeReef(_) | Pose1678::AlgaeGround) && !self.algae && !self.coral;
        let slow = io.load("ee_algae").is_some_and(|l| l.rps.abs() < DIP_RPS);
        if taking && self.spun > 0.3 && slow { self.dip += io.dt; } else { self.dip = 0.0; }
        if taking && (self.beam || self.dip > 0.05) { self.algae = true; }
        // (one it had that its beam break has lost sight of for half a second: gone)
        if self.algae && !self.beam && self.ascore <= 0.0 { self.lost += io.dt; } else { self.lost = 0.0; }
        if self.lost > 0.5 { self.algae = false; self.lost = 0.0; if !matches!(self.pose, Pose1678::AlgaeReef(_)) { self.pose = Pose1678::Stow; } }
        if self.algae && !had { self.since = 0.0; }
        if self.algae { self.since += io.dt; }
        if let Some(l) = c.level {
            self.level = l;
            if self.algae {
                if l == 4 { self.pose = Pose1678::Net; self.ascore = 0.0; } else if l == 1 { self.pose = Pose1678::Processor; self.ascore = 0.0; }
            } else if self.coral { self.pose = Pose1678::Level(l); }
            // (a REEF ALGAE: at the level the face's is at, whichever was pressed, as their
            // reefIntakeAtRightLevel takes the level from the face)
            else if l == 2 || l == 3 { self.pose = Pose1678::AlgaeReef(io.reef_algae_high); }
        }
        // (and the face it's nearest now, until it's in at one)
        if matches!(self.pose, Pose1678::AlgaeReef(_)) && !self.algae && io.reef_gap > 0.5 { self.pose = Pose1678::AlgaeReef(io.reef_algae_high); }
        // (from the ground, held while asked (algaeIntakeToHold))
        if c.intake && c.algae_mode && !self.algae && !self.coral { self.pose = Pose1678::AlgaeGround; }
        if self.pose == Pose1678::AlgaeGround && !c.intake && !self.algae { self.pose = Pose1678::Stow; }
        // (taken: off the REEF to its hold once it's backed away (algaeStow, stowAlgaeWhenReady);
        // from the ground straight to its hold)
        if self.algae {
            if matches!(self.pose, Pose1678::AlgaeReef(_)) && io.reef_gap > 0.6 { self.pose = Pose1678::AlgaeHold; }
            if self.pose == Pose1678::AlgaeGround { self.lifting = true; }
            if self.pose == Pose1678::AlgaeGround || self.pose == Pose1678::Stow { self.pose = Pose1678::AlgaeHold; }
        }
        let algae_pose = matches!(self.pose, Pose1678::AlgaeReef(_) | Pose1678::AlgaeGround | Pose1678::AlgaeHold | Pose1678::Net | Pose1678::Processor) && !self.coral;
        // (scoring it: the NET once it's up there, -9 V for 0.3 s; the PROCESSOR -3 V with the ground
        // intake's rollers out, 0.5 s)
        if c.score && self.algae && matches!(self.pose, Pose1678::Net | Pose1678::Processor) && self.ascore <= 0.0 { self.ascore = 1e-4; }
        let mut ee_algae: Option<f32> = None;
        let mut rollers = 0.0f32;
        if algae_pose {
            let v = match self.pose {
                Pose1678::AlgaeReef(_) | Pose1678::AlgaeGround if !self.algae || self.since < 0.2 => EE_ALGAE_IN,
                Pose1678::Net if self.ascore > 0.0 => EE_ALGAE_NET,
                Pose1678::Processor if self.ascore > PROC_T => 0.0,
                Pose1678::Processor if self.ascore > 0.0 => EE_ALGAE_PROC,
                _ => EE_ALGAE_HOLD,
            };
            ee_algae = Some(v);
            if self.pose == Pose1678::AlgaeGround && !self.algae { rollers = ROLLERS_IN; }
            if self.pose == Pose1678::Processor && self.ascore > 0.0 && self.ascore <= PROC_T { rollers = ROLLERS_OUT; }
            if self.ascore > 0.0 {
                self.ascore += io.dt;
                let t = if self.pose == Pose1678::Net { NET_T } else { PROC_T + PROC_STAY };
                if self.ascore > t { self.ascore = 0.0; self.algae = false; self.beam = false; self.adeb = 0.0; self.pose = Pose1678::Stow; }
            }
            if !self.algae && matches!(self.pose, Pose1678::AlgaeHold | Pose1678::Net | Pose1678::Processor) && self.ascore <= 0.0 { self.pose = Pose1678::Stow; }
        }
        // the rollers: intake, indexer, end effector (+: CORAL out of its mouth; ALGAE in)
        let (mut intake_w, mut index_w, mut ee_w) = (0.0f32, 0.0f32, 0.0f32);
        let scoring = matches!(self.pose, Pose1678::Level(_)) && self.coral;
        let c = if ee_algae.is_some() { Command { intake: false, score: false, ..c } } else { c };
        if c.score && scoring && self.eject <= 0.0 { self.eject = EJECT_T; self.out = 0.0; }
        if self.eject > 0.0 {
            // (as their code scores: out until its beam break's clear, then a moment more (L2/L3
            // longer), and it's done)
            self.eject -= io.dt;
            ee_w = ee_out(self.level);
            if !io.has(Z_CLAW, Kind::Coral) { self.out += io.dt; } else { self.out = 0.0; }
            if self.out > let_go(self.level) {
                self.eject = 0.0;
                self.coral = false;
                self.deb[0] = 0.0;
                self.spit = true;
                self.pose = Pose1678::Stow;
            }
        } else if self.clear > 0.0 {
            // (jammed: as their driver's spit does, everything runs backward a moment, spitting it back
            // out the intake to be taken again)
            self.clear -= io.dt;
            self.pose = Pose1678::Intake;
            intake_w = -4.0;
            index_w = -3.0;
            // (the end effector too: one jammed nose down in its claw is pushed back out to fall flat)
            ee_w = 1.5;
        } else if !self.coral && (c.intake && !c.algae_mode || self.indexed) {
            // (taking one in: the intake down while asked, the indexer and end effector running until
            // it's in the claw. At a CORAL STATION the intake is up (below) and its rollers run backward,
            // their tops turning in, carrying one dropped on them in over the bumper)
            if c.intake && !c.algae_mode { self.pose = Pose1678::Intake; intake_w = if io.near_station { -5.0 } else { 4.0 }; }
            index_w = 3.0;
            ee_w = -EE_IN;
        } else if self.coral {
            ee_w = -EE_HOLD;
        }
        // (tucking after scoring, the end effector runs out until it's swung back down past -45°, as
        // their code's does)
        if self.spit {
            if io.q("pivot") < -45.0 * d || self.coral { self.spit = false; } else { ee_w = ee_out(self.level); }
        }
        // (a CORAL just taken: the intake and indexer run backward a second, once it's lifted out of
        // the indexer, spitting out any other one)
        if self.exhaust > 0.0 && self.coral {
            self.exhaust -= io.dt;
            if !io.has(Z_INDEX, Kind::Coral) { intake_w = -4.0; index_w = -2.4; }
        } else { self.exhaust = 0.0; }
        // (a CORAL in the indexer that hasn't reached the end effector in two seconds is jammed)
        if self.indexed && !self.coral && self.clear <= 0.0 { self.jam += io.dt; } else { self.jam = 0.0; }
        if self.jam > JAM_T { self.jam = 0.0; self.clear = 0.25; }
        if self.pose == Pose1678::Intake && (!c.intake || self.coral) && self.clear <= 0.0 { self.pose = Pose1678::Stow; }
        // (one lost (not let go): tucked again, ready for another)
        if !self.coral && self.eject <= 0.0 && matches!(self.pose, Pose1678::Level(_)) { self.pose = Pose1678::Stow; }
        let [mut i, mut h, mut p] = self.joints_for(self.pose);
        // (to the REEF's ALGAE: out at REEF_PREP till the elevator's at its height, then in)
        if matches!(self.pose, Pose1678::AlgaeReef(_)) && !self.algae && (io.q("stage") + io.q("carriage") - h).abs() > 0.03 { p = REEF_PREP * d; }
        // (to the NET: round the back at 30 in, then up)
        if self.pose == Pose1678::Net && (io.q("pivot") - NET_Q * d).abs() > 8.0 * d { h = NET_PREP_H * IN; }
        // (at a CORAL STATION, front first (their robot backs up to one and takes it straight into the
        // end effector, which this one can't from its front): the intake up out of the way of one
        // sliding off the chute, and the claw lifted clear of the tray, where it drops in, till one's
        // in the indexer; one in the tray where the claw comes back down is first run forward out of
        // its way, then the claw comes down and it's fed back into it)
        let station = io.near_station && !self.coral && self.pose == Pose1678::Intake;
        let sweep = io.has(Z_SWEEP, Kind::Coral);
        if station { i = 1.4; }
        if station && (!self.indexed || sweep) { h = h.max(STATION_H); }
        if station && sweep { index_w = -2.0; }
        let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
        let now = io.q("stage") + io.q("carriage");
        let at = io.q("pivot");
        let down = now < hand + 0.05 && (at - HANDOFF).abs() < 0.3;
        // (their motion planner: the end effector swings round, out of the range it's clear of the
        // robot in (50°-105°, up), only with the elevator up clear of the robot: going up it waits on
        // the elevator; coming down the elevator waits up there on it)
        let hc = |x: f32| (50.0 * d..=105.0 * d).contains(&x);
        // (taking one up from the handoff, it goes to its hold first, as their code does once it has
        // one: the elevator up to its hold height, then the end effector swung up, and only then on to
        // a level)
        let swing = self.coral && p > 50.0 * d && at < 50.0 * d;
        if swing { h = h.min(HOLD_H); }
        // (a joint held mid-move (their planner hasn't sent it on yet) is stopped where its profile
        // brings it to rest: told to stay where it is now, it ran past and came back)
        let hold_p = io.joint("pivot").stopping();
        // (their MotionPlanner.safePivotAndElevatorToPosition: before the end effector swings out of
        // the range it's clear in, ensureAlgaeDeployClearOut sends the ALGAE intake out to its clear
        // position (AlgaeDeployConstants.kClearPosition, 65 deg) and waits till it's near it (3 deg)
        // or past; elevatorClearLowUp / HighUp are near (1 in) or past 12 in / 18.608 in)
        let (low_up, high_up) = (now >= CLEAR_LOW - IN, now >= CLEAR_HIGH - IN);
        let moves = (at - p).abs() > 10.0 * d && !(hc(at) && hc(p));
        let deploy_clear_needed = if high_up { h < CLEAR_HIGH && moves } else if h >= CLEAR_HIGH { moves && !hc(at) } else { moves };
        let deploy_clear = io.q("algae") <= (PLANNER_CLEAR + 3.0) * d;
        if moves {
            h = h.max(if now > CLEAR_HIGH - 0.02 { CLEAR_HIGH } else { CLEAR_LOW });
            if !low_up { p = hold_p; }
        }
        if deploy_clear_needed && !deploy_clear {
            // (going down from high clear, the elevator waits at it; otherwise the end effector)
            if high_up { h = h.max(CLEAR_HIGH); } else { p = hold_p; }
        }
        // (and swings it only once the elevator's stopped: stopped short under the swing, a CORAL
        // held by its end is thrown out of the claw)
        if swing && (now - h).abs() > 0.01 { p = hold_p; }
        // (and out to L4 only once the elevator's past L4's clear height, holding it at its hold angle
        // till then)
        if p > 105.0 * d && (now < L4_CLEAR - 0.02 || at < (HOLD_Q - 5.0) * d) { p = HOLD_Q * d; }
        // (swinging a CORAL round the front, the intake stays down out of its way, as theirs does
        // while it exhausts)
        if self.coral && at < 20.0 * d && !down { i = 0.0; }
        if self.exhaust > 0.0 { i = 0.0; }
        // (every move on their MotionMagicExpo profiles: SPEEDS, as build() gives the joints)
        io.go("intake", i);
        io.go("stage", h / 2.0);
        io.go("carriage", h / 2.0);
        io.go("pivot", p);
        if std::env::var("DBG1678").is_ok() { eprintln!("pose {:?} coral {} indexed {} jam {:.2} clear {:.2} eject {:.2} out {:.2} w {:.1} {:.1} {:.1} h {:.2} p {:.0}", self.pose, self.coral, self.indexed, self.jam, self.clear, self.eject, self.out, intake_w, index_w, ee_w, now, at / d); }
        io.spin("intake", intake_w);
        io.spin("feed", index_w);
        io.spin("belt", index_w * 0.8);
        io.spin("funnel_r", index_w * 1.2);
        // (one lying across (its end seen out at the left side) can stall on the feed wheels, dragged
        // back at both ends: the left one runs out, its end going forward while the right one's goes
        // back, turning it)
        let across = io.has(Z_ACROSS, Kind::Coral) && !io.has(Z_HELD, Kind::Coral);
        io.spin("funnel_l", if across && index_w > 0.0 { -index_w * 0.8 } else { index_w });
        if let Some(v) = ee_algae { ee_w = -v / 6.0 * EE_IN; }
        io.spin("ee", ee_w);
        // (one motor turns both: its volts, ALGAE in +; the CORAL's surface speed EE_IN at their 6 V)
        let v = if let Some(v) = ee_algae { v } else { -ee_w / EE_IN * 6.0 };
        if v > 11.0 { self.spun += io.dt; } else { self.spun = 0.0; }
        io.volts("ee_algae", v.clamp(-12.0, 12.0));
        // (their ALGAE intake out over the bumper at L1 (55°), its rollers running softly out along their
        // tops, out till the robot's backed off the REEF, as their code keeps it, so a CORAL let out
        // onto it is laid into the trough. Here one let out at L1 falls clear of it into the trough)
        let at_l1 = self.pose == Pose1678::Level(1);
        if at_l1 { self.l1 = 0.0; } else if self.l1 >= 0.0 { self.l1 += io.dt; }
        let out = at_l1 || (self.l1 >= 0.0 && self.l1 < 2.0 && io.reef_gap < 0.6);
        if !out { self.l1 = -1.0; }
        // (the ALGAE: deployed to take one off the ground; at the PROCESSOR clear (40 deg) while the end
        // effector comes down, then 70)
        if self.lifting && (self.pose != Pose1678::AlgaeHold || ((io.q("pivot") - ALGAE_HOLD_Q * d).abs() < 3.0 * d && (io.q("stage") + io.q("carriage") - ALGAE_HOLD_H * IN).abs() < 0.01)) { self.lifting = false; }
        self.proc_in = self.pose == Pose1678::Processor && (io.q("pivot") - PROC_Q * d).abs() < 3.0 * d && (io.q("stage") + io.q("carriage") - self.joints_for(Pose1678::Processor)[1]).abs() < 0.02;
        let deploy = match self.pose {
            Pose1678::AlgaeGround if !self.algae => Some(DEPLOY),
            // (as their algaeIntakeToHold does: the end effector up to its hold first, then the
            // ground intake stowed: stowed at once it swings up through the ALGAE)
            Pose1678::AlgaeHold if self.lifting => Some(DEPLOY),
            Pose1678::Processor => Some(if (io.q("pivot") - PROC_Q * d).abs() > 5.0 * d { DEPLOY_CLEAR } else { DEPLOY_PROC }),
            _ => None,
        };
        if let Some(a) = deploy {
            io.go("algae", a * d);
            io.spin("algae", rollers / 12.0 * ROLLERS_FULL);
        } else {
            io.go("algae", if out { 55.0 * d } else { 90.0 * d });
            // (L1: their softCoralScore runs them at AlgaeRollerConstants.kSoftL1Spit, 3.5 V)
            io.spin("algae", if out && (self.eject > 0.0 || !self.coral) { 3.5 / 12.0 * ROLLERS_FULL } else { 0.0 });
        }
        // (out to its clear position while the end effector needs it out of its way, its rollers
        // as they were)
        if deploy_clear_needed {
            let a = deploy.unwrap_or(if out { 55.0 } else { 90.0 }).min(PLANNER_CLEAR);
            io.go("algae", a * d);
        }
        if std::env::var("DBG1678A").is_ok() { eprintln!("  algae {} seen {} pose {:?} ascore {:.2} h {:.2} q {:.0}", self.algae, io.has(Z_ALGAE, Kind::Algae), self.pose, self.ascore, io.q("stage") + io.q("carriage"), io.q("pivot").to_degrees()); }
    }
    fn holding(&self) -> (bool, bool) { (self.coral, self.algae && self.beam) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.indexed }
    // (the REEF with its back; the ALGAE off the carpet with the ground intake at its back, and spat
    // out of the back into the PROCESSOR; into the NET forward, over its front: each one way only,
    // as their PivotConstants' angles have it (kL1-kL4Score, kReefIntake, kProcessorScore, kNetScore))
    fn sides(&self, at: crate::robot::At) -> crate::robot::Sides { if at == crate::robot::At::Net { crate::robot::Sides::Front } else { crate::robot::Sides::Back } }
    fn processor_gap(&self) -> f32 { if self.proc_in { 0.0 } else { 0.4 } }
    // (at the NET, its middle where their code shoots from: distanceFromMidlineNetScore, 34 in off
    // the midline, its front in under the BARGE's side)
    fn net_gap(&self) -> f32 { 34.0 * crate::field::IN - crate::field::barge::DEPTH / 2.0 - HALF - crate::robot::BUMPER_T }
    // (off the carpet, lined up so the ball comes up into the mouth's middle, `ALGAE_Z` to its right;
    // at the REEF, its middle on the face's, as their auto-align puts it (FieldLayout
    // .getAlgaeReefIntakePose: no offset across), the ALGAE met by the wheels on their side of the mouth)
    fn algae_side(&self) -> f32 { if self.pose == Pose1678::AlgaeGround { ALGAE_Z } else { 0.0 } }
    // (close, so one sliding off the chute drops in over the intake into the tray; at 7 cm, in the
    // middle of a run of gaps that work. GAP sets it, to measure others)
    fn station_gap(&self) -> f32 { std::env::var("GAP").ok().and_then(|x| x.parse().ok()).unwrap_or(0.07) }
    fn standoff(&self) -> f32 {
        if !self.coral && matches!(self.pose, Pose1678::AlgaeReef(_)) { return ALGAE_STANDOFF; }
        // (its pivot is where it is: the robot stands off the face as far as puts the CORAL there)
        let (q, x, _) = level_aim(self.level);
        (x - held_at(q).0).max(0.0)
    }
}

/// Each joint's top speed and acceleration (rad or m, per s): the elevator's two stages, the end
/// effector's pivot, the CORAL intake, the ALGAE intake. Every one runs MotionMagicExpoVoltage
/// (MotorIOTalonFX, FOC), whose profile is the response of Phoenix 6's default Expo kV and kA (0.12 V
/// per turn/s, 0.1 V per turn/s/s, in mechanism turns: at most 100 turns/s and 120 turns/s/s) capped
/// by the cruise velocity where they set one, as far as the motors can follow it:
///   - the elevator: 2 Kraken X60, ElevatorConstants.kGearing 3:1 to a drum the converter has carry
///     the carriage 2.125 in x pi = 6.68 in a turn; kCruiseVelocity 20 turns/s, 3.39 m/s (their motors
///     could do 32); the Expo's 120 turns/s/s from rest (20.3 m/s/s; 16 at speed), within what its
///     120 A stator limits give their sim's 27 lb carriage (32 up); half of each per stage;
///   - the end effector's pivot: a Kraken X44, PivotConstants.kGearing (48/10)(64/18)(48/18) = 45.5;
///     cruise 2 turns/s (12.6 rad/s, of 2.7 free); its 60 A stator / 30 A supply limits on their
///     sim's 0.112 kg m^2 (and a CORAL) allow some 250 rad/s/s;
///   - the CORAL intake: a Kraken X60, CoralDeployConstants.kGearing 40:1 (cruise 7 turns/s, past its
///     2.4 free): 90% of free, 13.7 rad/s; on their sim's 0.605 kg m^2, 120 A stator and 40 A supply:
///     some 100 rad/s/s;
///   - the ALGAE intake: a Kraken X44, AlgaeDeployConstants.kGearing (62/8)(68/18)(15/9) = 48.8: 90%
///     of free, 14.2 rad/s; on their sim's 0.132 kg m^2 at 40 A supply: some 300 rad/s/s
const SPEEDS: [(f32, f32); 5] = {
    const TAU: f32 = std::f32::consts::TAU;
    const STAGE_V: f32 = 20.0 * 2.125 * IN * std::f32::consts::PI / 2.0;
    [
        (STAGE_V, 10.2),
        (STAGE_V, 10.2),
        (2.0 * TAU, 250.0),
        (0.9 * 5800.0 / 60.0 / 40.0 * TAU, 100.0),
        (0.9 * 7368.0 / 60.0 / ((62.0 / 8.0) * (68.0 / 18.0) * (15.0 / 9.0)) * TAU, 300.0),
    ]
};

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
    let [(stage_v, stage_a), _, (pivot_v, pivot_a), (intake_v, intake_a), (algae_v, algae_a)] = SPEEDS;
    let joints = vec![
        Joint::new("intake", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(INTAKE_PIVOT[0], INTAKE_PIVOT[1], 0.0), Rotation::IDENTITY), -0.1, 1.45, intake_v, intake_a, 1.4),
        Joint::new("stage", JointKind::Slide(Vector::Y), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], 0.0, 0.0), Rotation::IDENTITY), 0.0, STAGE, stage_v, stage_a, hand / 2.0),
        Joint::new("carriage", JointKind::Slide(Vector::Y), Parent::Link(1), Pose::IDENTITY, 0.0, STAGE, stage_v, stage_a, hand / 2.0),
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Link(2), Pose::from_parts(Vector::new(0.0, PIVOT[1], 0.0), Rotation::IDENTITY), -230.0 * d, 150.0 * d, pivot_v, pivot_a, HANDOFF),
        // (their ALGAE intake, at the robot's back: from back level (0°) up; stowed straight up)
        Joint::new("algae", JointKind::Turn(-Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(ALGAE_PIVOT[0], ALGAE_PIVOT[1], 0.0), Rotation::IDENTITY), 20.0 * d, 90.0 * d, algae_v, algae_a, 90.0 * d),
    ];
    let mut parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)> = Vec::new();
    let roll = |axis: Vector, c: Vector, r: f32, k: f32| Roller::about(axis, c, r, 0.0, k);
    let cyl_z = |half: f32, r: f32, c: Vector| ColliderBuilder::cylinder(half, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2)));
    // the intake (its link's frame: the robot's, from the pivot, deployed): a CORAL comes in under the
    // star roller, over the low roller and the flex wheels, under the squish wheels, onto the tray
    let at = |x: f32, y: f32| Vector::new(x - INTAKE_PIVOT[0], y - INTAKE_PIVOT[1], 0.0);
    {
        // (a heuristic: their rollers' layout read from the CAD left a CORAL wedged under the robot's
        // front, so the rollers are laid out as 5940's proven intake, on the same size frame; the
        // intake drawn is 1678's)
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
        // (a ramp from among the flex wheels (its front edge 1.4 cm under their tops, so a CORAL
        // rolls off them onto it: one coming end first, its end only a few mm over the edge, was
        // stopped dead by it) up over the bumper to the tray)
        let (x0, y0, x1, y1) = (0.48f32, 0.125f32, 0.37f32, TRAY);
        let slope = (y1 - y0).atan2(x1 - x0);
        let n = Vector::new(-slope.sin(), slope.cos(), 0.0) * if slope.cos() < 0.0 { -1.0 } else { 1.0 };
        parts.push((Parent::Link(0), ColliderBuilder::cuboid(((x1 - x0).powi(2) + (y1 - y0).powi(2)).sqrt() / 2.0 + 0.005, 0.006, 0.30)
            .position(Pose::from_parts(at((x0 + x1) / 2.0, (y0 + y1) / 2.0) - n * 0.006, Rotation::from_rotation_z((y1 - y0).atan2(x1 - x0) + std::f32::consts::PI))).material(Material::Polycarbonate), None));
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
    // (the slick floor on back to the feed wheels: its top a little under the belt's and its front
    // edge tucked under it, so a CORAL's end rides off the belt onto it; an edge square to a CORAL's
    // end, even one it clears by a few mm, stops it dead)
    parts.push((Parent::Chassis, ColliderBuilder::round_cuboid(0.297, 0.003, 0.167, 0.003).translation(Vector::new(0.07, TRAY - 0.0015 - 0.006, 0.0)).material(Material::Polycarbonate), None));
    for s in [1.0f32, -1.0] {
        // (the funnel walls: belts running in toward the flex wheels, the right one reaching further
        // forward, so a CORAL coming in across has its right end caught first and dragged round)
        let (a, b) = if s > 0.0 { (Vector::new(0.36, 0.0, 0.21), Vector::new(0.16, 0.0, 0.10)) } else { (Vector::new(0.30, 0.0, -0.16), Vector::new(0.16, 0.0, -0.10)) };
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
    // climb a wall and flip out; along the funnel walls, ahead of where a held CORAL's end lies at
    // the handoff (one lifted crooked caught its end under them). Open down the middle, where one
    // from the station drops in)
    for s in [1.0f32, -1.0] {
        let (x0, x1) = (0.24, 0.36);
        parts.push((Parent::Chassis, ColliderBuilder::cuboid((x1 - x0) / 2.0, 0.004, 0.05).translation(Vector::new((x0 + x1) / 2.0, TRAY + 2.0 * CORAL_OR + 0.03 + 0.004, s * 0.15)).material(Material::Polycarbonate), None));
    }
    // (low walls on back to the claw's stop at the handoff, as its guides: thick, out from their faces)
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.07, 0.05, 0.012).translation(Vector::new(-0.07, TRAY + 0.05, s * 0.102)).material(Material::Polycarbonate), None));
    }
    // the elevator: its fixed uprights (stage 0, on the chassis), stage 1 and the carriage, at the
    // robot's right; nothing of them in a CORAL's way
    // (its rails, at the robot's right)
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.09, 0.5, 0.012).translation(Vector::new(PIVOT[0], 0.53, -0.152)), None));
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.05, 0.5, 0.012).translation(Vector::new(0.0, 0.53, -0.17)), None));
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.05, 0.1, 0.03).translation(Vector::new(0.0, PIVOT[1], -0.15)), None));
    // the end effector (its frame: the pivot's, x out along its arm): the claw at the arm's end, a
    // CORAL's inner end in it between its 2 in flex wheels (40A) and a plate, between side guides,
    // against a stop; the rest of the CORAL out past it; the ALGAE squish wheels on its arms; all on
    // one motor (+: CORAL out of its mouth, ALGAE in)
    {
        let (hx, hy) = (HELD[0], HELD[1]);
        // (the stop's face, the claw's mouth)
        let (ya, yc) = (hy - 0.15, hy - 0.15 + CLAW);
        // (the wheels sprung up into the CORAL: at the handoff they ride through the tray's floor
        // (slotted), so a CORAL's end coming back climbs onto them, and squeeze it against the plate)
        for y in [ya + 0.045, yc - 0.045] {
            let c = Vector::new(0.392, y, 0.0);
            parts.push((Parent::Link(3), cyl_z(0.045, 0.025, c), Some(("ee", roll(-Vector::Z, c, 0.025, 2500.0).press(Vector::X).travel(0.012).tread(Material::Tpe(45))))));
        }
        // (the far side: a plate. Modeled as a belt run with the wheels (a heuristic: wheels against a
        // plate grip a CORAL by friction the wheels' motor works against, which this gives without the
        // drag of a plate a CORAL comes in along). Sprung, resting 3 mm into a CORAL's way, pushed
        // back by one coming in; bent away at the mouth)
        let px = hx - CORAL_OR + 0.003;
        let (y0, y1) = (ya - 0.006, yc);
        let plate = Roller::belt(Vector::Y, 0.0, 8000.0).press(-Vector::X).travel(0.006).tread(Material::Polycarbonate);
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.006, (y1 - y0) / 2.0, 0.05).translation(Vector::new(px - 0.006, (y0 + y1) / 2.0, 0.0)), Some(("ee", plate))));
        let fl = 0.6f32;
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.006, 0.04, 0.05).position(Pose::from_parts(Vector::new(px - 0.006 - 0.04 * fl.sin(), y1 + 0.04 * fl.cos(), 0.0), Rotation::from_rotation_z(fl))), Some(("ee", plate))));
        // (side guides along the claw, flared where it comes in: they keep it from twisting as the arm
        // swings; the flare turns a CORAL coming in a little crooked straight)
        for s in [1.0f32, -1.0] {
            let (ya, yb) = (ya - 0.006, yc - 0.05);
            // (thick, out from their faces: the robot spinning swings a CORAL hard against one, and a
            // thin one it would push through)
            parts.push((Parent::Link(3), ColliderBuilder::round_cuboid(0.046, (yb - ya) / 2.0 - 0.004, 0.008, 0.0035).translation(Vector::new(hx + 0.01, (ya + yb) / 2.0, s * (CORAL_OR + GUIDE + 0.0075))).material(Material::Polycarbonate), None));
            // (the flare a wedge whose inner edge starts just inside the guide's face, so nothing
            // square faces a CORAL coming in)
            let zin = CORAL_OR + GUIDE - 0.004;
            let mut wedge = Vec::new();
            for x in [hx + 0.01 - 0.046, hx + 0.01 + 0.046] {
                for (y, z) in [(yb - 0.012, zin - 0.002), (yb + 0.05, zin + 0.035), (yb - 0.012, zin + 0.006), (yb + 0.05, zin + 0.043)] { wedge.push(Vector::new(x, y, s * z)); }
            }
            parts.push((Parent::Link(3), ColliderBuilder::convex_hull(&wedge).unwrap().material(Material::Polycarbonate), None));
        }
        // (the claw's floor on the wheels' side, along the CORAL's inner end: at the handoff it lies
        // under the tray's floor, through its slot, so a CORAL coming back rides the tray in over it;
        // lifted, the CORAL drops onto it and rests on it and the wheels)
        // (its end toward the mouth a ramp, a CORAL's end coming back riding up onto it)
        {
            let (t0, ya, yb) = (hx + CORAL_OR + 0.008, ya - 0.006, yc - 0.026);
            let mut floor = Vec::new();
            for z in [-0.055f32, 0.055] {
                for (x, y) in [(t0, ya), (t0, yb - 0.035), (t0 + 0.009, yb), (t0 + 0.012, ya), (t0 + 0.012, yb)] { floor.push(Vector::new(x, y, z)); }
            }
            parts.push((Parent::Link(3), ColliderBuilder::convex_hull(&floor).unwrap().material(Material::Polycarbonate), None));
        }
        // (the stop at its inner end, across the whole of its end: a corner of its end past the
        // stop's edge, it twists round the stop out of the claw)
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(CORAL_OR + 0.02, 0.006, CORAL_OR + 0.02).translation(Vector::new(hx, ya - 0.006, 0.0)), None));
        // (the ALGAE side, from their CAD (End Effector, "Rembrandts style"; the photo of their robot
        // shows the same): the end effector's mouth on its other side from a CORAL, a C of two plates
        // whose ends hold the ALGAE between them: at one end a shaft along the claw (`SHAFT`) with
        // a 3 in 40A wheel at each plate, on the CORAL wheels' motor at 6:1; at the other a 7/8 in
        // bar between the plates. The ALGAE sits in the mouth, bulging out of it, squeezed across
        // between the wheels and the bar; the wheels running in roll it deeper in, against the bar)
        let along = claw(1.0, 0.0, 0.0);
        let turn = Rotation::from_rotation_z(SHAFT - std::f32::consts::FRAC_PI_2);
        // (the wheels: their tread gives toward the ALGAE's middle in its seat)
        let (wn, wz) = (WHEELS[1], WHEELS[2]);
        let press = (claw(0.0, wn - ALGAE_SEAT[1], 0.0) + Vector::new(0.0, 0.0, wz - ALGAE_Z)).normalize();
        for d in [WHEELS[0], WHEELS[0] + WHEEL_GAP] {
            let c = claw(d, wn, wz);
            parts.push((Parent::Link(3), ColliderBuilder::cylinder(0.0127, ALGAE_WHEEL_R).position(Pose::from_parts(c, turn)), Some(("ee_algae", roll(-along, c, ALGAE_WHEEL_R, 3000.0).press(press).travel(0.02).tread(Material::Tpe(40)).motor(MotorKind::KRAKEN_X44, EE_ALGAE_RATIO, 1.0).limits(80.0, 60.0)))));
        }
        // (their shaft between them, a 1/2 in hex in a 1 1/8 in spacer tube: what the ALGAE rests on
        // between the wheels, which stand out of it into the ALGAE)
        // (turning with them: an ALGAE wrapped round it is driven by it too, its surface slower)
        let c = claw(WHEELS[0] + WHEEL_GAP / 2.0, wn, wz);
        parts.push((Parent::Link(3), ColliderBuilder::cylinder(WHEEL_GAP / 2.0 - 0.0127, HUB_R).position(Pose::from_parts(c, turn)), Some(("ee_algae", roll(-along, c, HUB_R, 0.0).tread(Material::Aluminium).motor(MotorKind::KRAKEN_X44, EE_ALGAE_RATIO, 1.0).limits(80.0, 60.0)))));
        // (the bars across the plates' ends, along the claw: the far one the ALGAE's other side)
        for (i, (n, z)) in [BAR_FAR, BAR_NEAR].into_iter().enumerate() {
            let cb = ColliderBuilder::round_cuboid(0.112, 0.0085, 0.0080, 0.003).position(Pose::from_parts(claw(WHEELS[0] + WHEEL_GAP / 2.0, n, z), turn * Rotation::from_rotation_z(std::f32::consts::FRAC_PI_2))).material(Material::Aluminium);
            if i == 0 {
                let c = claw(WHEELS[0] + WHEEL_GAP / 2.0, n, z);
                let pr = (claw(0.0, n - ALGAE_SEAT[1], 0.0) + Vector::new(0.0, 0.0, z - ALGAE_Z)).normalize();
                parts.push((Parent::Link(3), cb, Some(("ee_bar", roll(-along, c, 0.0115, BAR_K).press(pr).travel(BAR_GIVE).tread(Material::Aluminium)))));
            } else { parts.push((Parent::Link(3), cb, None)); }
        }
        // (the mouth's back, between the plates: the end effector's side plate, up to the near bar.
        // Here only on the ALGAE's side of the claw (n under 0, d short of the far plate): the claw
        // holding a CORAL here (a heuristic, not the CAD's) has its CORAL's inner end there)
        // (the end effector's body between the plates, under the mouth (their CAD: the arm's box, out to
        // z 0.05 across, n -0.06 to 0.1): what an ALGAE pulled deep into the mouth comes up against.
        // Short of the claw's CORAL (d past 0.3))
        {
            let (d0, d1, n0, n1, z0, z1) = (0.0f32, 0.24f32, -0.04f32, 0.10f32, -0.12f32, 0.05f32);
            parts.push((Parent::Link(3), ColliderBuilder::cuboid((n1 - n0) / 2.0, (d1 - d0) / 2.0, (z1 - z0) / 2.0).position(Pose::from_parts(claw((d0 + d1) / 2.0, (n0 + n1) / 2.0, (z0 + z1) / 2.0), turn)).material(Material::Aluminium), None));
        }
        // (the plates, either side of the ALGAE, outboard of the wheels: each a C, its bottom arm out
        // round the wheels' shaft, its back, its top arm out to the far bar; the ALGAE's sides meet
        // the arms' tips)
        for d in [WHEELS[0] - 0.025, WHEELS[0] + WHEEL_GAP + 0.025] {
            for (n0, n1, z0, z1) in PLATE {
                parts.push((Parent::Link(3), ColliderBuilder::round_cuboid(0.001, (n1 - n0) / 2.0 - 0.006, (z1 - z0) / 2.0 - 0.006, 0.006).position(Pose::from_parts(claw(d, (n0 + n1) / 2.0, (z0 + z1) / 2.0), turn * Rotation::from_rotation_z(std::f32::consts::FRAC_PI_2))).material(Material::Polycarbonate), None));
            }
        }
    }
    // their ALGAE intake (its frame: the robot's, from its pivot, level): a roller across the robot at
    // its arms' ends. Only a roller, which meets only the pieces: it reaches out over the
    // REEF's trough at L1
    {
        let c = Vector::new(-ALGAE_ARM, 0.0, 0.0);
        // (its arms give, up, as their position loop lets them: pinching an ALGAE against the bumper it
        // swings up a little rather than squeeze it out)
        parts.push((Parent::Link(4), cyl_z(0.29, ALGAE_ROLLER_R, c), Some(("algae", roll(Vector::Z, c, ALGAE_ROLLER_R, 1500.0).press(Vector::Y).travel(0.06).tread(Material::Tpe(60)).motor(MotorKind::KRAKEN_X44, ROLLERS_RATIO, 1.0).limits(80.0, 40.0)))));
        // (and on its pivot, across the robot, a row of 1.5 in rollers turning free: what an ALGAE fed
        // into the end effector rests on, over the bumper)
        parts.push((Parent::Link(4), cyl_z(0.33, 0.0185, Vector::ZERO).material(Material::Idler), None));
    }
    let zones = vec![
        // (held: only once it's in against the stop, square between the guides. One a little short of
        // it, crooked, would be lifted and swung half held, and twist out)
        Zone { on: Parent::Link(3), center: Vector::new(HELD[0], HELD[1], 0.0), half: Vector::new(0.04, 0.035, 0.04), ends: false },
        // (up over the feed wheels: one from the station leaning on them, its end down in the tray,
        // counts as in the indexer, so it's cleared as jammed and nothing's dropped on it)
        Zone { on: Parent::Chassis, center: Vector::new(0.12, cy + 0.04, 0.0), half: Vector::new(0.3, 0.1, 0.2), ends: false },
        // (a CORAL's end out at the tray's left side, ahead of the feed wheels: one lying across)
        Zone { on: Parent::Chassis, center: Vector::new(0.24, cy, -0.135), half: Vector::new(0.2, 0.06, 0.065), ends: true },
        // (where the claw comes down through, tipped back out of the way at a station)
        Zone { on: Parent::Chassis, center: Vector::new(-0.04, TRAY + 0.08, 0.0), half: Vector::new(0.16, 0.09, 0.12), ends: true },
        // (any of one still in the claw: its middle or an end)
        Zone { on: Parent::Link(3), center: Vector::new(HELD[0], HELD[1] - 0.15 + CLAW / 2.0, 0.0), half: Vector::new(0.05, CLAW / 2.0, 0.05), ends: true },
        // (an ALGAE in its seat)
        Zone { on: Parent::Link(3), center: claw(ALGAE_SEAT[0], BEAM_N, ALGAE_Z), half: Vector::new(0.15, 0.1, 0.12), ends: false },
    ];
    Build {
        team: "1678",
        name: "SubLime",
        frame: [2.0 * HALF, 2.0 * HALF],
        mass: 58.0,
        // (their GeneratedConstants: Kraken X60 (FOC), kDriveGearRatio 6.48, 1.94 in wheels, kSlipCurrent
        // 80 A (Phoenix 6's swerve sets it as the drive motors' stator limit), the supply left at the
        // Talon FX's 70 A; DriveConstants.kMaxSpeed (kSpeedAt12Volts, 5.91 m/s: the stick's full
        // scale, past what the motors reach) and kMaxAngularRate 2.75 pi rad/s)
        drive: DriveCfg { ratio: 6.48, wheel: 2.0 * 1.94 * 0.0254, stator: 80.0, supply: 70.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 5.91,
        max_omega: 2.75 * std::f32::consts::PI,
        joints,
        parts,
        zones,
        holds: vec![
            // (a CORAL in the claw: its flex wheels have its inner end against the plate, from where
            // that end comes onto the first of them (its middle CORAL_REACH out past where it's
            // held) in to the stop, and roll it out of the mouth the same way)
            Hold { touch: vec![vec!["ee"]], stop: Some(0.0), ..Hold::coral(Parent::Link(3), Vector::new(HELD[0], HELD[1], 0.0), Vector::Y,
                vec![Driver::new("ee", 1.0, -0.03, CORAL_REACH)]) },
            // (an ALGAE in the mouth: the wheels on their shaft roll it in between themselves and the
            // far bar, at nearly their surface's speed (ALGAE_GAIN), to its seat against the end
            // effector's body, where they stall on it (their velocity dip: the motor at its 80 A is
            // 186 N at the wheels, less than they grip a ball squeezed between the lips with); and
            // roll it back out until it's off them, its middle past where it just touches both lips)
            {
                let out = claw(0.0, -1.0, 0.0);
                Hold { touch: vec![vec!["ee_algae"]], gain: ALGAE_GAIN, grip: 400.0, accept: [0.10, 0.0], ..Hold::algae(Parent::Link(3), claw(ALGAE_SEAT[0], ALGAE_SEAT[1], ALGAE_Z), out,
                    vec![Driver::new("ee_algae", -1.0, -0.05, ALGAE_REACH)]) }
            },
        ],
        brain: Box::new(Citrus { pose: Pose1678::Stow, level: 4, eject: 0.0, out: 0.0, spit: false, exhaust: 0.0, coral: false, indexed: false, deb: [0.0; 2], jam: 0.0, clear: 0.0, l1: -1.0, algae: false, adeb: 0.0, since: 0.0, ascore: 0.0, beam: false, dip: 0.0, spun: 0.0, lost: 0.0, proc_in: false, lifting: false }),
    }
}
