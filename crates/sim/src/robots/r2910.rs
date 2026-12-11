//! 2910 Jack in the Bot, Spectre (2025 world champions), from their tech binder and CAD release:
//!   - a pivoting, telescoping arm: the pivot (3 Kraken X60, 120.83:1) low and back on an A-frame
//!     ("the offset pivot enables a stowed configuration with very low CG"), a two-stage cascade
//!     extension (3 Kraken X60, 6.28:1);
//!   - a wrist (Kraken X44, over 180 degrees) carrying the intake, which is also the scorer: a
//!     pass-through channel, open underneath, that takes a CORAL lengthwise between four vertical
//!     wheels (2 Kraken X44) under a row of horizontal wheels at its mouth (a Kraken X60), from the
//!     ground, the CORAL STATION or a mark, and puts it out either end; an upper compliant roller
//!     over the horizontal wheels takes an ALGAE (from the ground or the REEF) into the mouth with
//!     them. Every part where their CAD has it (build()); the intake rides just over the carpet.
//! A piece comes to those wheels by its contacts alone; once it's among them, what they do to it
//! is their hold (build()'s `holds`, robot.rs `Hold`): gripped as hard as they'd really grip it,
//! through the arm's real moves, rolled as they turn, and let go where they end.
//!
//! Its code follows theirs (github.com/FRCTeam2910/2025CompetitionRobot-Public: IntakeSubsystem,
//! Superstructure, ArmSubsystem, ArmPoseConstants, Constants):
//!   - the intake's states as their IntakeSubsystem's, each motor set in volts: collecting, all
//!     three in at 12 V (the vertical wheels at 5 V from the station); its back CANrange seeing the
//!     CORAL, all off (held, braked); both front side CANranges seeing one lying across the mouth,
//!     the left and right vertical wheels run against each other (+10 / -10 V) to turn it end first;
//!     held, kept between its front and back CANranges by a volt or so in or out; scored out the
//!     mouth at -12 V (L1 gently, -2.5 V and -1 V); an ALGAE taken and held with the horizontal
//!     wheels backward at 12 V, and thrown into the NET at +12 V;
//!   - the arm's poses theirs (their shoulder's zero, level forward, and their wrist's, the intake in
//!     line with the arm, are ours): stowed with the arm down and the intake folded up over it,
//!     carrying a CORAL with the arm up, L2-L4 scored over the back with the intake pointing where
//!     theirs points (and over the front, as their _FRONT poses, out through the channel's back,
//!     when the robot's front faces the REEF more: their RobotState's choice), the REEF's ALGAE
//!     taken with either end the same way, at the level the face's is at (theirs from its tag),
//!     L1 and the NET as theirs; its sequencing theirs (the extension in until the
//!     shoulder's within 40 degrees of its target, the shoulder upright before coming in from L4,
//!     the wrist short of 130 degrees until the extension's past 27 in) and its joints' speeds.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::IN;
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{At, Brain, Build, Driver, Hold, Io, Joint, JointKind, Parent, Side, Sides, Zone};
use crate::rollers::{MotorKind, Roller};

/// the arm's pivot (robot frame: x forward, y up), the arm's length retracted (pivot to wrist), the
/// extension's reach
const PIVOT: [f32; 2] = [-0.261, 0.324];
const ARM: f32 = 0.62;
const EXT: f32 = 1.4;
/// the wrist's pivot sits this far off the arm's line (the arm's +y; it hangs below), at the end of
/// the arm's tubes, which hang below the pivot's line, as in their CAD
const WRIST_UP: f32 = -0.16;
/// the intake on the wrist, as in their CAD (the wrist's frame: x along the channel, from the pivot
/// out to the mouth; y up from the channel to the motors): a channel open underneath, under the plate
/// the motors sit on, hanging below the wrist's pivot, out to the horizontal wheels at its mouth; the
/// four vertical wheels (two each side, one over the other, on vertical shafts) hold a CORAL between
/// them in it; the upper compliant roller over the mouth, on gussets either side; nothing behind the
/// channel (it passes through)
/// where a held CORAL's axis is in it (midway between the upper and lower vertical wheels, which
/// squeeze it a centimeter each, as compliant wheels do; just under the plate),
/// and its middle (out from under the back sensor to the front one, its ends either side of them)
const CH_Y: f32 = -0.1305;
const CORAL_AT: f32 = 0.21;
/// (and where it is in it carried to the REEF to score over the front: slid back into the channel,
/// whose back end then points down and forward, to where the vertical wheels hold its front half)
const FRONT_CORAL_AT: f32 = 0.06;
/// how far a CORAL's middle is rolled either way from there before the vertical wheels are off it
/// (m): in, until its front end's past them out the channel's back; out, until its back end's
/// come in between them at the mouth
const CORAL_BACK: f32 = 0.26;
const CORAL_OUT: f32 = 0.11;
/// how far off the channel's middle a CORAL under the horizontal wheels can be and still be taken
/// (m): what fits between the gussets either side of the mouth (0.152 m out, less its radius)
const MOUTH: f32 = 0.095;
/// how fast the intake turns a CORAL lying across its mouth end first (rad/s): a quarter turn in a
/// fifth of a second. Their side wheels are two durometers of AndyMark compliant wheel (green one
/// side, blue the other, their tech binder says so a CORAL across the mouth rotates in), and their
/// code runs the two sides against each other while both front side sensors see one
/// (INDEX_CORAL_RIGHT_FASTER). The rate is an estimate: no measurement of it is published
const CORAL_TURN: f32 = 8.0;
/// (so where its middle is as it leaves them out the back, and, scoring L4 over the front, how far
/// up the channel's line from the post's top that is: its lower end at the top)
const BACK_OUT_AT: f32 = CORAL_AT - CORAL_BACK;
const L4_FRONT_OVER: f32 = 0.17;
/// the vertical wheels (4 in compliant wheels): along the channel, either side of it, their heights,
/// their radius and half-thickness
const VW_X: f32 = 0.1395;
const VW_Z: f32 = 0.095;
const VW_Y: [f32; 2] = [-0.0875, -0.1735];
const VW_R: f32 = 0.056;
const VW_HALF: f32 = 0.0145;
/// the horizontal wheels over the mouth (the CORAL's) and the upper compliant roller over them (both
/// on the horizontal wheels' motor): their middles and radii
const HW: [f32; 3] = [0.2505, -0.0555, 0.0255];
const UR: [f32; 3] = [0.2775, 0.125, 0.025];
/// a held ALGAE's middle: in the mouth, against both (their code takes and holds one with them)
const ALGAE_AT: [f32; 2] = [0.4746, 0.0039];
/// how much faster than the horizontal wheels' surface an ALGAE between them and the upper roller
/// is rolled: its skin at each runs along the roller's at 0.39 of the ball's own speed (the angle
/// of each roller's tread to the line out between them), so with none slipping it'd leave at 2.54
/// of the wheels' surface speed, or 1.74 of the upper roller's, which its gearing runs slower: one
/// of them always slips, and it goes between the two
const ALGAE_GAIN: f32 = 2.0;
/// how far into the ball's skin the two rollers hold it (m): the dents they leave in it, stalled
const ALGAE_IN: f32 = 0.045;

/// The arm's joints for the wrist's reference point `at` (on the wrist's x axis, `e` along it) at
/// robot-frame (x, y), the wrist pointing `pitch` (rad, from forward, up +): pivot, extension, wrist
fn reach(x: f32, y: f32, pitch: f32, e: f32, up: f32) -> [f32; 3] {
    let (c, s) = (pitch.cos(), pitch.sin());
    // (the wrist's pivot: back from the point along the wrist's axis, and down off it by `up`)
    let wx = x - c * e + s * up;
    let wy = y - s * e - c * up;
    let (dx, dy) = (wx - PIVOT[0], wy - PIVOT[1]);
    // (the wrist's pivot is (ARM + extension, WRIST_UP) in the arm's frame)
    let len = (dx * dx + dy * dy - WRIST_UP * WRIST_UP).max(0.0).sqrt();
    let q = dy.atan2(dx) - WRIST_UP.atan2(len);
    [q, (len - ARM).clamp(0.0, EXT), pitch - q]
}

/// How much further than their setpoints the intake presses into a piece on the carpet (deg): the
/// wrist's nose down for a CORAL (GROUND_CORAL_STRAIGHT), the shoulder down for an ALGAE
/// (GROUND_ALGAE) (joints_for says why)
const GROUND_CORAL_BITE: f32 = 1.0;
const GROUND_ALGAE_PRESS: f32 = 5.0;

/// the intake's wheels' surface speed at 12 V (m/s): their code sets each motor's volts, and a
/// setting of v volts runs its wheels at v / 12 of it
const WHEEL: f32 = 4.5;

/// The horizontal wheels' and the upper roller's motor (their "top" motor), as their CAD (Intake &
/// Wrist V3) and code (IntakeIOPhoenix6) have it: a Kraken X60 on a Talon FX, run by voltage
/// requests (Phoenix 6's, FOC by default) with a 100 A stator and a 30 A supply current limit. Its
/// 9 T pinion drives a 40 T gear, whose shaft takes a #25 chain (10 T to 16 T, 40 links) to the
/// horizontal wheels' shaft, and a 24 T gear to a 28 T one whose shaft's 15 T 5 mm pulley belts
/// (105 T, 5 mm, over the 207 mm between the shafts: a pulley of 29 T at the other end) the upper
/// roller, turning the other way
const TOP_MOTOR: MotorKind = MotorKind::KRAKEN_X60_FOC;
const HW_RATIO: f32 = 40.0 / 9.0 * 16.0 / 10.0;
const UR_RATIO: f32 = -(40.0 / 9.0 * 28.0 / 24.0 * 29.0 / 15.0);
const TOP_STATOR: f32 = 100.0;
const TOP_SUPPLY: f32 = 30.0;
/// their IntakeConstants' thresholds for it (rotor rps, their ALGAE in negative): spun up, it has an
/// ALGAE once slowed to 20 rps, and holding one, still has it while under 70
const TOP_SPUN_UP_RPS: f32 = 80.0;
const TOP_SPUN_UP_A: f32 = 9.0;
const TOP_HAS_ALGAE_RPS: f32 = 20.0;
const TOP_HOLDING_RPS: f32 = 70.0;

/// The intake's states, as their IntakeSubsystem's: what each of its three motors (the horizontal
/// wheels', the left and the right vertical wheels') is set to, in volts
#[derive(Debug, Clone, Copy, PartialEq)]
enum Intake {
    Off,
    /// (COLLECTING_CORAL_STRAIGHT, and _FROM_STATION: the vertical wheels slower, as the chute
    /// feeds it)
    Collect,
    CollectStation,
    /// (INDEX_CORAL_RIGHT_FASTER: a CORAL lying across the mouth, both front side sensors seeing
    /// it: the vertical wheels run against each other (one side in, the other out), sliding it
    /// across the mouth and turning it, so it goes in end first)
    Turn,
    /// (HOLDING_CORAL_STRAIGHT: all off, the motors braked; and the INDEXING_CORAL_ states that
    /// keep it between its front and back sensors)
    Hold,
    IndexForward,
    IndexBackward,
    /// (EJECTING_CORAL_FORWARDS: out the mouth; EJECTING_CORAL_BACKWARDS: on through the channel
    /// and out its back, scoring over the robot's front; EJECTING_CORAL_L1_STRAIGHT: gently)
    EjectForward,
    EjectBackward,
    EjectL1,
    /// (COLLECTING_ALGAE and HOLDING_ALGAE: the horizontal wheels backward, full; out, full for the
    /// NET, a volt for the PROCESSOR)
    CollectAlgae,
    HoldAlgae,
    EjectAlgae,
    EjectProcessor,
}

impl Intake {
    /// (horizontal, left vertical, right vertical) volts, + in
    fn volts(self) -> [f32; 3] {
        match self {
            Intake::Off | Intake::Hold => [0.0, 0.0, 0.0],
            Intake::Collect => [12.0, 12.0, 12.0],
            Intake::CollectStation => [12.0, 5.0, 5.0],
            Intake::Turn => [12.0, 10.0, -10.0],
            Intake::IndexForward => [0.0, -1.0, -1.0],
            Intake::IndexBackward => [0.0, 1.5, 1.5],
            Intake::EjectForward => [-12.0, -12.0, -12.0],
            Intake::EjectBackward => [12.0, 12.0, 12.0],
            Intake::EjectL1 => [-1.0, -2.5, -2.5],
            // (COLLECTING_TOP_ALGAE_VOLTAGE, HOLDING_TOP_ALGAE_VOLTAGE and _HARDER_: all -12 V)
            Intake::CollectAlgae | Intake::HoldAlgae => [-12.0, 0.0, 0.0],
            // (EJECTING_TOP_ALGAE_VOLTAGE: 12 V, the motor slowing as it throws the ball)
            Intake::EjectAlgae => [12.0, 0.0, 0.0],
            // (EJECTING_PROCESSOR_TOP_ALGAE_VOLTAGE: a volt, the ball rolled out of the mouth into
            // the PROCESSOR's opening)
            Intake::EjectProcessor => [1.0, 0.0, 0.0],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose2910 { Stow, HoldCoral, Ground, Station, Level(u8), AlgaeReef(bool), AlgaeGround, HoldAlgae, Net, Processor }

pub struct Spectre {
    pose: Pose2910, level: u8, intake: Intake, eject: f32,
    /// told to score: to the level's pose once it's at the REEF
    raise: bool,
    /// a CORAL in (its back sensor has seen it, and it's not gone), an ALGAE held
    coral: bool, algae: bool,
    lost: f32, gone: f32,
    /// taking an ALGAE, whether the horizontal wheels' motor has spun up (so its slowing says it has
    /// one)
    allowed: bool,
    /// told to put an ALGAE in the NET or the PROCESSOR before the arm's got there: it will once it
    /// has (the driver lets it go once it's in place)
    pending: bool,
    /// the end it scores a CORAL on the REEF with: as their RobotState picks it
    /// (getClosestRotationToFaceNearestReefFace), its back if the robot's heading is within 90
    /// degrees of the one that puts its back to the nearest face, else its front; kept while the
    /// arm's out there
    side: Side,
}


/// their shoulder's zero: the arm down on its stop, as their CAD has it STOWED, 3.1 degrees over level
/// (our pivot's zero); and their wrist's then the channel level, as in the CAD (STOWED's 125 degrees
/// is the channel's 125 over level there)
const SHOULDER_ZERO: f32 = 3.1;

/// one of their ArmPoseConstants: (extension (in), shoulder (deg), wrist (deg)) as our joints (our
/// pivot's zero the arm level, forward; our wrist's the channel in line with the arm)
fn arm(ext: f32, shoulder: f32, wrist: f32) -> [f32; 3] {
    let d = std::f32::consts::PI / 180.0;
    [(shoulder + SHOULDER_ZERO) * d, ext * IN, (wrist - SHOULDER_ZERO) * d]
}

impl Spectre {
    fn joints_for(&self, p: Pose2910) -> [f32; 3] {
        let d = std::f32::consts::PI / 180.0;
        match p {
            // (STOWED: the arm down on its stop, the intake folded up over it pointing up and back,
            // all of it inside the frame's perimeter: their CAD's pose)
            Pose2910::Stow => arm(0.0, 0.0, 125.0),
            // (HOLD_CORAL_TELEOP: the arm up, the CORAL in the intake pointing up and back over the
            // robot, held between its vertical wheels)
            Pose2910::HoldCoral => arm(0.0, 70.5, 80.0),
            // (GROUND_CORAL_STRAIGHT, (0 in, 0, -2): the arm down on its stop, retracted, the intake
            // level just ahead of the bumpers, its lowest (the lower vertical wheels' undersides) 2 mm
            // off the carpet and its horizontal wheels' undersides 6 mm into the top of a CORAL lying
            // there: it goes in between its wheels until its end is against the bumper, under the back
            // sensor. Here the wrist a degree further down (the lower wheels' front edges on the
            // carpet, the horizontal wheels 4 mm lower): their compliant treads bite into the CORAL
            // where ours, a rigid roller on a stiff slide, gives way over it, and pressed only as
            // theirs are, at the horizontal wheels' true speed (2.2 m/s free, from their gearing),
            // ours let a CORAL lying across the mouth roll away ahead of them)
            Pose2910::Ground => arm(0.0, 0.0, -2.0 - GROUND_CORAL_BITE),
            // (facing the CORAL STATION, the channel in line with the chute: the CORAL slides down the
            // chute straight into it)
            // (their STATION_CORAL, 38 degrees, is for the robot turned to the station as their
            // driver snaps it; square to it, as here, the CORAL comes down the chute at 55)
            // (the mouth's underside, where a CORAL in the channel has its own, on the line of the chute's
            // floor, just short of the opening)
            Pose2910::Station => reach(0.44, 0.925, 55.0 * d, 0.29, CH_Y - CORAL_OR - 0.008),
            // (L1_CORAL_BASE: the arm low over the front, the intake pointing up and out over the
            // trough; the CORAL let out of it slowly, to fall in)
            Pose2910::Level(1) => arm(0.0, 35.0, -8.0),
            Pose2910::Level(l) if self.side == Side::Back => {
                // (over the back (they score out the robot's back unless turning to its front is
                // quicker, and always in auto): the intake pointing back and down at the BRANCH, as
                // L2/L3/L4_CORAL_BACK point it (shoulder + wrist: 229, 215 and 246 degrees, the BRANCH's
                // 35 degrees for L3, steeper for the others), the CORAL out its mouth onto the tip
                // (on our arm the joints come out within a few degrees and inches of theirs))
                let (h, pitch) = match l { 2 => (31.875 * IN, 229.0), 3 => (47.625 * IN, 215.0), _ => (72.0 * IN, 246.0) };
                let a = pitch * d;
                // (the BRANCH's tip, back from the robot's middle: 2.3 in out from the face, which
                // is the standoff and its half-length with bumpers away)
                let tip = self.standoff() + (16.75 + 2.34) * IN;
                // (the CORAL's middle that far back from the tip along it: its end just short of the
                // tip; at L4 further, its rim well over the pipe's top as the robot drives in under
                // it, arm up, from half a meter out)
                let along = if l == 4 { 0.23 } else { 0.17 };
                reach(-tip - a.cos() * along, h - a.sin() * along, a, CORAL_AT, CH_Y)
            }
            Pose2910::Level(l) => {
                // (over the front, when the robot's front faced the REEF more: as L2/L3_CORAL_FRONT,
                // the arm forward, the intake's mouth pointing up and back over the robot (shoulder +
                // wrist: 156 and 151 degrees), so its channel's back end points forward and down at
                // the BRANCH, and the CORAL put out through the channel's back (EJECT_CORAL_BACKWARDS)
                // onto the tip: placed as over the back, that end just short of the tip, along the
                // line their pose points it. The CORAL's where it's carried there, deep in the
                // channel (FRONT_CORAL_AT), not where it's taken in: carrying it, the channel's back
                // end points down and forward and it's slid back there.
                // L4_CORAL_FRONT (110.5 degrees): the channel's back end 70 degrees down at the post,
                // its line through the post's top; the CORAL, rolled back down the channel, leaves
                // the vertical wheels (BACK_OUT_AT) with its lower end at the top, the post in it)
                let (h, pitch) = match l { 2 => (31.875 * IN, 156.0), 3 => (47.625 * IN, 151.0), _ => (72.0 * IN, 110.5) };
                let a = pitch * d;
                let tip = self.standoff() + (16.75 + 2.34) * IN;
                let along = if l == 2 { 0.17 } else { 0.22 };
                if l == 4 { reach(tip + a.cos() * L4_FRONT_OVER, h + a.sin() * L4_FRONT_OVER, a, BACK_OUT_AT, CH_Y) }
                else { reach(tip + a.cos() * along, h + a.sin() * along, a, FRONT_CORAL_AT, CH_Y) }
            }
            // (an ALGAE on the REEF: L3_REEF_ALGAE_FRONT (24 in, 65.2, -70) and L2_REEF_ALGAE_FRONT
            // (11 in, 57.6, -65), held there all the time it's taken and backed away with: the intake
            // nearly level (4.8 and 7.4 degrees down), out over the face at their 18 in off the tag
            // (standoff), where a ball held at the mouth would be 0.82 / 0.79 m out from the
            // robot's middle; the one resting there is 0.60 m out, so the rollers press 20 cm into it,
            // its back against the REEF, until the motor stalls under it)
            // (over the back, their L3/L2_REEF_ALGAE_BACK, (24 in, 105, 112) and (7 in, 105, 100): the
            // arm up and back over the robot, the mouth pointing back and 37 and 25 degrees down at
            // the ball)
            Pose2910::AlgaeReef(true) if self.side == Side::Back => arm(24.0, 105.0, 112.0),
            Pose2910::AlgaeReef(false) if self.side == Side::Back => arm(7.0, 105.0, 100.0),
            Pose2910::AlgaeReef(true) => arm(24.0, 65.2, -70.0),
            Pose2910::AlgaeReef(false) => arm(11.0, 57.6, -65.0),
            // (GROUND_ALGAE, (0 in, 32, -85): the intake pointing down at one on the carpet against
            // the bumper, its rollers on its top and back, pressing 2-3 cm into it. Here the shoulder
            // 5 degrees lower (the rollers 6-8 cm further into it): pressed only as theirs is, the
            // soft ball rolls ahead of ours, the rollers spinning on it short of stalling, until it's
            // pushed into something)
            Pose2910::AlgaeGround => arm(0.0, 32.0 - GROUND_ALGAE_PRESS, -85.0),
            // (HOLD_ALGAE: the arm upright, the intake pointing up and forward, the ALGAE on its mouth)
            Pose2910::HoldAlgae => arm(0.0, 90.0, -20.0),
            // (NET_ALGAE_PREP: the arm upright and out, the intake pointing up and out over the
            // BARGE; then shooting, NET_ALGAE: out the rest of the way as it throws it, wheels full)
            Pose2910::Net => arm(if self.eject > 0.0 { 40.5 } else { 35.0 }, 90.0, -20.0),
            // (PROCESSOR_ALGAE: the arm level, the intake tipped up 25 degrees, the ALGAE out in
            // front at the opening's height (0.40 m), 0.34 m past the bumpers: theirs is lowered
            // there as it drives up, ours once it's stopped, short of the wall (processor_gap))
            Pose2910::Processor => arm(0.0, 0.0, 25.0),
        }
    }
}

/// zones (on the wrist), their four CANranges (build() places them); and an ALGAE held (their code
/// knows that by the horizontal wheels' motor slowing under it)
const Z_BACK: usize = 0;
const Z_FRONT: usize = 1;
const Z_FL: usize = 2;
const Z_FR: usize = 3;
const Z_ALGAE: usize = 4;
const Z_ALGAE_HELD: usize = 5;

impl Brain for Spectre {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        let (back, front) = (io.has(Z_BACK, Kind::Coral), io.has(Z_FRONT, Kind::Coral));
        let across = io.has(Z_FL, Kind::Coral) && io.has(Z_FR, Kind::Coral);
        // (their hasStraightCoral: either sensor)
        let straight = back || front;
        if back { self.coral = true; self.lost = 0.0; } else if straight { self.lost = 0.0; } else { self.lost += io.dt; if self.lost > 0.25 { self.coral = false; } }
        let algae_seen = io.has(if self.algae { Z_ALGAE_HELD } else { Z_ALGAE }, Kind::Algae);
        // (taking one, their IntakeSubsystem's COLLECT_ALGAE: it knows it has one by the horizontal
        // wheels' motor: once it's spun up (over 80 rps, drawing 9 A or less), it has it when it's
        // slowed to 20 rps under it, the ball pressed well into its wheels; then HOLD_ALGAE_HARDER
        // while the arm swings it to where it's going, and once there (their Superstructure's
        // holdingAlgae: the arm's reachedSetpoint) HOLD_ALGAE: it still has it while the motor's
        // slowed under 70 rps, read each loop as it is, with no debounce or filter in their code)
        let taking = matches!(self.pose, Pose2910::AlgaeReef(_) | Pose2910::AlgaeGround) && !self.algae;
        let top = io.load("top").unwrap_or_default();
        let set = ["pivot", "extend", "wrist"].iter().all(|j| io.there(j));
        // (off the REEF, their drive takes the intake in to the ALGAE only once the arm's at its pose
        // (Superstructure.intakeAlgaeFromReef: to its intermediate point until the arm's
        // reachedSetpoint), so the rollers meet the ball with the arm still. Here the arm can still be
        // on its way as it comes in: a stall then, the rollers pushed into the ball by the arm, not
        // yet pulling it into the mouth, isn't counted; they must spin up free again with the arm
        // there)
        let reef_moving = matches!(self.pose, Pose2910::AlgaeReef(_)) && !set;
        if taking && self.intake == Intake::CollectAlgae && !reef_moving {
            if !self.allowed { self.allowed = top.supply.abs() <= TOP_SPUN_UP_A && top.rps <= -TOP_SPUN_UP_RPS; }
            else if top.rps >= -TOP_HAS_ALGAE_RPS { self.algae = true; }
        } else { self.allowed = false; }
        if self.algae && self.eject <= 0.0 && self.intake == Intake::HoldAlgae && set && matches!(self.pose, Pose2910::HoldAlgae | Pose2910::Net | Pose2910::Processor) {
            self.algae = top.rps >= -TOP_HOLDING_RPS;
        }
        if let Some(l) = c.level {
            self.level = l;
            if self.algae {
                if l == 4 { self.pose = Pose2910::Net; } else if l == 1 { self.pose = Pose2910::Processor; }
            } else if self.coral {
                self.raise = true;
            } else if l == 3 || l == 2 {
                // (a REEF ALGAE: at the level the face's is at, whichever was pressed: their code
                // takes the level from the face's tag)
                self.pose = Pose2910::AlgaeReef(io.reef_algae_high);
            }
        }
        // (their code drives to the BRANCH first and moves the arm to score only once it's lined up
        // there, its camera on that side seeing the REEF's tag: here, once it's near the REEF; never
        // swinging the arm out while the robot's still turning to it)
        // (which end to the REEF: chosen afresh each step, as their periodic does, but kept once the
        // arm's out there scoring)
        if !matches!(self.pose, Pose2910::Level(_) | Pose2910::AlgaeReef(_)) { self.side = self.sides(At::Reef).pick(io.facing.reef); }
        if self.raise && self.coral && (io.reef_gap < 0.7 || self.level == 1) { self.pose = Pose2910::Level(self.level); }
        if !self.coral { self.raise = false; }
        // (and the face it's nearest now, until it's in at one: driven round the REEF, the arm
        // follows the faces' levels)
        if matches!(self.pose, Pose2910::AlgaeReef(_)) && !self.algae && io.reef_gap > 0.5 { self.pose = Pose2910::AlgaeReef(io.reef_algae_high); }
        // (an ALGAE let go only once the arm's where it puts it from, as their driver does: the
        // scripted one asks a set time after it's stopped, while ours, gentler with a ball than
        // their profiles, may still be on its way)
        if c.score && (self.coral || self.algae) { if self.algae && !set { self.pending = true; } else { self.eject = 1.0; } }
        if self.pending && set { self.pending = false; self.eject = 1.0; }
        if !self.algae { self.pending = false; }
        let algae_out = matches!(self.pose, Pose2910::Net | Pose2910::Processor);
        if self.eject > 0.0 {
            self.eject -= io.dt;
            // (until its sensors don't see it, and a moment more)
            if (algae_out && !algae_seen) || (!algae_out && !straight) { self.eject = self.eject.min(0.15); }
        }
        self.intake = if self.eject > 0.0 {
            if algae_out { if self.pose == Pose2910::Processor { Intake::EjectProcessor } else { Intake::EjectAlgae } }
            else if self.pose == Pose2910::Level(1) { Intake::EjectL1 } else if self.side == Side::Front && matches!(self.pose, Pose2910::Level(_)) { Intake::EjectBackward } else { Intake::EjectForward }
        } else if c.intake && !c.algae_mode && !self.coral && !self.algae {
            let station = io.near_station;
            self.pose = if station { Pose2910::Station } else { Pose2910::Ground };
            if back { Intake::Hold } else if across { Intake::Turn } else if station { Intake::CollectStation } else { Intake::Collect }
        } else if ((c.intake && c.algae_mode) || matches!(self.pose, Pose2910::AlgaeReef(_))) && !self.algae && !self.coral {
            if !matches!(self.pose, Pose2910::AlgaeReef(_)) { self.pose = Pose2910::AlgaeGround; }
            Intake::CollectAlgae
        } else if self.coral || straight {
            // (HOLDING_CORAL_STRAIGHT: seen by both, held; by the front one only, slid out toward the
            // mouth, back in (INDEX_CORAL_BACKWARD, as they also run it before scoring out the back,
            // here only until it's on the back stop again); by the back one only, out)
            // Going to score L2-L4 over the front, held where it is (their INDEX_CORAL_FORWARD, out
            // toward the mouth until the back one doesn't see it, here leaves it hanging out of the
            // vertical wheels on the horizontal ones, and the arm's swing down to the front poses
            // tips it out))
            if matches!(self.pose, Pose2910::Level(2..=4)) && self.side == Side::Front { Intake::Hold }
            else if front == back { Intake::Hold } else if back { Intake::IndexForward } else { Intake::IndexBackward }
        } else if self.algae { Intake::HoldAlgae } else { Intake::Off };
        // (a piece just taken: off the floor or the REEF to carry it)
        if self.coral && matches!(self.pose, Pose2910::Ground | Pose2910::Station) { self.pose = Pose2910::HoldCoral; }
        // (off the carpet at once (their intakeAlgaeFromGround: HOLD_ALGAE once it has it); off the
        // REEF, the arm kept where it took it while it backs straight out to their backout point,
        // 50 in off the tag (X_OFFSET_FROM_TAG_FOR_BACKOUT_INTAKING_ALGAE_INCHES), the ball pulled
        // out of its cradle between the BRANCHES, and only then up to hold it)
        if self.algae && matches!(self.pose, Pose2910::AlgaeGround | Pose2910::AlgaeReef(_)) && !c.intake && (self.pose == Pose2910::AlgaeGround || io.reef_gap > (50.0 - 16.75) * IN) { self.pose = Pose2910::HoldAlgae; }
        // (scored: back to stowed once it's gone)
        if !self.coral && !self.algae && self.eject <= 0.0 && matches!(self.pose, Pose2910::Level(_) | Pose2910::Net | Pose2910::Processor | Pose2910::HoldAlgae | Pose2910::HoldCoral) {
            // (once it's backed off the REEF: folding the intake back at the REEF would hit what
            // it just scored)
            self.gone += io.dt;
            if self.gone > 0.3 && (io.reef_gap > 0.8 || self.gone > 4.0) { self.pose = Pose2910::Stow; }
        } else { self.gone = 0.0; }
        if !c.intake && matches!(self.pose, Pose2910::Ground | Pose2910::Station | Pose2910::AlgaeGround) { self.pose = Pose2910::Stow; }
        if self.coral && self.pose == Pose2910::Stow { self.pose = Pose2910::HoldCoral; }
        if self.algae && self.pose == Pose2910::Stow { self.pose = Pose2910::HoldAlgae; }
        // (every move on their MotionMagic profiles (ArmConstants: one per joint, whatever it holds),
        // within their motors' speed: SPEEDS, as build() gives the joints)
        let [p, e, w] = self.joints_for(self.pose);
        // their arm's sequencing: the extension in until the shoulder's within 40 degrees of where
        // it's going; coming down from L4, the shoulder upright (75-91 degrees) before the
        // extension comes in; the wrist short of 130 degrees until it's out past 27 in
        let d = std::f32::consts::PI / 180.0;
        let (q, x) = (io.q("pivot"), io.q("extend"));
        let (mut tp, mut te) = (p, e);
        if x - e > 5.0 * IN && x >= 35.0 * IN {
            if q >= 93.0 * d { tp = 91.0 * d; te = x; } else if q <= 73.0 * d { tp = 75.0 * d; te = x; } else { tp = q; }
        } else if (p - q).abs() > 40.0 * d { te = 0.0; }
        let tw = if x <= 27.0 * IN { w.min(130.0 * d) } else { w };
        io.go("pivot", tp);
        io.go("extend", te);
        // (the arm's middle stage: a two-stage telescope's runs half as far)
        io.go("arm1", io.q("extend") / 2.0);
        io.go("wrist", tw);
        let [top, left, right] = self.intake.volts();
        // (the horizontal wheels and the upper roller on their motor, set in volts as theirs is: it
        // slows under what they grip; the vertical wheels at their volts' share of their speed)
        io.volts("top", top);
        io.spin("left", left / 12.0 * WHEEL);
        io.spin("right", right / 12.0 * WHEEL);
    }
    // (an ALGAE off the REEF: once it knows it has it, it backs out, as their intakeAlgaeFromReef
    // drives to its backout point once hasAlgae)
    fn holding(&self) -> (bool, bool) { (self.coral, self.algae) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.algae }
    // (at the REEF, either end: their poses have both for a CORAL, L2-L4_CORAL_FRONT and _BACK,
    // and for its ALGAE, L2/L3_REEF_ALGAE_FRONT and _BACK, chosen as their RobotState chooses
    // (`side`); L1 over the front only, as their scoreL1 (L1_CORAL_FRONT, turned to put its front
    // to the face). Off the carpet, the NET and the PROCESSOR, the front: one pose each
    // (GROUND_ALGAE, NET_ALGAE, PROCESSOR_ALGAE; the way their moveAlgaeToNetPosition and
    // moveAlgaeToProcessorPosition turn the robot doesn't swing the arm round). Once the arm's out
    // there, and backing off after, the end it chose)
    fn sides(&self, at: At) -> Sides {
        if at != At::Reef { return Sides::Front }
        if matches!(self.pose, Pose2910::Level(_) | Pose2910::AlgaeReef(_)) { return if self.side == Side::Back { Sides::Back } else { Sides::Front } }
        if self.coral && self.raise && self.level == 1 { return Sides::Front }
        Sides::Either
    }
    fn side(&self, at: At) -> Side { self.sides(at).pick(if self.side == Side::Back { -1.0 } else { 1.0 }) }
    // (driven up to the PROCESSOR: theirs with the arm already down, the ball poked into the
    // opening, bumpers to the wall; the scripted driver lowers ours only once it's there, so it
    // stops 35 cm off the wall, where the ball comes down in front of the opening, not onto the
    // wall over it, and rolls in from the mouth)
    fn processor_gap(&self) -> f32 { 0.35 }
    // (their drive-to-point targets, robot middle to the face's tag: 22 in to score L2-L4, 21 in for
    // the base of L1, 18 in for the REEF's ALGAE; less its half-length with bumpers, 16.75 in)
    fn standoff(&self) -> f32 {
        let to_tag = if !self.coral && matches!(self.pose, Pose2910::AlgaeReef(_)) { 18.0 } else if self.level == 1 { 21.0 } else { 22.0 };
        (to_tag - 16.75) * IN
    }
}

/// The shoulder's, the extension's and the wrist's top speeds and accelerations (rad or m, per s).
/// The accelerations are their MotionMagic profiles' (Constants.ArmConstants: the shoulder 600
/// deg/s/s, the extension 400 in/s/s, the wrist 4500 deg/s/s), and the top speeds theirs too (1000
/// deg/s, 200 in/s, 2000 deg/s) only where the motors can reach them: none can, and a Talon FX's
/// MotionMagicVoltage asks for no more than its 12 V give, so each runs at its motors' free speed
/// through its gearing, less a tenth for its load and the battery's sag:
///   - the shoulder: 3 Kraken X60 (FOC, 5800 rpm), SHOULDER_GEAR_RATIO (60/12)(60/16)(58/9) = 120.83:
///     288 deg/s free, 259 here;
///   - the extension: 3 Kraken X60, EXTENSION_GEAR_RATIO (32/16)(40/26)(50/20)(62/76) = 6.275 to a
///     16 T #25 sprocket (1.273 in), a two-stage cascade (x2): 1.275 in a motor turn, 123 in/s free,
///     111 here;
///   - the wrist: a Kraken X44 (FOC, 7368 rpm), WRIST_GEAR_RATIO (50/9)(38/12)(38/12) = 55.7: 793
///     deg/s free, 714 here
const SPEEDS: [(f32, f32); 3] = {
    const D: f32 = std::f32::consts::PI / 180.0;
    const TAU: f32 = std::f32::consts::TAU;
    // (a motor's turns a second at 90% of its free speed)
    const X60: f32 = 0.9 * 5800.0 / 60.0;
    const X44: f32 = 0.9 * 7368.0 / 60.0;
    [
        (X60 / ((60.0 / 12.0) * (60.0 / 16.0) * (58.0 / 9.0)) * TAU, 600.0 * D),
        (X60 / ((32.0 / 16.0) * (40.0 / 26.0) * (50.0 / 20.0) * (62.0 / 76.0)) * (0.25 * 16.0 * IN) * 2.0, 400.0 * IN),
        (X44 / ((50.0 / 9.0) * (38.0 / 12.0) * (38.0 / 12.0)) * TAU, 4500.0 * D),
    ]
};

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    let [(shoulder_v, shoulder_a), (extend_v, extend_a), (wrist_v, wrist_a)] = SPEEDS;
    let joints = vec![
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], PIVOT[1], 0.0), Rotation::IDENTITY), -25.0 * d, 110.0 * d, shoulder_v, shoulder_a, SHOULDER_ZERO * d),
        Joint::new("extend", JointKind::Slide(Vector::X), Parent::Link(0), Pose::IDENTITY, 0.0, EXT, extend_v, extend_a, 0.0),
        Joint::new("wrist", JointKind::Turn(Vector::Z), Parent::Link(1), Pose::from_parts(Vector::new(ARM, WRIST_UP, 0.0), Rotation::IDENTITY), -200.0 * d, 230.0 * d, wrist_v, wrist_a, (125.0 - SHOULDER_ZERO) * d),
        // (the arm's middle stage, carried along with the end one: nothing on it but how it looks)
        Joint::new("arm1", JointKind::Slide(Vector::X), Parent::Link(0), Pose::IDENTITY, 0.0, EXT / 2.0, extend_v / 2.0, extend_a / 2.0, 0.0),
    ];
    let mut parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)> = Vec::new();
    // the arm, as their CAD has it: its outer tube (the pivot's link), hanging below the pivot's
    // line, and the block at its end the stages run in; the inner stage (the extension's), out to the
    // wrist's pivot (the middle stage, between them, only drawn)
    parts.push((Parent::Link(0), ColliderBuilder::cuboid(0.325, 0.042, 0.038).translation(Vector::new(0.225, -0.136, 0.0)), None));
    parts.push((Parent::Link(0), ColliderBuilder::cuboid(0.05, 0.075, 0.054).translation(Vector::new(0.50, -0.15, 0.0)), None));
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.38, 0.05, 0.033).translation(Vector::new(0.28, -0.15, 0.0)), None));
    // the wrist's intake, every part where their CAD has it (the wrist's frame, as the consts say):
    // over the channel, the plate its motors sit on (thick, up into the motors over it, so a CORAL
    // flung against it as the arm whips round can't get through; its front 2 cm, under the CANranges
    // and just behind the horizontal wheels, which hang lower, left off: within the contacts' 2 cm
    // look-ahead it caught a CORAL's rim coming in under them), and over that the wrist's hub, its
    // plates and motors
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.0685, 0.0125, 0.152).translation(Vector::new(0.1315, -0.0575, 0.0)), None));
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.10, 0.055, 0.13).translation(Vector::new(0.08, -0.01, 0.0)), None));
    for s in [1.0f32, -1.0] {
        // (either side, under the plate: the posts at the channel's back, the brackets from them out
        // to the bottoms of the vertical wheels' shafts and the bar along the side there (the channel
        // open between them), and the gusset up to the upper roller)
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.0045, 0.0405, 0.005).translation(Vector::new(0.0695, -0.1105, s * 0.07)), None));
        let (a, b) = (Vector::new(0.072, -0.154, s * 0.066), Vector::new(0.152, -0.154, s * 0.099));
        let ab = b - a;
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(ab.length() / 2.0, 0.003, 0.007).position(Pose::from_parts((a + b) / 2.0, Rotation::from_rotation_y(-ab.z.atan2(ab.x)))).friction(0.1), None));
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.03, 0.003, 0.004).translation(Vector::new(0.13, -0.154, s * 0.148)), None));
        let gusset: Vec<Vector> = [(0.104f32, -0.051f32), (0.104, -0.066), (0.127, -0.070), (0.259, -0.075), (0.276, -0.06), (0.301, 0.125), (0.289, 0.146), (0.262, 0.144)]
            .iter().flat_map(|&(x, y)| [Vector::new(x, y, s * 0.152), Vector::new(x, y, s * 0.16)]).collect();
        parts.push((Parent::Link(2), ColliderBuilder::convex_hull(&gusset).expect("gusset"), None));
    }
    // the vertical wheels: each side's pair on its own motor (+z the right, -z the left), their axes
    // vertical (y), compliant: a CORAL between them (they squeeze one a centimeter each) pushes them
    // apart, a softer give than the horizontal wheels'
    let (k, give) = (8000.0, 0.0);
    for y in VW_Y {
        for s in [1.0f32, -1.0] {
            let c = Vector::new(VW_X, y, s * VW_Z);
            parts.push((Parent::Link(2), ColliderBuilder::cylinder(VW_HALF, VW_R).translation(c), Some((if s > 0.0 { "right" } else { "left" }, Roller::about(Vector::Y * s, c, VW_R, give, 2500.0).press(Vector::Z * s)))));
        }
    }
    // the horizontal wheels over the mouth (axis -z: positive pulls a CORAL under them in, toward
    // -x), and the upper compliant roller over them, on the same motor (TOP_MOTOR: an ALGAE in the
    // mouth against both, each pulls it in). Their treads' grip on a piece is set over the default:
    // both rollers are just behind the ball, its lines to them 15 and 32 degrees off the way they
    // pull it, so with it just touching them their friction pulls it in only past mu ~2.35
    // (cot of those angles); the skin wrapping them (sim::algae's wrap) doesn't change that, its
    // pieces' radial pulls cancelling either side. Pressed in deeper (the REEF, the carpet) the
    // angles open and it's pulled in until the motor stalls under it, as theirs does. So their
    // grip on the ball is 2.4, just past that (2.0 was enough only while the ball's friction was
    // taken along its slip, sim::algae, which let a roller pull it harder than mu F round itself).
    // (The horizontal wheels, which a CORAL passes under too, grip it, harder PVC, with the
    // default 1.4, which takes one off the carpet more surely (109 of 120 intakes over five solver
    // settings, 96 at 2.0); the upper roller, 2.0, as it was. The ball with GRIP: grip_algae.)
    // The upper roller rides on the link, not on a sprung slide as the horizontal wheels do: its
    // tread is far stiffer than the ball, and on a light sprung body the ball's rigid core, pulled
    // in by the stalled rollers, pushed it to the end of its travel and then passed round it, the
    // ball's middle at the roller, rattling until it rolled out over the top)
    const GRIP: f32 = 2.4;
    {
        let c = Vector::new(HW[0], HW[1], 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.149, HW[2]).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("top", Roller::about(-Vector::Z, c, HW[2], give, k).press(Vector::Y).grip_algae(GRIP).motor(TOP_MOTOR, HW_RATIO, 1.0).limits(TOP_STATOR, TOP_SUPPLY)))));
        let c = Vector::new(UR[0], UR[1], 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.149, UR[2]).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("top", Roller::about(-Vector::Z, c, UR[2], 0.0, 0.0).grip(2.0).grip_algae(GRIP).motor(TOP_MOTOR, UR_RATIO, 1.0).limits(TOP_STATOR, TOP_SUPPLY)))));
    }
    // their four CANranges, over the channel looking down into it (a CORAL under one, it sees it): the
    // back one and the front one along its middle, and two either side of the front one (both see a
    // CORAL lying across the mouth); a CORAL's under one if its middle is within its half-length of
    // it; and an ALGAE held (their code knows that by the horizontal wheels' motor slowing under it)
    let half = crate::pieces::CORAL_LEN / 2.0;
    // (the front side ones, 0.102 m either side, see a CORAL whose body is under them, within their
    // 27 degree cone, about a centimeter across at the CORAL: one lying across the mouth is seen by
    // both until it's slid 6 cm to a side. The zone sees a CORAL's end (2 cm in from it) or middle:
    // from where that end is just under the sensor out past the intake's side)
    const SIDE: (f32, f32) = ((0.072 + 0.25) / 2.0, (0.25 - 0.072) / 2.0);
    let zones = vec![
        Zone { on: Parent::Link(2), center: Vector::new(0.08, CH_Y, 0.0), half: Vector::new(half, 0.06, 0.04), ends: false },
        Zone { on: Parent::Link(2), center: Vector::new(0.201, CH_Y, 0.0), half: Vector::new(half, 0.06, 0.04), ends: false },
        Zone { on: Parent::Link(2), center: Vector::new(0.22, CH_Y, -SIDE.0), half: Vector::new(0.06, 0.07, SIDE.1), ends: true },
        Zone { on: Parent::Link(2), center: Vector::new(0.22, CH_Y, SIDE.0), half: Vector::new(0.06, 0.07, SIDE.1), ends: true },
        // (an ALGAE seated in the mouth, against both rollers, not just touching them)
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0] - 0.07, ALGAE_AT[1], 0.0), half: Vector::new(0.09, 0.08, 0.08), ends: false },
        // (held, it's held still while it's pressed down into the horizontal wheels, as it
        // rattles in them run full, and wherever it's rolled across the intake's width: their code
        // knows it by the wheels' motor slowing under it)
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0] - 0.06, ALGAE_AT[1] - 0.02, 0.0), half: Vector::new(0.11, 0.11, 0.16), ends: false },
    ];
    Build {
        team: "2910",
        name: "Spectre",
        frame: [27.0 * IN, 27.0 * IN],
        mass: 64.0,
        // (their Spectre config: Kraken X60 drive motors (FOC), DRIVE_GEAR_RATIO (54/12)(25/32)(30/15) =
        // 7.03, 1.95 in wheels, 100 A stator and 50 A supply limits; their top speed,
        // MAX_SPEED_METERS_PER_SECOND, 15 ft/s x (425/63) / 7.03 = 4.39 m/s, and turn, that over the
        // modules' radius (22.75 x 20.75 in): 11.2 rad/s)
        drive: DriveCfg { ratio: (54.0 / 12.0) * (25.0 / 32.0) * (30.0 / 15.0), wheel: 2.0 * 1.95 * 0.0254, stator: 100.0, supply: 50.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 4.39,
        max_omega: 11.2,
        joints,
        parts,
        zones,
        holds: vec![
            // (a CORAL in the channel: the four vertical wheels have it, cradled between the upper and
            // lower pairs, from where its end comes in between them (its middle 11 cm out past its
            // seat) to where its other end leaves them out the back. The horizontal wheels at the
            // mouth, a full row of flex wheels across its top, grip it as hard as the two side pairs
            // together while it's under them too: run slower than the side wheels, as their L1 has
            // them (a volt against two and a half), they hold it back, and it's let out at a walk. On
            // their own they hold nothing up (the channel's open underneath), so past the vertical
            // wheels it's let go, to drop from the mouth or fly from it as fast as it was going.
            // Forward they all roll it in. They have one that's between the side pairs, or under the
            // horizontal row anywhere across the mouth (MOUTH): the row rolls it back and the side
            // wheels, which give, center it; rolling one in off the carpet, the row has it from
            // where its end comes under it, its middle as far out again. One lying across the mouth
            // they turn end first (CORAL_TURN) before it goes in)
            Hold { touch: vec![vec!["left", "right"], vec!["top"]], accept: [MOUTH, 0.6], turn: CORAL_TURN, ..Hold::coral(Parent::Link(2), Vector::new(CORAL_AT, CH_Y, 0.0), Vector::X,
                vec![Driver::new("left", -1.0, -CORAL_BACK, CORAL_OUT), Driver::new("right", -1.0, -CORAL_BACK, CORAL_OUT), Driver::new("top", -1.0, -0.11, CORAL_OUT).share(2.0).take(CORAL_OUT)]) },
            // (an ALGAE in the mouth: the horizontal wheels and the upper roller, on their one motor,
            // have it once it's in between them, draw it in, squeezed into its skin (ALGAE_IN), and
            // stall on it there: their code knows a held ball by the motor slowed under it to 20 rps
            // (TOP_HAS_ALGAE_RPS), which at its 30 A supply limit is 1.7 N m at the motor, 480 N at
            // the wheels' surface. It's rolled along the line away from the pair of them, and, wedged
            // between two rollers turning against each other, faster than either's surface
            // (ALGAE_GAIN). Let out, its squeezed skin springs it out of them too: 3.5 m/s out of the
            // mouth at the NET with their 12 V, as it left by contact before (3.6); into the NET from
            // 3.3 to 4.3)
            {
                let out = Vector::new(ALGAE_AT[0] - (HW[0] + UR[0]) / 2.0, ALGAE_AT[1] - (HW[1] + UR[1]) / 2.0, 0.0).normalize();
                Hold { touch: vec![vec!["top"]], gain: ALGAE_GAIN, grip: 480.0 / ALGAE_GAIN, squeeze: ALGAE_IN, accept: [0.10, 0.0], ..Hold::algae(Parent::Link(2), Vector::new(ALGAE_AT[0], ALGAE_AT[1], 0.0) - out * ALGAE_IN, out, vec![Driver::new("top", 1.0, -0.15, ALGAE_IN + 0.01)]) }
            },
        ],
        brain: Box::new(Spectre { pose: Pose2910::Stow, level: 4, intake: Intake::Off, eject: 0.0, raise: false, coral: false, algae: false, lost: 0.0, gone: 0.0, allowed: false, pending: false, side: Side::Front }),
    }
}
