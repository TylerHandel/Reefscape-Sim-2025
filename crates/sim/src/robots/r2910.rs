//! 2910 Jack in the Bot, Spectre (2025 world champions), from their tech binder and CAD release:
//!   - a pivoting, telescoping arm: the pivot (3 Kraken X60, 120.83:1) low and back on an A-frame
//!     ("the offset pivot enables a stowed configuration with very low CG"), a two-stage cascade
//!     extension (3 Kraken X60, 6.28:1);
//!   - a wrist (Kraken X44, over 180 degrees) carrying the intake, which is also the scorer: a
//!     pass-through channel that takes a CORAL lengthwise between four vertical wheels (2 Kraken X44)
//!     over a row of horizontal wheels (a Kraken X60), from the ground, the CORAL STATION or a mark,
//!     and puts it out either end; an upper compliant roller over the horizontal wheels grips an
//!     ALGAE (from the ground or the REEF) against them.
//! The CORAL is held by those wheels alone, and leaves by them: nothing moves it but its contacts.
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
//!     theirs points, L1 and the NET as theirs; its sequencing theirs (the extension in until the
//!     shoulder's within 40 degrees of its target, the shoulder upright before coming in from L4,
//!     the wrist short of 130 degrees until the extension's past 27 in) and its joints' speeds.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::IN;
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{Brain, Build, Io, Joint, JointKind, Parent, Zone};
use crate::rollers::Roller;

/// the arm's pivot (robot frame: x forward, y up), the arm's length retracted (pivot to wrist), the
/// extension's reach
const PIVOT: [f32; 2] = [-0.261, 0.324];
const ARM: f32 = 0.62;
const EXT: f32 = 1.4;
/// the wrist's pivot sits this far off the arm's line (the arm's +y; it hangs below): folded back
/// under the arm the intake clears it, and reaching the carpet ahead the arm stays over the bumper
const WRIST_UP: f32 = -0.16;
/// on the wrist: where a held CORAL's middle is (along the channel), and a held ALGAE's (where the
/// soft ball sits, pulled down into the horizontal wheels and back against the plate behind it,
/// squashed by the ALGAE roller over it: lower than a whole ball laid across the wheels' tops,
/// SEAT, which is what the plate and the rollers are placed from)
const CORAL_AT: f32 = 0.14;
const ALGAE_AT: [f32; 2] = [0.13, 0.26];
const SEAT: [f32; 2] = [0.16, CORAL_OR + 0.05 + 0.2064 - 0.02];
/// the channel: half its width between the vertical wheels' faces, its floor and roof
const HALF_W: f32 = CORAL_OR + 0.006;
const FLOOR: f32 = -CORAL_OR;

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

/// the intake's wheels' surface speed at 12 V (m/s): their code sets each motor's volts, and a
/// setting of v volts runs its wheels at v / 12 of it
const WHEEL: f32 = 4.5;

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
    /// (EJECTING_CORAL_FORWARDS: out the mouth; EJECTING_CORAL_L1_STRAIGHT: gently)
    EjectForward,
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
            Intake::EjectL1 => [-1.0, -2.5, -2.5],
            Intake::CollectAlgae | Intake::HoldAlgae => [-12.0, 0.0, 0.0],
            // (theirs is 12 V: a velocity source here, the wheels would leave a 1 kg ball at their
            // free speed, where the real ones slow as they throw it; at 9 V's free speed it flies as
            // theirs does, over the BARGE into the middle of the NET)
            Intake::EjectAlgae => [9.0, 0.0, 0.0],
            // (theirs is a volt, the ball in the PROCESSOR's opening, the driver holding it there;
            // spat for the second ours is, 3 V carries it through)
            Intake::EjectProcessor => [3.0, 0.0, 0.0],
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
    lost: f32, gone: f32, deb: f32,
}

/// a sensor read through a debounce: on once it's been seen for 60 ms, off once it's been gone for
/// 250 ms
fn debounce(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.06) || (!now && *t > 0.25) { *t = 0.0; now } else { was }
}

/// one of their ArmPoseConstants: (extension (in), shoulder (deg), wrist (deg, from the arm)) as our
/// joints (their shoulder's zero is the arm level, forward, as our pivot's; their wrist's is the
/// intake in line with the arm, as ours)
fn arm(ext: f32, shoulder: f32, wrist: f32) -> [f32; 3] {
    let d = std::f32::consts::PI / 180.0;
    [shoulder * d, ext * IN, wrist * d]
}

impl Spectre {
    fn joints_for(&self, p: Pose2910) -> [f32; 3] {
        let d = std::f32::consts::PI / 180.0;
        match p {
            // (STOWED: the arm down level, the intake folded up over it pointing up and back, all of
            // it inside the frame's perimeter)
            Pose2910::Stow => arm(0.0, 0.0, 125.0),
            // (HOLD_CORAL_TELEOP: the arm up, the CORAL in the intake pointing up and back over the
            // robot, resting on its back stop)
            Pose2910::HoldCoral => arm(0.0, 70.5, 80.0),
            // (the intake level on the carpet ahead of the bumpers, its lip down on it)
            Pose2910::Ground => reach(0.90, -0.02, -2.0 * d, 0.46, FLOOR - 0.026),
            // (facing the CORAL STATION, its intake's lip up in the opening, the channel in line with
            // the chute: the CORAL slides down the chute straight into it)
            // (their STATION_CORAL, 38 degrees, is for the robot turned to the station as their
            // driver snaps it; square to it, as here, the CORAL comes down the chute at 55)
            Pose2910::Station => reach(0.50, 1.00, 55.0 * d, 0.36, FLOOR - 0.008),
            // (L1: their L1 poses are for a CORAL held across the intake (L1_CORAL_BASE), or
            // pointing it up and out (L1_CORAL_FRONT); held straight, as ours always is, those lay
            // it out past the trough onto the REEF's top. Here the intake's mouth just over the
            // trough, tipped 18 degrees down, the CORAL let out of it slowly to slide in)
            Pose2910::Level(1) => reach(0.42, 0.64, -18.0 * d, CORAL_AT, 0.0),
            Pose2910::Level(l) => {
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
                reach(-tip - a.cos() * along, h - a.sin() * along, a, CORAL_AT, 0.0)
            }
            // (an ALGAE on the REEF: low ones at 0.93 m, high ones 1.32 m, where the soft ball
            // settles on its face's pipes; the intake put where it sits in it, the wheels under it
            // pulling it in and off the BRANCHES)
            // (then, holding it, higher: up and over the BRANCHES' rise as it's pulled out)
            Pose2910::AlgaeReef(high) => reach(0.66, if high { 1.32 } else { 0.93 } + if self.algae { 0.15 } else { 0.0 }, 0.0, ALGAE_AT[0], ALGAE_AT[1]),
            Pose2910::AlgaeGround => reach(0.75, 0.21, -25.0 * d, SEAT[0], SEAT[1]),
            // (HOLD_ALGAE: the arm upright, the intake pointing up and forward, the ALGAE on it)
            Pose2910::HoldAlgae => arm(0.0, 90.0, -20.0),
            // (NET_ALGAE_PREP: the arm upright and out, the intake pointing up and out over the
            // BARGE; then shooting, NET_ALGAE: out the rest of the way as it throws it, wheels full)
            Pose2910::Net => arm(if self.eject > 0.0 { 40.5 } else { 35.0 }, 90.0, -20.0),
            // (PROCESSOR_ALGAE: the arm level, the intake tipped up 25 degrees, the ALGAE out in
            // front at the opening's height, driven up to it)
            Pose2910::Processor => arm(0.0, 0.0, 25.0),
        }
    }
}

/// zones (on the wrist), their four CANranges: the back one and the front one in the channel (a
/// CORAL's end in front of them: they see 7 cm), and two either side of the mouth, out past the
/// front vertical wheels (they see a CORAL lying across the mouth); and an ALGAE held (their code
/// knows that by the horizontal wheels' motor slowing under it)
const Z_BACK: usize = 0;
const Z_FRONT: usize = 1;
const Z_FL: usize = 2;
const Z_FR: usize = 3;
const Z_ALGAE: usize = 4;
/// (and, for the REEF's ALGAE, where one would be a level up or down: their code knows which level a
/// face's ALGAE is at from its tag; here, by seeing it there)
const Z_ALGAE_HELD: usize = 5;
const Z_ALGAE_UP: usize = 6;
const Z_ALGAE_DOWN: usize = 7;

impl Brain for Spectre {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        let (back, front) = (io.has(Z_BACK, Kind::Coral), io.has(Z_FRONT, Kind::Coral));
        let across = io.has(Z_FL, Kind::Coral) && io.has(Z_FR, Kind::Coral);
        // (their hasStraightCoral: either sensor)
        let straight = back || front;
        if back { self.coral = true; self.lost = 0.0; } else if straight { self.lost = 0.0; } else { self.lost += io.dt; if self.lost > 0.25 { self.coral = false; } }
        let algae_seen = io.has(if self.algae { Z_ALGAE_HELD } else { Z_ALGAE }, Kind::Algae);
        self.algae = debounce(algae_seen, self.algae, &mut self.deb, io.dt);
        if let Some(l) = c.level {
            self.level = l;
            if self.algae {
                if l == 4 { self.pose = Pose2910::Net; } else if l == 1 { self.pose = Pose2910::Processor; }
            } else if self.coral {
                self.raise = true;
            } else if l == 3 || l == 2 {
                self.pose = Pose2910::AlgaeReef(l == 3);
            }
        }
        // (their code drives to the BRANCH first and moves the arm to score only once it's lined up
        // there, its camera on that side seeing the REEF's tag: here, once it's near the REEF; never
        // swinging the arm out while the robot's still turning to it)
        if self.raise && self.coral && (io.reef_gap < 0.7 || self.level == 1) { self.pose = Pose2910::Level(self.level); }
        if !self.coral { self.raise = false; }
        if let Pose2910::AlgaeReef(high) = self.pose {
            if !self.algae && !high && io.has(Z_ALGAE_UP, Kind::Algae) { self.pose = Pose2910::AlgaeReef(true); }
            if !self.algae && high && io.has(Z_ALGAE_DOWN, Kind::Algae) { self.pose = Pose2910::AlgaeReef(false); }
        }
        if c.score && (self.coral || self.algae) { self.eject = 1.0; }
        let algae_out = matches!(self.pose, Pose2910::Net | Pose2910::Processor);
        if self.eject > 0.0 {
            self.eject -= io.dt;
            // (until its sensors don't see it, and a moment more)
            if (algae_out && !algae_seen) || (!algae_out && !straight) { self.eject = self.eject.min(0.15); }
        }
        self.intake = if self.eject > 0.0 {
            if algae_out { if self.pose == Pose2910::Processor { Intake::EjectProcessor } else { Intake::EjectAlgae } }
            else if self.pose == Pose2910::Level(1) { Intake::EjectL1 } else { Intake::EjectForward }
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
            if front == back { Intake::Hold } else if back { Intake::IndexForward } else { Intake::IndexBackward }
        } else if self.algae { Intake::HoldAlgae } else { Intake::Off };
        // (a piece just taken: off the floor or the REEF to carry it)
        if self.coral && matches!(self.pose, Pose2910::Ground | Pose2910::Station) { self.pose = Pose2910::HoldCoral; }
        // (off the REEF only once it's backed away, pulling it straight out of its cradle)
        if self.algae && matches!(self.pose, Pose2910::AlgaeGround | Pose2910::AlgaeReef(_)) && !c.intake && (self.pose == Pose2910::AlgaeGround || io.reef_gap > 0.35) { self.pose = Pose2910::HoldAlgae; }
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
        // (carrying a CORAL the arm moves a little gentler, as the teams tune it, so it isn't
        // flung out of the channel; an ALGAE gentler still (their code holds it harder while the
        // arm moves, HOLD_ALGAE_HARDER, at the same 12 V: here the grip is the rollers' friction
        // alone, and the wrist's full 4500 deg/s/s flings the soft ball out from between them),
        // but for the NET's throw, at full speed)
        let throwing = self.pose == Pose2910::Net && self.eject > 0.0;
        let slow = if self.coral { 0.8 } else if self.algae && !throwing { 0.6 } else { 1.0 };
        for j in ["pivot", "extend", "wrist"] { io.joint(j).slow = slow; }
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
        let [top, left, right] = self.intake.volts().map(|v| v / 12.0 * WHEEL);
        io.spin("top", top);
        io.spin("left", left);
        io.spin("right", right);
        // (the funnel's belts, off the front vertical wheels, at half their surface speed: one
        // lying nearly across isn't flung aside before they've turned it)
        io.spin("left_f", left * 0.5);
        io.spin("right_f", right * 0.5);
        // (the upper compliant roller, on the horizontal wheels' motor: its underside runs the
        // other way, so an ALGAE between them is carried by both)
        io.spin("algae", -top);
    }
    fn holding(&self) -> (bool, bool) { (self.coral, self.algae) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.algae }
    // (L2-L4 over its back, its pivot's side (and still, backing off once it's scored); L1 and the
    // ALGAE over its front)
    fn scores_back(&self) -> bool { matches!(self.pose, Pose2910::Level(2..=4)) || (self.raise && self.level >= 2) }
    // (driven up to the PROCESSOR, bumpers to the wall, its ALGAE in the opening)
    fn processor_gap(&self) -> f32 { 0.03 }
    // (their drive-to-point targets, robot middle to the face's tag: 22 in to score L2-L4, 21 in for
    // the base of L1, 18 in for the REEF's ALGAE; less its half-length with bumpers, 16.75 in)
    fn standoff(&self) -> f32 {
        let to_tag = if !self.coral && matches!(self.pose, Pose2910::AlgaeReef(_)) { 18.0 } else if self.level == 1 { 21.0 } else { 22.0 };
        (to_tag - 16.75) * IN
    }
}

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    // (each joint's top speed and acceleration their motion profiles': the shoulder 1000 deg/s and
    // 600 deg/s/s, the extension 200 in/s and 400 in/s/s, the wrist 2000 deg/s and 4500 deg/s/s)
    let joints = vec![
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], PIVOT[1], 0.0), Rotation::IDENTITY), -25.0 * d, 110.0 * d, 1000.0 * d, 600.0 * d, 0.0),
        Joint::new("extend", JointKind::Slide(Vector::X), Parent::Link(0), Pose::IDENTITY, 0.0, EXT, 200.0 * IN, 400.0 * IN, 0.0),
        Joint::new("wrist", JointKind::Turn(Vector::Z), Parent::Link(1), Pose::from_parts(Vector::new(ARM, WRIST_UP, 0.0), Rotation::IDENTITY), -200.0 * d, 230.0 * d, 2000.0 * d, 4500.0 * d, 125.0 * d),
        // (the arm's middle stage, carried along with the end one: nothing on it but how it looks)
        Joint::new("arm1", JointKind::Slide(Vector::X), Parent::Link(0), Pose::IDENTITY, 0.0, EXT / 2.0, 100.0 * IN, 200.0 * IN, 0.0),
    ];
    let mut parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)> = Vec::new();
    // the arm: its outer tube (the pivot's link) and its stages (the extension's), along the wrist's
    // pivot's line (as in their CAD: the tubes hang below the pivot), ending well short of the wrist
    // (its fork carries it): the intake folded back over the arm, as it scores over the back,
    // clears them
    parts.push((Parent::Link(0), ColliderBuilder::cuboid(0.2, 0.035, 0.05).translation(Vector::new(0.2, WRIST_UP, 0.0)), None));
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.165, 0.025, 0.04).translation(Vector::new(0.235, WRIST_UP, 0.0)), None));
    // (its end: a fork, either side of the intake, to the wrist's pivot; the intake swings between
    // its tines)
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.12, 0.02, 0.006).translation(Vector::new(ARM - 0.1, WRIST_UP, s * 0.215)), None));
    }
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.015, 0.02, 0.215).translation(Vector::new(ARM - 0.22, WRIST_UP, 0.0)), None));
    // the wrist's intake, along its x from the wrist (0) to its mouth: its floor, a smooth thick
    // plate (a thin one could slide into a CORAL's bore as a BRANCH does) and past it a ramped lip
    // down to the carpet; the vertical wheels in pairs either side of the channel, the front pair out
    // past the lip, squeezing a CORAL's sides a little (their treads give) to pull it in end first;
    // over the channel the horizontal wheels (axis -z: positive pulls in, toward -x, along its top);
    // past the front pair a funnel flaring out to steer a CORAL's end between them
    let (k, give) = (8000.0, 0.0);
    // (no roof: the horizontal wheels over the channel are its top)
    // (one wedge: flat under the channel, its front sloping down into the carpet's pile (a CORAL's
    // edge meets only the slope, never the lip's edge), no seam to catch on)
    {
        let hw = HALF_W + 0.03;
        let mut pts = Vec::new();
        for z in [-hw, hw] {
            for (x, y) in [(-0.02f32, FLOOR), (0.26, FLOOR), (0.46, FLOOR - 0.026), (0.46, FLOOR - 0.029), (0.26, FLOOR - 0.03), (-0.02, FLOOR - 0.03)] { pts.push(Vector::new(x, y, z)); }
        }
        parts.push((Parent::Link(2), ColliderBuilder::convex_hull(&pts).expect("floor").friction(0.12), None));
        // (under where a held CORAL sits, the plate it's built on: thick, so a CORAL flung against
        // the floor as the arm whips round can't get through it)
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.07, 0.03, hw).translation(Vector::new(0.05, FLOOR - 0.036, 0.0)), None));
    }
    for x in [0.06f32, 0.20, 0.34, 0.46] {
        for s in [1.0f32, -1.0] {
            // (the front pair bigger and softer: a CORAL's end pushes between them easily, and
            // they take it by its sides)
            let (r, k) = if x > 0.4 { (0.036, 900.0) } else { (0.024, k) };
            let c = Vector::new(x, 0.0, s * (CORAL_OR - 0.004 + r));
            // (each side its own motor: +z the right, -z the left)
            parts.push((Parent::Link(2), ColliderBuilder::cylinder(if x > 0.4 { 0.04 } else { 0.05 }, r).translation(c), Some((if s > 0.0 { "right" } else { "left" }, Roller::about(Vector::Y * s, c, r, give, k).press(Vector::Z * s)))));
        }
    }
    for x in [0.05f32, 0.17, 0.29, 0.41] {
        let r = 0.025;
        let c = Vector::new(x, CORAL_OR + r + 0.003, 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.06, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("top", Roller::about(-Vector::Z, c, r, give, k).press(Vector::Y)))));
    }
    for s in [1.0f32, -1.0] {
        // (one side longer than the other: a CORAL squarely across the mouth meets the long one's
        // belt first, and it turns it)
        let flare = 0.5f32;
        let len = if s > 0.0 { 0.28 } else { 0.12 };
        let c = Vector::new(0.49 + len / 2.0 * flare.cos(), 0.0, s * (CORAL_OR + 0.03 + len / 2.0 * flare.sin()));
        // (each a belt running toward the mouth, off its side's front vertical wheel (their intake
        // has none: these stand in for the reach of its front wheels, which take a CORAL off the
        // carpet at an angle): a CORAL lying across the mouth has one end dragged in, which turns it
        // end-first, and run against each other, as their code runs those wheels for one squarely
        // across, they turn it harder)
        let belt = Roller::belt(-Vector::new(flare.cos(), 0.0, s * flare.sin()), 0.0, 2000.0).press(Vector::new(-flare.sin(), 0.0, s * flare.cos()));
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(len / 2.0, CORAL_OR + 0.01, 0.006).position(Pose::from_parts(c, Rotation::from_rotation_y(-s * flare))), Some((if s > 0.0 { "right_f" } else { "left_f" }, belt))));
    }
    // the back stop (the CORAL stops against it), up past the horizontal wheels: upside down over
    // the back, a CORAL's end pressed on them can't ride up over it
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.025, CORAL_OR + 0.04, HALF_W + 0.03).translation(Vector::new(-0.039, 0.02, 0.0)), None));
    // the side plates the wheels ride in, and up from them the arms of the ALGAE roller
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.23, 0.06, 0.004).translation(Vector::new(0.21, 0.01, s * (CORAL_OR + 0.075))), None));
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.03, 0.22, 0.004).translation(Vector::new(0.06, 0.28, s * 0.235)), None));
    }
    // (behind where an ALGAE sits, a plate between those arms: it stops there)
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.004, 0.17, 0.23).translation(Vector::new(SEAT[0] - crate::pieces::ALGAE_R - 0.012, SEAT[1] + 0.02, 0.0)), None));
    // the ALGAE roller over the intake (the upper compliant wheels: a row of 70 mm wheels the
    // intake's 0.3 m width, as their CAD has it): an ALGAE held between it and the horizontal wheels
    // (axis -z: positive pulls an ALGAE in, toward -x, along its underside). On a long, soft swing
    // that rests 12 cm into where a whole ball would lie: a soft ball pushes it up most of that and
    // is squashed under it, 2-4 cm (20-40 N) as it's taken, 1-2 cm (15-20 N) held, however far
    // it's pulled down into the wheels below. Its tread a little less grippy than the treaded wheels': the plate behind the ball
    // (0.75 against its rubber) times the roller's grip under 1, so when the roller out-drives the
    // wheels the spinning ball can't climb the plate and out over it
    {
        let r = 0.035;
        let c = Vector::new(0.12, SEAT[1] + crate::pieces::ALGAE_R + r - 0.12, 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.15, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("algae", Roller::about(-Vector::Z, c, r, 0.0, 500.0).press(Vector::Y).travel(0.14).grip(1.15)))));
    }
    // the front ALGAE roller, over the mouth: on a long sprung swing, an ALGAE coming in lifts it
    // (it helps pull it in); one going out is pinched under it and shot out
    {
        let r = 0.035;
        let c = Vector::new(SEAT[0] + 0.2, SEAT[1] + crate::pieces::ALGAE_R * 0.75 + r - 0.03, 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.15, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("algae", Roller::about(-Vector::Z, c, r, 0.0, 900.0).press(Vector::new(0.5, 0.87, 0.0)).travel(0.09)))));
    }
    let zones = vec![
        // (the back and front CANranges: a CORAL on the back stop has an end in front of each; one
        // slid forward off it, only in front of the front one, and their code pulls it back in)
        Zone { on: Parent::Link(2), center: Vector::new(0.02, 0.0, 0.0), half: Vector::new(0.035, 0.07, 0.05), ends: true },
        Zone { on: Parent::Link(2), center: Vector::new(0.32, 0.0, 0.0), half: Vector::new(0.1, 0.07, 0.05), ends: true },
        // (the front left and right ones, out past the front wheels either side: both see a CORAL
        // only when it lies across the mouth)
        Zone { on: Parent::Link(2), center: Vector::new(0.56, 0.0, -0.13), half: Vector::new(0.1, 0.06, 0.05), ends: true },
        Zone { on: Parent::Link(2), center: Vector::new(0.56, 0.0, 0.13), half: Vector::new(0.1, 0.06, 0.05), ends: true },
        // (an ALGAE seated between the rollers, not just touching them)
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0], ALGAE_AT[1], 0.0), half: Vector::new(0.06, 0.05, 0.08), ends: false },
        // (held, it's held still while it's pressed down into the horizontal wheels, as it
        // rattles in them run full, and wherever it's rolled across the intake's width: their code
        // knows it by the wheels' motor slowing under it)
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0], ALGAE_AT[1] - 0.04, 0.0), half: Vector::new(0.08, 0.09, 0.16), ends: false },
        // (where one would be a level up or down, out ahead of the intake: their code knows it from
        // the face's tag as it drives up; seen here before the intake's under it)
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0] + 0.5, ALGAE_AT[1] + 0.40, 0.0), half: Vector::new(0.7, 0.12, 0.15), ends: false },
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0] + 0.5, ALGAE_AT[1] - 0.40, 0.0), half: Vector::new(0.7, 0.12, 0.15), ends: false },
    ];
    Build {
        team: "2910",
        name: "Spectre",
        frame: [27.0 * IN, 27.0 * IN],
        mass: 64.0,
        drive: DriveCfg { ratio: 6.75, wheel: 4.0 * 0.0254, stator: 80.0, supply: 60.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 4.5,
        max_omega: 11.0,
        joints,
        parts,
        zones,
        brain: Box::new(Spectre { pose: Pose2910::Stow, level: 4, intake: Intake::Off, eject: 0.0, raise: false, coral: false, algae: false, lost: 0.0, gone: 0.0, deb: 0.0 }),
    }
}
