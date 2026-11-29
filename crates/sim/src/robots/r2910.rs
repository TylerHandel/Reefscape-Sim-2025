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
/// on the wrist: where a held CORAL's middle is (along the channel), and a held ALGAE's
const CORAL_AT: f32 = 0.14;
/// how fast the CORAL wheels turn in holding one (pressing it against the back stop)
const HOLD: f32 = 0.3;
const ALGAE_AT: [f32; 2] = [0.16, CORAL_OR + 0.05 + 0.2064 - 0.02];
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

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose2910 { Stow, Ground, Station, Level(u8), AlgaeReef(bool), AlgaeGround, Net, Processor, AlgaeStow }

pub struct Spectre { pose: Pose2910, level: u8, eject: f32, coral: bool, algae: bool, gone: f32, deb: [f32; 2] }

/// a sensor read through a debounce, as the teams' code reads its beam breaks and CANranges: on
/// once it's been seen for 60 ms, off once it's been gone for 250 ms
fn debounce(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.06) || (!now && *t > 0.25) { *t = 0.0; now } else { was }
}

impl Spectre {
    fn joints_for(&self, p: Pose2910) -> [f32; 3] {
        let d = std::f32::consts::PI / 180.0;
        // (where a scoring CORAL's middle goes, robot frame, its bumpers at the REEF's face: the
        // BRANCH's tip is 0.48 m ahead; the CORAL along the BRANCH's line, just out from its tip)
        let tip_ahead = 0.50;
        let along = 0.19;
        match p {
            // (stowed: the arm up and the wrist inside the frame's perimeter, the intake pointing up
            // and a little back, a CORAL resting in it on its back stop)
            Pose2910::Stow => [1.05, 0.0, 95.0 * d - 1.05],
            Pose2910::AlgaeStow => [0.35, 0.0, -0.35],
            // (the intake level on the carpet ahead of the bumpers, its lip down on it)
            Pose2910::Ground => reach(0.90, -0.02, 0.0, 0.46, FLOOR - 0.026),
            // (facing the CORAL STATION, its intake's lip up in the opening, the channel in line with
            // the chute: the CORAL slides down the chute straight into it)
            Pose2910::Station => reach(0.50, 1.00, 55.0 * d, 0.36, FLOOR - 0.008),
            // (L1: the mouth over the trough, a hand above its lip, pointing steeply down into it)
            Pose2910::Level(1) => reach(0.52, 0.55, -50.0 * d, 0.50, 0.0),
            Pose2910::Level(l) => {
                let a = 35.0 * d;
                let h = match l { 2 => 31.875 * IN, 3 => 47.625 * IN, _ => 72.0 * IN };
                if l == 4 {
                    // (L4 is vertical: the CORAL held pointing down, over the pipe's top)
                    reach(tip_ahead, h + along + 0.02, -90.0 * d, CORAL_AT, 0.0)
                } else {
                    // (the BRANCH rises toward the robot: out from its tip is back and up)
                    reach(tip_ahead - along * a.cos(), h + along * a.sin(), -a, CORAL_AT, 0.0)
                }
            }
            // (an ALGAE on the REEF: low ones at about 0.87 m, high ones about 1.27 m, 0.15 m in
            // from the face)
            // (a little high: the wheels under it lift it off the BRANCHES it rests on)
            // (then, holding it, higher still: up and over the BRANCHES' rise as it's pulled out)
            Pose2910::AlgaeReef(high) => reach(0.66, if high { 1.27 } else { 0.87 } + if self.algae { 0.15 } else { 0.03 }, 0.0, ALGAE_AT[0], ALGAE_AT[1]),
            Pose2910::AlgaeGround => reach(0.75, 0.21, -25.0 * d, ALGAE_AT[0], ALGAE_AT[1]),
            // (the NET: up high by the BARGE, pointing up and out, shot over its edge into the NET)
            Pose2910::Net => [80.0 * d, EXT, -30.0 * d],
            // (the PROCESSOR: its ALGAE level with the opening, just short of it, to be spat in)
            Pose2910::Processor => reach(0.55, 0.42, 0.0, ALGAE_AT[0], ALGAE_AT[1]),
        }
    }
}

/// zones (on the wrist): a CORAL in the channel; one in its mouth; an ALGAE held
const Z_CORAL: usize = 0;
const Z_MOUTH: usize = 1;
const Z_ALGAE: usize = 2;

impl Brain for Spectre {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        self.coral = debounce(io.has(Z_CORAL, Kind::Coral), self.coral, &mut self.deb[0], io.dt);
        self.algae = debounce(io.has(Z_ALGAE, Kind::Algae), self.algae, &mut self.deb[1], io.dt);
        let mouth = io.has(Z_MOUTH, Kind::Coral);
        if let Some(l) = c.level {
            self.level = l;
            if self.algae {
                if l == 4 { self.pose = Pose2910::Net; } else if l == 1 { self.pose = Pose2910::Processor; }
            } else if self.coral {
                self.pose = Pose2910::Level(l);
            } else if l == 3 || l == 2 {
                self.pose = Pose2910::AlgaeReef(l == 3);
            }
        }
        // the wheels: (coral) horizontal and vertical wheels, (algae) the upper roller
        let (mut coral_w, mut algae_w) = (0.0f32, 0.0f32);
        if c.score {
            self.eject = 0.4;
        }
        if self.eject > 0.0 {
            self.eject -= io.dt;
            if self.algae || matches!(self.pose, Pose2910::Net | Pose2910::Processor) {
                algae_w = if self.pose == Pose2910::Net { -3.5 } else { -4.0 };
                coral_w = -algae_w;
            } else {
                coral_w = -3.5;
            }
        } else if c.intake && !c.algae_mode && !self.coral && !self.algae {
            self.pose = if io.near_station { Pose2910::Station } else { Pose2910::Ground };
            coral_w = 4.5;
        } else if c.intake && c.algae_mode && !self.algae && !self.coral {
            if !matches!(self.pose, Pose2910::AlgaeReef(_)) { self.pose = Pose2910::AlgaeGround; }
            // (an ALGAE rides over the horizontal wheels: they run backward to carry it in)
            algae_w = 3.5;
            coral_w = -3.5;
        } else if matches!(self.pose, Pose2910::AlgaeReef(_)) && !self.algae {
            // (picking ALGAE off the REEF: the wheels run as it's lined up)
            algae_w = 3.5;
            coral_w = -3.5;
        } else if !self.coral && mouth && matches!(self.pose, Pose2910::Level(_)) {
            // (just scored, its end still in the mouth: keep running it out while backing away)
            coral_w = -2.0;
        } else if !self.coral && mouth && matches!(self.pose, Pose2910::Level(_)) {
            // (just scored, its end still in the mouth: keep running it out while backing away)
            coral_w = -2.0;
        } else if self.coral {
            // (held: the wheels stopped grip it where it is (pulled back in if it's slipped out)
            coral_w = if mouth { 1.5 } else { HOLD };
        } else if self.algae {
            algae_w = 0.8;
            coral_w = -0.8;
        }
        // (a piece just taken: off the floor or the REEF to carry it)
        if self.coral && matches!(self.pose, Pose2910::Ground | Pose2910::Station) && !c.intake { self.pose = Pose2910::Stow; }
        // (off the REEF only once it's backed away, pulling it straight out of its cradle)
        if self.algae && matches!(self.pose, Pose2910::AlgaeGround | Pose2910::AlgaeReef(_)) && !c.intake && (self.pose == Pose2910::AlgaeGround || io.reef_gap > 0.35) { self.pose = Pose2910::AlgaeStow; }
        // (scored: back to stowed once it's gone)
        if !self.coral && !self.algae && self.eject <= 0.0 && matches!(self.pose, Pose2910::Level(_) | Pose2910::Net | Pose2910::Processor | Pose2910::AlgaeStow) {
            // (once it's backed off the REEF: folding the intake back at the REEF would hit what
            // it just scored)
            self.gone += io.dt;
            if self.gone > 0.3 && (io.reef_gap > 0.8 || self.gone > 4.0) { self.pose = Pose2910::Stow; }
        } else { self.gone = 0.0; }
        if !c.intake && matches!(self.pose, Pose2910::Ground | Pose2910::Station | Pose2910::AlgaeGround) { self.pose = Pose2910::Stow; }
        // (carrying a CORAL the arm moves gentler, as the teams tune it, so it isn't flung out)
        let slow = if self.coral { 0.6 } else { 1.0 };
        io.joint("pivot").slow = slow.max(0.8);
        io.joint("extend").slow = slow.max(0.8);
        io.joint("wrist").slow = slow;
        let [p, e, w] = self.joints_for(self.pose);
        io.go("pivot", p);
        io.go("extend", e);
        // (the arm's middle stage: a two-stage telescope's runs half as far)
        io.go("arm1", e / 2.0);
        io.go("wrist", w);
        io.spin("coral", coral_w);
        // (the funnel's belts: in while taking a CORAL in, out while flinging an ALGAE over them)
        let f = if algae_w < -2.0 { algae_w } else if coral_w > 2.0 && algae_w == 0.0 { coral_w } else { 0.0 };
        io.spin("funnel_l", f);
        io.spin("funnel_r", f);
        io.spin("algae", algae_w);
    }
    fn holding(&self) -> (bool, bool) { (self.coral, self.algae) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.algae }
}

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    let joints = vec![
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], PIVOT[1], 0.0), Rotation::IDENTITY), -25.0 * d, 100.0 * d, 4.2, 26.0, 1.05),
        Joint::new("extend", JointKind::Slide(Vector::X), Parent::Link(0), Pose::IDENTITY, 0.0, EXT, 3.2, 22.0, 0.0),
        Joint::new("wrist", JointKind::Turn(Vector::Z), Parent::Link(1), Pose::from_parts(Vector::new(ARM, WRIST_UP, 0.0), Rotation::IDENTITY), -200.0 * d, 230.0 * d, 11.0, 70.0, 95.0 * d - 1.05),
        // (the arm's middle stage, carried along with the end one: nothing on it but how it looks)
        Joint::new("arm1", JointKind::Slide(Vector::X), Parent::Link(0), Pose::IDENTITY, 0.0, EXT / 2.0, 1.6, 11.0, 0.0),
    ];
    let mut parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)> = Vec::new();
    // the arm: its outer tube (the pivot's link) and its stages (the extension's)
    parts.push((Parent::Link(0), ColliderBuilder::cuboid(ARM / 2.0 - 0.06, 0.035, 0.05).translation(Vector::new(ARM / 2.0 - 0.06, 0.0, 0.0)), None));
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(ARM / 2.0 - 0.1, 0.025, 0.04).translation(Vector::new(ARM / 2.0 - 0.03, 0.0, 0.0)), None));
    // (its end: a fork, either side of the intake, down to the wrist's pivot; the intake swings
    // between its tines)
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.03, -WRIST_UP / 2.0 + 0.03, 0.006).translation(Vector::new(ARM - 0.02, WRIST_UP / 2.0, s * 0.215)), None));
        parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.07, 0.02, 0.006).translation(Vector::new(ARM - 0.17, 0.0, s * 0.215)), None));
    }
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.015, 0.02, 0.215).translation(Vector::new(ARM - 0.22, 0.0, 0.0)), None));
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
            parts.push((Parent::Link(2), ColliderBuilder::cylinder(if x > 0.4 { 0.04 } else { 0.05 }, r).translation(c), Some(("coral", Roller::about(Vector::Y * s, c, r, give, k).press(Vector::Z * s)))));
        }
    }
    for x in [0.05f32, 0.17, 0.29, 0.41] {
        let r = 0.025;
        let c = Vector::new(x, CORAL_OR + r + 0.003, 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.06, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("coral", Roller::about(-Vector::Z, c, r, give, k).press(Vector::Y)))));
    }
    for s in [1.0f32, -1.0] {
        // (one side longer than the other: a CORAL squarely across the mouth meets the long one's
        // belt first, and it turns it)
        let flare = 0.5f32;
        let len = if s > 0.0 { 0.28 } else { 0.12 };
        let c = Vector::new(0.49 + len / 2.0 * flare.cos(), 0.0, s * (CORAL_OR + 0.03 + len / 2.0 * flare.sin()));
        // (each a belt running toward the mouth: a CORAL lying across the mouth has one end
        // dragged in, which turns it end-first)
        let belt = Roller::belt(-Vector::new(flare.cos(), 0.0, s * flare.sin()), 0.0, 2000.0).press(Vector::new(-flare.sin(), 0.0, s * flare.cos()));
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(len / 2.0, CORAL_OR + 0.01, 0.006).position(Pose::from_parts(c, Rotation::from_rotation_y(-s * flare))), Some((if s > 0.0 { "funnel_l" } else { "funnel_r" }, belt))));
    }
    // the back stop (the CORAL stops against it, unless the wheels run it out the back)
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.025, CORAL_OR + 0.02, HALF_W + 0.03).translation(Vector::new(-0.039, 0.0, 0.0)), None));
    // the side plates the wheels ride in, and up from them the arms of the ALGAE roller
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.25, 0.06, 0.004).translation(Vector::new(0.23, 0.01, s * (CORAL_OR + 0.075))), None));
        parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.03, 0.22, 0.004).translation(Vector::new(0.06, 0.28, s * 0.235)), None));
    }
    // (behind where an ALGAE sits, a plate between those arms: it stops there)
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.004, 0.17, 0.23).translation(Vector::new(ALGAE_AT[0] - crate::pieces::ALGAE_R - 0.012, ALGAE_AT[1] + 0.02, 0.0)), None));
    // the ALGAE roller over the intake: an ALGAE held between it and the horizontal wheels (axis -z:
    // positive pulls an ALGAE in, toward -x, along its underside)
    {
        let r = 0.04;
        let c = Vector::new(0.12, ALGAE_AT[1] + crate::pieces::ALGAE_R + r - 0.012, 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.17, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("algae", Roller::about(-Vector::Z, c, r, 0.025, 2500.0).press(Vector::Y)))));
    }
    // the front ALGAE roller, over the mouth: on a long sprung swing, an ALGAE coming in lifts it
    // (it helps pull it in); one going out is pinched under it and shot out
    {
        let r = 0.035;
        let c = Vector::new(ALGAE_AT[0] + 0.2, ALGAE_AT[1] + crate::pieces::ALGAE_R * 0.75 + r - 0.03, 0.0);
        parts.push((Parent::Link(2), ColliderBuilder::cylinder(0.15, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))), Some(("algae", Roller::about(-Vector::Z, c, r, 0.0, 900.0).press(Vector::new(0.5, 0.87, 0.0)).travel(0.09)))));
    }
    let zones = vec![
        Zone { on: Parent::Link(2), center: Vector::new(CORAL_AT, 0.0, 0.0), half: Vector::new(0.08, 0.04, 0.04), ends: false },
        Zone { on: Parent::Link(2), center: Vector::new(0.42, 0.0, 0.0), half: Vector::new(0.1, 0.07, 0.08), ends: false },
        // (an ALGAE seated between the rollers, not just touching them)
        Zone { on: Parent::Link(2), center: Vector::new(ALGAE_AT[0], ALGAE_AT[1], 0.0), half: Vector::new(0.06, 0.05, 0.08), ends: false },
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
        brain: Box::new(Spectre { pose: Pose2910::Stow, level: 4, eject: 0.0, coral: false, algae: false, gone: 0.0, deb: [0.0; 2] }),
    }
}
