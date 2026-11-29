//! 1678 Citrus Circuits (2025), from their public CAD release (Onshape): the intake, indexer,
//! elevator and end effector's pivot where that CAD puts them.
//!   - a full-width ground intake on a chain-driven pivot: a row of 5 in compliant stars in front over
//!     a 2 in roller, 5 in stars and 2.25 in compliant wheels over the ramp up onto the indexer;
//!   - an indexer ("Orbit" style) whose 3 in compliant wheels, on vertical shafts, close in to a
//!     CORAL's width and feed it back end first;
//!   - an elevator off to the robot's right at its back, its carriage carrying the end effector's
//!     pivot.
//! The end effector itself is a heuristic: how its CAD holds a CORAL couldn't be read with
//! confidence from the CAD alone, so it holds one the way 5940's does (across its arm, between a
//! wheel and a sprung plate, against a stop), sized to reach the BRANCHES from where its pivot is.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::reef;
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{Brain, Build, Io, Joint, JointKind, Parent, Zone};
use crate::rollers::Roller;

/// the frame's half length (29.5 in square)
const HALF: f32 = 0.375;
/// the intake's pivot (robot frame; its CAD pose is deployed)
const INTAKE_PIVOT: [f32; 2] = [0.141, 0.236];
/// the end effector's pivot with the elevator all the way down (robot frame); each stage's travel
const PIVOT: [f32; 2] = [-0.173, 0.524];
const STAGE: f32 = 0.72;
/// a held CORAL's middle in the end effector's frame (x out along its arm, y square to it; the
/// CORAL lies along y, its mouth end +y)
const HELD: [f32; 2] = [0.316, -0.08];
/// the indexer's floor (their CAD's is 0.148, level with the frame rails' tops; here 5 mm over the
/// frame's box, 0.15, so a CORAL rides the tray's belt and slick floors, not the frame box)
const TRAY: f32 = 0.155;
/// the end effector's angle (its arm from forward, up +) taking a CORAL off the tray: straight down
const HANDOFF: f32 = 1.5 * std::f32::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose1678 { Stow, Intake, Level(u8) }

pub struct Citrus { pose: Pose1678, level: u8, eject: f32, coral: bool, indexed: bool, gone: f32, deb: [f32; 2], jam: f32, clear: f32 }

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
    let d = std::f32::consts::PI / 180.0;
    let tip = -(HALF + crate::robot::BUMPER_T + 0.051);
    match l {
        4 => (180.0 * d, tip, reef::L4_TOP + 0.15 + 0.03),
        // (the arm tipped up 60° off straight back, the bumpers on the face: the CORAL slants 30° down
        // toward the REEF and runs out into the trough. Steeper, it runs out onto the trough's lip
        // and topples back off it, between the bumpers and the REEF)
        1 => { let q = 120.0 * d; (q, held_at(q).0, 0.78) }
        _ => {
            // (as steep as lets its pivot, where it is, reach out over the tip: the CORAL's axis
            // through the tip, its lower end carried over the tip coming in, so the tip doesn't
            // catch its wall; scoring lowers it onto the tip (PLACE) and then lets it go)
            let h = if l == 2 { reef::L2_TIP } else { reef::L3_TIP };
            let q = 165.0 * d;
            let a = (-q.sin(), q.cos());
            (q, tip - 0.13 * a.0, h - 0.13 * a.1 + PLACE)
        }
    }
}

/// How far scoring at L2/L3 lowers a CORAL onto the tip before letting it go, and how long that takes
const PLACE: f32 = 0.06;
const PLACE_T: f32 = 0.3;
/// How long the end effector runs out to let a CORAL go
const EJECT_T: f32 = 0.35;
/// The least height (robot frame) the end effector's pivot is lifted to swinging a CORAL round
const SWING: f32 = 0.70;
/// How long a CORAL can sit in the indexer before it counts as jammed
const JAM_T: f32 = 2.0;
/// The end effector's side guides: how far each stands off a CORAL held centered (wide: a guide
/// close to a CORAL coming in crooked catches its end)
const GUIDE: f32 = 0.03;

impl Citrus {
    /// intake angle, elevator height, pivot angle
    fn joints_for(&self, p: Pose1678) -> [f32; 3] {
        let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
        match p {
            // (ready for one: the end effector down at the tray's end)
            Pose1678::Stow => [1.4, hand, HANDOFF],
            Pose1678::Intake => [0.0, hand, HANDOFF],
            Pose1678::Level(l) => { let (q, _, y) = level_aim(l); [1.4, lift(q, y), q] }
        }
    }
}

/// zones: a CORAL held in the end effector; one in the indexer
const Z_HELD: usize = 0;
const Z_INDEX: usize = 1;
const Z_ACROSS: usize = 2;

impl Brain for Citrus {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        self.coral = debounce(io.has(Z_HELD, Kind::Coral), self.coral, &mut self.deb[0], io.dt);
        self.indexed = debounce(io.has(Z_INDEX, Kind::Coral), self.indexed, &mut self.deb[1], io.dt);
        if let Some(l) = c.level { self.level = l; if self.coral { self.pose = Pose1678::Level(l); } }
        // the rollers: intake, indexer, end effector (+: CORAL out of its mouth; ALGAE in)
        let (mut intake_w, mut index_w, mut ee_w) = (0.0f32, 0.0f32, 0.0f32);
        let places = matches!(self.pose, Pose1678::Level(2 | 3)) && self.coral;
        if c.score && self.eject <= 0.0 { self.eject = if places { PLACE_T + EJECT_T } else { EJECT_T }; }
        if self.eject > 0.0 {
            self.eject -= io.dt;
            // (lowering it onto the tip first, still held)
            ee_w = if self.eject > EJECT_T && places { -1.0 } else { 3.0 };
            // (let go: once it's out of the end effector it's gone, not still held for the sensor's
            // debounce, its wheel pulling it back in off the BRANCH or out of the trough)
            if self.eject <= 0.0 && !io.has(Z_HELD, Kind::Coral) { self.coral = false; self.deb[0] = 0.0; }
        } else if self.clear > 0.0 {
            // (jammed: as their code does, everything runs backward a moment, spitting it back out
            // the intake to be taken again)
            self.clear -= io.dt;
            self.pose = Pose1678::Intake;
            intake_w = -4.0;
            index_w = -3.0;
            // (the end effector too: one jammed nose down in its mouth is pushed back out to fall flat)
            ee_w = 1.5;
        } else if !self.coral && (c.intake && !c.algae_mode || self.indexed) {
            // (taking one in: the intake down while asked, the indexer and end effector running until
            // it's in the end effector. At a CORAL STATION the intake's rollers stand still: their tops
            // run out, and would fling one dropped on them back off the robot)
            if c.intake && !c.algae_mode { self.pose = Pose1678::Intake; intake_w = if io.near_station { 0.0 } else { 4.0 }; }
            index_w = 3.0;
            ee_w = -1.2;
        } else if self.coral {
            ee_w = -1.0;
        }
        // (a CORAL in the indexer that hasn't reached the end effector in a second and a half is
        // jammed)
        if self.indexed && !self.coral && self.clear <= 0.0 { self.jam += io.dt; } else { self.jam = 0.0; }
        if self.jam > JAM_T { self.jam = 0.0; self.clear = 0.25; }
        if self.pose == Pose1678::Intake && (!c.intake || self.coral) && self.clear <= 0.0 { self.pose = Pose1678::Stow; }
        if !self.coral && self.eject <= 0.0 && matches!(self.pose, Pose1678::Level(_)) {
            self.gone += io.dt;
            if self.gone > 0.3 && (io.reef_gap > 0.6 || self.gone > 4.0) { self.pose = Pose1678::Stow; }
        } else { self.gone = 0.0; }
        let [i, mut h, mut p] = self.joints_for(self.pose);
        // (a CORAL in the end effector down at the tray stays down there, in the tray's walls,
        // while the robot's spinning: lifted out and flung, it would fly out)
        let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
        let down = io.q("stage") + io.q("carriage") < hand + 0.05 && (io.q("pivot") - HANDOFF).abs() < 0.3;
        if self.coral && c.omega.abs() > 1.5 && down { h = hand; p = HANDOFF; }
        if self.eject > 0.0 && matches!(self.pose, Pose1678::Level(2 | 3)) { h = (h - PLACE).max(0.0); }
        // (going up, the end effector turns once the elevator has lifted it clear of the robot;
        // coming down, the elevator waits on the end effector)
        let now = io.q("stage") + io.q("carriage");
        // (swinging a CORAL round, the elevator up enough that its end clears the bumpers)
        if self.coral && (io.q("pivot") - p).abs() > 0.25 { h = h.max(SWING - PIVOT[1]); }
        let p = if h > now + 0.15 { io.q("pivot") } else { p };
        let h = if h < now - 0.05 && (io.q("pivot") - p).abs() > 0.3 { now } else { h };
        // (carrying a CORAL, the pivot swings it gently: flung, it would pull out past the wheel)
        io.joint("pivot").slow = if self.coral { 0.45 } else { 1.0 };
        io.go("intake", i);
        io.go("stage", h / 2.0);
        io.go("carriage", h / 2.0);
        io.go("pivot", p);
        if std::env::var("DBG1678").is_ok() { eprintln!("pose {:?} coral {} indexed {} jam {:.2} clear {:.2} w {:.1} {:.1} {:.1}", self.pose, self.coral, self.indexed, self.jam, self.clear, intake_w, index_w, ee_w); }
        io.spin("intake", intake_w);
        io.spin("feed", index_w);
        io.spin("belt", index_w * 0.8);
        io.spin("funnel_r", index_w * 1.2);
        // (one lying across (its end seen out at the left side) can stall on the feed wheels, dragged
        // back at both ends: the left one runs out, its end going forward while the right one's goes
        // back, turning it)
        let across = io.has(Z_ACROSS, Kind::Coral) && !io.has(Z_HELD, Kind::Coral);
        io.spin("funnel_l", if across && index_w > 0.0 { -index_w * 0.8 } else { index_w });
        io.spin("ee", ee_w);
    }
    fn holding(&self) -> (bool, bool) { (self.coral, false) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.indexed }
    fn scores_back(&self) -> bool { true }
    // (close, so one sliding off the chute drops in over the intake into the tray, its lower end
    // just ahead of the feed wheels; at 10.5 cm, in the middle of a run of gaps that work)
    fn station_gap(&self) -> f32 { 0.105 }
    fn standoff(&self) -> f32 {
        // (its pivot is where it is: the robot stands off the face as far as puts the CORAL there)
        let (q, x, _) = level_aim(self.level);
        (x - held_at(q).0).max(0.0)
    }
}

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    let hand = lift(HANDOFF, TRAY + CORAL_OR + 0.003);
    let joints = vec![
        Joint::new("intake", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(INTAKE_PIVOT[0], INTAKE_PIVOT[1], 0.0), Rotation::IDENTITY), -0.1, 1.45, 9.0, 60.0, 1.4),
        Joint::new("stage", JointKind::Slide(Vector::Y), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], 0.0, 0.0), Rotation::IDENTITY), 0.0, STAGE, 1.6, 22.0, hand / 2.0),
        Joint::new("carriage", JointKind::Slide(Vector::Y), Parent::Link(1), Pose::IDENTITY, 0.0, STAGE, 1.6, 22.0, hand / 2.0),
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Link(2), Pose::from_parts(Vector::new(0.0, PIVOT[1], 0.0), Rotation::IDENTITY), -20.0 * d, 280.0 * d, 9.0, 60.0, HANDOFF),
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
        parts.push((Parent::Link(0), cyl_z(0.30, 0.027, c), Some(("intake", roll(Vector::Z, c, 0.027, 0.0)))));
        let c = at(0.485, 0.114);
        parts.push((Parent::Link(0), cyl_z(0.27, 0.025, c), Some(("intake", roll(Vector::Z, c, 0.025, 6000.0).press(-Vector::Y).travel(0.006)))));
        // (top rollers: axis -z, positive carries it in along their undersides. The 3 in front roller
        // swings free on its arms, up over a CORAL; the 5 in stars (60A, but a star's spokes bend:
        // far softer than a 60A wheel) and the 4 in squish wheels are sprung by their own give)
        let c = at(0.655, 0.14);
        parts.push((Parent::Link(0), cyl_z(0.30, 0.054, c), Some(("intake", roll(-Vector::Z, c, 0.054, 250.0).press(Vector::Y).travel(0.08)))));
        let c = at(0.586, 0.276);
        parts.push((Parent::Link(0), cyl_z(0.24, 0.061, c), Some(("intake", roll(-Vector::Z, c, 0.061, 600.0).press(Vector::Y).travel(0.035)))));
        for (x, y) in [(0.449, 0.305), (0.309, 0.311)] {
            let c = at(x, y);
            parts.push((Parent::Link(0), cyl_z(0.14, 0.051, c), Some(("intake", roll(-Vector::Z, c, 0.051, 2500.0).press(Vector::Y).travel(0.02)))));
        }
        // (the plate from the flex wheels onto the tray; the side plates; the wedges to the indexer)
        // (a ramp from among the flex wheels (its front edge 1.4 cm under their tops, so a CORAL
        // rolls off them onto it: one coming end first, its end only a few mm over the edge, was
        // stopped dead by it) up over the bumper to the tray)
        let (x0, y0, x1, y1) = (0.48f32, 0.125f32, 0.37f32, TRAY);
        let slope = (y1 - y0).atan2(x1 - x0);
        let n = Vector::new(-slope.sin(), slope.cos(), 0.0) * if slope.cos() < 0.0 { -1.0 } else { 1.0 };
        parts.push((Parent::Link(0), ColliderBuilder::cuboid(((x1 - x0).powi(2) + (y1 - y0).powi(2)).sqrt() / 2.0 + 0.005, 0.006, 0.30)
            .position(Pose::from_parts(at((x0 + x1) / 2.0, (y0 + y1) / 2.0) - n * 0.006, Rotation::from_rotation_z((y1 - y0).atan2(x1 - x0) + std::f32::consts::PI))).friction(0.3), None));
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
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.13, 0.006, 0.085).translation(Vector::new(0.24, TRAY - 0.006, 0.085)), Some(("belt", Roller::belt(-Vector::X, 0.0, 0.0)))));
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.13, 0.006, 0.085).translation(Vector::new(0.24, TRAY - 0.006, -0.085)).friction(0.1), None));
    // (the slick floor on back to the feed wheels: its top a little under the belt's and its front
    // edge tucked under it, so a CORAL's end rides off the belt onto it; an edge square to a CORAL's
    // end, even one it clears by a few mm, stops it dead)
    parts.push((Parent::Chassis, ColliderBuilder::round_cuboid(0.297, 0.003, 0.167, 0.003).translation(Vector::new(0.07, TRAY - 0.0015 - 0.006, 0.0)).friction(0.1), None));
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
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(len / 2.0, 0.06, 0.006).position(Pose::from_parts(Vector::new(m.x, cy + 0.02, m.z), Rotation::from_rotation_y(yaw))), Some((if s > 0.0 { "funnel_r" } else { "funnel_l" }, Roller::belt(dir, 0.0, 2000.0).press(out)))));
        // (no walls between the flex wheels: they're the guide, and a wall's edge is something for a
        // crooked CORAL's end to catch on)
        // (the first pair bigger and softer, so a CORAL's end pushes in between them)
        // (the first pair big and soft on long swings: a CORAL's end, even coming in crooked, is
        // caught between them and pulled in by it, which straightens it)
        for (x, r, k, t) in [(0.02f32, 0.036f32, 4000.0f32, 0.015f32)] {
            let c = Vector::new(x, cy, s * (CORAL_OR - 0.003 + r));
            parts.push((Parent::Chassis, ColliderBuilder::cylinder(0.045, r).translation(c), Some(("feed", roll(Vector::Y * s, c, r, k).press(Vector::Z * s).travel(t)))));
        }
    }
    // (clear lids over the indexer's sides, 3 cm over a CORAL lying in it: one turning round can't
    // climb a wall and flip out; from the feed wheels forward along the funnel walls. Open down the
    // middle, where one from the station drops in)
    for s in [1.0f32, -1.0] {
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.17, 0.004, 0.05).translation(Vector::new(0.19, TRAY + 2.0 * CORAL_OR + 0.03 + 0.004, s * 0.15)).friction(0.1), None));
    }
    // (the bent polycarbonate tray on back to the robot's back: a slick floor (its front edge tucked
    // under the tray's, so a CORAL's end can't catch on it), low walls; the end effector's flex
    // wheel comes up through its slot)
    // (its top under the slick floor's, which it's tucked under, and so the end effector's hood floor's)
    parts.push((Parent::Chassis, ColliderBuilder::round_cuboid(0.117, 0.003, 0.087, 0.003).translation(Vector::new(-0.31, TRAY - 0.003 - 0.006, 0.0)).friction(0.15), None));
    for s in [1.0f32, -1.0] {
        // (thick, out from their faces, as the end effector's guides)
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.215, 0.05, 0.012).translation(Vector::new(-0.215, TRAY + 0.05, s * 0.102)).friction(0.1), None));
    }
    // the elevator: its fixed uprights (stage 0, on the chassis), stage 1 and the carriage, at the
    // robot's right; nothing of them in a CORAL's way
    // (its rails, at the robot's right)
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.09, 0.5, 0.012).translation(Vector::new(PIVOT[0], 0.53, -0.152)), None));
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.05, 0.5, 0.012).translation(Vector::new(0.0, 0.53, -0.17)), None));
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.05, 0.1, 0.03).translation(Vector::new(0.0, PIVOT[1], -0.15)), None));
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
            parts.push((Parent::Link(3), cyl_z(0.045, 0.025, c), Some(("ee", roll(-Vector::Z, c, 0.025, k).press(Vector::X).travel(0.012)))));
        }
        // (the far side: in the CAD a plate. Modeled as a belt run with the wheel (a heuristic: one
        // wheel against a plate grips a CORAL by friction the wheel's motor works against, which
        // this gives without the drag of a plate a CORAL comes in along). Sprung, resting 3 mm into
        // a CORAL's way, pushed back by one coming in; bent away at the mouth)
        let px = hx - CORAL_OR + 0.003;
        let (y0, y1) = (hy - 0.156, 0.0);
        let plate = Roller::belt(Vector::Y, 0.0, 4000.0).press(-Vector::X).travel(0.03).grip(1.0);
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.006, (y1 - y0) / 2.0, 0.05).translation(Vector::new(px - 0.006, (y0 + y1) / 2.0, 0.0)), Some(("ee", plate))));
        let fl = 0.6f32;
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.006, 0.04, 0.05).position(Pose::from_parts(Vector::new(px - 0.006 - 0.04 * fl.sin(), y1 + 0.04 * fl.cos(), 0.0), Rotation::from_rotation_z(fl))), Some(("ee", plate))));
        // (side guides at its inner end only, flared where it comes in: they keep it from twisting as
        // the arm swings; the flare turns a CORAL coming in a little crooked straight)
        for s in [1.0f32, -1.0] {
            let (ya, yb) = (hy - 0.156, hy - 0.04);
            // (thick, out from their faces: the robot spinning swings a CORAL hard against one, and a
            // thin one it would push through)
            parts.push((Parent::Link(3), ColliderBuilder::round_cuboid(0.046, (yb - ya) / 2.0 - 0.004, 0.008, 0.0035).translation(Vector::new(hx + 0.01, (ya + yb) / 2.0, s * (CORAL_OR + GUIDE + 0.0075))).friction(0.15), None));
            // (the flare a wedge whose inner edge starts just inside the guide's face, so nothing
            // square faces a CORAL coming in)
            let zin = CORAL_OR + GUIDE - 0.004;
            let mut wedge = Vec::new();
            for x in [hx + 0.01 - 0.046, hx + 0.01 + 0.046] {
                for (y, z) in [(yb - 0.012, zin - 0.002), (yb + 0.05, zin + 0.035), (yb - 0.012, zin + 0.006), (yb + 0.05, zin + 0.043)] { wedge.push(Vector::new(x, y, s * z)); }
            }
            parts.push((Parent::Link(3), ColliderBuilder::convex_hull(&wedge).unwrap().friction(0.15), None));
        }
        // (the hood's floor on the wheel's side, along the CORAL's inner part: at the handoff it lies
        // under the tray's floor, through its slot, so a CORAL coming back rides the tray in over it;
        // lifted, the CORAL drops onto it and rests on it and the wheel)
        // (its end toward the mouth a ramp, a CORAL's end coming back riding up onto it)
        {
            let (t0, ya, yb) = (hx + CORAL_OR + 0.008, hy - 0.156, hy - 0.016);
            let mut floor = Vec::new();
            for z in [-0.055f32, 0.055] {
                for (x, y) in [(t0, ya), (t0, yb - 0.035), (t0 + 0.009, yb), (t0 + 0.012, ya), (t0 + 0.012, yb)] { floor.push(Vector::new(x, y, z)); }
            }
            parts.push((Parent::Link(3), ColliderBuilder::convex_hull(&floor).unwrap().friction(0.3), None));
        }
        // (the stop at its inner end)
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.07, 0.006, 0.05).translation(Vector::new(hx + 0.02, hy - 0.156, 0.0)), None));
        for s in [1.0f32, -1.0] {
            // (the H frame's rails, out along the arm: they're what keeps a CORAL from sliding out
            // sideways, as wide apart as the tray's walls)
            // (round tube: a CORAL coming in a little crooked has its corner turned in off it)
            parts.push((Parent::Link(3), ColliderBuilder::capsule_x(0.245, 0.012).translation(Vector::new(0.175, 0.01, s * 0.107)).friction(0.15), None));
        }
        // (the ALGAE squish wheels, 3 in, on its two arms, beside the CORAL's way)
        for (x, y) in [(0.069f32, 0.186f32), (0.433, 0.135)] {
            let c = Vector::new(x, y, -0.15);
            parts.push((Parent::Link(3), cyl_z(0.04, 0.038, c), Some(("ee", roll(Vector::Z, c, 0.038, 1500.0).travel(0.03)))));
        }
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
    ];
    Build {
        team: "1678",
        name: "Citrus Circuits 2025",
        frame: [2.0 * HALF, 2.0 * HALF],
        mass: 58.0,
        drive: DriveCfg { ratio: 5.9, wheel: 4.0 * 0.0254, stator: 80.0, supply: 60.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 4.8,
        max_omega: 11.0,
        joints,
        parts,
        zones,
        brain: Box::new(Citrus { pose: Pose1678::Stow, level: 4, eject: 0.0, coral: false, indexed: false, gone: 0.0, deb: [0.0; 2], jam: 0.0, clear: 0.0 }),
    }
}
