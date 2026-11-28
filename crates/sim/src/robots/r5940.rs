//! 5940 BREAD, Taiyaki (2025), from their technical binder and CAD release:
//!   - a full-width ground intake that deploys over the front bumper (65:1): a low front roller and a
//!     free-pivoting compliant star roller take a CORAL at any angle, 2 in flex wheels and 4 in
//!     squish wheels carry it up over the bumper, polycarbonate wedges center it;
//!   - an indexer down the middle of the robot: star wheels at its mouth, laid out asymmetrically,
//!     turn a CORAL end-first; 2 in flex wheels feed it back into the end effector;
//!   - a two-stage cascade elevator (2 Kraken X60, 7:1, to full height in about half a second) at the
//!     back, its carriage carrying a pivot (52:1);
//!   - the end effector on that pivot, one Kraken X60 driving the CORAL wheels and the ALGAE wheels
//!     together ("place CORAL and grab ALGAE in quick succession"): it takes the CORAL from the
//!     indexer pointing forward and scores it out the robot's back.
//! The CORAL goes intake to indexer to end effector by its wheels alone.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::IN;
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{Brain, Build, Io, Joint, JointKind, Parent, Zone};
use crate::rollers::Roller;

/// the frame's half length (29.6 in square)
const HALF: f32 = 0.376;
/// the intake's pivot (robot frame)
const INTAKE_PIVOT: [f32; 2] = [0.30, 0.30];
/// the elevator (its carriage's pivot, robot frame, all the way down); each stage's travel
const PIVOT: [f32; 2] = [-0.28, 0.46];
const STAGE: f32 = 0.76;
/// a held CORAL's middle in the end effector's frame (its x along the CORAL, toward its mouth)
const HELD: [f32; 2] = [-0.10, -0.25];
/// the indexer's floor
const TRAY: f32 = 0.153;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose5940 { Stow, Intake, Level(u8) }

pub struct Taiyaki { pose: Pose5940, level: u8, eject: f32, coral: bool, indexed: bool, gone: f32, deb: [f32; 2], jam: f32, clear: f32 }

fn debounce(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.06) || (!now && *t > 0.25) { *t = 0.0; now } else { was }
}

/// The elevator's height and the pivot's angle putting a held CORAL's middle at (x, y) (robot
/// frame), the CORAL pointing `pitch` (its mouth end; rad from forward, up +)
fn place(x: f32, y: f32, pitch: f32) -> (f32, f32) {
    let (c, s) = (pitch.cos(), pitch.sin());
    let off = Vector::new(HELD[0] * c - HELD[1] * s, HELD[0] * s + HELD[1] * c, 0.0);
    // (x is where the elevator puts it: the pose is laid out so it lands where it's wanted)
    let _ = x;
    ((y - off.y - PIVOT[1]).clamp(0.0, 2.0 * STAGE), pitch)
}

impl Taiyaki {
    /// intake angle, elevator height, pivot angle
    fn joints_for(&self, p: Pose5940) -> [f32; 3] {
        let d = std::f32::consts::PI / 180.0;
        // (the REEF's BRANCHES behind it: the robot backs up to a face, bumpers on it; a BRANCH's
        // tip is then 0.51 m behind its middle)
        let tip = -(HALF + crate::robot::BUMPER_T + 0.051);
        let along = 0.17;
        match p {
            Pose5940::Stow => [1.4, 0.0, 0.0],
            // (the intake down over the bumper, the end effector at the indexer's end)
            Pose5940::Intake => [0.0, 0.0, 0.0],
            Pose5940::Level(1) => { let (h, a) = place(tip + 0.05, 0.66, 230.0 * d); [1.4, h, a] }
            Pose5940::Level(l) => {
                if l == 4 {
                    // (pointing straight down over L4's post, a little above its top)
                    let (h, a) = place(tip, 72.0 * IN + 0.15 + 0.03, 270.0 * d);
                    [1.4, h, a]
                } else {
                    let a = 35.0 * d;
                    let h = if l == 2 { 31.875 * IN } else { 47.625 * IN };
                    // (the BRANCH rises toward the robot: out from its tip is forward and up)
                    let (h, a) = place(tip + along * a.cos(), h + along * a.sin(), 180.0 * d + a);
                    [1.4, h, a]
                }
            }
        }
    }
}

/// zones: a CORAL held in the end effector; one in the indexer
const Z_HELD: usize = 0;
const Z_INDEX: usize = 1;

impl Brain for Taiyaki {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        self.coral = debounce(io.has(Z_HELD, Kind::Coral), self.coral, &mut self.deb[0], io.dt);
        self.indexed = debounce(io.has(Z_INDEX, Kind::Coral), self.indexed, &mut self.deb[1], io.dt);
        if let Some(l) = c.level { self.level = l; if self.coral { self.pose = Pose5940::Level(l); } }
        // the rollers: intake, indexer, end effector (+: CORAL out of its mouth; ALGAE in)
        let (mut intake_w, mut index_w, mut ee_w) = (0.0f32, 0.0f32, 0.0f32);
        if c.score { self.eject = 0.35; }
        if self.eject > 0.0 {
            self.eject -= io.dt;
            ee_w = 4.0;
        } else if self.clear > 0.0 {
            // (jammed: as their code does, everything runs backward a moment, spitting it back out
            // the intake to be taken again)
            self.clear -= io.dt;
            self.pose = Pose5940::Intake;
            intake_w = -4.0;
            index_w = -3.0;
        } else if !self.coral && (c.intake && !c.algae_mode || self.indexed) {
            // (taking one in: the intake down while asked, the indexer and end effector running until
            // it's in the end effector)
            if c.intake && !c.algae_mode { self.pose = Pose5940::Intake; intake_w = 4.0; }
            index_w = 3.0;
            ee_w = -3.0;
        } else if self.coral {
            ee_w = -0.3;
        }
        // (a CORAL in the indexer that hasn't reached the end effector in a second and a half is
        // jammed)
        if self.indexed && !self.coral && self.clear <= 0.0 { self.jam += io.dt; } else { self.jam = 0.0; }
        if self.jam > 1.5 { self.jam = 0.0; self.clear = 0.6; }
        if self.pose == Pose5940::Intake && (!c.intake || self.coral) && self.clear <= 0.0 { self.pose = Pose5940::Stow; }
        if !self.coral && self.eject <= 0.0 && matches!(self.pose, Pose5940::Level(_)) {
            self.gone += io.dt;
            if self.gone > 0.3 && (io.reef_gap > 0.6 || self.gone > 4.0) { self.pose = Pose5940::Stow; }
        } else { self.gone = 0.0; }
        let [i, h, p] = self.joints_for(self.pose);
        // (the end effector clears the REEF before the elevator drops: the elevator waits on it)
        io.go("intake", i);
        io.go("stage", h / 2.0);
        io.go("carriage", h / 2.0);
        io.go("pivot", p);
        io.spin("intake", intake_w);
        io.spin("star_r", index_w * 1.4);
        io.spin("star_l", index_w * 0.6);
        io.spin("feed", index_w);
        io.spin("belt", index_w * 0.8);
        io.spin("funnel_r", index_w * 1.2);
        io.spin("funnel_l", index_w);
        io.spin("ee", ee_w);
    }
    fn holding(&self) -> (bool, bool) { (self.coral, false) }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.indexed }
    fn scores_back(&self) -> bool { true }
    fn standoff(&self) -> f32 { 0.0 }
}

pub fn build() -> Build {
    let d = std::f32::consts::PI / 180.0;
    let joints = vec![
        Joint::new("intake", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(INTAKE_PIVOT[0], INTAKE_PIVOT[1], 0.0), Rotation::IDENTITY), -0.05, 1.45, 9.0, 60.0, 1.4),
        Joint::new("stage", JointKind::Slide(Vector::Y), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], 0.0, 0.0), Rotation::IDENTITY), 0.0, STAGE, 1.6, 22.0, 0.0),
        Joint::new("carriage", JointKind::Slide(Vector::Y), Parent::Link(1), Pose::IDENTITY, 0.0, STAGE, 1.6, 22.0, 0.0),
        Joint::new("pivot", JointKind::Turn(Vector::Z), Parent::Link(2), Pose::from_parts(Vector::new(0.0, PIVOT[1], 0.0), Rotation::IDENTITY), -20.0 * d, 280.0 * d, 9.0, 60.0, 0.0),
    ];
    let mut parts: Vec<(Parent, ColliderBuilder, Option<(&'static str, Roller)>)> = Vec::new();
    let roll = |axis: Vector, c: Vector, r: f32, k: f32| Roller::about(axis, c, r, 0.0, k);
    let cyl_z = |half: f32, r: f32, c: Vector| ColliderBuilder::cylinder(half, r).position(Pose::from_parts(c, Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2)));
    // the intake (its link's frame: the robot's, from the pivot, deployed): a CORAL comes in under the
    // star roller, over the low roller and the flex wheels, under the squish wheels, onto the tray
    let at = |x: f32, y: f32| Vector::new(x - INTAKE_PIVOT[0], y - INTAKE_PIVOT[1], 0.0);
    {
        // (bottom rollers: axis +z, positive carries a CORAL in along their tops)
        let c = at(0.56, 0.045);
        parts.push((Parent::Link(0), cyl_z(0.33, 0.029, c), Some(("intake", roll(Vector::Z, c, 0.029, 0.0)))));
        let c = at(0.485, 0.115);
        parts.push((Parent::Link(0), cyl_z(0.30, 0.035, c), Some(("intake", roll(Vector::Z, c, 0.035, 0.0)))));
        // (top rollers: axis -z, positive carries it in along their undersides; the star free to
        // swing up over a CORAL, the squish wheels sprung)
        let c = at(0.62, 0.16);
        parts.push((Parent::Link(0), cyl_z(0.30, 0.064, c), Some(("intake", roll(-Vector::Z, c, 0.064, 250.0).press(Vector::Y).travel(0.08)))));
        for (x, y) in [(0.449, 0.300), (0.33, 0.285)] {
            let c = at(x, y);
            parts.push((Parent::Link(0), cyl_z(0.12, 0.05, c), Some(("intake", roll(-Vector::Z, c, 0.05, 2500.0).press(Vector::Y).travel(0.02)))));
        }
        // (the plate from the flex wheels onto the tray; the side plates; the wedges to the indexer)
        parts.push((Parent::Link(0), ColliderBuilder::cuboid(0.05, 0.006, 0.30).translation(at(0.42, TRAY - 0.006)), None));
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
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.30, 0.006, 0.085).translation(Vector::new(0.07, TRAY - 0.006, 0.085)), Some(("belt", Roller::belt(-Vector::X, 0.0, 0.0)))));
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.30, 0.006, 0.085).translation(Vector::new(0.07, TRAY - 0.006, -0.085)).friction(0.1), None));
    // (the star wheels at its mouth: STARS=1)
    if std::env::var("STARS").is_ok() {
    for (s, g, x) in [(1.0f32, "star_r", 0.25f32), (-1.0, "star_l", 0.23)] {
            let r = 0.062;
            let c = Vector::new(x, cy, s * 0.112);
            parts.push((Parent::Chassis, ColliderBuilder::cylinder(0.04, r).translation(c), Some((g, roll(Vector::Y * s, c, r, 1500.0).press(Vector::Z * s)))));
        }
    }
    for s in [1.0f32, -1.0] {
        // (the funnel walls: belts running in toward the flex wheels, the right one reaching further
        // forward, so a CORAL coming in across has its right end caught first and dragged round)
        let (a, b) = if s > 0.0 { (Vector::new(0.36, 0.0, 0.21), Vector::new(0.06, 0.0, 0.085)) } else { (Vector::new(0.22, 0.0, -0.15), Vector::new(0.06, 0.0, -0.085)) };
        let m = (a + b) * 0.5;
        let dir = (b - a).normalize();
        let len = (b - a).length();
        let yaw = (-dir.z).atan2(dir.x);
        let out = Vector::new(-dir.z, 0.0, dir.x) * if s > 0.0 { -1.0 } else { 1.0 };
        let out = if out.z * s < 0.0 { -out } else { out };
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(len / 2.0, 0.06, 0.006).position(Pose::from_parts(Vector::new(m.x, cy + 0.02, m.z), Rotation::from_rotation_y(yaw))), Some((if s > 0.0 { "funnel_r" } else { "funnel_l" }, Roller::belt(dir, 0.0, 2000.0).press(out)))));
        // (behind the flex wheels, the channel's walls: they start behind the first pair, so a
        // CORAL's end meets only the wheels)
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.08, 0.06, 0.004).translation(Vector::new(-0.13, cy + 0.02, s * (CORAL_OR + 0.008))).friction(0.15), None));
        // (the first pair bigger and softer, so a CORAL's end pushes in between them)
        // (the first pair big and soft on long swings: a CORAL's end, even coming in crooked, is
        // caught between them and pulled in by it, which straightens it)
        for (x, r, k, t) in [(0.0f32, 0.036f32, 1200.0f32, 0.015f32), (-0.12, 0.026, 4000.0, 0.015)] {
            let c = Vector::new(x, cy, s * (CORAL_OR - 0.003 + r));
            parts.push((Parent::Chassis, ColliderBuilder::cylinder(0.045, r).translation(c), Some(("feed", roll(Vector::Y * s, c, r, k).press(Vector::Z * s).travel(t)))));
        }
    }
    // the elevator: its fixed uprights (stage 0, on the chassis), stage 1 and the carriage, at the
    // robot's right; nothing of them in a CORAL's way
    for z in [0.13f32, 0.25] {
        parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.02, 0.8, 0.02).translation(Vector::new(PIVOT[0] - 0.03, 0.85, z)), None));
        parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.015, 0.45, 0.015).translation(Vector::new(0.01, 0.5, z - 0.03)), None));
    }
    parts.push((Parent::Link(2), ColliderBuilder::cuboid(0.05, 0.1, 0.07).translation(Vector::new(0.03, PIVOT[1], 0.19)), None));
    // the end effector (its frame: the pivot's; x toward its mouth): a CORAL between a row of wheels
    // under it and a sprung row over it, on side guides, against a back stop; all its wheels on one
    // motor (+: out of the mouth)
    {
        let (hx, hy) = (HELD[0], HELD[1]);
        for x in [hx - 0.10, hx + 0.02, hx + 0.14] {
            let r = 0.024;
            let c = Vector::new(x, hy - CORAL_OR - r - 0.001, 0.0);
            parts.push((Parent::Link(3), cyl_z(0.05, r, c), Some(("ee", roll(-Vector::Z, c, r, 0.0)))));
            let c = Vector::new(x, hy + CORAL_OR + r - 0.004, 0.0);
            parts.push((Parent::Link(3), cyl_z(0.05, r, c), Some(("ee", roll(Vector::Z, c, r, 4000.0).press(Vector::Y)))));
        }
        for s in [1.0f32, -1.0] {
            // (side guides, flared at the mouth so a CORAL's end can't catch on them)
            parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.13, CORAL_OR + 0.03, 0.004).translation(Vector::new(hx - 0.02, hy, s * (CORAL_OR + 0.012))).friction(0.15), None));
            let flare = 0.35f32;
            let c = Vector::new(hx + 0.11 + 0.04 * flare.cos(), hy, s * (CORAL_OR + 0.012 + 0.04 * flare.sin()));
            parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.04, CORAL_OR + 0.03, 0.004).position(Pose::from_parts(c, Rotation::from_rotation_y(-s * flare))).friction(0.15), None));
        }
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.012, CORAL_OR + 0.03, CORAL_OR + 0.02).translation(Vector::new(hx - 0.15 - 0.014, hy, 0.0)), None));
        // (the arm from the pivot down to it)
        parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.03, -hy / 2.0, 0.006).translation(Vector::new(hx - 0.05, hy / 2.0, CORAL_OR + 0.03)), None));
    }
    let zones = vec![
        Zone { on: Parent::Link(3), center: Vector::new(HELD[0], HELD[1], 0.0), half: Vector::new(0.08, 0.04, 0.04) },
        Zone { on: Parent::Chassis, center: Vector::new(0.12, cy, 0.0), half: Vector::new(0.3, 0.06, 0.2) },
    ];
    Build {
        team: "5940",
        name: "Taiyaki",
        frame: [2.0 * HALF, 2.0 * HALF],
        mass: 58.0,
        drive: DriveCfg { ratio: 5.9, wheel: 4.0 * 0.0254, stator: 80.0, supply: 60.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 4.8,
        max_omega: 11.0,
        joints,
        parts,
        zones,
        brain: Box::new(Taiyaki { pose: Pose5940::Stow, level: 4, eject: 0.0, coral: false, indexed: false, gone: 0.0, deb: [0.0; 2], jam: 0.0, clear: 0.0 }),
    }
}
