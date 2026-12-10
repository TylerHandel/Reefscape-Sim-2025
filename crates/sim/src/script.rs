//! Scripted scenes, for checking the robots without a person driving (the app's REEF_SCRIPT and the
//! examples run them):
//!   - "intake": a CORAL on the carpet ahead (ANGLE turns it from lengthwise), the robot drives at it
//!     intaking, and stops once it holds it;
//!   - "station": the robot drives to its nearer CORAL STATION, backs up to it and intakes;
//!   - "score<L>": as "intake", then auto-aligns to its REEF's left BRANCH, raises to L<L> and scores;
//!   - "algae<low|high>": auto-aligns to the REEF's nearest face and takes its ALGAE, then backs
//!     off the REEF with it;
//!   - "groundalgae": an ALGAE on the carpet ahead, taken with the end the robot takes one with;
//!   - "net", "processor": as "groundalgae" (or, START=reef, as "algae<low|high>" with whichever
//!     ALGAE is on the nearest face, for a robot that doesn't take one off the carpet), then to the
//!     NET or the PROCESSOR with the end it scores one with, and scores it.
//!   - FACE=low (or high): a REEF ALGAE taken from the face that has one at that level nearest the
//!     robot (and the NET or the PROCESSOR it then goes to), the robot first driven out in front of
//!     it: the REEF's ALGAE are low and high on alternate faces, and the face the robot starts
//!     facing has a high one, so without this no scene takes a low one (L2) off the REEF.
//!     START=reeflow is START=reef with FACE=low.
//!   - FLIP=1: the robot starts turned half round, facing away from its REEF (and, where the scene
//!     puts a piece ahead of it, 1.6 m nearer the REEF, so that piece isn't under the BARGE), so it
//!     comes to where it scores facing the other way: a robot that can use either end then uses the
//!     other one (one that can use only one turns back round). Once it has a CORAL to score, it
//!     stops a moment before it drives back the way it came.

use rapier3d::math::{Pose, Rotation, Vector};

use crate::pieces::{self, Kind, Piece};
use crate::robot::{At, Command, Side};
use crate::world::{Scored, World};

/// How a scene is run: what the examples take from the environment (START, FACE, FLIP), and what a
/// test run varies from one seed to the next (examples/bench.rs)
#[derive(Debug, Clone, Copy, Default)]
pub struct Opts {
    /// "net" and "processor": start with a REEF ALGAE instead of one off the carpet (START=reef)
    pub from_reef: bool,
    /// a REEF ALGAE from the nearest face with one at this level (high: true) (FACE=)
    pub face: Option<bool>,
    /// the robot starts turned half round (FLIP=1)
    pub flip: bool,
    /// how fast the scripted driver drives at a piece on the carpet (m/s), if not the scene's own
    /// gentle 0.45 to 0.6
    pub approach: Option<f32>,
    /// where the piece on the carpet lies: how far ahead of the robot (m), if not the scene's own,
    /// and how far to the robot's right of straight ahead (m)
    pub ahead: Option<f32>,
    pub aside: f32,
}

impl Opts {
    /// as the environment says (START, FACE, FLIP)
    pub fn from_env() -> Self {
        let start = std::env::var("START").unwrap_or_default();
        let from_reef = start == "reef" || start == "reeflow";
        let face = match std::env::var("FACE").as_deref() { Ok("low") => Some(false), Ok("high") => Some(true), _ => if start == "reeflow" { Some(false) } else { None } };
        let flip = std::env::var("FLIP").is_ok_and(|v| v == "1");
        Opts { from_reef, face, flip, ..Default::default() }
    }
}

pub struct Script {
    pub name: String, pub angle: f32,
    /// "net" and "processor": start with a REEF ALGAE (START=reef) instead of one off the carpet
    pub from_reef: bool,
    /// a REEF ALGAE from the nearest face with one at this level (high: true), if set (FACE=)
    pub face: Option<bool>,
    phase: u8, t0: f32,
    /// out in front of that face yet
    approached: bool,
    /// FLIP=1 (above)
    flip: bool,
    /// the scripted driver's speed at a piece on the carpet, and where that piece lies (Opts)
    approach: Option<f32>, ahead: Option<f32>, aside: f32,
}

impl Script {
    pub fn new(name: &str, angle: f32) -> Self { Self::with(name, angle, Opts::from_env()) }

    pub fn with(name: &str, angle: f32, o: Opts) -> Self {
        Script { name: name.to_string(), angle, from_reef: o.from_reef, face: o.face, phase: 0, t0: 0.0, approached: false, flip: o.flip, approach: o.approach, ahead: o.ahead, aside: o.aside }
    }

    /// whether the scene's driver has done all it does (a REEF ALGAE taken and backed off with; a
    /// CORAL or an ALGAE scored and let go of)
    pub fn finished(&self) -> bool { (self.phase >= 3 && !(self.name == "net" || self.name == "processor")) || self.phase >= 13 }

    /// what the scene starts with
    pub fn setup(&self, w: &mut World, ri: usize) {
        if self.flip {
            let ahead = self.name == "intake" || self.name.starts_with("score") || self.name.starts_with("raise") || self.name == "groundalgae" || ((self.name == "net" || self.name == "processor") && !self.from_reef);
            turn_around(w, ri, if ahead { 1.6 } else { 0.0 });
        }
        if self.name == "intake" || self.name.starts_with("score") || self.name.starts_with("raise") { coral_at(w, ri, self.ahead.unwrap_or(1.25), self.aside, self.angle); }
        if self.name == "groundalgae" || ((self.name == "net" || self.name == "processor") && !self.from_reef) { algae_at(w, ri, self.ahead.unwrap_or(1.4), self.aside); }
    }

    /// From the REEF's nearest face: lined up on its ALGAE, taken at its level (`high`: the scene's
    /// choice; None, whichever is there), then backed off the REEF, the way the score scenes back off
    /// (away from it with the end that faced it) until it's clear of it. Whether it's done (clear).
    fn reef_algae(&mut self, w: &World, ri: usize, cam_right: Vector, high: Option<bool>, c: &mut Command) -> bool {
        let t = w.time;
        let r = &w.robots[ri];
        let b = &w.physics.bodies[r.body];
        let fwd = *b.rotation() * Vector::X;
        let algae = r.brain.holding().1;
        // (FACE=: first out in front of the face whose ALGAE is at that level, 1.6 m off it, facing it
        // with the end it takes one with, so that face is then the nearest: of those, the one nearest
        // it and where it's going with it after, the NET or the PROCESSOR)
        if let (Some(level), false) = (self.face, self.approached) {
            let p = b.translation();
            let (_, _, faces, _) = w.field.reef(r.alliance);
            let ball_high = |f: &crate::field::Face| w.pieces.iter().filter(|q| q.kind == Kind::Algae).map(|q| w.physics.bodies[q.body].translation())
                .filter(|q| (Vector::new(q.x, 0.0, q.z) - Vector::new(f.mid.x, 0.0, f.mid.z)).length() < 0.6)
                .map(|q| q.y > 1.1).next();
            let dest = match self.name.as_str() {
                "net" => w.field.nets.iter().find(|n| n.0 == r.alliance).map(|n| n.1),
                "processor" => w.field.processors.iter().find(|n| n.0 == r.alliance).map(|n| n.1),
                _ => None,
            }.map(|d| Vector::new(d.x, 0.0, d.z)).unwrap_or(Vector::new(p.x, 0.0, p.z));
            let cost = |f: &crate::field::Face| (f.mid - p).length() + (Vector::new(f.mid.x, 0.0, f.mid.z) - dest).length();
            if let Some(face) = faces.iter().filter(|f| ball_high(f) == Some(level)).min_by(|a, b| cost(a).total_cmp(&cost(b))) {
                let spot = face.mid + face.out * (1.6 + r.half_l);
                let d = Vector::new(spot.x - p.x, 0.0, spot.z - p.z);
                let n = d.length();
                if n > 0.1 {
                    c.vx = d.x / n * 2.5f32.min(n * 3.0); c.vz = d.z / n * 2.5f32.min(n * 3.0);
                    // (an end that can take it either way: the one nearer facing it now)
                    let facing = -face.out.dot(Vector::new(fwd.x, 0.0, fwd.z).normalize_or_zero());
                    let want = if r.brain.sides(At::Reef).pick(facing) == Side::Back { face.out } else { -face.out };
                    let yaw = (-fwd.z).atan2(fwd.x);
                    let mut e = (-want.z).atan2(want.x) - yaw;
                    while e > std::f32::consts::PI { e -= std::f32::consts::TAU; }
                    while e < -std::f32::consts::PI { e += std::f32::consts::TAU; }
                    c.omega = (e * 5.0).clamp(-6.0, 6.0);
                    return false;
                }
            }
            self.approached = true;
        }
        // (taking it: lined up; once it's had it, backing off)
        if self.phase == 0 {
            let high = high.unwrap_or_else(|| {
                let p = b.translation();
                let (_, _, faces, _) = w.field.reef(r.alliance);
                let face = faces.iter().min_by(|a, b| (a.mid - p).length().total_cmp(&(b.mid - p).length())).unwrap();
                w.pieces.iter().filter(|q| q.kind == Kind::Algae).map(|q| w.physics.bodies[q.body].translation())
                    .min_by(|a, b| (*a - face.mid).length().total_cmp(&(*b - face.mid).length())).is_some_and(|q| q.y > 1.1)
            });
            c.level = Some(if high { 3 } else { 2 });
            self.phase = 1;
        }
        if self.phase == 1 && algae { self.phase = 2; self.t0 = t; }
        if self.phase == 1 {
            let (vx, vz, w_) = w.align(ri, cam_right, true);
            c.vx = vx; c.vz = vz; c.omega = w_;
            return false;
        }
        // (back for one that faced it with its front, forward for its back; stopped once it's a
        // meter off it, its ALGAE held)
        let away = if r.brain.side(At::Reef) == Side::Back { 1.0 } else { -1.0 };
        if r.reef_gap < 1.0 && self.phase == 2 { c.vx = away * fwd.x * 0.8; c.vz = away * fwd.z * 0.8; c.omega = 0.0; return false; }
        self.phase = self.phase.max(3);
        true
    }

    /// the scripted driver's command at time t
    pub fn command(&mut self, w: &World, ri: usize, cam_right: Vector) -> Command {
        let t = w.time;
        let r = &w.robots[ri];
        let b = &w.physics.bodies[r.body];
        let fwd = *b.rotation() * Vector::X;
        let p = b.translation();
        let (holding, algae) = r.brain.holding();
        let mut c = Command::default();
        let drive = |c: &mut Command, to: Vector, speed: f32| {
            let d = Vector::new(to.x - p.x, 0.0, to.z - p.z);
            let n = d.length();
            if n > 0.02 { c.vx = d.x / n * speed.min(n * 3.0); c.vz = d.z / n * speed.min(n * 3.0); }
        };
        let face_yaw = |c: &mut Command, want: Vector| {
            let yaw = (-fwd.z).atan2(fwd.x);
            let goal = (-want.z).atan2(want.x);
            let mut e = goal - yaw;
            while e > std::f32::consts::PI { e -= std::f32::consts::TAU; }
            while e < -std::f32::consts::PI { e += std::f32::consts::TAU; }
            c.omega = (e * 5.0).clamp(-6.0, 6.0);
        };
        match self.name.as_str() {
            "intake" => { let v = self.approach.unwrap_or(0.45); c.intake = !holding; if t > 0.6 && !holding { c.vx = fwd.x * v; c.vz = fwd.z * v; } }
            "station" => {
                let st = w.field.stations.iter().filter(|s| s.alliance == r.alliance).min_by(|a, b| (a.mid - p).length().total_cmp(&(b.mid - p).length())).copied().unwrap();
                // (facing it, a robot's half-length off the face)
                let spot = st.mid + st.out * (r.half_l + crate::robot::BUMPER_T + r.brain.station_gap());
                face_yaw(&mut c, -st.out);
                drive(&mut c, Vector::new(spot.x, 0.0, spot.z), 3.0);
                c.intake = !holding;
            }
            // ("raise<L>": as "intake", then raise to L<L> standing still: the mechanism alone)
            s if s.starts_with("raise") => {
                let level: u8 = s[5..].parse().unwrap_or(4);
                let v = self.approach.unwrap_or(0.6);
                c.intake = !holding && self.phase == 0;
                if t > 0.6 && !holding && self.phase == 0 { c.vx = fwd.x * v; c.vz = fwd.z * v; }
                if holding && self.phase == 0 { self.phase = 1; self.t0 = t; }
                if self.phase == 1 && t > self.t0 + 1.0 { c.level = Some(level); self.phase = 2; }
            }
            s if s.starts_with("score") => {
                let level: u8 = s[5..].parse().unwrap_or(4);
                if self.phase == 0 {
                    let v = self.approach.unwrap_or(0.6);
                    c.intake = !holding;
                    if t > 0.6 && !holding { c.vx = fwd.x * v; c.vz = fwd.z * v; }
                    if holding { self.phase = 1; self.t0 = t; }
                } else if self.phase == 1 && self.flip && (t < self.t0 + 0.4 || (t < self.t0 + 1.5 && r.joints.iter().any(|j| (j.q - j.target.clamp(j.lo, j.hi)).abs() > 0.05))) {
                    // (FLIP: stopped a moment, the mechanism come to where it carries the CORAL,
                    // before it drives back the way it came)
                } else {
                    let (vx, vz, w_) = w.align(ri, cam_right, true);
                    c.vx = vx; c.vz = vz; c.omega = w_;
                    if self.phase == 1 && t > self.t0 + 0.3 { c.level = Some(level); self.phase = 2; }
                    let settled = vx.hypot(vz) < 0.1 && w_.abs() < 0.1;
                    if self.phase == 2 && settled && r.joints.iter().all(|j| (j.q - j.target.clamp(j.lo, j.hi)).abs() < 0.02) { self.phase = 3; self.t0 = t; }
                    if self.phase == 2 && t > self.t0 + 3.0 { self.phase = 3; self.t0 = t; }
                    if self.phase == 3 {
                        c.score = t < self.t0 + 0.5;
                        // (then back off the REEF, as a driver does)
                        // (away from it: back for one that scores out its front, forward for one that
                        // scores out its back)
                        let away = if r.brain.side(At::Reef) == Side::Back { 1.0 } else { -1.0 };
                        if t > self.t0 + 0.6 { c.vx = away * fwd.x * 0.8; c.vz = away * fwd.z * 0.8; c.omega = 0.0; }
                    }
                }
            }
            s if s.starts_with("algae") => {
                let high = s.ends_with("high");
                self.reef_algae(w, ri, cam_right, Some(high), &mut c);
            }
            "groundalgae" | "net" | "processor" => {
                c.algae_mode = true;
                // (phases: below 10 taking it (the REEF's in reef_algae), 10 to the NET or the
                // PROCESSOR, 11 there and set (at the NET, then up to the BARGE), 13 scoring, kept
                // there)
                if self.phase < 10 && self.from_reef && self.name != "groundalgae" {
                    c.algae_mode = false;
                    if self.reef_algae(w, ri, cam_right, None, &mut c) { self.phase = 10; self.t0 = t; }
                } else if self.phase < 10 {
                    c.intake = !algae;
                    // (with the end it takes one off the carpet with: its back turned to it first)
                    if r.brain.side(At::Ground) == Side::Back {
                        if !algae {
                            let ball = w.pieces.iter().rev().find(|q| q.kind == Kind::Algae).map(|q| w.physics.bodies[q.body].translation()).unwrap_or(p);
                            // (lined up so the ball comes in where across its width it takes one:
                            // `algae_side` to its right)
                            let side = r.brain.algae_side();
                            let right = *b.rotation() * Vector::Z;
                            let ball = if side != 0.0 { ball - right * side } else { ball };
                            let to = Vector::new(ball.x - p.x, 0.0, ball.z - p.z).normalize_or_zero();
                            face_yaw(&mut c, -to);
                            if t > 0.6 && fwd.dot(to) < -0.98 {
                                let v = self.approach.unwrap_or(0.6);
                                c.vx = -fwd.x * v; c.vz = -fwd.z * v;
                                if side != 0.0 {
                                    let off = Vector::new(ball.x - p.x, 0.0, ball.z - p.z).dot(right);
                                    c.vx += right.x * (off * 3.0).clamp(-0.4, 0.4); c.vz += right.z * (off * 3.0).clamp(-0.4, 0.4);
                                }
                            }
                        }
                    } else if t > 0.6 && !algae { let v = self.approach.unwrap_or(0.6); c.vx = fwd.x * v; c.vz = fwd.z * v; }
                    if algae && self.name != "groundalgae" { self.phase = 10; self.t0 = t; }
                } else {
                    // (to the NET from our side of the BARGE, or to the PROCESSOR, with the end it
                    // puts one in with)
                    let (spot, face, back) = if self.name == "net" {
                        let (_, mid, _) = w.field.nets.iter().find(|n| n.0 == r.alliance).copied().unwrap();
                        let toward = if mid.x > p.x { Vector::X } else { -Vector::X };
                        // (raised a quarter meter further off than it shoots from: net_gap)
                        (mid - toward * (crate::field::barge::DEPTH / 2.0 + r.half_l + crate::robot::BUMPER_T + r.brain.net_gap() + 0.25), toward, r.brain.side(At::Net) == Side::Back)
                    } else {
                        // (its `out` is the way an ALGAE goes through it, off the field; and across,
                        // where it holds the ALGAE (processor_side, to its right) on the opening's
                        // middle)
                        let (_, mid, out) = w.field.processors.iter().find(|n| n.0 == r.alliance).copied().unwrap();
                        let back = r.brain.side(At::Processor) == Side::Back;
                        let ahead = if back { -out } else { out };
                        let right = Vector::new(-ahead.z, 0.0, ahead.x);
                        (mid - out * (r.half_l + crate::robot::BUMPER_T + r.brain.processor_gap()) - right * r.brain.processor_side(), out, back)
                    };
                    face_yaw(&mut c, if back { -face } else { face });
                    drive(&mut c, Vector::new(spot.x, 0.0, spot.z), 3.0);
                    let there = Vector::new(spot.x - p.x, 0.0, spot.z - p.z).length() < 0.05;
                    if self.phase == 10 && there { c.level = Some(if self.name == "net" { 4 } else { 1 }); self.phase = 11; self.t0 = t; }
                    // (at the NET: raised, then up to the BARGE, the ALGAE over the NET, and kept there
                    // while it shoots)
                    if self.name == "net" && ((self.phase == 11 && t > self.t0 + 1.6) || self.phase == 13) {
                        let close = spot + face * 0.25;
                        c.vx = 0.0; c.vz = 0.0;
                        drive(&mut c, Vector::new(close.x, 0.0, close.z), 1.0);
                        if self.phase == 11 && Vector::new(close.x - p.x, 0.0, close.z - p.z).length() < 0.05 { self.phase = 13; self.t0 = t; }
                    } else if self.phase == 11 && t > self.t0 + 1.6 { self.phase = 13; self.t0 = t; }
                    if self.phase == 13 { c.score = t < self.t0 + 0.4; }
                }
            }
            _ => {}
        }
        c
    }
}

/// an ALGAE on the carpet `ahead` m in front of robot `ri`
pub fn algae_ahead(w: &mut World, ri: usize, ahead: f32) { algae_at(w, ri, ahead, 0.0) }

/// an ALGAE on the carpet `ahead` m in front of robot `ri` and `aside` m to its right
pub fn algae_at(w: &mut World, ri: usize, ahead: f32, aside: f32) {
    let b = &w.physics.bodies[w.robots[ri].body];
    let at = b.translation() + *b.rotation() * (Vector::X * ahead + Vector::Z * aside) + Vector::Y * (pieces::ALGAE_R + 0.002);
    let g = pieces::algae(&mut w.physics, at);
    w.pieces.push(Piece { kind: Kind::Algae, body: g });
    w.scored.push(Scored::No);
}

/// a CORAL on the carpet `ahead` m in front of robot `ri`, turned `deg` from lengthwise
pub fn coral_ahead(w: &mut World, ri: usize, ahead: f32, deg: f32) { coral_at(w, ri, ahead, 0.0, deg) }

/// a CORAL on the carpet `ahead` m in front of robot `ri` and `aside` m to its right, turned `deg`
/// from lengthwise
pub fn coral_at(w: &mut World, ri: usize, ahead: f32, aside: f32, deg: f32) {
    let b = &w.physics.bodies[w.robots[ri].body];
    let (p, q) = (b.translation(), *b.rotation());
    let fwd = q * Vector::X;
    let at = p + fwd * ahead + q * Vector::Z * aside + Vector::Y * (pieces::CORAL_OR + 0.002);
    let yaw = (-fwd.z).atan2(fwd.x) + deg.to_radians();
    let c = pieces::coral(&mut w.physics, Pose::from_parts(at, Rotation::from_rotation_y(yaw)));
    w.pieces.push(Piece { kind: Kind::Coral, body: c });
    w.scored.push(Scored::No);
}

/// robot `ri` turned half round about its middle and moved `by` m the way it faced: its chassis, its
/// links and its rollers' own bodies all moved together, as one rigid thing
pub fn turn_around(w: &mut World, ri: usize, by: f32) {
    let pose = w.robots[ri].pose(&w.physics);
    let f = pose.rotation * Vector::X;
    shift(w, ri, Vector::new(f.x, 0.0, f.z).normalize_or_zero() * by, std::f32::consts::PI);
}

/// robot `ri` moved by `by` (world, level) and turned `yaw` about its middle, before the match starts:
/// its chassis, its links and its rollers' own bodies all moved together, as one rigid thing
pub fn shift(w: &mut World, ri: usize, by: Vector, yaw: f32) {
    let r = &w.robots[ri];
    let pose = r.pose(&w.physics);
    let c = pose.translation;
    let to = c + by;
    let turn = Pose::from_translation(to) * Pose::from_rotation(Rotation::from_rotation_y(yaw)) * Pose::from_translation(-c);
    let bodies: Vec<_> = std::iter::once(r.body).chain(r.links.iter().map(|l| l.body)).chain(r.wheel_bodies.iter().copied()).collect();
    for h in bodies {
        let b = &mut w.physics.bodies[h];
        let p = turn * *b.position();
        b.set_position(p, true);
        if b.is_kinematic() { b.set_next_kinematic_position(p); }
    }
    w.starts[ri] = to;
}
