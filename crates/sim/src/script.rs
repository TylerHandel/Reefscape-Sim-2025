//! Scripted scenes, for checking the robots without a person driving (the app's REEF_SCRIPT and the
//! examples run them):
//!   - "intake": a CORAL on the carpet ahead (ANGLE turns it from lengthwise), the robot drives at it
//!     intaking, and stops once it holds it;
//!   - "station": the robot drives to its nearer CORAL STATION, backs up to it and intakes;
//!   - "score<L>": as "intake", then auto-aligns to its REEF's left BRANCH, raises to L<L> and scores;
//!   - "algae<low|high>": auto-aligns to the REEF's nearest face and takes its ALGAE.

use rapier3d::math::{Pose, Rotation, Vector};

use crate::pieces::{self, Kind, Piece};
use crate::robot::Command;
use crate::world::{Scored, World};

pub struct Script { pub name: String, pub angle: f32, phase: u8, t0: f32 }

impl Script {
    pub fn new(name: &str, angle: f32) -> Self { Script { name: name.to_string(), angle, phase: 0, t0: 0.0 } }

    /// what the scene starts with
    pub fn setup(&self, w: &mut World, ri: usize) {
        if self.name == "intake" || self.name.starts_with("score") || self.name.starts_with("raise") { coral_ahead(w, ri, 1.25, self.angle); }
        if self.name == "groundalgae" || self.name == "net" || self.name == "processor" { algae_ahead(w, ri, 1.4); }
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
            "intake" => { c.intake = !holding; if t > 0.6 && !holding { c.vx = fwd.x * 0.45; c.vz = fwd.z * 0.45; } }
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
                c.intake = !holding && self.phase == 0;
                if t > 0.6 && !holding && self.phase == 0 { c.vx = fwd.x * 0.6; c.vz = fwd.z * 0.6; }
                if holding && self.phase == 0 { self.phase = 1; self.t0 = t; }
                if self.phase == 1 && t > self.t0 + 1.0 { c.level = Some(level); self.phase = 2; }
            }
            s if s.starts_with("score") => {
                let level: u8 = s[5..].parse().unwrap_or(4);
                if self.phase == 0 {
                    c.intake = !holding;
                    if t > 0.6 && !holding { c.vx = fwd.x * 0.6; c.vz = fwd.z * 0.6; }
                    if holding { self.phase = 1; self.t0 = t; }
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
                        let away = if r.brain.scores_back() { 1.0 } else { -1.0 };
                        if t > self.t0 + 0.6 { c.vx = away * fwd.x * 0.8; c.vz = away * fwd.z * 0.8; c.omega = 0.0; }
                    }
                }
            }
            s if s.starts_with("algae") => {
                let high = s.ends_with("high");
                let (vx, vz, w_) = w.align(ri, cam_right, true);
                c.vx = vx; c.vz = vz; c.omega = w_;
                if !algae && self.phase == 0 { c.level = Some(if high { 3 } else { 2 }); self.phase = 1; }
                if algae { c.vx = -fwd.x * 0.8; c.vz = -fwd.z * 0.8; c.omega = 0.0; }
            }
            "groundalgae" | "net" | "processor" => {
                c.algae_mode = true;
                if self.phase == 0 {
                    c.intake = !algae;
                    if t > 0.6 && !algae { c.vx = fwd.x * 0.6; c.vz = fwd.z * 0.6; }
                    if algae && self.name != "groundalgae" { self.phase = 1; self.t0 = t; }
                } else {
                    // (to the NET from our side of the BARGE, or backed up to the PROCESSOR)
                    let (spot, face) = if self.name == "net" {
                        let (_, mid, _) = w.field.nets.iter().find(|n| n.0 == r.alliance).copied().unwrap();
                        let toward = if mid.x > p.x { Vector::X } else { -Vector::X };
                        (mid - toward * (crate::field::barge::DEPTH / 2.0 + r.half_l + crate::robot::BUMPER_T + 0.5), toward)
                    } else {
                        // (its `out` is the way an ALGAE goes through it, off the field)
                        let (_, mid, out) = w.field.processors.iter().find(|n| n.0 == r.alliance).copied().unwrap();
                        (mid - out * (r.half_l + crate::robot::BUMPER_T + 0.4), out)
                    };
                    face_yaw(&mut c, face);
                    drive(&mut c, Vector::new(spot.x, 0.0, spot.z), 3.0);
                    let there = Vector::new(spot.x - p.x, 0.0, spot.z - p.z).length() < 0.05;
                    if self.phase == 1 && there { c.level = Some(if self.name == "net" { 4 } else { 1 }); self.phase = 2; self.t0 = t; }
                    // (at the NET: raised, then up to the BARGE, the ALGAE over the NET)
                    if self.phase >= 2 && self.name == "net" && t > self.t0 + 1.6 {
                        let close = spot + face * 0.25;
                        c.vx = 0.0; c.vz = 0.0;
                        drive(&mut c, Vector::new(close.x, 0.0, close.z), 1.0);
                        if self.phase == 2 && Vector::new(close.x - p.x, 0.0, close.z - p.z).length() < 0.05 { self.phase = 3; self.t0 = t; }
                    } else if self.phase == 2 && t > self.t0 + 1.6 { self.phase = 3; self.t0 = t; }
                    if self.phase == 3 { c.score = t < self.t0 + 0.4; }
                }
            }
            _ => {}
        }
        c
    }
}

/// an ALGAE on the carpet `ahead` m in front of robot `ri`
pub fn algae_ahead(w: &mut World, ri: usize, ahead: f32) {
    let b = &w.physics.bodies[w.robots[ri].body];
    let at = b.translation() + *b.rotation() * Vector::X * ahead + Vector::Y * (pieces::ALGAE_R + 0.002);
    let g = pieces::algae(&mut w.physics, at);
    w.pieces.push(Piece { kind: Kind::Algae, body: g });
    w.scored.push(Scored::No);
}

/// a CORAL on the carpet `ahead` m in front of robot `ri`, turned `deg` from lengthwise
pub fn coral_ahead(w: &mut World, ri: usize, ahead: f32, deg: f32) {
    let b = &w.physics.bodies[w.robots[ri].body];
    let (p, q) = (b.translation(), *b.rotation());
    let fwd = q * Vector::X;
    let at = p + fwd * ahead + Vector::Y * (pieces::CORAL_OR + 0.002);
    let yaw = (-fwd.z).atan2(fwd.x) + deg.to_radians();
    let c = pieces::coral(&mut w.physics, Pose::from_parts(at, Rotation::from_rotation_y(yaw)));
    w.pieces.push(Piece { kind: Kind::Coral, body: c });
    w.scored.push(Scored::No);
}
