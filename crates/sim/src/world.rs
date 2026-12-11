//! A match: the field, the pieces, the robots and the human players, stepped together; and the
//! score, judged from where the pieces physically are.

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::field::{self, Alliance, Field, IN};
use crate::pieces::{self, Kind, Piece, ALGAE_R, CORAL_IR, CORAL_LEN};
use crate::robot::{At, Build, Robot, Side};
use crate::rollers::Rollers;

pub const DT: f32 = 1.0 / 120.0;

/// The step's contact hook: an ALGAE's shell's contacts made to do nothing (its soft contacts are
/// joints, algae.rs); a hull split for its rigid contacts met by its pieces or its whole
/// (field::rigid_hulls); a piece's contacts (a CORAL's, an ALGAE's core's) given the friction of the
/// two materials (materials.rs); and the rollers' surfaces moving
pub struct Hooks<'a>(pub &'a Rollers);

impl PhysicsHooks for Hooks<'_> {
    fn filter_contact_pair(&self, ctx: &PairFilterContext) -> Option<SolverFlags> {
        crate::field::hull_filter(ctx)
    }
    fn modify_solver_contacts(&self, ctx: &mut ContactModificationContext) {
        if crate::algae::neutralize(ctx) { return }
        let (c1, c2) = (&ctx.colliders[ctx.collider1], &ctx.colliders[ctx.collider2]);
        if let Some(mu) = crate::materials::pair(crate::materials::material(c1), crate::materials::material(c2)) {
            if let Some(m) = ctx.rigid_mut() { *m.friction = mu; }
        }
        self.0.modify_solver_contacts(ctx);
    }
}

/// the match's periods (s)
pub const AUTO: f32 = 15.0;
pub const TELEOP: f32 = 135.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase { Pre, Auto, Teleop, Done }

/// Where a scored piece is (so it's counted once, and uncounted if it leaves)
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Scored { No, Branch(Alliance, usize, bool), Trough(Alliance, bool), Processor(Alliance, bool), Net(Alliance, bool) }

#[derive(Debug, Clone, Default)]
pub struct Score { pub blue: i32, pub red: i32, pub coral: [[u8; 4]; 2], pub algae_net: [u8; 2], pub algae_processor: [u8; 2], pub leave: [i32; 2], pub barge: [i32; 2] }

/// A human player at a CORAL STATION: how many CORAL they have, and how long until they can drop
/// the next
#[derive(Debug, Clone, Copy)]
pub struct HumanPlayer { pub supply: u32, pub wait: f32 }

pub struct World {
    pub physics: PhysicsWorld,
    pub rollers: Rollers,
    /// the ALGAE's soft contacts, and each one's patches (where it's pressed flat) for drawing
    pub soft: crate::algae::Soft,
    pub field: Field,
    pub pieces: Vec<Piece>,
    pub scored: Vec<Scored>,
    pub robots: Vec<Robot>,
    pub hp: Vec<HumanPlayer>,
    pub phase: Phase,
    /// time into the current period (s)
    pub clock: f32,
    pub time: f32,
    pub score: Score,
    /// each robot's start (for LEAVE)
    pub starts: Vec<Vector>,
}

impl World {
    /// The field with its pieces staged, and the robots (blue's then red's) at their starts
    pub fn new(blue: Vec<Build>, red: Vec<Build>) -> World {
        let mut physics = PhysicsWorld::default();
        physics.gravity = Vector::new(0.0, -9.81, 0.0);
        physics.integration_parameters.dt = DT;
        physics.integration_parameters.num_solver_iterations = std::env::var("ITER").ok().and_then(|v| v.parse().ok()).unwrap_or(6);
        // (how near two things must come for contacts between them to be made ahead of their
        // touching: Rapier's 2 cm default lets a square edge a piece is passing push on it from a
        // centimetre off, along the edge's normal: a wall where there's a gap)
        physics.integration_parameters.normalized_prediction_distance = std::env::var("PRED").ok().and_then(|v| v.parse().ok()).unwrap_or(0.02);
        // (EXP_* knobs, for the stress scenes: examples/stress.rs)
        {
            let ip = &mut physics.integration_parameters;
            let f = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<f32>().ok());
            if let Some(v) = f("EXP_CNF") { ip.contact_softness.natural_frequency = v; }
            if let Some(v) = f("EXP_CDR") { ip.contact_softness.damping_ratio = v; }
            if let Some(v) = f("EXP_SNF") { ip.static_contact_softness.natural_frequency = v; }
            if let Some(v) = f("EXP_SDR") { ip.static_contact_softness.damping_ratio = v; }
            if let Some(v) = f("EXP_MCV") { ip.normalized_max_corrective_velocity = v; }
            if let Some(v) = f("EXP_PGS") { ip.num_internal_pgs_iterations = v as usize; }
            if let Some(v) = f("EXP_STAB") { ip.num_internal_stabilization_iterations = v as usize; }
            if let Some(v) = f("EXP_CCD") { ip.max_ccd_substeps = v as usize; }
            if let Some(v) = f("EXP_RECYC") { if v <= 0.0 { ip.contact_recycling = false; } else { ip.normalized_contact_recycle_distance = v; } }
            if let Some(v) = f("EXP_WSJ") { ip.warmstart_joints = v > 0.0; }
        }
        let field = Field::build(&mut physics, [true; 6]);
        let rollers = Rollers::default();
        let mut w = World { physics, rollers, soft: Default::default(), field, pieces: Vec::new(), scored: Vec::new(), robots: Vec::new(), hp: vec![HumanPlayer { supply: 29, wait: 0.0 }; 4], phase: Phase::Pre, clock: 0.0, time: 0.0, score: Score::default(), starts: Vec::new() };
        w.stage();
        for (alliance, builds) in [(Alliance::Blue, blue), (Alliance::Red, red)] {
            let n = builds.len();
            for (i, b) in builds.into_iter().enumerate() {
                // (on the ROBOT STARTING LINE, facing the REEF, spread across the field)
                let fy = field::W / 2.0 + (i as f32 - (n as f32 - 1.0) / 2.0) * 2.0;
                let half = b.frame[0] / 2.0 + crate::robot::BUMPER_T;
                let (x, z) = alliance.fw(field::START_FX + half - 0.05, fy);
                let yaw = alliance.yaw(180.0);
                let r = Robot::new(&mut w.physics, &w.rollers, b, alliance, Vector::new(x, 0.0, z), yaw);
                w.starts.push(Vector::new(x, 0.0, z));
                w.robots.push(r);
            }
        }
        w
    }

    /// The pieces where a match starts them: a CORAL on each CORAL MARK with an ALGAE on top, and 6
    /// ALGAE on each REEF
    fn stage(&mut self) {
        for a in [Alliance::Blue, Alliance::Red] {
            for &(fx, fy) in &field::CORAL_MARKS {
                let (x, z) = a.fw(fx, fy);
                // (standing on end)
                let c = pieces::coral(&mut self.physics, Pose::from_parts(Vector::new(x, CORAL_LEN / 2.0 + 0.002, z), Rotation::from_rotation_z(std::f32::consts::FRAC_PI_2)));
                self.pieces.push(Piece { kind: Kind::Coral, body: c });
                let g = pieces::algae(&mut self.physics, Vector::new(x, CORAL_LEN + ALGAE_R - 0.03, z));
                self.pieces.push(Piece { kind: Kind::Algae, body: g });
            }
        }
        for k in 0..2 {
            let (_, c, faces, _) = self.field.reefs[k].clone();
            for face in faces.iter() {
                // (resting on a face's two BRANCHES, against the pipes they come off: high on every
                // other face. Where a whole, soft ALGAE settles there, barely squashed: out where it
                // touches those pipes, on the L2 BRANCHES or between the L3 and L4 ones)
                let high = face.high;
                let r = 27.05 * IN;
                let h = if high { 51.9 * IN } else { 36.65 * IN };
                let at = c + face.out * r + Vector::Y * h;
                let g = pieces::algae(&mut self.physics, at);
                self.pieces.push(Piece { kind: Kind::Algae, body: g });
            }
        }
        self.scored = vec![Scored::No; self.pieces.len()];
    }

    pub fn start(&mut self) { self.phase = Phase::Auto; self.clock = 0.0; for r in &mut self.robots { r.enabled = true; } }

    /// One step
    pub fn step(&mut self) {
        let dt = DT;
        // the match clock
        match self.phase {
            Phase::Auto => { self.clock += dt; if self.clock >= AUTO { self.phase = Phase::Teleop; self.clock = 0.0; self.judge_leave(); } }
            Phase::Teleop => { self.clock += dt; if self.clock >= TELEOP { self.phase = Phase::Done; self.clock = 0.0; for r in &mut self.robots { r.enabled = false; } self.judge_barge(); } }
            _ => {}
        }
        // what each robot's sensors see
        for ri in 0..self.robots.len() {
            let chassis = self.robots[ri].pose(&self.physics);
            let poses = self.robots[ri].link_poses(chassis);
            let r = &mut self.robots[ri];
            for (zi, z) in r.zones.iter().enumerate() {
                let frame = match z.on { crate::robot::Parent::Chassis => chassis, crate::robot::Parent::Link(k) => poses[k] };
                let inv = frame.inverse();
                let mut seen = Vec::new();
                for (pi, p) in self.pieces.iter().enumerate() {
                    let b = &self.physics.bodies[p.body];
                    let inside = |q: Vector| { let l = inv * q - z.center; l.x.abs() <= z.half.x && l.y.abs() <= z.half.y && l.z.abs() <= z.half.z };
                    let ends = z.ends && p.kind == Kind::Coral && {
                        let a = *b.rotation() * Vector::X * (crate::pieces::CORAL_LEN / 2.0 - 0.02);
                        inside(b.translation() + a) || inside(b.translation() - a)
                    };
                    if inside(b.translation()) || ends { seen.push((p.kind, pi)); }
                }
                r.seen[zi] = seen;
            }
        }
        // (at one of its CORAL STATIONS: within a robot's length of the opening)
        for r in &mut self.robots {
            let p = self.physics.bodies[r.body].translation();
            r.near_station = self.field.stations.iter().any(|s| s.alliance == r.alliance && Vector::new(s.mid.x - p.x, 0.0, s.mid.z - p.z).length() < r.half_l + crate::robot::BUMPER_T + 0.75);
            let (_, _, faces, _) = self.field.reef(r.alliance);
            r.reef_gap = faces.iter().map(|f| (Vector::new(p.x, 0.0, p.z) - f.mid).dot(f.out)).fold(f32::MIN, f32::max) - r.half_l - crate::robot::BUMPER_T;
            // (how its front faces its REEF's nearest face (the one auto-align takes it to), its NET
            // and its PROCESSOR: what the code that picks which end to use by heading reads)
            let f = *self.physics.bodies[r.body].rotation() * Vector::X;
            let f = Vector::new(f.x, 0.0, f.z).normalize_or_zero();
            r.facing.reef = nearest_face(faces, p).map(|face| -face.out.dot(f)).unwrap_or(0.0);
            r.reef_algae_high = nearest_face(faces, p).is_some_and(|face| face.high);
            r.facing.net = self.field.nets.iter().find(|n| n.0 == r.alliance).map(|n| f.x * (n.1.x - p.x).signum()).unwrap_or(0.0);
            r.facing.processor = self.field.processors.iter().find(|n| n.0 == r.alliance).map(|n| f.dot(n.2)).unwrap_or(0.0);
        }
        for p in &self.pieces { self.physics.bodies[p.body].reset_forces(false); }
        for r in &mut self.robots { r.pre_step(&mut self.physics, &self.rollers, &self.pieces, &self.soft, dt); }
        self.human_players(dt);
        let balls: Vec<RigidBodyHandle> = self.pieces.iter().filter(|p| p.kind == Kind::Algae).map(|p| p.body).collect();
        // (an ALGAE a gripper has hold of doesn't press on that gripper: the hold is its wheels' sum)
        self.soft.skip = self.robots.iter().flat_map(|r| r.soft_skips()).collect();
        self.soft.pre_step(&mut self.physics, &self.rollers, &balls);
        self.physics.step_with_events(&Hooks(&self.rollers), &());
        for r in &mut self.robots { r.stall(&self.physics, &self.pieces, &self.soft); }
        for r in &mut self.robots { r.grips(&self.physics, &self.rollers, &self.soft); }
        for r in &mut self.robots { r.suction(&mut self.physics, &self.rollers, &self.pieces); }
        for ri in 0..self.robots.len() {
            // (a piece is in one gripper at a time: not one another robot, or a cup, has)
            let taken: Vec<RigidBodyHandle> = self.robots.iter().enumerate().flat_map(|(k, r)| r.held.iter().map(|h| h.piece).chain(r.gripped.iter().filter(move |_| k != ri).map(|g| g.piece))).collect();
            self.robots[ri].holds(&mut self.physics, &self.pieces, &self.soft, &taken);
        }
        self.time += dt;
        self.judge();
    }

    /// The human players: each drops a CORAL into their chute when one of their robots wants one
    /// (it's intaking near the station, or driving toward it without a CORAL), one at a time: the
    /// next once the last has left the chute and they've reached for another
    fn human_players(&mut self, dt: f32) {
        for (si, st) in self.field.stations.clone().iter().enumerate() {
            let hp = &mut self.hp[si];
            hp.wait = (hp.wait - dt).max(0.0);
            if hp.wait > 0.0 || hp.supply == 0 || self.phase == Phase::Done || self.phase == Phase::Pre { continue }
            // (who's coming for one: the nearest robot of theirs that wants a CORAL and is intaking
            // near the station, driving at it, or at it)
            let wanted = self.robots.iter().filter_map(|r| {
                if r.alliance != st.alliance || !r.brain.wants_coral() { return None }
                let b = &self.physics.bodies[r.body];
                let p = b.translation();
                let to = Vector::new(st.mid.x - p.x, 0.0, st.mid.z - p.z);
                let d = to.length();
                let toward = b.linvel().dot(to / d.max(1e-3));
                ((r.cmd.intake && d < 2.2) || (d < 3.0 && toward > 0.8) || d < 1.4).then_some((d, p))
            }).min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((_, at)) = wanted else { continue };
            // (the chute clear: no CORAL near the drop or still sliding down)
            let busy = self.pieces.iter().any(|p| p.kind == Kind::Coral && {
                let q = self.physics.bodies[p.body].translation();
                let rel = q - st.mid;
                rel.dot(st.out) < 0.15 && rel.dot(st.out) > -0.9 && rel.dot(st.along).abs() < 1.1 && q.y > 0.85
            });
            if busy { continue }
            // a CORAL down the chute near its top, end first (it slides out of the opening end first,
            // into a robot's intake), dropped in front of that robot (as a good human player does,
            // give or take a few cm) and a little turned
            let jitter = ((self.time * 7.31).sin()) * 0.25;
            let aim = (at - st.mid).dot(st.along).clamp(-field::station::OPEN_W / 2.0 + 0.2, field::station::OPEN_W / 2.0 - 0.2);
            let c55 = field::station::CHUTE_DEG.to_radians();
            let down = (st.out * c55.cos() - Vector::Y * c55.sin()).normalize();
            let side = Rotation::from_axis_angle(Vector::Y, jitter * 0.3);
            let rot = Rotation::from_rotation_arc(Vector::X, side * down);
            let c = pieces::coral(&mut self.physics, Pose::from_parts(st.drop + st.along * (aim + jitter * 0.12), rot));
            self.physics.bodies[c].set_linvel(-st.out * 0.2 - Vector::Y * 0.3, true);
            self.pieces.push(Piece { kind: Kind::Coral, body: c });
            self.scored.push(Scored::No);
            let hp = &mut self.hp[si];
            hp.supply -= 1;
            hp.wait = 1.2;
        }
    }

    fn auto(&self) -> bool { self.phase == Phase::Auto }

    /// LB / RB: the robot drives itself to the nearest face of its REEF, square to it, lined up on
    /// the BRANCH that's on the left (or right) as the camera sees it (cam_right: the camera's right,
    /// level). The command (field velocity, turn) that takes it there.
    pub fn align(&self, ri: usize, cam_right: Vector, left: bool) -> (f32, f32, f32) {
        let r = &self.robots[ri];
        let b = &self.physics.bodies[r.body];
        let p = b.translation();
        let (_, _, faces, _) = self.field.reef(r.alliance);
        let Some(face) = nearest_face(faces, p) else { return (0.0, 0.0, 0.0) };
        let out = face.out;
        let side = Vector::new(-out.z, 0.0, out.x);
        let back = r.half_l + crate::robot::BUMPER_T + r.brain.standoff();
        let spots = [face.mid + out * back + side * field::reef::SIDE, face.mid + out * back - side * field::reef::SIDE];
        // (which is on the camera's left; without a CORAL, the face's middle, where its ALGAE is; for
        // L1 the middle too: the trough runs the face's width, and at a BRANCH, L2 is right over it)
        let (a, bb) = (spots[0].dot(cam_right), spots[1].dot(cam_right));
        // (its scoring end to the REEF: its front, or for a robot that scores out its back, its back;
        // one that can use either, the one it's chosen, the end that faced it more)
        let ahead = if r.brain.side(At::Reef) == Side::Back { out } else { -out };
        // (for the ALGAE, where across its width it takes one, on the face's middle: its right (+z)
        // is the forward way turned a quarter clockwise, seen from above)
        let right = Vector::new(-ahead.z, 0.0, ahead.x);
        let want = if !r.brain.holding().0 { face.mid + out * back - right * r.brain.algae_side() }
            else if r.brain.level() == 1 { face.mid + out * back } else if (a < bb) == left { spots[0] } else { spots[1] };
        // (as the teams' auto-align does: the last half meter in only once the mechanism has got
        // where it's going, so nothing swings into the REEF)
        // (a joint held where it is by something it's pressing on isn't moving: only one on its way)
        let moving = r.joints.iter().any(|j| (j.q - j.target.clamp(j.lo, j.hi)).abs() > 0.04 && (j.q - j.prev).abs() > 1e-4);
        // (nor while it's still turning to face it: a square robot turning near the REEF would catch
        // a corner on it)
        let f = *b.rotation() * Vector::X;
        let yaw = (-f.z).atan2(f.x);
        let goal = (-ahead.z).atan2(ahead.x);
        let mut e = goal - yaw;
        while e > std::f32::consts::PI { e -= std::f32::consts::TAU; }
        while e < -std::f32::consts::PI { e += std::f32::consts::TAU; }
        let want = if moving || e.abs() > 0.4 { want + out * 0.45 } else { want };
        let d = Vector::new(want.x - p.x, 0.0, want.z - p.z);
        let dist = d.length();
        // (fast from afar, easing in: as fast as stops it there)
        let speed = (2.0 * 5.0 * dist).sqrt().min(r.max_speed * 0.9).min(dist * 6.0);
        let v = if dist > 1e-4 { d / dist * speed } else { Vector::ZERO };
        // (and close to it, it backs off before it turns)
        let omega = if e.abs() > 0.4 && r.reef_gap < 0.3 { 0.0 } else { (e * 7.0).clamp(-r.max_omega, r.max_omega) };
        (v.x, v.z, omega)
    }

    /// Each piece judged where it is: a CORAL on a BRANCH (the BRANCH inside its volume) or in a
    /// trough; an ALGAE through a PROCESSOR or in a NET. Points for each the first time, taken back
    /// if it leaves.
    fn judge(&mut self) {
        let touching_robot = |w: &World, b: RigidBodyHandle| -> bool {
            let body = &w.physics.bodies[b];
            body.colliders().iter().any(|&c| w.physics.narrow_phase.contact_pairs_with(c).any(|pair| {
                let other = if pair.collider1 == c { pair.collider2 } else { pair.collider1 };
                let ob = w.physics.colliders.get(other).and_then(|o| o.parent());
                pair.has_any_active_contact() && ob.is_some_and(|ob| w.robots.iter().any(|r| r.body == ob || r.links.iter().any(|l| l.body == ob)))
            }))
        };
        for i in 0..self.pieces.len() {
            let p = self.pieces[i];
            let b = &self.physics.bodies[p.body];
            let now = match p.kind {
                Kind::Coral => {
                    let (axis, mid) = pieces::coral_axis(b);
                    let inside = |q: Vector| { let r = q - mid; let a = r.dot(axis); a.abs() < CORAL_LEN / 2.0 && (r - axis * a).length() < CORAL_IR + 0.004 };
                    let mut s = Scored::No;
                    'reefs: for (alliance, c, faces, branches) in &self.field.reefs {
                        for (bi, br) in branches.iter().enumerate() {
                            // (any of the BRANCH's last 25 cm inside the CORAL)
                            let d = (br.tip - br.base).normalize();
                            if (0..6).any(|k| inside(br.tip - d * (k as f32 * 0.05))) { s = Scored::Branch(*alliance, bi, false); break 'reefs; }
                        }
                        // (in a trough: low against a face)
                        for f in faces {
                            let rel = mid - *c;
                            let out = rel.dot(f.out);
                            let along = rel.dot(Vector::new(-f.out.z, 0.0, f.out.x));
                            if mid.y > 0.28 && mid.y < 0.62 && out > field::reef::APOTHEM - field::reef::TROUGH_DEPTH - 0.05 && out < field::reef::APOTHEM + 0.08 && along.abs() < 0.48 {
                                s = Scored::Trough(*alliance, false);
                                break 'reefs;
                            }
                        }
                    }
                    s
                }
                Kind::Algae => {
                    let q = b.translation();
                    let mut s = Scored::No;
                    for (alliance, mid, out) in &self.field.processors {
                        if (q - *mid).dot(*out) > 0.35 && (q - *mid).length() < 1.5 { s = Scored::Processor(*alliance, false); }
                    }
                    for (alliance, mid, half) in &self.field.nets {
                        let rel = q - *mid;
                        if rel.x.abs() < half[0] && rel.z.abs() < half[1] && q.y > mid.y - 0.05 && q.y < field::barge::TOP + ALGAE_R && b.linvel().length() < 1.0 {
                            s = Scored::Net(*alliance, false);
                        }
                    }
                    s
                }
            };
            let was = self.scored[i];
            let same = |a: Scored, b: Scored| match (a, b) {
                (Scored::Branch(x, i, _), Scored::Branch(y, j, _)) => x == y && i == j,
                (Scored::Trough(x, _), Scored::Trough(y, _)) | (Scored::Processor(x, _), Scored::Processor(y, _)) | (Scored::Net(x, _), Scored::Net(y, _)) => x == y,
                (Scored::No, Scored::No) => true,
                _ => false,
            };
            if same(was, now) { continue }
            // (a scored CORAL or NET ALGAE mustn't be touching its alliance's robot; a PROCESSOR one
            // has gone through)
            if !matches!(now, Scored::No | Scored::Processor(..)) && touching_robot(self, p.body) { continue }
            // (a CORAL is held on a branch only if it's settled there: slow)
            if matches!(now, Scored::Branch(..) | Scored::Trough(..)) && b.linvel().length() > 0.6 { continue }
            // a processed ALGAE stays scored
            if matches!(was, Scored::Processor(..)) { continue }
            self.points(was, -1);
            let auto = self.auto();
            let now = match now { Scored::Branch(a, i, _) => Scored::Branch(a, i, auto), Scored::Trough(a, _) => Scored::Trough(a, auto), Scored::Processor(a, _) => Scored::Processor(a, auto), Scored::Net(a, _) => Scored::Net(a, auto), s => s };
            self.points(now, 1);
            self.scored[i] = now;
        }
    }

    fn points(&mut self, s: Scored, sign: i32) {
        let (a, pts, which) = match s {
            Scored::No => return,
            Scored::Branch(a, bi, auto) => {
                let level = self.field.reef(a).3[bi].level;
                let p = match (level, auto) { (2, true) => 4, (2, false) => 3, (3, true) => 6, (3, false) => 4, (_, true) => 7, (_, false) => 5 };
                (a, p, Some(level as usize - 1))
            }
            Scored::Trough(a, auto) => (a, if auto { 3 } else { 2 }, Some(0)),
            Scored::Processor(a, _) => { let k = if a == Alliance::Blue { 0 } else { 1 }; self.score.algae_processor[k] = (self.score.algae_processor[k] as i32 + sign) as u8; (a, 6, None) }
            Scored::Net(a, _) => { let k = if a == Alliance::Blue { 0 } else { 1 }; self.score.algae_net[k] = (self.score.algae_net[k] as i32 + sign) as u8; (a, 4, None) }
        };
        let k = if a == Alliance::Blue { 0 } else { 1 };
        if let Some(l) = which { self.score.coral[k][l] = (self.score.coral[k][l] as i32 + sign) as u8; }
        if a == Alliance::Blue { self.score.blue += sign * pts; } else { self.score.red += sign * pts; }
    }

    /// LEAVE: each robot whose bumpers are clear of its ROBOT STARTING LINE at AUTO's end
    fn judge_leave(&mut self) {
        for r in &self.robots {
            let p = self.physics.bodies[r.body].translation();
            let (line_x, _) = r.alliance.fw(field::START_FX, 0.0);
            let clear = (p.x - line_x).abs() > r.half_l + crate::robot::BUMPER_T && (p.x - line_x).signum() == (field::HL * if r.alliance == Alliance::Blue { -1.0 } else { 1.0 } - line_x).signum();
            if clear {
                let k = if r.alliance == Alliance::Blue { 0 } else { 1 };
                self.score.leave[k] += 3;
                if k == 0 { self.score.blue += 3 } else { self.score.red += 3 }
            }
        }
    }

    /// The BARGE at the match's end: off the carpet on a CAGE (deep 12, shallow 6), or PARKED in the
    /// BARGE ZONE (2)
    fn judge_barge(&mut self) {
        for r in &self.robots {
            let b = &self.physics.bodies[r.body];
            let p = b.translation();
            let k = if r.alliance == Alliance::Blue { 0 } else { 1 };
            let bx = field::barge::FX - field::HL;
            let near = |c: &Vector| (p.x - c.x).abs() < 0.9 && (p.z - c.z).abs() < 0.6;
            let mut pts = 0;
            if p.y > 0.06 {
                if let Some(&(_, _, deep)) = self.field.cages.iter().find(|(a, c, _)| *a == r.alliance && near(c)) { pts = if deep { 12 } else { 6 }; }
            }
            if pts == 0 {
                let s = if r.alliance == Alliance::Blue { -1.0 } else { 1.0 };
                let zone_z = (field::barge::CAGES[0] + field::barge::CAGES[2]) / 2.0 * s;
                if (p.x - bx).abs() < field::barge::DEPTH / 2.0 + 0.03 + r.half_l + crate::robot::BUMPER_T && (p.z - zone_z).abs() < 1.86 + r.half_w { pts = 2; }
            }
            self.score.barge[k] += pts;
            if k == 0 { self.score.blue += pts } else { self.score.red += pts }
        }
    }
}

/// A REEF's face nearest `p` (its middle nearest): the one auto-align takes a robot to
pub fn nearest_face(faces: &[field::Face], p: Vector) -> Option<&field::Face> {
    faces.iter().min_by(|a, b| (a.mid - p).length().total_cmp(&(b.mid - p).length()))
}
