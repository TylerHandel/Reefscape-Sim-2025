//! 1690 Orbit (2025), from their public CAD release: the intake, the indexer, the elevator and its
//! "wand" where that CAD puts them.
//!   - a full-width ground intake on long arms (rows of compliant stars over a 2 in roller);
//!   - an indexer whose compliant wheels close in to a CORAL's width and feed it back end first,
//!     to a stop under the wand;
//!   - an elevator at the middle of the robot, its carriage carrying the wand: an arm hanging from a
//!     pivot with a vacuum cup at its tip. Let down onto a CORAL in the indexer, the cup holds it by
//!     its side (a pump draws the vacuum); the wand swings forward, standing the CORAL up, and lets
//!     go over a BRANCH; or back, over the robot's back, for the end that faces the REEF more (the
//!     wand's pivot is at the robot's middle, and nothing in the CAD stops it either way).
//! The intake's rollers are laid out as 5940's proven intake (a heuristic, as for 1678); the wand
//! and its cup are the CAD's. The cup holds what it touches while its pump runs (robot.rs). A CORAL
//! that's come onto the indexer's tray is in its wheels' hold (build()'s `holds`, robot.rs `Hold`):
//! turned end first, centered, fed back to the stop, and given up to the cup there.
//!
//! ALGAE (their code isn't public: a heuristic, from what the CAD shows): the same cup, in the
//! middle of the pump's 18 cm housing at the wand's tip, holds an ALGAE by its side.
//!   - from the REEF: the wand swung out level, the cup at the ALGAE's middle, the robot driving in
//!     till the cup's on it; held, lifted up off the BRANCHES it rests on, then pulled out, and
//!     carried on the wand pointing straight up (it swings over the top: nothing in the CAD stops
//!     it), the ALGAE over the robot's middle;
//!   - the NET: all the way up, the wand wound back over the top and swung forward, letting go of
//!     it short of straight up, so it's lobbed over the BARGE's near side and drops into the NET;
//!   - the PROCESSOR: held low out in front, then flicked, the wand swinging up while the elevator
//!     drops, so it's carried forward level, and let go to roll in through the opening;
//!   - off the carpet, over the robot's back: in the CAD the carriage rides at the top of its
//!     stage, with some 0.6 m of rail below it before anything (the indexer's floor) stops it, so
//!     with the wand swung out behind (some 70 degrees), it runs on down till the cup's square on
//!     the upper side of an ALGAE lying just off the back bumper (the robot backs into it; the cup
//!     seals only on one met square, within some 5 cm of its line). In front, the folded intake
//!     stands up in the wand's way (deployed, it holds the ball out past the wand's reach). Held,
//!     the elevator lifts it high enough to swing it under the pivot, clear of the robot, and on up
//!     over the top, as one off the REEF;
//!   - the REEF's ALGAE, the NET and the PROCESSOR likewise with either end, the wand's poses
//!     mirrored: about straight down for the REEF (swung out from hanging down), about straight up
//!     for the NET and the PROCESSOR (swung out over the top from holding it up);
//!   - not a CORAL and an ALGAE at once (one cup).

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::drive::DriveCfg;
use crate::field::reef;
use crate::pieces::{Kind, CORAL_OR};
use crate::robot::{At, Brain, Build, Driver, Facing, Hold, Io, Joint, JointKind, Parent, Side, Sides, Zone};
use crate::materials::{Material, WithMaterial};
use crate::rollers::Roller;

/// the frame's half length (29.5 in square)
const HALF: f32 = 0.375;
/// the intake's pivot (robot frame; its CAD pose is deployed)
const INTAKE_PIVOT: [f32; 2] = [0.21, 0.23];
/// the wand's pivot with the elevator where the CAD has it (robot frame); each stage's travel
const PIVOT: [f32; 2] = [0.0, 0.987];
const STAGE: f32 = 0.6;
/// how far the elevator goes below where the CAD has it (letting the wand down onto a CORAL). In
/// the CAD the stage is down on the frame, and its carriage rides at the stage's top, with ~0.6 m of
/// rail below it before its lowest block meets the indexer's floor: the carriage runs down it
const DOWN: f32 = 0.16;
/// how far the carriage runs down its stage at most (letting the wand, swung out behind, down onto
/// an ALGAE on the carpet)
const DEEP: f32 = 0.55;
/// the wand: pivot to the cup's face (its tip)
const WAND: f32 = 0.585;
/// the indexer's floor
const TRAY: f32 = 0.153;
/// the intake folded part way (its squish wheels out from over the tray's front) and the elevator's
/// height carrying a CORAL over the tray clear of them, the intake folded all the way
const FOLD: f32 = 0.6;
const CARRY: f32 = 0.25;
/// how far scoring lets a CORAL down onto L2's slanted tip before letting go (further, its wall
/// meets the BRANCH below the tip and twists it on the cup), and onto L4's post
const PLACE: f32 = 0.015;
const PLACE_L4: f32 = 0.07;
/// L3: how far past level the wand swings (deg: the CORAL leans back that far from upright; at 27
/// its lower end reaches as far as it does upright), how far over the tip its lower end's middle
/// comes in (its rim on the robot's side, the lower one leaning, clear of the tip), and how far
/// it's let down from there before it's let go (the tip inside its mouth)
const L3_LEAN: f32 = 27.0;
const L3_OVER: f32 = 0.04;
const PLACE_L3: f32 = 0.05;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Pose1690 { Stow, Intake, Station, Grab, Level(u8), AlgaeReef(bool), AlgaeGround, AlgaeHold, Net, Processor }

pub struct Orbit { pose: Pose1690, level: u8, coral: bool, indexed: bool, deb: [f32; 3], vacuum: bool, grab: f32, settle: f32, clear: f32, tries: u8, floor: bool, scoop: f32, gone: f32, release: f32, lower: f32,
    /// an ALGAE on the cup; how long it's been throwing one (NET, PROCESSOR)
    algae: bool, throw: f32,
    /// (off the carpet: an ALGAE met square enough on the cup for it to seal, the pump on)
    seal: bool,
    /// which end it's scoring with (or taking the REEF's ALGAE with), once it's set to (kept while
    /// it's out there); and how the robot faced each place last step, to choose by till then
    side: Option<Side>, side_at: At, facing: Facing }

fn debounce(now: bool, was: bool, t: &mut f32, dt: f32) -> bool {
    if now == was { *t = 0.0; return was }
    *t += dt;
    if (now && *t > 0.06) || (!now && *t > 0.25) { *t = 0.0; now } else { was }
}

/// The wand's angle and the elevator's height (from the CAD's) for a level: the wand swung forward
/// level, the CORAL standing on the cup's face, its bottom just above the BRANCH's tip (L4's post's
/// top; L2's slanted tip, the next BRANCH up only just clear of its top). L3: the wand swung on
/// past level (L3_LEAN), the CORAL leaning back from the REEF toward the BRANCH's own slant, its
/// lower end over the tip: let go, it slides down its own length onto the BRANCH. (Stood upright
/// over L3's tip, as over L2's, one in four stayed standing on the tip against L4's post behind
/// it; L2 has nothing behind to lean on, and its tip is too low for the wand to lean one there.)
/// L1: the elevator all the way down, the wand short of level, the CORAL's top leaning toward the
/// REEF, over the trough (it falls in, top first, onto the trough's floor)
fn level_aim(l: u8) -> (f32, f32) {
    if l == 1 { return (80.0f32.to_radians(), -DOWN); }
    let lean = if l == 3 { L3_LEAN.to_radians() } else { 0.0 };
    let top = match l { 4 => reef::L4_TOP + 0.03, 3 => reef::L3_TIP + L3_OVER, _ => reef::L2_TIP + 0.02 };
    // (the CORAL's lower end's middle at `top`: half its length below the pivot with the wand
    // level; leaning, the cup is up above the pivot and the end's that much higher)
    let end = (WAND + CORAL_OR) * lean.sin() - CORAL_LEN_HALF * lean.cos();
    (std::f32::consts::FRAC_PI_2 + lean, (top - end - PIVOT[1]).clamp(-DOWN, 2.0 * STAGE - DOWN))
}

impl Orbit {
    /// where a throw (NET, PROCESSOR) swings the wand on to: forward level, or over the back
    fn throw_to(&self) -> f32 { if self.side == Some(Side::Back) { 1.5 * std::f32::consts::PI } else { std::f32::consts::FRAC_PI_2 } }
    /// intake angle, elevator height (from the CAD's), wand angle: for the end it's scoring with,
    /// the wand swung out that way (over the back, mirrored about straight down for what it takes
    /// from or puts on the REEF, which it swings out to from hanging down, and about straight up
    /// for the NET and the PROCESSOR, which it swings out to over the top from holding the ALGAE up)
    fn joints_for(&self, p: Pose1690) -> [f32; 3] {
        let [i, h, q] = self.joints_front(p);
        let q = match (self.side, p) {
            (Some(Side::Back), Pose1690::Level(_) | Pose1690::AlgaeReef(_)) => -q,
            (Some(Side::Back), Pose1690::Net | Pose1690::Processor) => std::f32::consts::TAU - q,
            _ => q,
        };
        [i, h, q]
    }
    fn joints_front(&self, p: Pose1690) -> [f32; 3] {
        // (letting the wand down: the cup's face just onto a CORAL's top in the indexer, not pushing
        // into it: one held pressed down into the tray springs back against the cup's hold)
        let grab = (TRAY + 2.0 * CORAL_OR) - (PIVOT[1] - WAND);
        match p {
            Pose1690::Stow => [1.4, 0.0, 0.0],
            Pose1690::Intake => [0.0, 0.0, 0.0],
            // (at the station the intake stays up: folded up, its mouth faces up under the chute's
            // opening, and run, it pulls one dropping out of the chute in end first, down onto the
            // indexer, as off the carpet)
            Pose1690::Station => [1.4, 0.0, 0.0],
            // (the intake folded only part way, its squish wheels out from over the tray's front, so a
            // CORAL taken off the tray lifts clear of them)
            Pose1690::Grab => [FOLD, grab.max(-DOWN), 0.0],
            Pose1690::Level(l) => { let (q, h) = level_aim(l); [1.4, h, q] }
            // (an ALGAE on the REEF: the wand swung out level, the cup at the ALGAE's middle, then,
            // held, lifted up off the BRANCHES it rests on before it's pulled out)
            Pose1690::AlgaeReef(high) => {
                let y = if high { ALGAE_HIGH } else { ALGAE_LOW } + if self.algae { 0.15 } else { 0.0 };
                [1.4, (y - PIVOT[1]).clamp(-DOWN, 2.0 * STAGE - DOWN), std::f32::consts::FRAC_PI_2]
            }
            // (an ALGAE on the carpet behind: the wand swung out back and let down onto it)
            Pose1690::AlgaeGround => { let (q, h) = ground_aim(); [1.4, h, q] }
            // (held: the wand straight up, the ALGAE on top over the robot's middle)
            Pose1690::AlgaeHold => [1.4, 0.0, std::f32::consts::PI],
            // (the NET: all the way up, the wand wound back over the top; it's lobbed off forward,
            // over the BARGE)
            Pose1690::Net => [1.4, 2.0 * STAGE, std::f32::consts::PI + NET_BACK],
            // (the PROCESSOR: the wand down and out in front, the ALGAE low, at the opening's height)
            Pose1690::Processor => [1.4, PROC_H, PROC_Q.to_radians()],
        }
    }
}

/// zones: a CORAL at the cup; one in the indexer at its stop; its front and back ends down on the
/// tray there; one on the carpet just ahead of the bumper
const Z_CUP: usize = 0;
const Z_INDEX: usize = 1;
const Z_FRONT: usize = 2;
const Z_BACK: usize = 3;
const Z_FLOOR: usize = 4;
/// (and an ALGAE on the cup)
const Z_ALGAE: usize = 5;
/// (an ALGAE square on the cup, as it must be for the cup to seal on one off the carpet)
const Z_SEAL: usize = 6;
/// where the REEF's ALGAE sit (their middles, low and high, settled down onto their BRANCHES)
/// (where staged ALGAE rest on the REEF: the soft ball between its pipes, sim::algae)
const ALGAE_LOW: f32 = 0.93;
const ALGAE_HIGH: f32 = 1.32;
use crate::pieces::ALGAE_R;
/// The PROCESSOR (a heuristic: the robot stands 0.1 m off it): the ALGAE held low out in front, the
/// wand at PROC_Q and the elevator at PROC_H; then flung, the wand swinging up and on while the
/// elevator drops, so it's carried forward level, and let go at PROC_LET_GO, rolling in through the
/// opening
const PROC_Q: f32 = 46.0;
const PROC_H: f32 = 0.16;
const PROC_LET_GO: f32 = 51.0;
/// The NET, a lob: the wand wound back over the top (NET_BACK past straight up, rad), swung forward
/// at NET_SPEED of its motor's speed (and NET_SPEED squared of its acceleration), letting go
/// NET_LET_GO short of straight up, the ALGAE ~3 m/s some 17 degrees up: it arcs over the near
/// side of the NET and drops into its middle. (Flung from straight up at full speed and let go
/// 0.25 rad round, it went in flat at ~4 m/s, bounced off the far side and back out over the near
/// one. From 0.5-0.65 rad back, let go 0.25-0.35 rad short, 0.65-0.75 speed, it scores at 6 and 4/8
/// solver iterations and 0.015/0.03 prediction, from the carpet or the REEF)
const NET_BACK: f32 = 0.6;
const NET_LET_GO: f32 = 0.3;
const NET_SPEED: f32 = 0.7;
/// how far off a REEF face the bumpers stand to take its ALGAE: the cup pressed a little into it
const ALGAE_STANDOFF: f32 = 0.11;
/// An ALGAE off the carpet: how far short of the back bumper an ALGAE the robot's backing into meets
/// the cup (so the cup, not the bumper, meets it first), and how far the cup's let into it there
const GROUND_EARLY: f32 = 0.07;
const GROUND_PRESS: f32 = 0.005;
/// how far off the cup's line an ALGAE's middle can be for the cup to seal on it (m: ~14 degrees
/// round the ball); further, the cup meets it slanted and only pushes it
const SEAL: f32 = 0.05;
/// how high the elevator lifts one held off the carpet before it's swung under the pivot: the ball
/// (0.79 m out on the wand) passes over the fixed rails' tops (1.04 m up; the moving stage's rails
/// beside it only just clear of a ball held square, the cup's in line with the robot's middle) and
/// the folded intake (0.73 m up)
const LIFT: f32 = 1.1;

/// The wand's angle and the elevator's height (from the CAD's) for an ALGAE on the carpet behind:
/// the wand pointed at its middle (the cup square to it) where it meets the cup, just short of the
/// bumper, the elevator as low as it goes for it
fn ground_aim() -> (f32, f32) {
    let x = HALF + crate::robot::BUMPER_T + ALGAE_R + GROUND_EARLY;
    let reach = WAND + ALGAE_R - GROUND_PRESS;
    let pivot = ALGAE_R + (reach * reach - x * x).sqrt();
    (-x.atan2(pivot - ALGAE_R), (pivot - PIVOT[1]).max(-DEEP))
}

impl Brain for Orbit {
    fn update(&mut self, io: &mut Io) {
        let c = io.cmd;
        self.coral = debounce(io.has(Z_CUP, Kind::Coral) && self.vacuum, self.coral, &mut self.deb[0], io.dt);
        self.indexed = debounce(io.has(Z_INDEX, Kind::Coral), self.indexed, &mut self.deb[1], io.dt);
        // (at the station, one that fell out of the chute past the intake's mouth lies on the carpet
        // just ahead: the intake goes down and takes it, as off the carpet, while the human player
        // waits. Given a while; one it can't get is left)
        if self.indexed || self.coral || !io.near_station { self.scoop = 0.0; }
        self.floor = io.near_station && io.has(Z_FLOOR, Kind::Coral) && self.scoop < 2.5;
        if self.floor { self.scoop += io.dt; }
        // (the ALGAE: on the cup, the pump running)
        self.algae = debounce(io.has(Z_ALGAE, Kind::Algae) && self.vacuum, self.algae, &mut self.deb[2], io.dt);
        if let Some(l) = c.level {
            self.level = l;
            if self.algae {
                if l == 4 { self.pose = Pose1690::Net; } else if l == 1 { self.pose = Pose1690::Processor; }
            } else if self.coral { self.pose = Pose1690::Level(l); }
            // (a REEF ALGAE: at the level the face's is at, whichever was pressed: a team's code
            // knows it from the face's tag)
            else if (l == 2 || l == 3) && self.release <= 0.0 { self.pose = Pose1690::AlgaeReef(io.reef_algae_high); }
        }
        // (and the face it's nearest now, until it's in at one)
        if matches!(self.pose, Pose1690::AlgaeReef(_)) && !self.algae && io.reef_gap > 0.5 { self.pose = Pose1690::AlgaeReef(io.reef_algae_high); }
        // (the end to use: chosen as it's set to score (or to take the REEF's ALGAE), the end the
        // robot faced it with more, and kept while it's out there)
        self.facing = io.facing;
        let at = match self.pose { Pose1690::Level(_) | Pose1690::AlgaeReef(_) => Some(At::Reef), Pose1690::Net => Some(At::Net), Pose1690::Processor => Some(At::Processor), _ => None };
        match at {
            None => self.side = None,
            Some(at) => if self.side.is_none() || self.side_at != at { self.side = Some(self.sides(at).pick(io.facing.at(at))); self.side_at = at; },
        }
        // (an ALGAE on the carpet: LT in ALGAE mode, none held, lets the wand down behind for it;
        // let go of LT, back up. Once it's on the cup, carried as one off the REEF)
        if c.intake && c.algae_mode && !self.algae && !self.coral && !self.indexed && self.throw <= 0.0 && matches!(self.pose, Pose1690::Stow | Pose1690::Intake | Pose1690::Station) { self.pose = Pose1690::AlgaeGround; }
        if self.pose != Pose1690::AlgaeGround { self.seal = false; }
        if self.pose == Pose1690::AlgaeGround {
            // (sealed while it stays on the cup; one that's rolled off, the pump stops)
            self.seal = io.has(Z_SEAL, Kind::Algae) || (self.seal && io.has(Z_ALGAE, Kind::Algae));
            if self.algae { self.pose = Pose1690::AlgaeHold; }
            else if !c.intake || !c.algae_mode || self.coral || self.indexed { self.pose = Pose1690::Stow; }
        }
        let algae_pose = matches!(self.pose, Pose1690::AlgaeReef(_) | Pose1690::AlgaeGround | Pose1690::AlgaeHold | Pose1690::Net | Pose1690::Processor);
        if c.score && self.algae && matches!(self.pose, Pose1690::Net | Pose1690::Processor) && self.throw <= 0.0 { self.throw = 1e-4; }
        let (mut intake_w, mut index_w) = (0.0f32, 0.0f32);
        // (scoring: the CORAL let down onto the BRANCH's tip first, so the tip's up inside its mouth,
        // then let go)
        if c.score && self.coral && self.lower <= 0.0 && self.release <= 0.0 { self.lower = 0.35; }
        if self.lower > 0.0 {
            self.lower -= io.dt;
            if self.lower <= 0.0 { self.release = 0.4; }
        }
        if algae_pose && !self.coral {
            // (the ALGAE: the pump on reaching for one and holding it; flung, let go part way round.
            // Off the carpet, on once one's met square on the cup: the cup seals on nothing else)
            self.vacuum = self.pose != Pose1690::AlgaeGround || self.seal;
            if self.throw > 0.0 {
                self.throw += io.dt;
                let q = io.q("wand");
                // (over the back, mirrored)
                let q = if self.side == Some(Side::Back) { std::f32::consts::TAU - q } else { q };
                let gone = match self.pose {
                    Pose1690::Net => q < std::f32::consts::PI + NET_LET_GO,
                    _ => q > PROC_LET_GO.to_radians(),
                };
                self.vacuum = !gone && self.throw < 1.5;
                if !self.vacuum && self.throw > 0.6 { self.throw = 0.0; self.algae = false; self.deb[2] = 0.0; self.pose = Pose1690::Stow; }
            }
            // (pulled off the REEF: once it's backed away, up over the robot)
            if self.algae && matches!(self.pose, Pose1690::AlgaeReef(_)) && io.reef_gap > 0.35 { self.pose = Pose1690::AlgaeHold; }
            // (one lost: back to stowed)
            if !self.algae && !matches!(self.pose, Pose1690::AlgaeReef(_) | Pose1690::AlgaeGround) && self.throw <= 0.0 { self.pose = Pose1690::Stow; }
        } else if self.release > 0.0 {
            // (the pump off and the cup vented: the CORAL drops)
            self.release -= io.dt;
            self.vacuum = false;
        } else if !self.coral && self.indexed {
            // (one at the stop: the wand down onto it, the pump on; held, up it comes)
            index_w = 1.0;
            self.vacuum = true;
            // (the wand comes down once it lies straight and level at the stop, both its ends down on
            // the tray: the cup holds it as it finds it, and one held crooked stays crooked. One
            // that doesn't settle so is fed back out a moment and in again, straightening it; after
            // a few tries it's taken as it is)
            let level = io.has(Z_FRONT, Kind::Coral) && io.has(Z_BACK, Kind::Coral);
            if self.pose != Pose1690::Grab {
                self.settle += io.dt;
                if self.clear > 0.0 { self.clear -= io.dt; index_w = -2.0; }
                if (level && self.clear <= 0.0) || self.tries >= 3 { self.pose = Pose1690::Grab; self.grab = 0.0; }
                else if self.settle > 0.8 { self.settle = 0.0; self.clear = 0.25; self.tries += 1; }
            }
            // (the wand coming down, the feed eases off: one pressed back hard against the stop
            // as it's taken is held pressed, and lifting it drags it up the stop)
            if self.pose == Pose1690::Grab { index_w = 0.3; }
            self.grab += io.dt;
            if self.grab > 2.0 { self.pose = Pose1690::Stow; self.grab = 0.0; }
        } else if !self.coral && c.intake && !c.algae_mode {
            (self.settle, self.clear, self.tries) = (0.0, 0.0, 0);
            self.pose = if io.near_station && !self.floor { Pose1690::Station } else { Pose1690::Intake };
            intake_w = 4.0;
            index_w = 3.0;
            self.vacuum = false;
        } else if !self.coral {
            (self.settle, self.clear, self.tries) = (0.0, 0.0, 0);
            self.vacuum = false;
            index_w = if matches!(self.pose, Pose1690::Intake | Pose1690::Station) { 3.0 } else { 0.0 };
        }
        if self.coral && self.pose == Pose1690::Grab { self.pose = Pose1690::Stow; }
        if matches!(self.pose, Pose1690::Intake | Pose1690::Station) && !c.intake { self.pose = Pose1690::Stow; }
        if !self.coral && self.release <= 0.0 && matches!(self.pose, Pose1690::Level(_)) {
            self.gone += io.dt;
            if self.gone > 0.3 && (io.reef_gap > 0.5 || self.gone > 4.0) { self.pose = Pose1690::Stow; }
        } else { self.gone = 0.0; }
        let [i, h, q] = self.joints_for(self.pose);
        // (throwing an ALGAE: the wand swung hard on round (the elevator dropping with it, at the
        // PROCESSOR), letting go part way)
        let (h, q) = match self.pose {
            Pose1690::Net if self.throw > 0.0 => (h, self.throw_to()),
            Pose1690::Processor if self.throw > 0.0 => (-DOWN, self.throw_to()),
            _ => (h, q),
        };
        let now = io.q("stage") + io.q("carriage");
        // (a CORAL still down over the tray stays down there while the robot's driving or turning
        // fast: lifted high on the wand and swung, it would be flung off the cup)
        let down = now < CARRY + 0.05 && io.q("wand").abs() < 0.3;
        let fast = c.vx.hypot(c.vz) > 1.5 || c.omega.abs() > 2.0;
        let (h, q) = if self.coral && down && fast && matches!(self.pose, Pose1690::Level(_)) { (CARRY, 0.0) } else { (h, q) };
        let place = match self.pose { Pose1690::Level(2) => PLACE, Pose1690::Level(3) => PLACE_L3, _ => PLACE_L4 };
        let h = if self.lower > 0.0 || self.release > 0.0 { h - place } else { h };
        // (one held over the tray is carried high enough to clear the folded intake's squish wheels,
        // which lean in over the tray's front; until it's up past them, the intake waits part way)
        let h = if self.coral && self.pose == Pose1690::Stow { h.max(CARRY) } else { h };
        let i = if (self.coral || self.pose == Pose1690::Grab) && io.q("wand").abs() < 0.3 && now < CARRY - 0.02 { i.min(FOLD) } else { i };
        // (a swing with a CORAL on the cup happens high enough to clear the robot's front)
        let h = if self.coral && (io.q("wand") - q).abs() > 0.15 { h.max(0.35) } else { h };
        // (an ALGAE held out behind (off the carpet) is swung forward under the pivot only once it's
        // lifted clear of the robot)
        let wq = io.q("wand");
        let under = self.algae && wq < 0.5 && q > wq + 0.2;
        let h = if under { h.max(LIFT) } else { h };
        // (a joint held mid-move stopped where its profile brings it to rest, not turned back to
        // where it is now)
        let wand_stop = io.joint("wand").stopping();
        let q = if under && now < LIFT - 0.05 { wand_stop } else { q };
        // (up first, then the swing; on the way down, the swing back first)
        let q = if h > now + 0.15 { wand_stop } else { q };
        let h = if h < now - 0.05 && (io.q("wand") - q).abs() > 0.3 { io.joint("stage").stopping() + io.joint("carriage").stopping() } else { h };
        // (a throw: both at once)
        let (h, q) = match self.pose {
            Pose1690::Processor if self.throw > 0.0 => (-DOWN, self.throw_to()),
            _ => (h, q),
        };
        io.joint("wand").slow = if self.coral { 0.5 } else if self.algae && self.throw <= 0.0 { 0.6 } else if self.pose == Pose1690::Net && self.throw > 0.0 { NET_SPEED } else { 1.0 };
        io.go("intake", i);
        // (the two stages share the travel up; below where the CAD has them, the stage is down on
        // the frame and the carriage runs on down it alone)
        let stage = h.max(0.0) / 2.0;
        io.go("stage", stage);
        io.go("carriage", h - stage);
        io.go("wand", q);
        io.spin("intake", intake_w);
        io.spin("feed", index_w);
        io.spin("belt", index_w * 0.8);
        io.spin("funnel_r", index_w * 1.2);
        io.spin("funnel_l", index_w);
        io.spin("cup", if self.vacuum { 1.0 } else { 0.0 });
        if std::env::var("DBG1690").is_ok() { eprintln!("pose {:?} coral {} algae {} vac {} throw {:.2} seen {} gap {:.2} h {:.2} q {:.2}", self.pose, self.coral, self.algae, self.vacuum, self.throw, io.has(Z_ALGAE, Kind::Algae), io.reef_gap, now, io.q("wand")); }
    }
    fn holding(&self) -> (bool, bool) { (self.coral, self.algae) }
    // (the wand swings both ways, through straight down and over the top (its pivot at the
    // robot's middle, nothing in the CAD in its way either side): the REEF (CORAL and ALGAE), the
    // NET and the PROCESSOR either end; an ALGAE off the carpet over its back (the folded intake in
    // the wand's way in front))
    fn sides(&self, at: At) -> Sides { if at == At::Ground { Sides::Back } else { Sides::Either } }
    fn side(&self, at: At) -> Side {
        match self.side { Some(s) if self.side_at == at => s, _ => self.sides(at).pick(self.facing.at(at)) }
    }
    fn level(&self) -> u8 { self.level }
    fn wants_coral(&self) -> bool { !self.coral && !self.indexed && !self.floor }
    // (standing off the station as far as puts the folded-up intake's mouth under where one falls
    // out of the chute: it comes out end first and drops nearly straight down)
    fn station_gap(&self) -> f32 { 0.36 }
    // (it drives up to the PROCESSOR's opening, 10 cm off, and rolls the ALGAE in: from the scene's
    // 0.4 m the flick carried it in, then out again off the back)
    fn processor_gap(&self) -> f32 { 0.1 }
    fn standoff(&self) -> f32 {
        // (the CORAL stands off the cup's face as far as the wand reaches: the robot stands off the
        // face as far as puts it over the tip. For L2 and L3, 2 cm further in: the slanted BRANCH
        // runs on in from its tip, and the CORAL's wall on that side has that much more room before
        // it meets it. L1: the CORAL over the trough, inside its lip)
        if !self.coral && matches!(self.pose, Pose1690::AlgaeReef(_)) { return ALGAE_STANDOFF; }
        if self.level == 1 { return 0.08; }
        let tip = HALF + crate::robot::BUMPER_T + 0.051;
        let inward = if matches!(self.level, 2 | 3) { 0.02 } else { 0.0 };
        (PIVOT[0] + WAND + CORAL_OR - tip - inward).max(0.0)
    }
}

/// the elevator's top speed and acceleration, each stage (m/s, m/s/s: build())
const ELEV_V: f32 = 0.9 * 5800.0 / 60.0 / 4.0 * 0.150;
const ELEV_A: f32 = 12.0;

pub fn build() -> Build {
    let joints = vec![
        Joint::new("intake", JointKind::Turn(Vector::Z), Parent::Chassis, Pose::from_parts(Vector::new(INTAKE_PIVOT[0], INTAKE_PIVOT[1], 0.0), Rotation::IDENTITY), -0.05, 1.45, 9.0, 60.0, 1.4),
        // (the elevator, from their CAD (their code isn't public: an estimate): two Kraken X60 (1690-25-1310,
        // -1320), each a 12 T pinion (WCP-1010) on a 48 T 20 DP gear, 4:1, to a 30 T HTD 5 mm pulley (150
        // mm a turn): 3.6 m/s free at the first stage, 90% of it here (3.26 m/s a stage); and as hard
        // as an 80 A stator limit (an estimate) lifts the stages, carriage and wand: some 12 m/s/s)
        Joint::new("stage", JointKind::Slide(Vector::Y), Parent::Chassis, Pose::from_parts(Vector::new(PIVOT[0], 0.0, 0.0), Rotation::IDENTITY), 0.0, STAGE, ELEV_V, ELEV_A, 0.0),
        Joint::new("carriage", JointKind::Slide(Vector::Y), Parent::Link(1), Pose::IDENTITY, -DEEP, STAGE, ELEV_V, ELEV_A, 0.0),
        Joint::new("wand", JointKind::Turn(Vector::Z), Parent::Link(2), Pose::from_parts(Vector::new(0.0, PIVOT[1], 0.0), Rotation::IDENTITY), -2.2, std::f32::consts::TAU - 0.3, 8.0, 50.0, 0.0),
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
        // intake drawn is 1690's)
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
        // riding up the wheels' fronts never finds an edge standing proud of them to butt into)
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
    // (the slick floor on back to the flex wheels, its front edge chamfered: a CORAL's end coming
    // back off the belt, pressed down into it, rides up the chamfer, never butts an edge)
    let mut floor = Vec::new();
    for z in [-0.17f32, 0.17] {
        for (x, y) in [(-0.23f32, TRAY), (0.085, TRAY), (0.11, TRAY - 0.007), (0.11, TRAY - 0.012), (-0.23, TRAY - 0.012)] { floor.push(Vector::new(x, y, z)); }
    }
    parts.push((Parent::Chassis, ColliderBuilder::convex_hull(&floor).unwrap().material(Material::Polycarbonate), None));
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
        // caught between them and pulled in by it, which straightens it. Tall: one riding up a little
        // between them meets their sides, not their top edges, which squeezing it would lift it on)
        for (x, r, k, t) in [(0.02f32, 0.036f32, 4000.0f32, 0.015f32)] {
            let c = Vector::new(x, cy, s * (CORAL_OR - 0.003 + r));
            parts.push((Parent::Chassis, ColliderBuilder::cylinder(0.065, r).translation(c), Some(("feed", roll(Vector::Y * s, c, r, k).press(Vector::Z * s).travel(t).tread(Material::Tpe(45))))));
        }
    }
    // (the tray on back under the wand, to a stop that puts a CORAL's middle right under the cup;
    // its front edge well down under the floor in front, where a CORAL's rim, pressed down into
    // that floor, can't reach it)
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.12, 0.006, 0.09).translation(Vector::new(-0.11, TRAY - 0.02, 0.0)).material(Material::Polycarbonate), None));
    // (slick, and only a little over a CORAL's middle: one held at the cup, pushed back against it
    // as it was taken (or swung back on the wand as the robot drives off), slides up off it and is
    // soon clear)
    let sh = 0.036;
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.006, sh, 0.08).translation(Vector::new(-CORAL_LEN_HALF - 0.006, TRAY + sh, 0.0)).material(Material::Polycarbonate), None));
    // (its walls only just wider than a CORAL, from the flex wheels (which center it) back to the
    // stop: one fed back to the stop lies straight under the cup, not a few degrees crooked, which
    // the cup would hold it at. Flared out behind the flex wheels, so one coming in crooked has its
    // end turned in off a slope, never an edge facing it)
    for s in [1.0f32, -1.0] {
        let w = CORAL_OR + 0.009;
        let mut wall = Vec::new();
        for y in [TRAY, TRAY + 0.1] {
            for (x, z) in [(-0.20f32, w), (-0.11, w), (0.01, 0.09), (0.01, 0.096), (-0.20, w + 0.006)] { wall.push(Vector::new(x, y, s * z)); }
        }
        parts.push((Parent::Chassis, ColliderBuilder::convex_hull(&wall).unwrap().material(Material::Polycarbonate), None));
    }
    // the elevator at the middle, off to the left: its rails (fixed and moving), nothing of them in a
    // CORAL's way
    parts.push((Parent::Chassis, ColliderBuilder::cuboid(0.11, 0.5, 0.025).translation(Vector::new(0.0, 0.53, 0.232)), None));
    // (the stage's rails where the CAD has them, beside the fixed ones: an ALGAE on the cup swung
    // under the pivot just passes them)
    parts.push((Parent::Link(1), ColliderBuilder::cuboid(0.08, 0.5, 0.025).translation(Vector::new(0.0, 0.56, 0.232)), None));
    // the wand (its frame: the pivot's; hanging down, -y): a bar down to the cup at its tip
    parts.push((Parent::Link(3), ColliderBuilder::cuboid(0.012, (WAND - 0.03) / 2.0, 0.012).translation(Vector::new(0.0, -(WAND - 0.03) / 2.0, 0.06)), None));
    let cup = Vector::new(0.0, -WAND + 0.01, 0.0);
    parts.push((Parent::Link(3), ColliderBuilder::cylinder(0.01, 0.033).translation(cup), Some(("cup", Roller::belt(Vector::X, 0.0, 0.0).suction().tread(Material::Cup)))));
    // (the pump's housing round the cup (18 cm across, in their CAD) isn't modeled: a CORAL on the
    // cup swung hard against it was knocked crooked; an ALGAE on the cup is held where it touches)
    let zones = vec![
        Zone { on: Parent::Link(3), center: Vector::new(0.0, -WAND - CORAL_OR, 0.0), half: Vector::new(0.06, 0.04, 0.06), ends: false },
        Zone { on: Parent::Chassis, center: Vector::new(0.0, TRAY + CORAL_OR, 0.0), half: Vector::new(0.05, 0.05, 0.05), ends: false },
        Zone { on: Parent::Chassis, center: Vector::new(CORAL_LEN_HALF - 0.02, TRAY + CORAL_OR, 0.0), half: Vector::new(0.03, 0.012, 0.015), ends: true },
        Zone { on: Parent::Chassis, center: Vector::new(-CORAL_LEN_HALF + 0.02, TRAY + CORAL_OR, 0.0), half: Vector::new(0.03, 0.012, 0.015), ends: true },
        Zone { on: Parent::Chassis, center: Vector::new(0.66, 0.06, 0.0), half: Vector::new(0.16, 0.06, 0.3), ends: true },
        // (an ALGAE against the cup: its middle a radius off the cup's face)
        Zone { on: Parent::Link(3), center: Vector::new(0.0, -WAND - ALGAE_R - 0.01, 0.0), half: Vector::new(0.08, 0.025, 0.08), ends: false },
        // (an ALGAE met square on the cup: its middle on the cup's line, within a few degrees)
        Zone { on: Parent::Link(3), center: Vector::new(0.0, -WAND - ALGAE_R, 0.0), half: Vector::new(SEAL, 0.015, SEAL), ends: false },
    ];
    Build {
        team: "1690",
        name: "Orbit 2025",
        frame: [2.0 * HALF, 2.0 * HALF],
        mass: 58.0,
        drive: DriveCfg { ratio: 5.9, wheel: 4.0 * 0.0254, stator: 80.0, supply: 60.0, mu: 1.3, ..DriveCfg::default() },
        max_speed: 4.8,
        max_omega: 11.0,
        joints,
        parts,
        zones,
        holds: vec![
            // (a CORAL in the indexer: its belt and its closing wheels have one that's come onto the
            // tray, turn it end first, center it and feed it back to the stop under the wand, where
            // the cup takes it from them)
            Hold { touch: vec![vec!["feed"], vec!["belt"], vec!["funnel_r"], vec!["funnel_l"]], stop: Some(0.0), accept: [INDEX_WIDE, 0.6], turn: INDEX_TURN, gives: true,
                ..Hold::coral(Parent::Chassis, Vector::new(0.0, TRAY + CORAL_OR, 0.0), Vector::X,
                    vec![Driver::new("feed", -1.0, -0.03, FEED_REACH), Driver::new("belt", -1.0, 0.0, BELT_REACH)]) },
        ],
        brain: Box::new(Orbit { pose: Pose1690::Stow, level: 4, coral: false, indexed: false, deb: [0.0; 3], vacuum: false, grab: 0.0, settle: 0.0, clear: 0.0, tries: 0, floor: false, scoop: 0.0, gone: 0.0, release: 0.0, lower: 0.0, algae: false, throw: 0.0, seal: false, side: None, side_at: At::Reef, facing: Facing::default() }),
    }
}

/// half a CORAL's length
const CORAL_LEN_HALF: f32 = crate::pieces::CORAL_LEN / 2.0;
/// The indexer's hold: how far forward of the stop a CORAL's middle is with its back end at the
/// closing wheels (0.02 m forward of the middle, 0.036 m in radius), and with it on the front of the
/// tray's belt; how far off the tray's middle it takes one (the funnel's mouth); and how fast it
/// turns one lying across end first (rad/s: an estimate, a quarter turn in a quarter second)
const FEED_REACH: f32 = 0.02 + 0.036 + CORAL_LEN_HALF;
const BELT_REACH: f32 = 0.50;
const INDEX_WIDE: f32 = 0.13;
const INDEX_TURN: f32 = 6.0;
