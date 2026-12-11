//! The test run: every robot through every task, many times over, each time from a slightly
//! different start, and one table of how often each task works and how long it takes.
//!
//!   cargo run --release -p sim --example bench              every robot, 20 seeds a task
//!   ROBOTS=2910,5940 TASKS=intake,L4 SEEDS=40 ...           a part of it
//!   SAVE=<file>     write the table (tab-separated) there
//!   AGAINST=<file>  compare with one saved before: each task's passes then, beside its passes now
//!   ONLY=<robot>:<task>:<seed> (TRACE=1)                    one run, said in full (and step by step)
//!   JOBS=<n>        how many run at once (every core, unless set)
//!
//! A run in which anything is flung (a piece or the robot over 20 m/s: nothing on the field goes a
//! third that fast) fails, whatever else it did: `flung` says how many.
//!
//! The solver's settings stay the game's own. What changes from seed to seed is what a driver
//! meets: where the robot starts (within 12 cm and 8 degrees), where the piece on the carpet lies
//! (15 cm nearer or further, 5 cm aside) and how it's turned (any way round), and how fast the
//! robot's driven at it. Seed 0 is the scene as it's always been (scene.rs). A run stops as soon
//! as its task is done and has stayed done a moment; one that never gets there runs its time out.
//!
//! The tasks:
//!   - `intake`, `intake fast`: a CORAL off the carpet, driven at gently (0.45 to 0.7 m/s) or as a
//!     driver in a hurry does (1.2 to 2.2 m/s): held 2 s; `intake wide`: one lying anywhere across
//!     the intake's width (`reach`), not just in front of its middle, driven at at 0.6 to 1.6 m/s;
//!   - `station`: a CORAL from the CORAL STATION: held 2 s;
//!   - `L1`..`L4`: a CORAL taken off the carpet, then scored on the REEF's nearest face at that
//!     level (the REEF's ALGAE off it first, as a partner would have): on it 2 s after;
//!     `L1 turned`..`L4 turned`: the same starting turned half round, so a robot that scores with
//!     either end uses its other one, and one that scores with one end turns back round;
//!   - `algae high`, `algae low`: an ALGAE off the REEF (a face with one at that level), backed
//!     off with, held 2 s (`... turned`: starting turned half round, as the CORAL ones);
//!     `algae ground`: one off the carpet;
//!   - `net`, `processor`: one off the carpet, into the NET or the PROCESSOR; `net reef`,
//!     `processor reef`: one off the REEF first (a high one; `... low`: a low one).

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use sim::pieces::Kind;
use sim::rapier3d::math::Vector;
use sim::script::{self, Opts, Script};
use sim::World;

#[derive(Clone, Copy, PartialEq)]
enum Judge { HoldCoral, Coral(usize), HoldAlgae, Net, Processor }

#[derive(Clone)]
struct Task {
    name: &'static str,
    scene: &'static str,
    opts: Opts,
    secs: f32,
    judge: Judge,
    /// the REEF's ALGAE taken off first
    clear_reef: bool,
    /// how fast the scripted driver drives at a piece on the carpet (m/s, from..to), if the task
    /// sets it
    approach: Option<[f32; 2]>,
    /// the piece on the carpet lies anywhere across the robot's intake (`reach`), not within 5 cm
    /// of straight ahead
    wide: bool,
}

/// How far to either side of its middle a robot's ground intake takes a CORAL's middle (m): the
/// full-width ones a CORAL lying across them still between their side plates (0.345 m out); 2910's
/// what comes into its mouth
fn reach(robot: &str) -> f32 { if robot == "2910" { 0.08 } else { 0.17 } }

fn tasks() -> Vec<Task> {
    let t = |name, scene, secs, judge| Task { name, scene, opts: Opts::default(), secs, judge, clear_reef: false, approach: None, wide: false };
    let mut v = vec![
        Task { approach: Some([0.45, 0.7]), ..t("intake", "intake", 8.0, Judge::HoldCoral) },
        Task { approach: Some([1.2, 2.2]), ..t("intake fast", "intake", 8.0, Judge::HoldCoral) },
        Task { approach: Some([0.6, 1.6]), wide: true, ..t("intake wide", "intake", 8.0, Judge::HoldCoral) },
        t("station", "station", 16.0, Judge::HoldCoral),
    ];
    for (l, (name, scene)) in [("L1", "score1"), ("L2", "score2"), ("L3", "score3"), ("L4", "score4")].into_iter().enumerate() {
        v.push(Task { clear_reef: true, ..t(name, scene, 12.0, Judge::Coral(l)) });
    }
    for (l, (name, scene)) in [("L1 turned", "score1"), ("L2 turned", "score2"), ("L3 turned", "score3"), ("L4 turned", "score4")].into_iter().enumerate() {
        v.push(Task { clear_reef: true, opts: Opts { flip: true, ..Default::default() }, ..t(name, scene, 14.0, Judge::Coral(l)) });
    }
    let reef = |high: bool| Opts { from_reef: true, face: Some(high), ..Default::default() };
    v.push(Task { opts: Opts { face: Some(true), ..Default::default() }, ..t("algae high", "algaehigh", 12.0, Judge::HoldAlgae) });
    v.push(Task { opts: Opts { face: Some(false), ..Default::default() }, ..t("algae low", "algaelow", 15.0, Judge::HoldAlgae) });
    v.push(Task { opts: Opts { face: Some(true), flip: true, ..Default::default() }, ..t("algae high turned", "algaehigh", 13.0, Judge::HoldAlgae) });
    v.push(Task { opts: Opts { face: Some(false), flip: true, ..Default::default() }, ..t("algae low turned", "algaelow", 16.0, Judge::HoldAlgae) });
    v.push(t("algae ground", "groundalgae", 10.0, Judge::HoldAlgae));
    v.push(t("net", "net", 14.0, Judge::Net));
    v.push(t("processor", "processor", 14.0, Judge::Processor));
    v.push(Task { opts: reef(true), ..t("net reef", "net", 14.0, Judge::Net) });
    v.push(Task { opts: reef(true), ..t("processor reef", "processor", 14.0, Judge::Processor) });
    v.push(Task { opts: reef(false), ..t("net reef low", "net", 17.0, Judge::Net) });
    v.push(Task { opts: reef(false), ..t("processor reef low", "processor", 17.0, Judge::Processor) });
    v
}

/// xorshift64*, seeded from what the run is (so a task's seeds don't change when tasks are added)
struct Rng(u64);
impl Rng {
    fn new(robot: &str, task: &str, seed: u64) -> Self {
        let mut h = 0xcbf29ce484222325u64;
        for b in robot.bytes().chain([0u8]).chain(task.bytes()).chain(seed.to_le_bytes()) { h ^= b as u64; h = h.wrapping_mul(0x100000001b3); }
        let mut r = Rng(h | 1);
        for _ in 0..4 { r.next(); }
        r
    }
    fn next(&mut self) -> u64 { self.0 ^= self.0 >> 12; self.0 ^= self.0 << 25; self.0 ^= self.0 >> 27; self.0.wrapping_mul(0x2545F4914F6CDD1D) }
    fn range(&mut self, lo: f32, hi: f32) -> f32 { lo + (hi - lo) * ((self.next() >> 40) as f32 / (1u64 << 24) as f32) }
}

struct Run {
    pass: bool,
    /// when what it was to do was first done (s from the start), if it was; and when it first held
    /// its piece
    at: Option<f32>,
    held: Option<f32>,
    /// what the seed made of it, for saying a failure over again
    note: String,
    /// the fastest a piece or the robot ever went (m/s)
    fastest: f32,
}

/// faster than this (m/s), a piece or a robot has been flung: the fastest thing on the field, an
/// ALGAE thrown at the NET, leaves at about 6
const FLUNG: f32 = 20.0;

fn run(robot: &str, task: &Task, seed: u64, trace: bool) -> Run {
    let mut rng = Rng::new(robot, task.name, seed);
    let mut w = World::new(vec![sim::robots::build(robot)], vec![]);
    if task.clear_reef {
        for (i, p) in w.pieces.iter().enumerate() {
            let b = &mut w.physics.bodies[p.body];
            if p.kind == Kind::Algae && b.translation().y > 0.5 { b.set_translation(Vector::new(40.0 + i as f32, 0.3, 0.0), true); }
        }
    }
    let mut o = task.opts;
    let mut angle = 0.0f32;
    let mut note = String::from("as the scene");
    if let Some([lo, _]) = task.approach { o.approach = Some(lo); }
    if seed > 0 {
        let by = Vector::new(rng.range(-0.12, 0.12), 0.0, rng.range(-0.12, 0.12));
        let yaw = rng.range(-8.0, 8.0);
        script::shift(&mut w, 0, by, yaw.to_radians());
        let nominal = if task.scene == "groundalgae" || task.scene == "net" || task.scene == "processor" { 1.4 } else { 1.25 };
        let ahead = nominal + rng.range(-0.15, 0.15);
        o.ahead = Some(ahead);
        let aside = if task.wide { reach(robot) } else { 0.05 };
        o.aside = rng.range(-aside, aside);
        angle = rng.range(-180.0, 180.0);
        if let Some([lo, hi]) = task.approach { o.approach = Some(rng.range(lo, hi)); }
        note = format!("start moved ({:.2}, {:.2}) m and {:.0} deg; piece {:.2} m ahead, {:.2} aside, turned {:.0} deg{}", by.x, by.z, yaw, ahead, o.aside, angle,
            o.approach.map(|v| format!("; driven at it at {v:.2} m/s")).unwrap_or_default());
    }
    let mut s = Script::with(task.scene, angle, o);
    s.setup(&mut w, 0);
    w.start();
    let cam_right = Vector::new(0.0, 0.0, 1.0);
    let n = (task.secs * 120.0) as usize;
    // (how long it's been done without a break, and when that began)
    let mut since: Option<f32> = None;
    let mut held: Option<f32> = None;
    let stay = match task.judge { Judge::Net | Judge::Processor => 0.3, _ => 2.0 };
    let mut fastest = 0.0f32;
    // (TRACE: a line every EVERY steps (60), from FROM s on)
    let every: usize = std::env::var("EVERY").ok().and_then(|v| v.parse().ok()).unwrap_or(60);
    let from: f32 = std::env::var("FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    for i in 0..n {
        let c = s.command(&w, 0, cam_right);
        w.robots[0].cmd = c;
        w.step();
        let r = &w.robots[0];
        let (coral, algae) = r.brain.holding();
        let p = w.physics.bodies[r.body].translation();
        // (what's on the field: the REEF's ALGAE taken off first are far off it, falling)
        fastest = w.pieces.iter().map(|q| q.body).chain([r.body]).map(|b| &w.physics.bodies[b]).filter(|b| b.translation().x.abs() < 20.0 && b.translation().y > -1.0)
            .map(|b| b.linvel().length()).fold(fastest, f32::max);
        // (an ALGAE it says it holds is one off the carpet, within its reach)
        let with_it = || w.pieces.iter().filter(|q| q.kind == Kind::Algae).map(|q| w.physics.bodies[q.body].translation())
            .any(|q| q.y > sim::pieces::ALGAE_R + 0.03 && Vector::new(q.x - p.x, 0.0, q.z - p.z).length() < 1.2);
        let done = match task.judge {
            Judge::HoldCoral => coral,
            Judge::Coral(l) => w.score.coral[0][l] >= 1 && !coral,
            Judge::HoldAlgae => algae && with_it() && (task.scene == "groundalgae" || s.finished()),
            Judge::Net => w.score.algae_net[0] >= 1,
            Judge::Processor => w.score.algae_processor[0] >= 1,
        };
        if held.is_none() && match task.judge { Judge::HoldCoral | Judge::Coral(_) => coral, _ => algae } { held = Some(w.time); }
        since = if done { since.or(Some(w.time)) } else { None };
        if trace && i % every == 0 && w.time >= from {
            let js: Vec<String> = r.joints.iter().map(|j| format!("{}={:.2}", j.name, j.q)).collect();
            // (each piece a gripper has hold of: where along its hold, and how far off its line)
            let held: Vec<String> = r.gripped.iter().map(|g| {
                let h = &r.holds[g.hold];
                let lb = match h.on { sim::robot::Parent::Chassis => r.body, sim::robot::Parent::Link(k) => r.links[k].body };
                let l = w.physics.bodies[lb].position().inverse() * w.physics.bodies[g.piece].translation() - h.seat;
                let s = l.dot(h.out);
                let lbb = &w.physics.bodies[lb];
                let pbb = &w.physics.bodies[g.piece];
                let rel = lbb.rotation().inverse() * (pbb.linvel() - lbb.velocity_at_point(pbb.translation()));
                let ax = lbb.rotation().inverse() * (*pbb.rotation() * Vector::X);
                format!("hold {} at {:.3} ({:.3} off: y {:.4} z {:.4}) relvel ({:.2},{:.2},{:.2}) link w {:.1} axis ({:.3},{:.3},{:.3}) rollers {}", g.hold, s, (l - h.out * s).length(), l.y, l.z, rel.x, rel.y, rel.z, lbb.angvel().z, ax.x, ax.y, ax.z, h.drive.iter().map(|d| format!("{} {:.2}", d.group, r.speeds.iter().find(|x| x.0 == d.group).map(|x| x.1).unwrap_or(f32::NAN))).collect::<Vec<_>>().join(" "))
            }).collect();
            // (the piece the scene put down, or the last there is: where it is in the robot's frame,
            // and how fast it's going)
            let lp = w.pieces.last().map(|q| { let b = &w.physics.bodies[q.body]; let l = r.pose(&w.physics).inverse() * b.translation(); format!("piece ({:.2},{:.2},{:.2}) {:.1} m/s", l.x, l.y, l.z, b.linvel().length()) }).unwrap_or_default();
            println!("  t {:.2} at ({:.2},{:.2}) {} holding {:?} score {} done {} {} {}", w.time, p.x, p.z, js.join(" "), (coral, algae), w.score.blue, done, lp, held.join(" "));
            // (TRACE=2: what each held piece touches, and how deep; TRACE=3: the scene's piece,
            // held or not)
            let level = std::env::var("TRACE").unwrap_or_default();
            // (TRACE=4: the scene's CORAL against the BRANCH nearest it: where its lower end's middle
            // is from the tip (out from the REEF, up, along the face), and how it lies)
            if level == "4" {
                if let Some(q) = w.pieces.last().filter(|q| q.kind == Kind::Coral) {
                    let (axis, mid) = sim::pieces::coral_axis(&w.physics.bodies[q.body]);
                    let axis = if axis.y < 0.0 { -axis } else { axis };
                    let end = mid - axis * (sim::pieces::CORAL_LEN / 2.0);
                    if let Some(br) = w.field.reefs.iter().flat_map(|(_, _, _, bs)| bs.iter()).min_by(|a, b| (a.tip - end).length().total_cmp(&(b.tip - end).length())).filter(|br| (br.tip - end).length() < 0.5) {
                        let d = br.tip - br.base;
                        let out = Vector::new(d.x, 0.0, d.z).normalize_or_zero();
                        let along = Vector::new(-out.z, 0.0, out.x);
                        let r = end - br.tip;
                        println!("      its lower end is {:+.3} m out from L{}'s tip, {:+.3} up, {:+.3} along the face; it lies {:.0} deg from upright", r.dot(out), br.level, r.y, r.dot(along), axis.y.clamp(-1.0, 1.0).acos().to_degrees());
                    }
                }
            }
            // (TRACE=3: each piece on a cup: where its link is on the robot, where the piece is
            // against that link, and how fast it's moving against it)
            if level == "3" {
                for h in &r.held {
                    let (c, piece) = (&h.cup, &h.piece);
                    let Some(lb) = w.physics.colliders.get(*c).and_then(|x| x.parent()) else { continue };
                    let (cb, l, q) = (&w.physics.bodies[r.body], &w.physics.bodies[lb], &w.physics.bodies[*piece]);
                    let on = cb.position().inverse() * l.translation();
                    let at = l.position().inverse() * q.translation();
                    let rel = l.rotation().inverse() * (q.linvel() - l.velocity_at_point(q.translation()));
                    let lv = cb.rotation().inverse() * (l.linvel() - cb.velocity_at_point(l.translation()));
                    // (an ALGAE's soft patches: what presses it, how deep and how hard)
                    for q in w.soft.patches(*piece) {
                        let ob = w.physics.colliders.get(q.other).and_then(|x| x.parent());
                        let what = if ob == Some(r.body) { "chassis".to_string() } else if let Some(k) = r.links.iter().position(|l| Some(l.body) == ob) { format!("link {k}") } else if ob.is_some_and(|b| r.wheel_bodies.contains(&b)) { "a sprung roller".to_string() } else if ob.is_some_and(|b| w.physics.bodies[b].is_fixed()) { "the field".to_string() } else { "another body".to_string() };
                        println!("      its skin on {what} (collider {}): {:.4} m in, {:.0} N", q.other.into_raw_parts().0, q.depth, q.force);
                    }
                    println!("      on a cup: its link at ({:.4},{:.4},{:.4}) on the robot, moving ({:.2},{:.2},{:.2}) against it; the piece at ({:.4},{:.4},{:.4}) on the link, moving ({:.2},{:.2},{:.2}) against it", on.x, on.y, on.z, lv.x, lv.y, lv.z, at.x, at.y, at.z, rel.x, rel.y, rel.z);
                }
            }
            if level == "2" || level == "3" {
                let which: Vec<_> = if level == "3" { w.pieces.last().map(|q| q.body).into_iter().collect() } else { r.gripped.iter().map(|g| g.piece).collect() };
                for piece in which {
                    for &c in w.physics.bodies[piece].colliders() {
                        for pair in w.physics.narrow_phase.contact_pairs_with(c) {
                            if !pair.has_any_active_contact() { continue }
                            let o = if pair.collider1 == c { pair.collider2 } else { pair.collider1 };
                            let Some(ob) = w.physics.colliders.get(o).and_then(|x| x.parent()) else { continue };
                            let what = if ob == r.body { "chassis".to_string() } else if let Some(k) = r.links.iter().position(|l| l.body == ob) { format!("link {k}") } else if r.wheel_bodies.contains(&ob) { "a sprung roller".to_string() } else if w.physics.bodies[ob].is_fixed() { "the field".to_string() } else { "another body".to_string() };
                            let depth = pair.manifolds().iter().flat_map(|m| m.points.iter().map(|q| q.dist)).fold(0.0f32, f32::min);
                            let imp: f32 = pair.manifolds().iter().flat_map(|m| m.points.iter().map(|q| q.data.impulse)).sum();
                            // (the part: where on its body it is, and what shape)
                            let part = w.physics.colliders.get(o).map(|x| { let t = x.position_wrt_parent().map(|q| q.translation).unwrap_or(Vector::ZERO); format!("{:?} at ({:.3},{:.3},{:.3})", x.shape().shape_type(), t.x, t.y, t.z) }).unwrap_or_default();
                            println!("      touches {what} (collider {}: {part}), depth {:.4}, pressed {:.0} N", o.into_raw_parts().0, depth, imp * 120.0);
                        }
                    }
                }
            }
        }
        if since.is_some_and(|t0| w.time - t0 >= stay) {
            if fastest > FLUNG { note += &format!("; something was flung at {fastest:.0} m/s"); }
            return Run { pass: fastest <= FLUNG, at: since, held, note, fastest };
        }
    }
    // (TRACE, a CORAL that wasn't scored: where it ended against the BRANCH nearest it)
    if trace && matches!(task.judge, Judge::Coral(_)) {
        if let Some(q) = w.pieces.last() {
            let (axis, mid) = sim::pieces::coral_axis(&w.physics.bodies[q.body]);
            let near = w.field.reefs.iter().flat_map(|(_, _, _, bs)| bs.iter()).min_by(|a, b| (a.tip - mid).length().total_cmp(&(b.tip - mid).length()));
            if let Some(br) = near {
                let d = (br.tip - br.base).normalize();
                let r = br.tip - mid;
                let a = r.dot(axis);
                println!("  the CORAL ended at ({:.3},{:.3},{:.3}), lying ({:.2},{:.2},{:.2}); the nearest BRANCH is L{}'s: its tip at ({:.3},{:.3},{:.3}), pointing ({:.2},{:.2},{:.2}), is {:.3} m along the CORAL from its middle and {:.3} m off its axis", mid.x, mid.y, mid.z, axis.x, axis.y, axis.z, br.level, br.tip.x, br.tip.y, br.tip.z, d.x, d.y, d.z, a, (r - axis * a).length());
            }
        }
    }
    if fastest > FLUNG { note += &format!("; something was flung at {fastest:.0} m/s"); }
    Run { pass: false, at: None, held, note, fastest }
}

fn main() {
    let all = tasks();
    let robots: Vec<String> = std::env::var("ROBOTS").map(|v| v.split(',').map(|s| s.trim().to_string()).collect()).unwrap_or_else(|_| ["2910", "5940", "1678", "1690"].map(String::from).to_vec());
    let want: Option<Vec<String>> = std::env::var("TASKS").ok().map(|v| v.split(',').map(|s| s.trim().to_string()).collect());
    let seeds: u64 = std::env::var("SEEDS").ok().and_then(|v| v.parse().ok()).unwrap_or(20);
    if let Ok(only) = std::env::var("ONLY") {
        let part: Vec<&str> = only.split(':').collect();
        let (Some(task), Some(seed)) = (all.iter().find(|t| Some(&t.name) == part.get(1)), part.get(2).and_then(|v| v.parse().ok())) else { eprintln!("ONLY=<robot>:<task>:<seed>"); std::process::exit(2) };
        let r = run(part[0], task, seed, std::env::var("TRACE").is_ok());
        println!("{} {} seed {}: {} ({}){}{}", part[0], task.name, seed, if r.pass { "pass" } else { "FAIL" }, r.note,
            r.held.map(|t| format!("; held its piece at {t:.1} s")).unwrap_or_default(), r.at.map(|t| format!("; done at {t:.1} s")).unwrap_or_default());
        return;
    }
    let tasks: Vec<Task> = all.into_iter().filter(|t| want.as_ref().is_none_or(|w| w.iter().any(|n| n == t.name))).collect();
    // every run there is, shared out among the workers
    let jobs: Vec<(usize, usize, u64)> = (0..robots.len()).flat_map(|r| (0..tasks.len()).flat_map(move |t| (0..seeds).map(move |s| (r, t, s)))).collect();
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<Option<Run>>> = Mutex::new((0..jobs.len()).map(|_| None).collect());
    let workers = std::env::var("JOBS").ok().and_then(|v| v.parse().ok()).unwrap_or_else(|| std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4));
    let started = std::time::Instant::now();
    std::thread::scope(|sc| {
        for _ in 0..workers {
            sc.spawn(|| loop {
                let k = next.fetch_add(1, Ordering::Relaxed);
                let Some(&(r, t, s)) = jobs.get(k) else { break };
                let res = run(&robots[r], &tasks[t], s, false);
                out.lock().unwrap()[k] = Some(res);
            });
        }
    });
    let out = out.into_inner().unwrap();
    let before: Vec<(String, String, u32, u32)> = std::env::var("AGAINST").ok().and_then(|f| std::fs::read_to_string(f).ok()).map(|s| s.lines().filter_map(|l| {
        let c: Vec<&str> = l.split('\t').collect();
        Some((c.first()?.to_string(), c.get(1)?.to_string(), c.get(2)?.parse().ok()?, c.get(3)?.parse().ok()?))
    }).collect()).unwrap_or_default();
    let mut saved = String::new();
    let fails = std::env::var("FAILS").is_ok();
    for (ri, robot) in robots.iter().enumerate() {
        println!("{robot}");
        let (mut passes, mut total) = (0u32, 0u32);
        for (ti, task) in tasks.iter().enumerate() {
            let runs: Vec<(u64, &Run)> = jobs.iter().zip(&out).filter(|(j, _)| j.0 == ri && j.1 == ti).map(|(j, r)| (j.2, r.as_ref().unwrap())).collect();
            let ok = runs.iter().filter(|(_, r)| r.pass).count() as u32;
            let n = runs.len() as u32;
            let times: Vec<f32> = runs.iter().filter_map(|(_, r)| r.at.filter(|_| r.pass)).collect();
            let mean = if times.is_empty() { None } else { Some(times.iter().sum::<f32>() / times.len() as f32) };
            let got = runs.iter().filter(|(_, r)| r.held.is_some()).count();
            let was = before.iter().find(|b| &b.0 == robot && b.1 == task.name).map(|b| format!("  (was {}/{})", b.2, b.3)).unwrap_or_default();
            let flung = runs.iter().filter(|(_, r)| r.fastest > FLUNG).count();
            let extra = if matches!(task.judge, Judge::Coral(_) | Judge::Net | Judge::Processor) { format!("  had its piece in {got}") } else { String::new() };
            let extra = if flung > 0 { format!("{extra}  flung {flung}") } else { extra };
            println!("  {:<20} {:>3}/{:<3} {:>7}{}{}", task.name, ok, n, mean.map(|t| format!("{t:.1} s")).unwrap_or_else(|| "-".into()), extra, was);
            if fails {
                for (seed, r) in runs.iter().filter(|(_, r)| !r.pass) { println!("      seed {seed}: {}{}", r.note, r.held.map(|t| format!("; held its piece at {t:.1} s")).unwrap_or_default()); }
            }
            saved += &format!("{robot}\t{}\t{ok}\t{n}\t{}\n", task.name, mean.map(|t| format!("{t:.2}")).unwrap_or_default());
            passes += ok; total += n;
        }
        println!("  {:<20} {:>3}/{:<3} {:>6.0}%", "all", passes, total, 100.0 * passes as f32 / total.max(1) as f32);
    }
    println!("{} runs in {:.0} s on {} workers", jobs.len(), started.elapsed().as_secs_f32(), workers);
    if let Ok(f) = std::env::var("SAVE") { std::fs::write(&f, saved).unwrap_or_else(|e| eprintln!("couldn't save to {f}: {e}")); }
}
