//! Drives a robot up to its REEF the way a person might, from anywhere round it, and reports whether
//! any of its joints swings back and forth on the way (a sequencing loop: one joint waiting on a
//! position another never settles at): ROBOT=<key> TH=<deg> (where round the REEF it starts, from its
//! middle) D=<m> (how far out) YAW=<deg> (which way it faces, from straight at the REEF) MODE=coral|algae
//! LV=<1-4> PRESS=early|late|spam (the level pressed as soon as it has a CORAL, once it's near the
//! REEF, or again and again) SIDE=left|right ANGLE=<deg> (the CORAL it takes first, from lengthwise)
//! SECONDS=<s> TRACE=1 (each joint's place and target every 0.05 s). Prints one line: each joint's
//! reversals (swings over 0.08) from having the piece (or the level pressed) on, whether it scored /
//! took the ALGAE, and when.
use sim::rapier3d::math::{Pose, Rotation, Vector};
use sim::World;

fn env<T: std::str::FromStr>(k: &str, d: T) -> T { std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d) }

fn main() {
    let robot = std::env::var("ROBOT").unwrap_or_else(|_| "1678".into());
    let th: f32 = env("TH", 180.0);
    let dist: f32 = env("D", 3.5);
    let yaw_off: f32 = env("YAW", 0.0);
    let mode = std::env::var("MODE").unwrap_or_else(|_| "coral".into());
    let lv: u8 = env("LV", 4);
    let press = std::env::var("PRESS").unwrap_or_else(|_| "early".into());
    let left = std::env::var("SIDE").map(|s| s != "right").unwrap_or(true);
    let angle: f32 = env("ANGLE", 0.0);
    let secs: f32 = env("SECONDS", 14.0);
    let trace = std::env::var("TRACE").is_ok();
    // (AIM=front|back: driven straight at the REEF's middle with that end, by hand, stopping with its
    // bumpers on the face, instead of auto-aligned)
    let aim = std::env::var("AIM").unwrap_or_else(|_| "align".into());
    let mut w = World::new(vec![sim::robots::build(&robot)], vec![]);
    // (where it starts: TH round its REEF's middle, D out, facing it turned YAW)
    let (_, c, _, _) = w.field.reef(w.robots[0].alliance).clone();
    let t = th.to_radians();
    let at = Vector::new(c.x + dist * t.cos(), 0.004, c.z - dist * t.sin());
    let to = Vector::new(c.x - at.x, 0.0, c.z - at.z).normalize();
    let face = (-to.z).atan2(to.x) + yaw_off.to_radians();
    {
        // (every body of it moved together: its chassis, its links, its rollers' own bodies)
        let r = &w.robots[0];
        let pose = Pose::from_parts(at, Rotation::from_rotation_y(face));
        let delta = pose * w.physics.bodies[r.body].position().inverse();
        for h in std::iter::once(r.body).chain(r.links.iter().map(|l| l.body)).chain(r.wheel_bodies.iter().copied()) {
            let b = &mut w.physics.bodies[h];
            let p = delta * *b.position();
            b.set_position(p, true);
        }
    }
    if mode == "coral" { sim::script::coral_ahead(&mut w, 0, 1.25, angle); }
    // (NOALGAE=1: the REEF's ALGAE taken off first)
    if std::env::var("NOALGAE").is_ok() && mode == "coral" {
        for (i, p) in w.pieces.iter().enumerate() {
            let b = &mut w.physics.bodies[p.body];
            if p.kind == sim::pieces::Kind::Algae && b.translation().y > 0.5 { b.set_translation(Vector::new(40.0 + i as f32, 0.3, 0.0), true); }
        }
    }
    w.start();
    let cam_right = Vector::new(0.0, 0.0, 1.0);
    let n = (secs * 120.0) as usize;
    // (each joint: the extreme since it last turned, the way it's going, how many times it's turned)
    let mut track: Vec<(f32, i8, u32)> = w.robots[0].joints.iter().map(|j| (j.q, 0, 0)).collect();
    let (mut have, mut pressed, mut t_have, mut t_done, mut last_press, mut scored_at) = (false, false, -1.0f32, -1.0f32, -9.0f32, -1.0f32);
    let mut phase = 0u8;
    let mut t0 = 0.0f32;
    for i in 0..n {
        let tm = w.time;
        let r = &w.robots[0];
        let b = &w.physics.bodies[r.body];
        let fwd = *b.rotation() * Vector::X;
        let (coral, algae) = r.brain.holding();
        let mut cmd = sim::robot::Command::default();
        // (by hand: straight at the REEF's middle with the end it's told, slowing to stop on the face)
        let drive_in = |w: &World| -> (f32, f32, f32) {
            if aim == "align" { return w.align(0, cam_right, left); }
            let r = &w.robots[0];
            let b = &w.physics.bodies[r.body];
            let p = b.translation();
            let to = Vector::new(c.x - p.x, 0.0, c.z - p.z).normalize();
            let want = if aim == "back" { -to } else { to };
            let f = *b.rotation() * Vector::X;
            let mut e = (-want.z).atan2(want.x) - (-f.z).atan2(f.x);
            while e > std::f32::consts::PI { e -= std::f32::consts::TAU; }
            while e < -std::f32::consts::PI { e += std::f32::consts::TAU; }
            let sp = (r.reef_gap * 3.0).clamp(0.0, 3.0);
            (to.x * sp, to.z * sp, (e * 5.0).clamp(-6.0, 6.0))
        };
        if mode == "coral" {
            if !have && coral { have = true; t_have = tm; }
            if !have {
                cmd.intake = true;
                if tm > 0.6 { cmd.vx = fwd.x * 0.6; cmd.vz = fwd.z * 0.6; }
            } else if phase < 3 {
                let (vx, vz, om) = drive_in(&w);
                cmd.vx = vx; cmd.vz = vz; cmd.omega = om;
                let near = r.reef_gap < 0.8;
                let want_press = match press.as_str() { "late" => near, "spam" => tm - last_press > 0.7, _ => tm > t_have + 0.1 };
                if want_press && (!pressed || press == "spam") && phase < 2 { cmd.level = Some(lv); pressed = true; last_press = tm; }
                let settled = vx.hypot(vz) < 0.1 && om.abs() < 0.1;
                if pressed && phase == 0 { phase = 1; t0 = tm; }
                if phase == 1 && settled && r.joints.iter().all(|j| (j.q - j.target.clamp(j.lo, j.hi)).abs() < 0.02) { phase = 2; t0 = tm; }
                if phase == 1 && tm > t0 + 4.0 { phase = 2; t0 = tm; }
                if phase == 2 { cmd.score = tm < t0 + 0.5; if !coral { phase = 3; t_done = tm; } }
            }
            if phase == 3 {
                let away = if r.brain.side(sim::robot::At::Reef) == sim::robot::Side::Back { 1.0 } else { -1.0 };
                if r.reef_gap < 1.0 { cmd.vx = away * fwd.x * 0.8; cmd.vz = away * fwd.z * 0.8; }
            }
        } else {
            // (no CORAL: the REEF's ALGAE, the level (2: low, 3: high) pressed early or late)
            let (vx, vz, om) = drive_in(&w);
            if !algae && phase == 0 {
                cmd.vx = vx; cmd.vz = vz; cmd.omega = om;
                let near = r.reef_gap < 0.8;
                let want_press = match press.as_str() { "late" => near, "spam" => tm - last_press > 0.7, _ => tm > 0.1 };
                if want_press && (!pressed || press == "spam") { cmd.level = Some(lv); pressed = true; last_press = tm; if t_have < 0.0 { t_have = tm; } }
            }
            if algae && phase == 0 { phase = 3; t_done = tm; }
            if phase == 3 {
                let away = if r.brain.side(sim::robot::At::Reef) == sim::robot::Side::Back { 1.0 } else { -1.0 };
                if r.reef_gap < 1.0 { cmd.vx = away * fwd.x * 0.8; cmd.vz = away * fwd.z * 0.8; }
            }
        }
        w.robots[0].cmd = cmd;
        w.step();
        if w.score.blue > 0 && scored_at < 0.0 { scored_at = w.time; }
        let r = &w.robots[0];
        // (counted from having the piece (or pressing for the ALGAE) until it's scored / taken)
        if t_have >= 0.0 && (t_done < 0.0 || w.time < t_done) {
            for (k, j) in r.joints.iter().enumerate() {
                let (ext, dir, rev) = &mut track[k];
                let v = j.q;
                match *dir {
                    0 => { if v - *ext > 0.08 { *dir = 1; *ext = v; } else if *ext - v > 0.08 { *dir = -1; *ext = v; } }
                    1 => { if v > *ext { *ext = v; } else if *ext - v > 0.08 { *rev += 1; *dir = -1; *ext = v; } }
                    _ => { if v < *ext { *ext = v; } else if v - *ext > 0.08 { *rev += 1; *dir = 1; *ext = v; } }
                }
            }
        } else if t_have < 0.0 {
            for (k, j) in r.joints.iter().enumerate() { track[k] = (j.q, 0, 0); }
        }
        if trace && i % 6 == 0 {
            let js: Vec<String> = r.joints.iter().map(|j| format!("{}={:.2}>{:.2}", j.name, j.q, j.target.clamp(j.lo, j.hi))).collect();
            println!("t {:.2} gap {:.2} {} holding {:?}", w.time, r.reef_gap, js.join(" "), r.brain.holding());
        }
    }
    let r = &w.robots[0];
    let revs: Vec<String> = r.joints.iter().zip(&track).filter(|(_, t)| t.2 > 0).map(|(j, t)| format!("{}:{}", j.name, t.2)).collect();
    println!("approach {} {} th {} d {} yaw {} {} L{} {} | have {:.2} done {:.2} scored {:.2} | coral {:?} | holding {:?} gap {:.2} | revs {}", robot, aim, th, dist, yaw_off, mode, lv, press, t_have, t_done, scored_at, w.score.coral[0], r.brain.holding(), r.reef_gap, revs.join(" "));
}
