//! Runs a scripted scene headless and prints how it goes: SCENE=<intake|station|score2..4|algaelow|
//! algaehigh|groundalgae|net|processor> ROBOT=<key> ANGLE=<deg> SECONDS=<s> (START=reef|reeflow,
//! FACE=low|high: script.rs)
use sim::rapier3d::math::Vector;
use sim::script::Script;
use sim::World;

fn main() {
    let scene = std::env::var("SCENE").unwrap_or_else(|_| "intake".into());
    let robot = std::env::var("ROBOT").unwrap_or_else(|_| "2910".into());
    let angle: f32 = std::env::var("ANGLE").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let secs: f32 = std::env::var("SECONDS").ok().and_then(|v| v.parse().ok()).unwrap_or(10.0);
    let mut w = World::new(vec![sim::robots::build(&robot)], vec![]);
    // (NOALGAE=1: the REEF's ALGAE taken off first, as a partner would have)
    if std::env::var("NOALGAE").is_ok() {
        for (i, p) in w.pieces.iter().enumerate() {
            let b = &mut w.physics.bodies[p.body];
            if p.kind == sim::pieces::Kind::Algae && b.translation().y > 0.5 { b.set_translation(Vector::new(40.0 + i as f32, 0.3, 0.0), true); }
        }
    }
    let mut s = Script::new(&scene, angle);
    s.setup(&mut w, 0);
    w.start();
    // (the camera behind the Driver Station: its right is the field's -z for blue)
    let cam_right = Vector::new(0.0, 0.0, 1.0);
    let n = (secs * 120.0) as usize;
    let every: usize = std::env::var("EVERY").ok().and_then(|v| v.parse().ok()).unwrap_or(60);
    let from: f32 = std::env::var("FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    for i in 0..n {
        let c = s.command(&w, 0, cam_right);
        w.robots[0].cmd = c;
        w.step();
        // (DUMP=1: the chassis' and the last piece's poses each step in full, to find where two runs part)
        if std::env::var("DUMP").is_ok() { let r = &w.robots[0]; let b = &w.physics.bodies[r.body]; let pb = &w.physics.bodies[w.pieces.last().unwrap().body]; println!("dump {} {:?} {:?} {:?} {:?}", i, b.translation(), b.rotation(), pb.translation(), pb.rotation()); }
        if i % every == 0 && w.time >= from {
            let r = &w.robots[0];
            let b = &w.physics.bodies[r.body];
            let p = b.translation();
            let js: Vec<String> = r.joints.iter().map(|j| format!("{}={:.2}", j.name, j.q)).collect();
            let lp = w.physics.bodies[w.pieces.last().unwrap().body].translation();
            let wli: usize = std::env::var("WL").ok().and_then(|v| v.parse().ok()).unwrap_or(2);
            let lw = r.link_poses(r.pose(&w.physics))[wli].inverse() * lp;
            if std::env::var("CONTACTS").is_ok() {
                let track = if scene.starts_with("algae") || scene == "net" || scene == "processor" || scene == "groundalgae" { let wl = r.link_poses(r.pose(&w.physics))[2]; w.pieces.iter().filter(|p| p.kind == sim::pieces::Kind::Algae).min_by(|a, b| (wl.inverse() * w.physics.bodies[a.body].translation()).length().total_cmp(&(wl.inverse() * w.physics.bodies[b.body].translation()).length())).unwrap().body } else { w.pieces.last().unwrap().body };
                let pb = &w.physics.bodies[track];
                for &c in pb.colliders() {
                    for pair in w.physics.narrow_phase.contact_pairs_with(c) {
                        if !pair.has_any_active_contact() { continue }
                        let other = if pair.collider1 == c { pair.collider2 } else { pair.collider1 };
                        let oc = &w.physics.colliders[other];
                        let roller = r.rollers.iter().any(|x| x.collider == other);
                        let depth: f32 = pair.manifolds().iter().flat_map(|m| m.points.iter().map(|p| p.dist)).fold(0.0, f32::min);
                        let wl = r.link_poses(r.pose(&w.physics))[2];
                        let n = pair.manifolds().first().map(|m| wl.rotation.inverse() * m.data.normal * if pair.collider1 == c { 1.0 } else { -1.0 }).unwrap_or_default();
                        let lp = wl.inverse() * oc.translation();
                        let pts: Vec<String> = pair.manifolds().iter().flat_map(|m| m.points.iter().map(|q| { let wp = w.physics.colliders[c].position() * if pair.collider1 == c { q.local_p1 } else { q.local_p2 }; let l = r.pose(&w.physics).inverse() * wp; format!("({:.3},{:.3},{:.3})", l.x, l.y, l.z) })).collect();
                        if !roller && other.into_raw_parts().0 >= 350 { let pb2 = oc.parent().unwrap(); let which = r.links.iter().position(|l| l.body == pb2).map(|k| format!("link {k}")).unwrap_or_else(|| if pb2 == r.body { "chassis".into() } else { "other".into() }); println!("     (robot collider {:?} on {} shape {:?} local {:?})", other.into_raw_parts().0, which, oc.shape().as_cuboid().map(|c| c.half_extents), oc.position_wrt_parent().map(|p| p.translation)); }
                        if !roller && other.into_raw_parts().0 < 350 { let t = oc.translation(); let rp = r.pose(&w.physics); let rl = rp.inverse() * t; println!("     (field collider {:?}: {:?} groups {:?} world ({:.3},{:.3},{:.3}) robot ({:.3},{:.3},{:.3}))", other.into_raw_parts().0, oc.shape().shape_type(), oc.collision_groups().memberships, t.x, t.y, t.z, rl.x, rl.y, rl.z); }
                        println!("     touching {:?} roller={} wrist-local ({:.2},{:.3},{:.2}) depth {:.4} normal(piece->other, wrist) ({:.2},{:.2},{:.2}) at {}", other.into_raw_parts().0, roller, lp.x, lp.y, lp.z, depth, n.x, n.y, n.z, pts.join(" "));
                    }
                }
            }
            let ax = r.link_poses(r.pose(&w.physics))[wli].rotation.inverse() * (*w.physics.bodies[w.pieces.last().unwrap().body].rotation() * Vector::X);
            if std::env::var("RF").is_ok() {
                // (the last piece in the robot's frame, compactly)
                let rp = r.pose(&w.physics);
                let pb = &w.physics.bodies[w.pieces.last().unwrap().body];
                let (q, a) = (rp.inverse() * pb.translation(), rp.rotation.inverse() * (*pb.rotation() * Vector::X));
                println!("rf t {:.1} zones {:?} piece ({:.2},{:.2},{:.2}) axis ({:.2},{:.2},{:.2}) at ({:.2},{:.2})", w.time, r.seen.iter().map(|z| z.len()).collect::<Vec<_>>(), q.x, q.y, q.z, a.x, a.y, a.z, p.x, p.z);
            }
            println!("   last piece ({:.2},{:.2},{:.2}) wrist-local ({:.2},{:.2},{:.2}) axis ({:.2},{:.2},{:.2})", lp.x, lp.y, lp.z, lw.x, lw.y, lw.z, ax.x, ax.y, ax.z);
            if scene.starts_with("score") {
                let (_, _, _, br) = w.field.reef(r.alliance);
                let pb = &w.physics.bodies[w.pieces.last().unwrap().body];
                let (ax, mid) = sim::pieces::coral_axis(pb);
                if let Some(b) = br.iter().filter(|b| b.level == scene[5..].parse::<u8>().unwrap_or(4)).min_by(|a, b| (a.tip - mid).length().total_cmp(&(b.tip - mid).length())) {
                    let d = b.tip - mid;
                    let along = d.dot(ax);
                    let off = (d - ax * along).length();
                    let rp = r.pose(&w.physics);
                    let (tl, bl, ml, al) = (rp.inverse() * b.tip, rp.inverse() * b.base, rp.inverse() * mid, rp.rotation.inverse() * ax);
                    println!("   nearest L{} tip {:.2},{:.2},{:.2}: along {:.3} off-axis {:.3} | robot frame: tip ({:.3},{:.3},{:.3}) base ({:.3},{:.3},{:.3}) coral ({:.3},{:.3},{:.3}) axis ({:.2},{:.2},{:.2})", b.level, b.tip.x, b.tip.y, b.tip.z, along, off, tl.x, tl.y, tl.z, bl.x, bl.y, bl.z, ml.x, ml.y, ml.z, al.x, al.y, al.z);
                }
            }
            if std::env::var("JOINTS").is_ok() {
                let awake = w.physics.bodies.iter().filter(|(_, b)| b.is_dynamic() && !b.is_sleeping()).count();
                let algae_awake = w.pieces.iter().filter(|p| p.kind == sim::pieces::Kind::Algae && !w.physics.bodies[p.body].is_sleeping()).count();
                let patches: usize = w.pieces.iter().filter(|p| p.kind == sim::pieces::Kind::Algae).map(|p| w.soft.patches(p.body).len()).sum();
                println!("   joints {} awake dynamic bodies {} awake ALGAE {} patches {}", w.physics.impulse_joints.iter().count(), awake, algae_awake, patches);
            }
            // (SLIDES=1: each sprung roller's place on its slide, in its slide's frame: along it (m, +
            // the way it gives), and off it, which its joint should keep at nothing)
            if std::env::var("SLIDES").is_ok() {
                let mut out = Vec::new();
                for &wb in &r.wheel_bodies {
                    for (h1, h2, _, j) in w.physics.impulse_joints.attached_joints(wb) {
                        if h2 != wb || j.data.locked_axes != sim::rapier3d::prelude::JointAxesMask::LOCKED_PRISMATIC_AXES { continue }
                        let f1 = w.physics.bodies[h1].position() * j.data.local_frame1;
                        let f2 = w.physics.bodies[h2].position() * j.data.local_frame2;
                        let d = f1.inverse() * f2.translation;
                        out.push(format!("{}:({:.3},{:.3},{:.3})", w.physics.bodies[wb].colliders()[0].into_raw_parts().0, d.x, d.y, d.z));
                    }
                }
                println!("   slides {}", out.join(" "));
            }
            if std::env::var("LAG").is_ok() {
                let mut worst = (0.0f32, 0.0f32);
                for &wb in &r.wheel_bodies {
                    for (h1, h2, _, j) in w.physics.impulse_joints.attached_joints(wb) {
                        let (b1, b2) = (&w.physics.bodies[h1], &w.physics.bodies[h2]);
                        let f1 = b1.position() * j.data.local_frame1;
                        let f2 = b2.position() * j.data.local_frame2;
                        let d = (f1.translation - f2.translation).length();
                        let a = (f1.rotation.inverse() * f2.rotation).to_scaled_axis().length();
                        if d > worst.0 { worst.0 = d; }
                        if a > worst.1 { worst.1 = a; }
                    }
                }
                println!("   roller joints: worst offset {:.4} m, {:.3} rad", worst.0, worst.1);
            }
            if std::env::var("LINKS").is_ok() {
                let lp = r.link_poses(r.pose(&w.physics));
                for (k, l) in r.links.iter().enumerate() {
                    let a = w.physics.bodies[l.body].position();
                    let d = a.translation - lp[k].translation;
                    let rl = r.pose(&w.physics).rotation.inverse() * d;
                    println!("   link {} actual-vs-computed (robot frame) ({:.4},{:.4},{:.4})", k, rl.x, rl.y, rl.z);
                }
                let c = r.pose(&w.physics);
                println!("   chassis y {:.4} pitch {:.4}", c.translation.y, (c.rotation * Vector::X).y);
            }
            if scene.starts_with("algae") || scene == "net" || scene == "processor" || scene == "groundalgae" {
                let wl = r.link_poses(r.pose(&w.physics))[wli];
                if let Some(q) = w.pieces.iter().filter(|p| p.kind == sim::pieces::Kind::Algae).map(|p| wl.inverse() * w.physics.bodies[p.body].translation()).min_by(|a, b| a.length().total_cmp(&b.length())) {
                    println!("   nearest ALGAE wrist-local ({:.2},{:.2},{:.2})", q.x, q.y, q.z);
                }
                // (PATCHES=1: where that ALGAE is pressed flat, in the wrist's frame: the flat's middle, its normal, depth and force)
                if std::env::var("PATCHES").is_ok() {
                    if let Some(p) = w.pieces.iter().filter(|p| p.kind == sim::pieces::Kind::Algae).min_by(|a, b| (wl.inverse() * w.physics.bodies[a.body].translation()).length().total_cmp(&(wl.inverse() * w.physics.bodies[b.body].translation()).length())) {
                        let ps: Vec<String> = w.soft.patches(p.body).iter().map(|q| { let at = wl.inverse() * q.point; let n = wl.rotation.inverse() * q.normal; format!("[{} ({:.2},{:.2},{:.2}) n ({:.1},{:.1},{:.1}) {:.0}mm {:.0}N]", if r.rollers.iter().any(|x| x.collider == q.other) { "roller" } else { "part" }, at.x, at.y, at.z, n.x, n.y, n.z, q.depth * 1e3, q.force) }).collect();
                        println!("   patches {} air {:.0} Pa", ps.join(" "), w.soft.pressure(p.body));
                    }
                }
            }
            // (LOAD=1: each motor-driven roller group's motor: volts, speed (rps), how far it's slowed, currents, the touches on its rollers)
            if std::env::var("LOAD").is_ok() {
                for m in &r.motors { let l = m.load(); println!("   motor {} {:.1} V {:.1} rps sag {:.2} stator {:.0} A supply {:.0} A torque {:.2} N m grips {} ({:.0} N)", m.group, m.volts, l.rps, l.sag, l.stator, l.supply, l.torque, m.grips.len(), m.grips.iter().map(|g| g.cap).sum::<f32>()); }
            }
            if std::env::var("ALIGN").is_ok() {
                let (vx, vz, om) = w.align(0, cam_right, true);
                let f = *w.physics.bodies[r.body].rotation() * Vector::X;
                println!("   align v ({:.2},{:.2}) omega {:.2} yaw {:.1} deg reef_gap {:.3} standoff {:.3}", vx, vz, om, (-f.z).atan2(f.x).to_degrees(), r.reef_gap, r.brain.standoff());
            }
            if std::env::var("RF").is_ok() {
                let rp = r.pose(&w.physics);
                let pb = &w.physics.bodies[w.pieces.last().unwrap().body];
                let q = rp.inverse() * pb.translation();
                let a = rp.rotation.inverse() * (*pb.rotation() * Vector::X);
                let v = rp.rotation.inverse() * pb.linvel();
                println!("   robot-frame piece ({:.3},{:.3},{:.3}) axis ({:.2},{:.2},{:.2}) vel ({:.2},{:.2},{:.2})", q.x, q.y, q.z, a.x, a.y, a.z, v.x, v.y, v.z);
            }
            println!("t {:.1} at ({:.2},{:.2}) {} holding {:?} zones {:?} score {} pieces {}", w.time, p.x, p.z, js.join(" "), r.brain.holding(), r.seen.iter().map(|z| z.len()).collect::<Vec<_>>(), w.score.blue, w.pieces.len());
        }
    }
    println!("final: blue {} coral {:?} net {:?} processor {:?}", w.score.blue, w.score.coral[0], w.score.algae_net, w.score.algae_processor);
}
