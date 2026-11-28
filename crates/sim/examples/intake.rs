//! 2910 drives at a CORAL on the carpet with its intake down: does the CORAL go in?
//! ANGLE=<deg>: the CORAL's turn from lying lengthwise (0) to across (90).
use sim::rapier3d::math::{Pose, Rotation, Vector};
use sim::{pieces, World};
fn main() {
    let angle: f32 = std::env::var("ANGLE").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let mut w = World::new(vec![sim::robots::build("2910")], vec![]);
    let r = &w.robots[0];
    let b = &w.physics.bodies[r.body];
    let (p, q) = (b.translation(), *b.rotation());
    let fwd = q * Vector::X;
    println!("robot at ({:.2},{:.2}) facing ({:.2},{:.2})", p.x, p.z, fwd.x, fwd.z);
    let at = p + fwd * 1.3 + Vector::Y * (pieces::CORAL_OR + 0.002);
    let yaw = (-fwd.z).atan2(fwd.x) + angle.to_radians();
    let c = pieces::coral(&mut w.physics, Pose::from_parts(at, Rotation::from_rotation_y(yaw)));
    w.pieces.push(pieces::Piece { kind: pieces::Kind::Coral, body: c });
    w.scored.push(sim::world::Scored::No);
    w.start();
    for i in 0..600 {
        let t = i as f32 / 120.0;
        let r = &mut w.robots[0];
        r.cmd.intake = true;
        let speed = if t > 0.6 { 0.7 } else { 0.0 };
        r.cmd.vx = fwd.x * speed;
        r.cmd.vz = fwd.z * speed;
        w.step();
        if i % 30 == 0 {
            let r = &w.robots[0];
            let cb = &w.physics.bodies[c];
            let poses = r.link_poses(r.pose(&w.physics));
            let local = poses[2].inverse() * cb.translation();
            let js: Vec<String> = r.joints.iter().map(|j| format!("{}={:.2}", j.name, j.q)).collect();
            let rb = &w.physics.bodies[r.body];
            println!("  robot y {:.3} tilt {:.3} coral world y {:.3}", rb.translation().y, (rb.rotation() * sim::rapier3d::math::Vector::Y).y, cb.translation().y);
            println!("t {t:.2} {} coral wrist-local ({:.3},{:.3},{:.3}) v {:.2} zones {:?} holding {:?}", js.join(" "), local.x, local.y, local.z, cb.linvel().length(), r.seen.iter().map(|z| z.len()).collect::<Vec<_>>(), r.brain.holding());
        }
    }
}
