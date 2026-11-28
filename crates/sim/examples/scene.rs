//! Runs a scripted scene headless and prints how it goes: SCENE=<intake|station|score2..4|algaelow|
//! algaehigh> ROBOT=<key> ANGLE=<deg> SECONDS=<s>
use sim::rapier3d::math::Vector;
use sim::script::Script;
use sim::World;

fn main() {
    let scene = std::env::var("SCENE").unwrap_or_else(|_| "intake".into());
    let robot = std::env::var("ROBOT").unwrap_or_else(|_| "2910".into());
    let angle: f32 = std::env::var("ANGLE").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let secs: f32 = std::env::var("SECONDS").ok().and_then(|v| v.parse().ok()).unwrap_or(10.0);
    let mut w = World::new(vec![sim::robots::build(&robot)], vec![]);
    let mut s = Script::new(&scene, angle);
    s.setup(&mut w, 0);
    w.start();
    // (the camera behind the Driver Station: its right is the field's -z for blue)
    let cam_right = Vector::new(0.0, 0.0, 1.0);
    let n = (secs * 120.0) as usize;
    for i in 0..n {
        let c = s.command(&w, 0, cam_right);
        w.robots[0].cmd = c;
        w.step();
        if i % 60 == 0 {
            let r = &w.robots[0];
            let b = &w.physics.bodies[r.body];
            let p = b.translation();
            let js: Vec<String> = r.joints.iter().map(|j| format!("{}={:.2}", j.name, j.q)).collect();
            let lp = w.physics.bodies[w.pieces.last().unwrap().body].translation();
            let lw = r.link_poses(r.pose(&w.physics))[2].inverse() * lp;
            println!("   last piece ({:.2},{:.2},{:.2}) wrist-local ({:.2},{:.2},{:.2})", lp.x, lp.y, lp.z, lw.x, lw.y, lw.z);
            println!("t {:.1} at ({:.2},{:.2}) {} holding {:?} zones {:?} score {} pieces {}", w.time, p.x, p.z, js.join(" "), r.brain.holding(), r.seen.iter().map(|z| z.len()).collect::<Vec<_>>(), w.score.blue, w.pieces.len());
        }
    }
    println!("final: blue {} coral {:?} net {:?} processor {:?}", w.score.blue, w.score.coral[0], w.score.algae_net, w.score.algae_processor);
}
