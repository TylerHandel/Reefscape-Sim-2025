//! The staged pieces after 3 s, nothing else moving: do they stay where they're staged?
use sim::World;
fn main() {
    let mut w = World::new(vec![], vec![]);
    let start: Vec<_> = w.pieces.iter().map(|p| w.physics.bodies[p.body].translation()).collect();
    let t = std::time::Instant::now();
    for _ in 0..360 { w.step(); }
    println!("360 steps in {:.2} s", t.elapsed().as_secs_f32());
    for (i, p) in w.pieces.iter().enumerate() {
        let now = w.physics.bodies[p.body].translation();
        let d = now - start[i];
        println!("{i:2} {:?} from ({:.2},{:.2},{:.2}) moved {:.3} m -> ({:.2},{:.2},{:.2})", p.kind, start[i].x, start[i].y, start[i].z, d.length(), now.x, now.y, now.z);
    }
}
