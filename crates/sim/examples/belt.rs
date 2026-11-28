//! Which way does a belt move what's on it? (the contact hook's sign)
use sim::rapier3d::prelude::*;
use sim::rapier3d::math::Vector;
use sim::rollers::{Roller, Rollers};
fn main() {
    for belt_is_first in [true, false] {
        let mut p = PhysicsWorld::default();
        p.gravity = Vector::new(0.0, -9.81, 0.0);
        let rollers = Rollers::default();
        let fixed = p.insert_body(RigidBodyBuilder::fixed());
        let boxb = p.insert_body(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 0.06, 0.0)));
        let (bh, ch);
        if belt_is_first {
            bh = p.insert_collider(ColliderBuilder::cuboid(2.0, 0.05, 1.0).friction(1.0).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS), Some(fixed));
            ch = p.insert_collider(ColliderBuilder::cuboid(0.05, 0.01, 0.05).friction(1.0), Some(boxb));
        } else {
            ch = p.insert_collider(ColliderBuilder::cuboid(0.05, 0.01, 0.05).friction(1.0), Some(boxb));
            bh = p.insert_collider(ColliderBuilder::cuboid(2.0, 0.05, 1.0).friction(1.0).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS), Some(fixed));
        }
        let _ = ch;
        let mut r = Roller::belt(Vector::X, 0.0, 0.0);
        r.speed = 1.0;
        rollers.set(bh, r);
        for _ in 0..120 { p.step_with_events(&rollers, &()); }
        let pair = p.narrow_phase.contact_pairs_with(bh).next().map(|c| (c.collider1 == bh)).unwrap_or(false);
        println!("belt collider1 in pair: {pair}; box velocity x after 1 s: {:.2} (belt surface +1)", p.bodies[boxb].linvel().x);
    }
}
