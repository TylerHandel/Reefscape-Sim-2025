//! Every roller, belt and wheel that touches a game piece: a collider whose surface moves. The
//! contact hook gives each contact between a roller and what it touches the roller's surface
//! velocity as the contact's tangent velocity, so the solver's friction drags the piece along (or
//! holds it, stalled) exactly as far as friction and the normal force allow. Nothing is moved by
//! code: a roller that isn't pressing on a piece doesn't move it.
//!
//! Their tread is compliant: a roller rides on its own light body on a short slide in its mechanism
//! (robot.rs), sprung (`k`) the way a piece presses it and rigid every other way, so a piece
//! squeezed between two rollers is gripped, as by real compliant wheels, instead of being shot out
//! by two rigid surfaces.

use std::collections::HashMap;
use std::sync::RwLock;

use rapier3d::prelude::*;
use rapier3d::math::Vector;

/// A roller: its axis (in its collider's frame, unit) and a point on it (local), its surface speed
/// (m/s, turning right-handed about the axis), its tread's give (m) and spring (N/m). A belt: the
/// way its surface moves (local, unit) instead of an axis.
#[derive(Debug, Clone, Copy)]
pub struct Roller { pub axis: Vector, pub center: Vector, pub radius: f32, pub belt: Option<Vector>, pub speed: f32, pub give: f32, pub k: f32, pub press: Vector, pub travel: f32, pub grip: f32, pub suction: bool }

impl Roller {
    /// a roller of radius r turning about `axis` through `center` (its link's frame)
    pub fn about(axis: Vector, center: Vector, r: f32, give: f32, k: f32) -> Self { Roller { axis: axis.normalize(), center, radius: r, belt: None, speed: 0.0, give, k, press: Vector::ZERO, travel: 0.015, grip: 1.4, suction: false } }
    /// a belt (or a plate of wheels) whose surface moves along `dir` (its link's frame)
    pub fn belt(dir: Vector, give: f32, k: f32) -> Self { Roller { axis: Vector::X, center: Vector::ZERO, radius: 0.0, belt: Some(dir.normalize()), speed: 0.0, give, k, press: Vector::ZERO, travel: 0.015, grip: 1.4, suction: false } }

    /// the way its tread gives when a piece presses on it (its link's frame: from the piece toward
    /// the roller): it rides on a slide that way, sprung (k), rigid every other way
    pub fn press(mut self, dir: Vector) -> Self { self.press = dir.normalize(); self }
    /// how far its slide lets it give (m; 15 mm unless set)
    pub fn travel(mut self, t: f32) -> Self { self.travel = t; self }
    /// its surface's friction (1.4, a grippy tread, unless set: a sprung plate is slicker)
    pub fn grip(mut self, g: f32) -> Self { self.grip = g; self }
    /// a suction cup, not a roller: its surface doesn't move; run (speed over 0.5), a piece it's
    /// against is held to it where it touches, as the vacuum holds it, until it's switched off
    pub fn suction(mut self) -> Self { self.suction = true; self }

    /// its surface's velocity at world point p (relative to its own body), world frame
    pub fn surface(&self, col: &Collider, p: Vector) -> Vector {
        if self.suction { return Vector::ZERO; }
        let pose = col.position();
        if let Some(d) = self.belt { return pose.rotation * d * self.speed; }
        let axis = pose.rotation * self.axis;
        let rel = p - pose * self.center;
        let rel = rel - axis * rel.dot(axis);
        // (only its tread drives: a contact on its flat end, near the axis, doesn't)
        if rel.length() < 0.6 * self.radius { return Vector::ZERO; }
        axis.cross(rel).normalize_or_zero() * self.speed
    }
}

/// The rollers, by collider (shared with the physics step's hook)
#[derive(Default)]
pub struct Rollers { pub map: RwLock<HashMap<ColliderHandle, Roller>> }

impl Rollers {
    pub fn set(&self, h: ColliderHandle, r: Roller) { self.map.write().unwrap().insert(h, r); }
    pub fn speed(&self, h: ColliderHandle, s: f32) { if let Some(r) = self.map.write().unwrap().get_mut(&h) { r.speed = s; } }
    pub fn get(&self, h: ColliderHandle) -> Option<Roller> { self.map.read().unwrap().get(&h).copied() }
    pub fn remove(&self, h: ColliderHandle) { self.map.write().unwrap().remove(&h); }
}

impl PhysicsHooks for Rollers {
    fn modify_solver_contacts(&self, ctx: &mut ContactModificationContext) {
        let map = self.map.read().unwrap();
        let (r1, r2) = (map.get(&ctx.collider1).copied(), map.get(&ctx.collider2).copied());
        if r1.is_none() && r2.is_none() { return }
        let (c1, c2) = (&ctx.colliders[ctx.collider1], &ctx.colliders[ctx.collider2]);
        let Some(m) = ctx.rigid_mut() else { return };
        let n = *m.normal;
        for sc in m.solver_contacts.iter_mut() {
            // (the anchors are world points while the hook runs; the tangent velocity is body 1's
            // surface relative to body 2's: examples/belt.rs)
            let mut v = Vector::ZERO;
            if let Some(r) = r1 { v += r.surface(c1, sc.anchor1); }
            if let Some(r) = r2 { v -= r.surface(c2, sc.anchor2); }
            sc.tangent_velocity = v - n * v.dot(n);
        }
    }
}
