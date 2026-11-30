//! The ALGAE as the real ball: an inflated rubber playground ball whose stiffness is its air, that
//! flattens wherever it's pressed and loses some of the energy of each squash in its rubber.
//!
//! What's known of the real ball (2025 game manual 5.7.2, Team Update 02, AndyMark, Chief Delphi):
//!   - a 16.25 in (413 mm) +-1/4 in rubber playground ball, made for FIRST by Baden Sports (AndyMark
//!     am-5602). FIRST gives no pressure: at events it's inflated on a jig until the seam touches a
//!     16.25 in hole (TU02, Jan 10 2025, after the two molds, crosshatch and clamshell, turned out to
//!     need very different pressures for the same size; events use crosshatch).
//!   - its mass: 2.231 lb (1.01 kg), one ball weighed (Chief Delphi "All the REEFSCAPE resources"
//!     #20, Jan 2025); AndyMark ships it as 1134 g with its box.
//!   - its squash: AndyMark (NathanNFM, Chief Delphi "Discovery: Multiple versions of the Algae
//!     ball" thread, Jan 2025) put a 45 lb plate on balls inflated to 15.5 and 16.5 in: crosshatch
//!     ("straight") 16.5 in -> 12.75 in tall, 15.5 in -> 12.00 in (clamshell 11.75, 11.50), +-1/4 in.
//!     At 16.25 in that's ~12.56 in: 200 N squashes the crosshatch ball 93.7 mm, top and bottom.
//!   - no bounce figure is published (FIRST ran a bounce test on both molds but didn't publish it).
//!
//! What follows from that (derived here, not published):
//!   - the pressure is tiny. A membrane pressed flat carries F = P_gauge * patch area; 200 N over the
//!     flat that 46.8 mm of squash makes (pi (2 R d - d^2) = 0.054 m^2) needs 3.7 kPa, and the air's
//!     pressure only rises under the squash, so the ball starts below 3.7 kPa (0.54 psi): too little
//!     for a tire gauge, which is why FIRST sizes it on a jig. We take 2.0 kPa (0.29 psi) gauge.
//!   - the air is compressed adiabatically (gamma 1.4): its heat takes minutes to leave a 16 in ball,
//!     far longer than a bounce or a hold. But most of the volume a flat pushes in is made up by the
//!     wall bulging out round the side (a fixed-area skin barely loses volume squashed), so the air
//!     loses only ETA of it: fit to AndyMark's plate test with P0 2.0 kPa, ETA = 0.171.
//!   - the wall: 1.64 mm of rubber (1.01 kg over the ball's area at ~1150 kg/m^3); its own bending
//!     stiffness (Reissner's thin-shell 4 E t^2 / (R sqrt(3 (1 - nu^2))), E ~3 MPa soft rubber) is
//!     ~105 N/m, a few newtons at a big squash: small, but it's there.
//!   - the bounce: COR, an estimate (a soft, underinflated playground ball's), see below.
//!
//! How it's modelled, and why: Rapier's contacts are rigid (their softness is one setting for the
//! whole world, scaled by mass), so the ball's own collider (its full size, the "shell") makes no
//! solver contacts at all: the hook (world.rs) keeps them, so everything that asks what a piece is
//! touching still sees it, but gives them no say. Instead, each step, each ALGAE finds what its shell
//! overlaps (a query against the colliders where they are now), works out each patch's size from the
//! surface's shape there (a pipe or a roller makes a narrower patch than a wall; a CORAL's open end
//! is a rim the skin spans), the air's pressure from what all its patches push in, and the force each
//! patch carries; and holds the ball to that surface for the step with joints at the patch whose
//! motors are the contact: along the normal an implicit spring at the force law's force and its slope
//! over the step (with a damper for the rubber's hysteresis), along the surface two velocity motors
//! capped at mu times that force (Coulomb friction, sticking until it slips; a roller's surface speed
//! is their target, so rollers drive the ball as they always have). Rapier solves those motors in its
//! substeps with everything else, so it's stable with the rollers' light sprung bodies squeezing it
//! at 1/120 s, where an explicit force per step wouldn't be.
//!   - Each is its own joint, from an anchor 1 m back in the other body to the patch, its motor along
//!     that line (coupled axes, untwisted frames): motors on the free axes of a turned frame between
//!     two moving bodies don't push in Rapier 0.36.1 once the ball has another joint or contact
//!     (found testing: a plate on the ball fell through it), and a line's direction doesn't need one.
//!   - A patch only starts or ends between steps, so the step it's met the ball's approach loses the
//!     energy the patch would hold there, and the step it's left it gets it back (less the damper's
//!     share); otherwise a bounce gains or loses energy by where in a step it lands.
//!   - A ball at rest keeps its joints untouched, so it can fall asleep.
//!   - Inside, a rigid core (the ball squashed to CORE_R) is a plain collider: it only meets anything
//!     when the ball is flattened most of the way.

use std::collections::BTreeMap;

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Vector};

use crate::pieces::ALGAE_R;
use crate::rollers::Rollers;

/// the atmosphere (Pa)
pub const P_ATM: f32 = 101_325.0;
/// the air's gauge pressure, the ball unsquashed (Pa; derived: see above)
pub const P0: f32 = 2000.0;
/// the air compressed adiabatically
pub const GAMMA: f32 = 1.4;
/// how much of the volume a flat pushes in the air loses (the rest the wall bulges out to make up;
/// fit to AndyMark's 45 lb plate test)
pub const ETA: f32 = 0.171;
/// the rubber wall's own stiffness at a patch (N/m)
pub const K_WALL: f32 = 105.0;
/// the coefficient of restitution the rubber's damping is set for, dropped on the carpet from 1 m
/// (an estimate: none is published; a well inflated playground ball is ~0.75, a basketball 0.75-0.8,
/// this one is soft and underinflated)
pub const COR: f32 = 0.6;
/// the rubber's hysteresis, as a damping ratio on each patch's spring (with the two bodies' reduced
/// mass), set for COR (examples/algae.rs drops it; the solver's implicit springs lose a little
/// themselves). A damper, not a loss proportional to the squash: Rapier solves it implicitly, so it
/// can't make a patch chatter.
pub const ZETA: f32 = 0.11;
/// the shell's own friction coefficient, for a surface that says nothing of what it is (combined as
/// Rapier would); everything a ball can touch says what it is, and the rubber's friction on it is the
/// table's (materials.rs)
pub const MU: f32 = 1.0;
/// the rigid core: the ball flattened to this, top and bottom, is solid
pub const CORE_R: f32 = ALGAE_R - 0.11;
/// the shell's and the core's colliders' user data, so the hook and the queries know them
pub const SHELL: u128 = 0xA16A_E000_0001;
pub const CORE: u128 = 0xA16A_E000_0002;
/// the friction motors' gain (N per m/s of slip): stiff, so the ball sticks until mu F runs out
const STICK: f32 = 3.0e4;
/// a CORAL's open end, as an ALGAE sits on it: the rim it rests on, in so many pieces, and the
/// rim's rounding
const RIM: usize = 16;
const RIM_ROUND: f32 = 0.004;
/// how far back in the other body a patch's joints are anchored (m): far, so each acts along its
/// line through the patch however the bodies turn in a step
const REACH: f32 = 1.0;

/// what a patch's joint does along its line
#[derive(Clone, Copy)]
enum Motor { Spring(f32, f32, f32), Slide(f32, f32) }

/// the ball's volume unsquashed
pub fn volume0() -> f32 { 4.0 / 3.0 * std::f32::consts::PI * ALGAE_R.powi(3) }

/// the air's gauge pressure (Pa) with `lost` m^3 of the ball's volume pushed in (after ETA)
pub fn pressure(lost: f32) -> f32 {
    let v0 = volume0();
    (P0 + P_ATM) * (v0 / (v0 - lost).max(0.05 * v0)).powf(GAMMA) - P_ATM
}

/// A patch: where the ball is pressed flat, as the app draws it (the sphere cut by the plane through
/// `point` square to `normal`)
#[derive(Debug, Clone, Copy)]
pub struct Patch {
    /// the middle of the flat (world): on the surface pressing it, `ALGAE_R - depth` from the ball's
    /// center along `normal`
    pub point: Vector,
    /// from the ball's center out through the flat (unit, world)
    pub normal: Vector,
    /// how far the ball's surface is pushed in there (m)
    pub depth: f32,
    /// the flat's two half-widths (m: an ellipse; a pipe or a roller makes a narrow one), the first
    /// along `along` (unit, world, in the flat), the second square to it
    pub half: [f32; 2],
    pub along: Vector,
    /// what it's pressed by (N)
    pub force: f32,
    /// the collider pressing it
    pub other: ColliderHandle,
}

/// How the surface pressing the ball curves there: its two principal radii (INFINITY flat) with the
/// most a patch can be across each way, and the first way (unit, world; the second is square to it)
#[derive(Debug, Clone, Copy)]
struct Curve { rho: [f32; 2], cap: [f32; 2], dir: Vector, ring: f32,
    /// an edge's two faces (their outward normals, world), which bound how far round it the skin wraps
    faces: Option<[Vector; 2]> }

impl Curve {
    fn flat(n: Vector) -> Self { Curve { faces: None, ring: 0.0, rho: [f32::INFINITY; 2], cap: [f32::INFINITY; 2], dir: n.any_orthonormal_vector() } }
    /// the patch's half-widths and area with the ball's surface pushed in d
    fn patch(&self, d: f32) -> ([f32; 2], f32) {
        // (a share of a rim the skin spans, as over a CORAL's open end: once it's down on the rim
        // all round, the air carries the load over the whole opening, so each share of the rim
        // carries its share of that, taken up over the rim's rounding)
        if self.ring > 0.0 { return ([RIM_ROUND, self.cap[1]], self.ring * (d / RIM_ROUND).min(1.0)) }
        let mut a = [0.0f32; 2];
        for i in 0..2 {
            let rho = self.rho[i];
            // (the ball's radius and the surface's together, as two curved bodies' are: a flat, the
            // ball's own; a thin pipe, about the pipe's; and the skin can't wrap wider than the pipe)
            let re = if rho.is_finite() { ALGAE_R * rho / (ALGAE_R + rho) } else { ALGAE_R };
            let w = (2.0 * re * d - d * d * re / ALGAE_R).max(0.0).sqrt();
            a[i] = w.min(rho).min(self.cap[i]);
            // (a part narrower that way than the dent it makes: the skin wraps it and runs back out
            // to the ball's sphere where a flat would have met it (the flat's chord c), a tent each
            // side whose tension (the air's, P R / 2) bears on the part as well. For a thin part,
            // per length of it 2 T sin(slope) = P R d / c = P c / 2: the air over a quarter of the
            // chord each side. A part w wide takes its own width and a quarter of what's left: from
            // a wire's c / 4 up to a flat's c, rising with d (a part's own contact capped at its
            // width alone let it sink 6-11 cm into the ball at a few newtons)
            let part = rho.min(self.cap[i]);
            let chord = (2.0 * ALGAE_R * d - d * d).max(0.0).sqrt();
            if part < chord { a[i] = a[i].max(part + (chord - part) / 4.0); }
        }
        (a, std::f32::consts::PI * a[0] * a[1])
    }
}

/// The surface's curve at world point p (on it), the ball pressed on it along n (ball to it)
fn curve(col: &Collider, p: Vector, n: Vector) -> Curve {
    let pose = col.position();
    let lp = pose.inverse() * p;
    let rot = pose.rotation;
    let shape = col.shape();
    let ln = rot.inverse() * n;
    // a cylinder along local y (a roller, a CORAL's outside): its side, its flat end, or its rim
    let cylinder = |h: f32, r: f32| -> Curve {
        let radial = (lp.x * lp.x + lp.z * lp.z).sqrt();
        let along = rot * Vector::Y;
        if lp.y.abs() < h - 0.002 {
            let round = (along.cross(n)).normalize_or(n.any_orthonormal_vector());
            Curve { faces: None, ring: 0.0, rho: [r, f32::INFINITY], cap: [r, h], dir: round }
        } else if radial < r - 0.003 {
            Curve { faces: None, ring: 0.0, rho: [f32::INFINITY; 2], cap: [r, r], dir: n.any_orthonormal_vector() }
        } else {
            // (across the rim, a rounded edge; along it, the cylinder's round)
            let round = (along.cross(n)).normalize_or(n.any_orthonormal_vector());
            let across = round.cross(n).normalize_or(n.any_orthonormal_vector());
            // (its end face, and its side there)
            let radial = rot * Vector::new(lp.x, 0.0, lp.z).normalize_or(Vector::X);
            Curve { faces: Some([along * lp.y.signum(), radial]), ring: 0.0, rho: [0.004, r], cap: [0.004, r], dir: across }
        }
    };
    // a box: a face (flat, as wide as the face), or an edge (a sharp round along it)
    let cuboid = |he: Vector, border: f32| -> Curve {
        let a = [ln.x.abs(), ln.y.abs(), ln.z.abs()];
        let e = [he.x, he.y, he.z];
        let axes = [rot * Vector::X, rot * Vector::Y, rot * Vector::Z];
        let (mut big, mut small) = (0, 0);
        for i in 0..3 { if a[i] > a[big] { big = i } if a[i] < a[small] { small = i } }
        if a[big] > 0.97 {
            let (i, j) = ((big + 1) % 3, (big + 2) % 3);
            Curve { faces: None, ring: 0.0, rho: [f32::INFINITY; 2], cap: [e[i] + border, e[j] + border], dir: axes[i] }
        } else {
            let round = border.max(0.003);
            let along = axes[small];
            let across = along.cross(n).normalize_or(n.any_orthonormal_vector());
            // (the two faces either side of it, outward)
            let (i, j) = ((small + 1) % 3, (small + 2) % 3);
            let lnv = [ln.x, ln.y, ln.z];
            let faces = [axes[i] * -lnv[i].signum(), axes[j] * -lnv[j].signum()];
            Curve { faces: Some(faces), ring: 0.0, rho: [round, f32::INFINITY], cap: [round, e[small] + border], dir: across }
        }
    };
    if let Some(b) = shape.as_ball() {
        return Curve { faces: None, ring: 0.0, rho: [b.radius; 2], cap: [b.radius; 2], dir: n.any_orthonormal_vector() };
    }
    if let Some(c) = shape.as_capsule() {
        let (a, b) = (c.segment.a, c.segment.b);
        let ab = b - a;
        let t = (lp - a).dot(ab) / ab.length_squared().max(1e-9);
        if (0.0..=1.0).contains(&t) {
            let along = rot * ab.normalize_or(Vector::Y);
            let round = along.cross(n).normalize_or(n.any_orthonormal_vector());
            return Curve { faces: None, ring: 0.0, rho: [c.radius, f32::INFINITY], cap: [c.radius, f32::INFINITY], dir: round };
        }
        return Curve { faces: None, ring: 0.0, rho: [c.radius; 2], cap: [c.radius; 2], dir: n.any_orthonormal_vector() };
    }
    if let Some(c) = shape.as_cylinder() { return cylinder(c.half_height, c.radius); }
    if let Some(c) = shape.as_round_cylinder() {
        let b = c.border_radius;
        return cylinder(c.inner_shape.half_height + b, c.inner_shape.radius + b);
    }
    if let Some(c) = shape.as_cuboid() { return cuboid(c.half_extents, 0.0); }
    if let Some(c) = shape.as_round_cuboid() { return cuboid(c.inner_shape.half_extents, c.border_radius); }
    // a hull (a robot's plate, gusset or ramp, the REEF's base): on a face, flat and no wider than
    // the face; off its faces, on an edge between the two it's most nearly between, as a box's edge
    if let Some(h) = shape.as_convex_polyhedron() {
        let (pts, faces, adj) = (h.points(), h.faces(), h.vertices_adj_to_face());
        let out = -ln;
        let mut order: Vec<usize> = (0..faces.len()).collect();
        order.sort_by(|&a, &b| faces[b].normal.dot(out).total_cmp(&faces[a].normal.dot(out)));
        let verts = |i: usize| -> Vec<Vector> { let f = &faces[i]; (0..f.num_vertices_or_edges).map(|k| pts[adj[(f.first_vertex_or_edge + k) as usize] as usize]).collect() };
        let Some(&f0) = order.first() else { return Curve::flat(n) };
        if faces[f0].normal.dot(out) > 0.97 || order.len() < 2 {
            // (the face's extent either way across it, about the patch)
            let fv = verts(f0);
            let fnrm = faces[f0].normal;
            let far = fv.iter().copied().max_by(|a, b| (*a - fv[0]).length_squared().total_cmp(&(*b - fv[0]).length_squared())).unwrap_or(fv[0]);
            let u = ((far - fv[0]) - fnrm * (far - fv[0]).dot(fnrm)).normalize_or(fnrm.any_orthonormal_vector());
            let v = fnrm.cross(u);
            let half = |a: Vector| { let (lo, hi) = fv.iter().fold((f32::MAX, f32::MIN), |(lo, hi), q| (lo.min((*q - lp).dot(a)), hi.max((*q - lp).dot(a)))); (hi - lo) / 2.0 };
            return Curve { faces: None, ring: 0.0, rho: [f32::INFINITY; 2], cap: [half(u), half(v)], dir: rot * u };
        }
        let f1 = order[1];
        let (n0, n1) = (faces[f0].normal, faces[f1].normal);
        let along = n0.cross(n1).normalize_or(n0.any_orthonormal_vector());
        // (the edge's length: the two faces' shared corners along it)
        let (v0, v1) = (verts(f0), verts(f1));
        let shared: Vec<Vector> = v0.iter().copied().filter(|a| v1.iter().any(|b| (*a - *b).length_squared() < 1e-10)).collect();
        let len = if shared.len() >= 2 { shared.iter().fold((f32::MAX, f32::MIN), |(lo, hi), q| (lo.min(q.dot(along)), hi.max(q.dot(along)))) } else { (0.0, f32::INFINITY) };
        let round = 0.003;
        let across = (rot * along).cross(n).normalize_or(n.any_orthonormal_vector());
        return Curve { faces: Some([rot * n0, rot * n1]), ring: 0.0, rho: [round, f32::INFINITY], cap: [round, (len.1 - len.0) / 2.0], dir: across };
    }
    // (anything else, a mesh, as flat)
    Curve::flat(n)
}

/// How far round what presses it the skin wraps, and what that does to its friction.
///
/// The skin lies on the part as far round as the part's inside the ball's sphere (as the force law
/// has it, Curve::patch: on a part narrower than its dent, the part's whole width, out to its sides,
/// 90 degrees round, and no further: past that it leaves for the tent back to the sphere), and on an
/// edge no further round than its two faces. The air and the skin's tension press it on evenly all
/// along that arc, each bit along its own normal: so the patch's force (the force law's, along the
/// patch's normal) is the sum of their normals' components, sin(hi) - sin(lo) of the arc's
/// (hi - lo) of contact. Friction, each bit's own (mu times what presses it there), acts in each
/// bit's own tangent plane: round the part, the bits' friction (all slipping the same way round, as
/// on a turning roller) sums to mu times the patch's force along the round's middle, their radial
/// parts cancelling either side, the same as one flat patch's; but along the part (all their tangent
/// planes share that way) to mu times all of what presses the skin on, (hi - lo) / (sin hi - sin lo)
/// times the patch's: the wrapped skin grips a part harder along it than a flat would.
/// The part's axis, and that factor; None on a flat, a ball, or a part the skin's only on the front of.
fn wrap(t: &Touch, c: Vector) -> Option<(Vector, f32)> {
    let cv = &t.curve;
    let rho = cv.rho[0];
    if t.other_ball.is_some() || cv.ring > 0.0 || !rho.is_finite() || (cv.rho[1].is_finite() && cv.faces.is_none()) { return None }
    // (the part's axis (an edge's rounding's) through the patch, and how far round from the patch's
    // middle it's inside the sphere)
    let axis = t.p + t.n * rho;
    let dd = (axis - c).length();
    let cs = ((dd * dd + rho * rho - ALGAE_R * ALGAE_R) / (2.0 * dd * rho).max(1e-9)).clamp(-1.0, 1.0);
    let theta = cs.acos().min(std::f32::consts::FRAC_PI_2);
    let (mut lo, mut hi) = (-theta, theta);
    // (round the part from the patch's middle: its outward normal turned toward `dir` by phi)
    let ang = |v: Vector| v.dot(cv.dir).atan2(v.dot(-t.n));
    if let Some(f) = cv.faces { let (a, b) = (ang(f[0]), ang(f[1])); lo = lo.max(a.min(b)); hi = hi.min(a.max(b)); }
    if hi - lo < 1e-3 { return None }
    let factor = (hi - lo) / (hi.sin() - lo.sin()).max(1e-3);
    Some((t.n.cross(cv.dir).normalize_or(cv.dir.any_orthonormal_vector()), factor.min(std::f32::consts::FRAC_PI_2)))
}

/// If `col` is a CORAL's outside and the ball (centered at c) is down on one of its ends (n, from
/// the ball to it, along the CORAL), the pieces of that end's rim it's on: each piece's point, normal
/// (ball to it), depth, share of the opening, and length
fn coral_end(col: &Collider, c: Vector, n: Vector) -> Option<Vec<(Vector, Vector, f32, f32, f32)>> {
    if !col.collision_groups().memberships.contains(crate::field::group::CORAL) { return None }
    let rc = col.shape().as_round_cylinder()?;
    let pose = col.position();
    let axis = pose.rotation * Vector::Y;
    if n.dot(axis).abs() < 0.8 { return None }
    let h = rc.inner_shape.half_height + rc.border_radius;
    // (the end the ball's over, and the rim's middle: the wall's, between the outside and the bore)
    let side = if (c - pose.translation).dot(axis) > 0.0 { 1.0 } else { -1.0 };
    let end = pose.translation + axis * (side * h);
    let r = (crate::pieces::CORAL_OR + crate::pieces::CORAL_IR) / 2.0;
    let u = axis.any_orthonormal_vector();
    let v = axis.cross(u);
    let mut out = Vec::new();
    for k in 0..RIM {
        let a = k as f32 / RIM as f32 * std::f32::consts::TAU;
        let q = end + (u * a.cos() + v * a.sin()) * r;
        let to = q - c;
        let dist = to.length();
        let d = ALGAE_R + RIM_ROUND - dist;
        if d > 0.0 { out.push((q, to / dist, d, std::f32::consts::PI * r * r / RIM as f32, std::f32::consts::PI * r / RIM as f32)); }
    }
    Some(out)
}

/// Where the ball meets something this step
#[derive(Debug, Clone, Copy)]
struct Touch {
    /// the ball (index into `balls`), and what it meets: a collider on a body, or another ALGAE
    ball: usize,
    other: ColliderHandle,
    other_body: RigidBodyHandle,
    other_ball: Option<usize>,
    /// the surface point, the normal (ball to it), the depth (each ball's, against another ALGAE)
    p: Vector,
    n: Vector,
    d: f32,
    curve: Curve,
    /// a part of the gripper that has hold of the ball (`Soft::skip`): it's found, for the dent it
    /// shows there, but presses nothing
    held: bool,
}

/// The ALGAE's soft contacts: each ball's joints (one per thing it's pressed on), its patches and
/// its air
#[derive(Default)]
pub struct Soft {
    joints: BTreeMap<(u64, u64), Vec<ImpulseJointHandle>>,
    /// each roller piece of each patch last step: the ball, the roller, where, its friction's cap
    grips: Vec<(RigidBodyHandle, ColliderHandle, Vector, f32)>,
    /// the depth each was last written at
    written: BTreeMap<(u64, u64), f32>,
    patches: BTreeMap<u64, Vec<Patch>>,
    pressures: BTreeMap<u64, f32>,
    /// (ball, other body) pairs that press nothing: a ball a gripper has hold of, and that gripper's
    /// parts (robot.rs `Hold`: the hold is what they do to it), set each step by the world. Its
    /// patches on them are still found, as dents to draw
    pub skip: Vec<(RigidBodyHandle, RigidBodyHandle)>,
}

fn key_b(h: RigidBodyHandle) -> u64 { let (i, g) = h.into_raw_parts(); ((g as u64) << 32) | i as u64 }
fn key_c(h: ColliderHandle) -> u64 { let (i, g) = h.into_raw_parts(); ((g as u64) << 32) | i as u64 }

/// the ball's shell collider
pub fn shell(physics: &PhysicsWorld, ball: RigidBodyHandle) -> Option<ColliderHandle> {
    physics.bodies.get(ball)?.colliders().iter().copied().find(|&c| physics.colliders[c].user_data == SHELL)
}

impl Soft {
    /// ball's patches, as of the last step (empty if it's touching nothing)
    pub fn patches(&self, ball: RigidBodyHandle) -> &[Patch] { self.patches.get(&key_b(ball)).map(|v| v.as_slice()).unwrap_or(&[]) }
    /// ball's air's gauge pressure (Pa), as of the last step
    pub fn pressure(&self, ball: RigidBodyHandle) -> f32 { self.pressures.get(&key_b(ball)).copied().unwrap_or(P0) }

    /// What the ball's patches on a roller grip it with, as of the last step (for its motor,
    /// rollers.rs): each piece of each patch's friction's cap, and how fast the ball's surface there
    /// moves along the roller's (relative to the roller)
    pub fn grips(&self, physics: &PhysicsWorld, rollers: &Rollers, roller: ColliderHandle) -> Vec<crate::rollers::Grip> {
        let (Some(r), Some(col)) = (rollers.get(roller), physics.colliders.get(roller)) else { return Vec::new() };
        let Some(rb) = col.parent() else { return Vec::new() };
        self.grips.iter().filter(|g| g.1 == roller).filter_map(|&(b, _, q, cap)| {
            let ball = physics.bodies.get(b)?;
            let u = r.dir(col, q);
            if u.length_squared() < 0.5 { return None }
            let v = (ball.velocity_at_point(q) - physics.bodies[rb].velocity_at_point(q)).dot(u);
            Some(crate::rollers::Grip { collider: roller, cap, v, stiff: STICK, push: 0.0 })
        }).collect()
    }

    /// Before the world's step: each ball's contacts found where everything is now, and the joints
    /// that are those contacts for this step set (made, changed, or taken away)
    pub fn pre_step(&mut self, physics: &mut PhysicsWorld, rollers: &Rollers, balls: &[RigidBodyHandle]) {
        let dt = physics.integration_parameters.dt;
        // the balls with their shells, awake (a sleeping one keeps its joints, as it was)
        let mut live: Vec<(RigidBodyHandle, ColliderHandle)> = Vec::new();
        for &b in balls {
            let Some(s) = shell(physics, b) else { continue };
            if physics.bodies[b].is_sleeping() || !physics.bodies[b].is_enabled() { continue }
            live.push((b, s));
        }
        let index = |h: RigidBodyHandle, live: &[(RigidBodyHandle, ColliderHandle)]| live.iter().position(|x| x.0 == h);
        // what each overlaps
        let mut touches: Vec<Touch> = Vec::new();
        let ball_shape = Ball::new(ALGAE_R);
        for (bi, &(b, s)) in live.iter().enumerate() {
            let center = physics.bodies[b].translation();
            let pose = Pose::from_translation(center);
            let groups = physics.colliders[s].collision_groups();
            let filter = QueryFilter::default().exclude_rigid_body(b).exclude_sensors().groups(groups);
            // (a little bigger, for what's moved since the broad phase last looked)
            let probe = Ball::new(ALGAE_R + 0.03);
            let mut found: Vec<ColliderHandle> = physics.intersect_shape(pose, &probe, filter).map(|(h, _)| h).collect();
            found.sort_by_key(|&h| key_c(h));
            for c in found {
                let col = &physics.colliders[c];
                if col.user_data == CORE { continue }
                // (a hull split for its rigid contacts: the ball meets its whole, field::rigid_hulls)
                if crate::materials::hull_flags(col.user_data) & crate::materials::HULL_PIECE != 0 { continue }
                let Some(ob) = col.parent() else { continue };
                let held = self.skip.iter().any(|&(ball, other)| ball == b && other == ob);
                let Ok(Some(k)) = rapier3d::parry::query::contact(&pose, &ball_shape, col.position(), col.shape(), 0.0) else { continue };
                if k.dist >= 0.0 { continue }
                let n = k.normal1;
                let other_ball = if col.user_data == SHELL { index(ob, &live) } else { None };
                if held {
                    touches.push(Touch { ball: bi, other: c, other_body: ob, other_ball: None, p: k.point2, n, d: -k.dist, curve: curve(col, k.point2, n), held });
                    continue;
                }
                if col.user_data == SHELL {
                    // (two ALGAE: the pair once, by the first; each flattened half the overlap
                    // against the plane between them)
                    match other_ball { Some(oi) if oi < bi => continue, Some(_) => {}, None => continue }
                    let mid = center + n * (ALGAE_R + k.dist / 2.0);
                    touches.push(Touch { ball: bi, other: c, other_body: ob, other_ball, p: mid, n, d: -k.dist / 2.0, curve: Curve::flat(n), held: false });
                    continue;
                }
                // (on a CORAL's end: it's open, the ball sits on its rim, cupped)
                // (one patch for the whole rim: the pieces it's down on, their normals averaged by
                // what each carries, so off the middle it's pushed back to it)
                if let Some(rim) = coral_end(col, center, n) {
                    if rim.is_empty() { continue }
                    let (mut w, mut nn, mut q, mut d, mut share, mut along) = (0.0f32, Vector::ZERO, Vector::ZERO, 0.0f32, 0.0f32, 0.0f32);
                    for &(qi, ni, di, si, li) in &rim {
                        let wi = si * (di / RIM_ROUND).min(1.0) + 1e-6;
                        w += wi; nn += ni * wi; q += qi * wi; d += di * wi; share += si; along += li;
                    }
                    let nn = nn.normalize_or(n);
                    touches.push(Touch { ball: bi, other: c, other_body: ob, other_ball: None, p: q / w, n: nn, d: d / w, curve: Curve { rho: [RIM_ROUND, f32::INFINITY], cap: [RIM_ROUND, along], dir: nn.any_orthonormal_vector(), ring: share, faces: None }, held: false });
                    continue;
                }
                touches.push(Touch { ball: bi, other: c, other_body: ob, other_ball: None, p: k.point2, n, d: -k.dist, curve: curve(col, k.point2, n), held: false });
            }
        }
        // each ball's air: the volume all its patches push in
        let mut lost = vec![0.0f32; live.len()];
        for t in touches.iter().filter(|t| !t.held) {
            let (_, a) = t.curve.patch(t.d);
            lost[t.ball] += ETA * a * t.d / 2.0;
            if let Some(o) = t.other_ball { lost[o] += ETA * a * t.d / 2.0; }
        }
        let pres: Vec<f32> = lost.iter().map(|&l| pressure(l)).collect();
        // each patch's force and slope, and the joint that's it
        let mut patches: BTreeMap<u64, Vec<Patch>> = BTreeMap::new();
        let mut used: Vec<(u64, u64)> = Vec::new();
        let mut grips: Vec<(RigidBodyHandle, ColliderHandle, Vector, f32)> = Vec::new();
        for t in &touches {
            let (b, _) = live[t.ball];
            if t.held {
                let (half, _) = t.curve.patch(t.d);
                patches.entry(key_b(b)).or_default().push(Patch { point: t.p, normal: t.n, depth: t.d, half, along: t.curve.dir, force: 0.0, other: t.other });
                continue;
            }
            // the relative motion there
            let bb = &physics.bodies[b];
            let ob = &physics.bodies[t.other_body];
            let v_rel = bb.velocity_at_point(t.p) - ob.velocity_at_point(t.p);
            let approach = v_rel.dot(t.n);
            // (the force with this patch pushed in d, the rest as they are)
            let force = |d: f32| -> f32 {
                let (_, a) = t.curve.patch(d);
                let (_, a0) = t.curve.patch(t.d);
                let dv = ETA * (a * d - a0 * t.d) / 2.0;
                let p = match t.other_ball {
                    Some(o) => (pressure(lost[t.ball] + dv) + pressure(lost[o] + dv)) / 2.0,
                    None => pressure(lost[t.ball] + dv),
                };
                // (two balls' walls in series)
                let kw = if t.other_ball.is_some() { K_WALL / 2.0 } else { K_WALL };
                (p * a + kw * d).max(0.0)
            };
            let f = force(t.d);
            // (against another ALGAE the joint sees the overlap, twice each one's flattening)
            let scale = if t.other_ball.is_some() { 0.5 } else { 1.0 };
            // its slope over the step it's about to take, at the speed it's coming in or going
            // out (the force law is steep, and a slope from where it is alone lags it each step)
            // (with gravity, and the patch's own force, over the step)
            let m1 = bb.mass();
            let m = if ob.is_dynamic() { let m2 = ob.mass(); m1 * m2 / (m1 + m2) } else { m1 };
            let accel = physics.gravity.dot(t.n) * if ob.is_dynamic() { 0.0 } else { 1.0 } - f / m;
            let d1 = (t.d + (approach * dt + 0.5 * accel * dt * dt) * scale).max(0.0);
            let k = if (d1 - t.d).abs() > 1e-4 { (force(d1) - f) / (d1 - t.d) } else { (force(t.d + 1e-4) - f) / 1e-4 };
            let k = (k * scale).max(K_WALL * scale);
            let (half, _) = t.curve.patch(t.d);
            patches.entry(key_b(b)).or_default().push(Patch { point: t.p, normal: t.n, depth: t.d, half, along: t.curve.dir, force: f, other: t.other });
            if let Some(o) = t.other_ball {
                let (ob, _) = live[o];
                patches.entry(key_b(ob)).or_default().push(Patch { point: t.p, normal: -t.n, depth: t.d, half, along: t.curve.dir, force: f, other: live[t.ball].1 });
            }
            // (the rubber's hysteresis: a damper, never pulling the ball back as it comes off)
            let mut c = 2.0 * ZETA * (k * m).sqrt();
            if approach < -1e-3 { c = c.min(f / -approach); }
            // (friction: the rubber's on what it's pressed on, by the two materials (materials.rs);
            // on something that says none, the two coefficients combined as Rapier would)
            let oc = &physics.colliders[t.other];
            let mu = crate::materials::pair(Some(crate::materials::Material::Rubber), crate::materials::material(oc))
                .unwrap_or_else(|| CoefficientCombineRule::combine(MU, oc.friction(), CoefficientCombineRule::Average, oc.friction_combine_rule()));
            // the patch's three joints, each a spring or a motor along the line from an anchor 1 m
            // back in the other body to the patch on the ball (so it acts along that line however
            // either turns this step): the normal's a spring at the force law, the surface's two ways
            // are velocity motors capped at mu F (more along a part the skin wraps: wrap())
            let key = (key_b(b), key_c(t.other));
            let at2 = bb.position().inverse() * t.p;
            let v_surf = rollers.get(t.other).map(|r| r.surface(oc, t.p)).unwrap_or(Vector::ZERO);
            let v_surf = v_surf - t.n * v_surf.dot(t.n);
            let slip = v_rel - t.n * approach - v_surf;
            // (the skin wrapped round a part grips it harder along the part than round it: wrap())
            let along = wrap(t, bb.translation());
            // (the two ways: on a roller, along its tread and across it (along its axle); on a part
            // the skin wraps, round it and along it; else the way it slips (or a roller drives it).
            // The two motors' caps are each way's own limit, so taken along the tread they're the
            // wrap's ellipse's two axes: round a roller it grips mu F, as wrap() has it, however the
            // ball slips. Taken along the slip instead, a box turned off those axes let a roller
            // pull a ball held still against it (its tread slipping) harder along its tread than
            // that, by how it happened to slip, and grip it less across, so it crept along the axle)
            let tread = rollers.get(t.other).map(|r| r.dir(oc, t.p)).map(|u| u - t.n * u.dot(t.n)).filter(|u| u.length() > 0.5);
            let t1 = if let Some(u) = tread { u.normalize() }
                else if let Some((axis, _)) = along { t.n.cross(axis) }
                else if slip.length() > 1e-3 { slip.normalize() } else if v_surf.length() > 1e-3 { v_surf.normalize() } else { t.n.any_orthonormal_vector() };
            let t1 = (t1 - t.n * t1.dot(t.n)).normalize_or(t.n.any_orthonormal_vector());
            let t2 = t.n.cross(t1).normalize();
            let cap = |u: Vector| mu * f * along.map(|(axis, a)| 1.0 / ((1.0 - u.dot(axis).powi(2)).max(0.0) + (u.dot(axis) / a).powi(2)).sqrt()).unwrap_or(1.0);
            let rows = [
                (t.p + t.n * REACH, Motor::Spring(REACH + f / k, k, c)),
                (t.p - t1 * REACH, Motor::Slide(v_surf.dot(t1), cap(t1))),
                (t.p - t2 * REACH, Motor::Slide(v_surf.dot(t2), cap(t2))),
            ];
            let mut mine = Vec::new();
            if let Some(r) = rollers.get(t.other) { let u = r.dir(oc, t.p); if u.length_squared() > 0.5 { mine.push((b, t.other, t.p, cap((u - t.n * u.dot(t.n)).normalize_or(t1)))); } }
            let joints: Vec<GenericJoint> = rows.iter().map(|&(a, m)| {
                let j = GenericJointBuilder::new(JointAxesMask::empty()).coupled_axes(JointAxesMask::LIN_AXES).contacts_enabled(true)
                    .local_anchor1(ob.position().inverse() * a).local_anchor2(at2).motor_model(JointAxis::LinX, MotorModel::ForceBased);
                match m {
                    Motor::Spring(rest, k, c) => j.motor_position(JointAxis::LinX, rest, k, c),
                    Motor::Slide(v, max) => j.motor_velocity(JointAxis::LinX, v, STICK).motor_max_force(JointAxis::LinX, max),
                }.build()
            }).collect();
            // (a patch only begins or ends between steps: met mid-step, the ball has come in
            // unresisted to where it's found, and leaving mid-step it would be held back by the
            // joint's spring past where it's let go. So, as the energy the patch would hold there
            // says: the step it's met, the speed it came in with less that; the step it leaves, the
            // rest of that given back (less what the damper would take on the way), and no joint)
            let stored = || -> f32 {
                let n = 8;
                let h = t.d / n as f32;
                let mut e = force(0.0) + force(t.d);
                for i in 1..n { e += force(i as f32 * h) * if i % 2 == 1 { 4.0 } else { 2.0 }; }
                e * h / 3.0 / scale
            };
            let settled = bb.linvel().length() < 0.02 && bb.angvel().length() < 0.05 && ob.linvel().length() < 0.02 && ob.angvel().length() < 0.05;
            let leaving = approach < 0.0 && d1 <= 0.0;
            let fresh = !self.joints.contains_key(&key);
            if (fresh && approach > 0.0) || leaving {
                let v2 = if leaving { approach * approach + 2.0 * (stored() - c * -approach * t.d / scale).max(0.0) / m } else { (approach * approach - 2.0 * stored() / m).max(0.0) };
                let j = m * (v2.sqrt() - approach.abs());
                let push = if leaving { -t.n * j } else { -t.n * -j };
                let (tb, ob_h) = (b, t.other_body);
                let other_dynamic = physics.bodies[ob_h].is_dynamic();
                physics.bodies[tb].apply_impulse(push, true);
                if other_dynamic { physics.bodies[ob_h].apply_impulse_at_point(-push, t.p, true); }
                if leaving { continue }
            }
            // (a patch carrying next to nothing gets no joints: drawn, but not worth solving)
            if f < 0.2 && !leaving { continue }
            used.push(key);
            grips.extend(mine);
            // (a ball settled where it is keeps its joints as they were, untouched, so it can fall
            // asleep: rewriting a joint wakes its bodies)
            if settled && self.written.get(&key).is_some_and(|&d0| (d0 - t.d).abs() < 2e-4) && self.joints.contains_key(&key) { continue }
            self.written.insert(key, t.d);
            // (as many joints as the wrap has pieces this step: the ones it had rewritten, the rest
            // made or taken away)
            let hs = self.joints.entry(key).or_default();
            while hs.len() > joints.len() { if let Some(h) = hs.pop() { physics.impulse_joints.remove(h, true); } }
            for (i, j) in joints.into_iter().enumerate() {
                if i < hs.len() { if let Some(x) = physics.impulse_joints.get_mut(hs[i], true) { x.data = j; } }
                else { hs.push(physics.impulse_joints.insert(t.other_body, b, j, true)); }
            }
        }
        // the contacts that have ended (for the balls looked at: a sleeping one's stay)
        let looked: Vec<u64> = live.iter().map(|x| key_b(x.0)).collect();
        let gone: Vec<(u64, u64)> = self.joints.keys().copied().filter(|k| (looked.contains(&k.0) || !balls.iter().any(|&b| key_b(b) == k.0)) && !used.contains(k)).collect();
        for k in gone {
            if let Some(hs) = self.joints.remove(&k) { for h in hs { physics.impulse_joints.remove(h, true); } }
            self.written.remove(&k);
        }
        // (a sleeping ball's grips kept as they were)
        self.grips.retain(|g| !looked.contains(&key_b(g.0)) && balls.contains(&g.0));
        self.grips.extend(grips);
        for (k, v) in live.iter().map(|x| key_b(x.0)).zip(pres.iter()) { self.pressures.insert(k, *v); }
        for k in looked { self.patches.insert(k, patches.remove(&k).unwrap_or_default()); }
        // (and nothing kept of a ball that's gone)
        let keep: Vec<u64> = balls.iter().map(|&b| key_b(b)).collect();
        self.patches.retain(|k, _| keep.contains(k));
        self.pressures.retain(|k, _| keep.contains(k));
    }
}

/// The hook's part: the shell's solver contacts kept (whatever asks what an ALGAE touches still
/// sees them) but made to do nothing, as if far apart and frictionless; the soft contact is the joint
pub fn neutralize(ctx: &mut ContactModificationContext) -> bool {
    let shell = |h: ColliderHandle| ctx.colliders.get(h).is_some_and(|c| c.user_data == SHELL);
    if !shell(ctx.collider1) && !shell(ctx.collider2) { return false }
    if let Some(m) = ctx.rigid_mut() {
        *m.friction = 0.0;
        *m.restitution = 0.0;
        m.solver_contacts.truncate(1);
        for sc in m.solver_contacts.iter_mut() { sc.dist = 10.0; sc.tangent_velocity = Vector::ZERO; }
    }
    true
}
