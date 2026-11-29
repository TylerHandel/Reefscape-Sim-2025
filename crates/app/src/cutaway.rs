//! The ALLIANCE WALL fades out when it's about to hide your robot (after REBUILT's cutaway.rs, the
//! browser game's wallCutaway.js). As the line from the camera to your robot comes down toward the
//! top of an end's solid part (the DRIVER STATIONS' diamond plate bases under their glass, the
//! CORAL STATIONS across the corners), that whole end (the wall, its glass, its CORAL STATIONS and
//! their chutes) fades away over a short ramp: starting when the line passes FADE_START over the
//! solid part's top, gone by FADE_END, so it's out by the time it would hide anything.
//!
//! The same for the BARGE (its trusses over the middle of the field, when the line runs through
//! them: Overhead, or a Chase under it) and each REEF's solid column and base (from behind it):
//! those only fade to a ghost, so you still see where they are.
//!
//! How it fades: the field's worn materials (look/materials.rs FieldMats: the dressing's ALLIANCE
//! WALLS, CORAL STATIONS, guardrails, from Medium graphics up) drop their fragments in a fine
//! ordered pattern past a plane across the field, END_BAND in from the wall, through their shader's
//! `cut` and `eye` (assets/shaders/worn.wesl; the main view only, so shadows stay), as REBUILT's do.
//! What's drawn in plain materials (view.rs's ALLIANCE WALL panels; everything on Low) gets its own
//! copy of its material, blended while it fades and hidden when it's gone; the REEFS' and BARGE's
//! parts a copy of theirs per REEF / BARGE. (REEF_SHOT_CUT=1: the end nearest the camera cut away
//! regardless.)

use bevy::prelude::*;
use sim::field::{barge, reef, Alliance, HL, HW, WALL_H};

use std::collections::HashMap;

use crate::cam::{Rig, DS_BASE_H, DS_W};
use crate::look::gfx::Gfx;
use crate::look::materials::{FieldMats, WornMaterial};
use crate::view::ColliderView;
use crate::Sim;

/// m the line to the robot passes over the solid part's top: starts to fade
const FADE_START: f32 = 0.35;
/// and gone
const FADE_END: f32 = 0.1;
/// how fast it follows (1/s)
const RATE: f32 = 6.0;
/// what fades with an end: from this far in front of its wall's face back (the CORAL STATIONS reach
/// 1.75 m in)
const END_BAND: f32 = 1.95;

pub struct CutawayPlugin;

impl Plugin for CutawayPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Cutaway>()
            .add_systems(PostUpdate, (adopt, update).chain().after(crate::cam::place).before(TransformSystems::Propagate));
    }
}

/// What fades together
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Group { BlueEnd, RedEnd, Barge, BlueReef, RedReef }
const GROUPS: [Group; 5] = [Group::BlueEnd, Group::RedEnd, Group::Barge, Group::BlueReef, Group::RedReef];
impl Group {
    fn i(self) -> usize { GROUPS.iter().position(|g| *g == self).unwrap_or(0) }
    /// how far it fades: the ends all the way, the BARGE and REEFS to a ghost
    fn floor(self) -> f32 { match self { Group::BlueEnd | Group::RedEnd => 0.0, Group::Barge => 0.15, _ => 0.3 } }
}

/// A faded part: its own material, and how it was
#[derive(Component)]
pub struct Fader { pub group: Group, mat: FadeMat, alpha: f32, mode: AlphaMode }
/// its copy of its material
enum FadeMat { Plain(Handle<StandardMaterial>), Worn(Handle<WornMaterial>) }

/// a stretch of an end's solid part, seen from above (world x, z; a to b) and its top
struct Span { a: Vec2, b: Vec2, h: f32 }

#[derive(Resource, Default)]
pub struct Cutaway {
    /// each end's spans: blue's (at -x), red's
    spans: [Vec<Span>; 2],
    /// each group's fade (0 there, 1 gone) and what its materials were last told
    pub fade: [f32; 5],
    sent: [f32; 5],
    frame: u32,
    /// the worn materials' copies for a REEF or the BARGE (group, the original)
    worn: HashMap<(usize, AssetId<WornMaterial>), Handle<WornMaterial>>,
    /// what the field's worn materials were last told: fade, which end
    sent_cut: (f32, f32),
}

impl Cutaway {
    /// the ends' solid parts: the DRIVER STATIONS' bases across the wall's straight part, the CORAL
    /// STATIONS (solid to the wall's top but for their slot) across the corners
    fn build(&mut self, field: &sim::field::Field) {
        for (k, s) in [-1.0f32, 1.0].into_iter().enumerate() {
            let x = s * HL;
            let e = 1.5 * DS_W;
            let mut v = vec![Span { a: Vec2::new(x, -e), b: Vec2::new(x, e), h: DS_BASE_H }];
            for st in &field.stations {
                if st.mid.x.signum() != s { continue }
                let m = Vec2::new(st.mid.x, st.mid.z);
                let al = Vec2::new(st.along.x, st.along.z) * 1.2;
                v.push(Span { a: m - al, b: m + al, h: WALL_H });
            }
            self.spans[k] = v;
        }
    }

    /// js `_block`: how far below the top of an end's solid part the line from the camera to the
    /// robot crosses it (m; negative: over it)
    fn block(&self, end: usize, c: Vec3, r: Vec3) -> f32 {
        let cross = |p: Vec2, q: Vec2| p.x * q.y - p.y * q.x;
        let mut best = f32::NEG_INFINITY;
        let c2 = Vec2::new(c.x, c.z);
        // (the robot's middle and, about, its corners: out before any of it's hidden)
        let around = [Vec2::ZERO, Vec2::new(-0.4, -0.4), Vec2::new(-0.4, 0.4), Vec2::new(0.4, -0.4), Vec2::new(0.4, 0.4)];
        for o in around {
            let d = Vec2::new(r.x, r.z) + o - c2;
            for y in [0.12f32, 0.3, 0.5] {
                for sp in &self.spans[end] {
                    let e = sp.b - sp.a;
                    let den = cross(d, e);
                    if den.abs() < 1e-9 { continue }
                    let t = cross(sp.a - c2, e) / den;
                    let u = cross(sp.a - c2, d) / den;
                    // (just past either end of it counts as passing over it by as much: so coming
                    // in from the side ramps as coming down from above does)
                    let len = e.length();
                    let past = if u < 0.0 { -u * len } else if u > 1.0 { (u - 1.0) * len } else { 0.0 };
                    if t <= 0.0 || t >= 1.0 || past > FADE_START { continue }
                    let yy = c.y + (y - c.y) * t;
                    best = best.max(sp.h - yy - past);
                }
            }
        }
        best
    }
}

/// whether the segment c..r runs through the box lo..hi
fn hits_box(c: Vec3, r: Vec3, lo: Vec3, hi: Vec3) -> bool {
    let d = r - c;
    let (mut t0, mut t1) = (0.0f32, 1.0f32);
    for k in 0..3 {
        if d[k].abs() < 1e-9 {
            if c[k] < lo[k] || c[k] > hi[k] { return false }
            continue;
        }
        let (a, b) = ((lo[k] - c[k]) / d[k], (hi[k] - c[k]) / d[k]);
        t0 = t0.max(a.min(b));
        t1 = t1.min(a.max(b));
        if t0 > t1 { return false }
    }
    true
}

/// whether the segment c..r runs through the upright cylinder at `o` (on the carpet), radius `rad`
/// and `h` tall, short of r itself
fn hits_cylinder(c: Vec3, r: Vec3, o: Vec3, rad: f32, h: f32) -> bool {
    let d = Vec2::new(r.x - c.x, r.z - c.z);
    let n = d.length_squared();
    if n < 1e-9 { return false }
    let t = (Vec2::new(o.x - c.x, o.z - c.z).dot(d) / n).clamp(0.0, 1.0);
    if t > 0.97 { return false }
    let p = Vec2::new(c.x, c.z) + d * t;
    p.distance(Vec2::new(o.x, o.z)) <= rad && c.y + (r.y - c.y) * t <= h
}

/// how much of the ramp from FADE_START to FADE_END out the line's in, for a test with that margin
fn ramp(hit: impl Fn(f32) -> bool) -> f32 {
    let n = 6;
    (0..n).filter(|&k| hit(FADE_START - (FADE_START - FADE_END) * k as f32 / (n - 1) as f32)).count() as f32 / n as f32
}

/// Newly drawn field parts: which group each fades with. The colliders' shapes (view.rs
/// ColliderView) by their collider, anything else drawn on its own at the root (view.rs's ALLIANCE
/// WALL panels) by where its mesh is. Those in plain materials get their own copy; worn ones (the
/// dressing's, Medium up) only for a REEF or the BARGE: an end's go with FieldMats' cut.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn adopt(
    mut commands: Commands,
    plain_cols: Query<(Entity, &ColliderView, &MeshMaterial3d<StandardMaterial>), (Added<ColliderView>, Without<Fader>)>,
    worn_cols: Query<(Entity, &ColliderView, &MeshMaterial3d<WornMaterial>), (Added<MeshMaterial3d<WornMaterial>>, Without<Fader>)>,
    plain: Query<(Entity, &Mesh3d, &Transform, &MeshMaterial3d<StandardMaterial>), (Added<Mesh3d>, Without<ColliderView>, Without<crate::view::PieceView>, Without<crate::view::PartView>, Without<ChildOf>, Without<Fader>)>,
    sim: Res<Sim>,
    gfx: Res<Gfx>,
    mut cut: ResMut<Cutaway>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut worn: ResMut<Assets<WornMaterial>>,
    meshes: Res<Assets<Mesh>>,
) {
    if plain_cols.is_empty() && worn_cols.is_empty() && plain.is_empty() { return }
    let w = &sim.0;
    cut.build(&w.field);
    cut.sent = [-1.0; 5];
    let end = |mid: Vec3, lo: Vec3, hi: Vec3| (mid.x.abs() > HL - 2.0 && hi.x - lo.x < 3.0 && lo.y < 3.0).then_some(if mid.x < 0.0 { Group::BlueEnd } else { Group::RedEnd });
    // which group a field collider fades with
    let group_of = |v: &ColliderView| -> Option<Group> {
        let c = w.physics.colliders.get(v.0)?;
        let parent = c.parent()?;
        let cage = w.field.cage_bodies.contains(&parent);
        if parent != w.field.fixed && !cage { return None }
        let bb = c.compute_aabb();
        let (lo, hi) = (Vec3::from(bb.mins), Vec3::from(bb.maxs));
        let mid = (lo + hi) / 2.0;
        if cage || ((mid.x - (barge::FX - HL)).abs() < 0.8 && hi.y > 1.0) { return Some(Group::Barge) }
        if let Some(g) = end(mid, lo, hi) { return Some(g) }
        let (a, _, _, _) = w.field.reefs.iter().find(|(_, o, _, _)| Vec2::new(mid.x - o.x, mid.z - o.z).length() < reef::TIP_R + 0.2)?;
        Some(if *a == Alliance::Blue { Group::BlueReef } else { Group::RedReef })
    };
    let mut plain_fader = |e: Entity, group: Group, src: &Handle<StandardMaterial>| {
        let m = mats.get(src).cloned().unwrap_or_default();
        let (alpha, mode) = (m.base_color.alpha(), m.alpha_mode);
        let h = mats.add(m);
        commands.entity(e).insert((Fader { group, mat: FadeMat::Plain(h.clone()), alpha, mode }, MeshMaterial3d(h)));
    };
    // (the dressing swaps the colliders' plain materials for worn ones from Medium up: those are
    // taken as they come, below)
    if !gfx.arena() {
        for (e, v, m) in &plain_cols {
            if let Some(g) = group_of(v) { plain_fader(e, g, &m.0); }
        }
    }
    for (e, mesh, t, m) in &plain {
        let Some(bb) = meshes.get(&mesh.0).and_then(bevy::camera::primitives::MeshAabb::get_aabb) else { continue };
        let (c, h) = (t.transform_point(Vec3::from(bb.center)), Vec3::from(bb.half_extents) * t.scale.abs());
        // (turned: the box round it, roughly)
        let h = if t.rotation.is_near_identity() { h } else { Vec3::splat(h.max_element()) };
        if let Some(g) = end(c, c - h, c + h) { plain_fader(e, g, &m.0); }
    }
    for (e, v, m) in &worn_cols {
        let Some(g) = group_of(v) else { continue };
        if matches!(g, Group::BlueEnd | Group::RedEnd) { continue }
        let key = (g.i(), m.0.id());
        let h = match cut.worn.get(&key) {
            Some(h) => h.clone(),
            None => {
                let Some(src) = worn.get(&m.0).cloned() else { continue };
                let h = worn.add(src);
                cut.worn.insert(key, h.clone());
                h
            }
        };
        // (a copy shared by the group's parts, maybe faded now: how it was is the original's)
        let Some(orig) = worn.get(&m.0) else { continue };
        let (alpha, mode) = (orig.base.base_color.alpha(), orig.base.alpha_mode);
        commands.entity(e).insert((Fader { group: g, mat: FadeMat::Worn(h.clone()), alpha, mode }, MeshMaterial3d(h)));
    }
}

fn update(
    mut cut: ResMut<Cutaway>,
    rig: Res<Rig>,
    sim: Res<Sim>,
    time: Res<Time>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut worn: ResMut<Assets<WornMaterial>>,
    field: Res<FieldMats>,
    mut faders: Query<(&Fader, &mut Visibility)>,
) {
    let w = &sim.0;
    let (c, r) = (rig.pos, rig.target);
    let mut want = [0.0f32; 5];
    // the ends
    for end in 0..2 {
        let b = cut.block(end, c, r);
        // (b = -FADE_START: just starting; b = -FADE_END: gone)
        want[end] = ((b + FADE_START) / (FADE_START - FADE_END)).clamp(0.0, 1.0);
    }
    // (screenshots: REEF_SHOT_CUT=1 cuts the end nearest the camera away regardless)
    if std::env::var("REEF_SHOT_CUT").is_ok_and(|v| v == "1") { want[if c.x < 0.0 { 0 } else { 1 }] = 1.0; }
    // the BARGE's trusses and NETS over the field
    let bx = barge::FX - HL;
    let r_mid = Vec3::new(r.x, 0.3, r.z);
    want[2] = ramp(|e| hits_box(c, r_mid, Vec3::new(bx - barge::DEPTH / 2.0 - e, barge::TRUSS_LOW - e, -HW - 0.4 - e), Vec3::new(bx + barge::DEPTH / 2.0 + e, barge::TOP + e, HW + 0.4 + e)));
    // each REEF's column, and its base under the troughs
    let k30 = std::f32::consts::FRAC_PI_6.cos();
    for (a, o, _, _) in &w.field.reefs {
        let i = if *a == Alliance::Blue { 3 } else { 4 };
        want[i] = ramp(|e| hits_cylinder(c, r_mid, *o, reef::CORE / k30 + e, reef::CORE_TOP + e) || hits_cylinder(c, r_mid, *o, reef::APOTHEM / k30 + e, reef::TROUGH_EDGE + e));
    }
    // (REEF_CUT_LOG=1: the camera, your robot and what each group wants, every 10 frames)
    if std::env::var("REEF_CUT_LOG").is_ok() {
        cut.frame += 1;
        if cut.frame % 10 == 0 { info!("cutaway frame {} cam {:.2} robot {:.2} want {:.2?}", cut.frame, c, r, want); }
    }
    let dt = time.delta_secs();
    for (g, &wt) in want.iter().enumerate() {
        let f = &mut cut.fade[g];
        *f += (wt - *f) * (RATE * dt).min(1.0);
        if *f < 0.01 && wt == 0.0 { *f = 0.0; }
        if *f > 0.99 && wt == 1.0 { *f = 1.0; }
    }
    // the ends' worn parts: cut away past a plane across the field (one end at a time: the more
    // faded one), told only while it's fading; their eye, which pass is the camera's, each frame
    // while it's out
    let (k, f) = if cut.fade[0] >= cut.fade[1] { (0, cut.fade[0]) } else { (1, cut.fade[1]) };
    let side = if k == 0 { -1.0 } else { 1.0 };
    if f > 0.0 || cut.sent_cut.0 != 0.0 {
        cut.sent_cut = (f, side);
        let v = Vec4::new(f, side, HL - END_BAND, 0.0);
        let eye = rig.pos.extend(1.0);
        for h in &field.mats {
            // (w: a clear part's scratches, kept)
            if let Some(mut m) = worn.get_mut(h) { m.extension.cut = v.with_w(m.extension.cut.w); m.extension.eye = eye; }
        }
    }
    // (the materials told only when a fade's changed)
    let changed: Vec<bool> = (0..5).map(|g| (cut.fade[g] - cut.sent[g]).abs() > 1e-3 || (cut.fade[g] == 0.0) != (cut.sent[g] == 0.0)).collect();
    if !changed.iter().any(|c| *c) { return }
    for (fd, mut vis) in &mut faders {
        let g = fd.group.i();
        if !changed[g] { continue }
        let f = cut.fade[g] * (1.0 - fd.group.floor());
        let a = fd.alpha * (1.0 - f);
        let v = if a < 0.01 { Visibility::Hidden } else { Visibility::Inherited };
        if *vis != v { *vis = v; }
        let mode = if f > 0.0 && matches!(fd.mode, AlphaMode::Opaque | AlphaMode::Mask(_)) { AlphaMode::Blend } else { fd.mode };
        match &fd.mat {
            FadeMat::Plain(h) => if let Some(mut m) = mats.get_mut(h) { m.base_color.set_alpha(a); m.alpha_mode = mode; },
            FadeMat::Worn(h) => if let Some(mut m) = worn.get_mut(h) { m.base.base_color.set_alpha(a); m.base.alpha_mode = mode; },
        }
    }
    for g in 0..5 { if changed[g] { cut.sent[g] = cut.fade[g]; } }
}
