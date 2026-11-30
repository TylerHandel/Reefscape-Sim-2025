//! The robots' rollers and wheels turning as the sim runs them. A CAD mesh's turning parts are nodes
//! of their own in its GLB (tools/cad/cadimport.py), each with its axis, middle and radius (its
//! extras' "spin", in its link's frame). Each is matched to the sim's roller on the same link that
//! lies along the same axis nearest it (or a belt beside it, or the roller group the import named
//! for it), and turns at that roller's surface speed over its own radius, going with the roller's
//! tread as it gives; a swerve wheel ("drive") turns and steers as its module does. No sim change:
//! it reads the rollers' speeds (World::rollers, Robot::speeds) and the swerve modules.
//! REEF_SPIN_LOG=1 logs what each is matched to.

use bevy::gltf::GltfExtras;
use bevy::prelude::*;
use sim::rapier3d::prelude::ColliderHandle;

use crate::view::PartView;
use crate::Sim;

pub struct SpinPlugin;

impl Plugin for SpinPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Update, attach).add_systems(PostUpdate, turn.before(TransformSystems::Propagate));
    }
}

/// a turning part of a robot's mesh, and what turns it
#[derive(Component)]
pub struct Spin {
    robot: usize,
    /// the link it's on (None: the chassis)
    link: Option<usize>,
    /// where its roller's collider sat on its link when matched: a compliant roller rides on its own
    /// sprung body, and the part goes with it as it gives (5940's front roller swinging up over a CORAL)
    rest: Vec3,
    axis: Vec3,
    center: Vec3,
    radius: f32,
    by: By,
    angle: f32,
    /// a swerve wheel that steers as its module does (its fork with it); only steers (the fork)
    steer: bool,
    steer_only: bool,
}

enum By {
    /// a sim roller: its collider, and +1 or -1 as its axis is ours or the other way
    Roller(ColliderHandle, f32),
    /// a group of the sim's rollers, by name: +1 or -1 as it turns about our axis for the group's
    /// positive speed (where the sim's rollers aren't where the CAD's are: tools/cad's spin_as): it
    /// turns as that group's roller nearest it does (a group on a motor turns each of its rollers
    /// through its own gearing, and its code sets its volts, not a speed)
    Group(&'static str, f32, ColliderHandle),
    /// a swerve module
    Module(usize),
    /// nothing the sim runs
    Nothing,
}

#[derive(serde::Deserialize)]
struct Extras { spin: Option<SpinX> }
#[derive(serde::Deserialize)]
struct SpinX { axis: [f32; 3], center: [f32; 3], radius: f32, #[serde(default)] half: f32, #[serde(default)] drive: bool, #[serde(default)] steer: bool, #[serde(default)] steer_only: bool, #[serde(default)] parts: Vec<String>, group: Option<String>, #[serde(default)] sense: f32 }

/// the turning nodes, once their scene has spawned: each matched to what turns it
fn attach(mut commands: Commands, sim: Res<Sim>, nodes: Query<(Entity, &GltfExtras), Without<Spin>>, parents: Query<&ChildOf>, parts: Query<&PartView>) {
    let w = &sim.0;
    for (e, x) in &nodes {
        let Ok(Extras { spin: Some(s) }) = serde_json::from_str::<Extras>(&x.value) else { continue };
        // (the part it's on: up its scene to the root)
        let mut at = e;
        let view = loop {
            if let Ok(v) = parts.get(at) { break Some(v) }
            match parents.get(at) { Ok(p) => at = p.parent(), Err(_) => break None }
        };
        let Some(view) = view else { continue };
        let Some(r) = w.robots.get(view.robot) else { continue };
        let axis = Vec3::from(s.axis).normalize();
        let center = Vec3::from(s.center);
        let body = match view.link { None => r.body, Some(k) => r.links[k].body };
        let link = *w.physics.bodies[body].position();
        let nearest = s.group.as_deref().and_then(|g| r.rollers.iter().filter(|p| p.group == g).min_by(|a, b| {
            let d = |h: ColliderHandle| w.physics.colliders.get(h).map(|c| ((link.inverse() * *c.position()).translation - center).length()).unwrap_or(f32::INFINITY);
            d(a.collider).total_cmp(&d(b.collider))
        }));
        let by = if let Some(g) = nearest {
            By::Group(g.group, if s.sense < 0.0 { -1.0 } else { 1.0 }, g.collider)
        } else if s.drive {
            // (the module at its corner)
            let i = r.swerve.pts.iter().enumerate().min_by(|a, b| {
                let d = |p: &[f64; 2]| (p[0] as f32 - center.x).powi(2) + (p[1] as f32 - center.z).powi(2);
                d(a.1).total_cmp(&d(b.1))
            }).map(|(i, _)| i);
            i.map(By::Module).unwrap_or(By::Nothing)
        } else {
            // (the sim's rollers on the same link, along the same axis: the nearest, by how far its
            // axis passes from our middle)
            let mut best: Option<(f32, ColliderHandle, f32)> = None;
            for rp in &r.rollers {
                let on = match view.link { None => r.chassis_colliders.contains(&rp.collider), Some(k) => r.link_colliders[k].contains(&rp.collider) };
                if !on { continue }
                let Some(sr) = w.rollers.get(rp.collider) else { continue };
                if sr.suction { continue }
                let Some(c) = w.physics.colliders.get(rp.collider) else { continue };
                let rel = link.inverse() * *c.position();
                if let Some(dir) = sr.belt {
                    // (a belt (or the wheels the sim has as one): a roller of ours beside it, across
                    // its run, turning its rim along it there)
                    let dir = (rel.rotation * dir).normalize();
                    if dir.dot(axis).abs() > 0.3 { continue }
                    let p = rel.translation;
                    let d = p - center;
                    let perp = d - axis * d.dot(axis);
                    if perp.length() > s.radius + 0.1 || d.dot(axis).abs() > s.half + 0.1 { continue }
                    let rim = axis.cross(perp.normalize_or_zero());
                    // (a belt counts for less than a roller on our axis)
                    let score = 0.3 + perp.length();
                    if best.is_none_or(|b| score < b.0) { best = Some((score, rp.collider, if rim.dot(dir) >= 0.0 { 1.0 } else { -1.0 })); }
                    continue;
                }
                let a = (rel.rotation * sr.axis).normalize();
                let p = rel * sr.center;
                let dot = a.dot(axis);
                if dot.abs() < 0.9 { continue }
                let d = center - p;
                let perp = (d - a * d.dot(a)).length();
                let along = d.dot(a).abs();
                // (not far off it, nor far along it past its end)
                if perp > 0.08 + sr.radius || along > s.half + 0.35 { continue }
                let score = perp + 0.2 * along;
                if best.is_none_or(|b| score < b.0) { best = Some((score, rp.collider, dot.signum())); }
            }
            best.map(|(_, h, sg)| By::Roller(h, sg)).unwrap_or(By::Nothing)
        };
        if std::env::var_os("REEF_SPIN_LOG").is_some() {
            let what = match &by { By::Roller(h, sg) => format!("roller {:?} ({})", h.into_raw_parts().0, r.rollers.iter().find(|p| p.collider == *h).map(|p| p.group).unwrap_or("?")) + if *sg < 0.0 { " reversed" } else { "" }, By::Group(g, sg, h) => format!("group {g} (roller {:?}){}", h.into_raw_parts().0, if *sg < 0.0 { " reversed" } else { "" }), By::Module(i) => format!("swerve module {i}"), By::Nothing => "nothing".into() };
            eprintln!("spin: {} link {:?} axis {:.2?} at {:.3?} r {:.3}: {} [{}]", r.team, view.link.map(|k| r.joints[k].name), axis, center, s.radius, what, s.parts.join(", "));
        }
        let rest = match &by {
            By::Roller(h, _) => roller_on_link(w, view.robot, view.link, *h).unwrap_or(Vec3::ZERO),
            _ => Vec3::ZERO,
        };
        commands.entity(e).insert(Spin { robot: view.robot, link: view.link, rest, axis, center, radius: s.radius.max(0.005), by, angle: 0.0, steer: s.steer, steer_only: s.steer_only });
    }
}

/// where a roller's collider is on its link now (its link's frame)
fn roller_on_link(w: &sim::World, robot: usize, link: Option<usize>, h: ColliderHandle) -> Option<Vec3> {
    let r = w.robots.get(robot)?;
    let body = match link { None => r.body, Some(k) => r.links.get(k)?.body };
    let c = w.physics.colliders.get(h)?;
    Some(w.physics.bodies[body].position().inverse() * c.translation())
}

/// each turning node turned by what turns it, over the sim's time since the last frame
fn turn(sim: Res<Sim>, mut last: Local<f32>, mut spins: Query<(&mut Spin, &mut Transform)>) {
    let w = &sim.0;
    // (the sim's own time: paused, nothing turns; a new match starts it over)
    let dt = (w.time - *last).clamp(0.0, 0.25);
    *last = w.time;
    // (REEF_SPIN_SCALE=<k>: everything turning k times as fast, for checking frame by frame (a 5 in
    // star at 4 m/s turns more than a fifth of a turn a frame at 60 fps))
    let dt = dt * std::env::var("REEF_SPIN_SCALE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1.0);
    for (mut s, mut t) in &mut spins {
        let Some(r) = w.robots.get(s.robot) else { continue };
        let mut steer = Quat::IDENTITY;
        let rate = match s.by {
            By::Roller(h, sg) => w.rollers.get(h).map(|x| sg * x.speed / s.radius).unwrap_or(0.0),
            By::Group(_, sg, h) => w.rollers.get(h).map(|x| sg * x.speed / s.radius).unwrap_or(0.0),
            By::Module(i) => {
                let Some(m) = r.swerve.modules.get(i) else { continue };
                // (rolling along its heading d: turning about up x d)
                let a = m.angle as f32;
                let fwd = Vec3::Y.cross(Vec3::new(a.cos(), 0.0, a.sin()));
                if s.steer {
                    let ours = Vec3::new(s.axis.x, 0.0, s.axis.z).normalize_or_zero();
                    steer = Quat::from_rotation_y(ours.cross(fwd).y.atan2(ours.dot(fwd)));
                }
                // (not steered: turning as far as its module rolls the way it points)
                if s.steer_only { 0.0 } else if s.steer { m.w as f32 } else { m.w as f32 * fwd.dot(s.axis) }
            }
            By::Nothing => 0.0,
        };
        s.angle = (s.angle + rate * dt) % std::f32::consts::TAU;
        let q = steer * Quat::from_axis_angle(s.axis, s.angle);
        t.rotation = q;
        t.translation = s.center - q * s.center;
        if let By::Roller(h, _) = s.by {
            if let Some(p) = roller_on_link(w, s.robot, s.link, h) { t.translation += p - s.rest; }
        }
    }
}
