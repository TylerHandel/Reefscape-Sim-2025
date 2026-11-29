//! Draws the match: the field's colliders (its structure, the REEFS' pipes, the NETS, the CAGES),
//! the pieces, and each robot as its colliders (frame, bumpers in its alliance's color, its
//! mechanisms, its rollers), every frame where the physics has them.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use sim::field::{group, Alliance};
use sim::pieces::{self, Kind};
use sim::rapier3d::prelude::{ColliderHandle, TypedShape};

use crate::Sim;

pub struct ViewPlugin;

impl Plugin for ViewPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(Respawn).add_systems(Update, spawn.run_if(resource_exists::<Respawn>).after(crate::switch)).add_systems(PostUpdate, (spawn_new_pieces, sync).chain().before(TransformSystems::Propagate));
    }
}

/// everything to be drawn (again): at the start, and when the match starts over with another robot
#[derive(Resource)]
pub struct Respawn;

/// a drawn collider: it follows its collider
#[derive(Component)]
pub struct ColliderView(pub ColliderHandle);
/// a drawn piece: it follows its body
#[derive(Component)]
pub struct PieceView(pub usize);
/// a part of a robot drawn from its team's CAD (its chassis, or one of its links): it follows that
/// body
#[derive(Component)]
pub struct PartView { pub robot: usize, pub link: Option<usize> }

#[derive(Resource)]
struct Looks { coral: (Handle<Mesh>, Handle<StandardMaterial>), algae: (Handle<Mesh>, Handle<StandardMaterial>), made: usize }

/// A triangle mesh of one collider's shape, in its own frame
pub fn collider_mesh(shape: TypedShape) -> Option<Mesh> {
    let (v, i) = match shape {
        TypedShape::Cuboid(s) => s.to_trimesh(),
        TypedShape::RoundCuboid(s) => s.inner_shape.to_trimesh(),
        TypedShape::ConvexPolyhedron(s) => s.to_trimesh(),
        TypedShape::Capsule(s) => s.to_trimesh(12, 6),
        TypedShape::Cylinder(s) => s.to_trimesh(20),
        TypedShape::Ball(s) => s.to_trimesh(16, 8),
        _ => return None,
    };
    let pos: Vec<[f32; 3]> = v.iter().map(|p| [p.x, p.y, p.z]).collect();
    let mut m = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    m.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
    m.insert_indices(Indices::U32(i.into_iter().flatten().collect()));
    Some(m.with_duplicated_vertices().with_computed_flat_normals())
}

fn mat(mats: &mut Assets<StandardMaterial>, c: Color, rough: f32, metal: f32) -> Handle<StandardMaterial> {
    mats.add(StandardMaterial { base_color: c, perceptual_roughness: rough, metallic: metal, ..default() })
}

fn spawn(mut commands: Commands, sim: Res<Sim>, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>, assets: Res<AssetServer>) {
    commands.remove_resource::<Respawn>();
    let w = &sim.0;
    commands.insert_resource(GlobalAmbientLight { brightness: 500.0, ..default() });
    commands.spawn((
        DirectionalLight { illuminance: 9000.0, shadow_maps_enabled: true, ..default() },
        Transform::from_xyz(3.0, 12.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
        bevy::light::CascadeShadowConfigBuilder { maximum_distance: 40.0, ..default() }.build(),
    ));
    // the carpet and the arena floor round it
    let carpet = mat(&mut mats, Color::srgb(0.36, 0.37, 0.4), 0.95, 0.0);
    commands.spawn((Mesh3d(meshes.add(Plane3d::new(Vec3::Y, Vec2::new(sim::field::HL, sim::field::HW)))), MeshMaterial3d(carpet), Transform::from_xyz(0.0, 0.001, 0.0)));
    let floor = mat(&mut mats, Color::srgb(0.12, 0.12, 0.13), 0.9, 0.0);
    commands.spawn((Mesh3d(meshes.add(Plane3d::new(Vec3::Y, Vec2::new(30.0, 20.0)))), MeshMaterial3d(floor), Transform::from_xyz(0.0, -0.002, 0.0)));
    // the field's lines: the ROBOT STARTING LINES, the REEF ZONES' tape round each REEF
    let tape = mat(&mut mats, Color::srgb(0.06, 0.06, 0.06), 0.9, 0.0);
    for a in [Alliance::Blue, Alliance::Red] {
        let (x, _) = a.fw(sim::field::START_FX, 0.0);
        commands.spawn((Mesh3d(meshes.add(Cuboid::new(0.05, 0.002, sim::field::W))), MeshMaterial3d(tape.clone()), Transform::from_xyz(x, 0.003, 0.0)));
    }
    let structure = mat(&mut mats, Color::srgb(0.55, 0.56, 0.58), 0.5, 0.3);
    let steel = mat(&mut mats, Color::srgb(0.75, 0.62, 0.82), 0.35, 0.6);
    let net = mats.add(StandardMaterial { base_color: Color::srgba(0.1, 0.1, 0.1, 0.55), alpha_mode: AlphaMode::Blend, double_sided: true, cull_mode: None, ..default() });
    let cage = mat(&mut mats, Color::srgb(0.25, 0.25, 0.28), 0.4, 0.7);
    let clear = mats.add(StandardMaterial { base_color: Color::srgba(0.85, 0.9, 0.95, 0.12), alpha_mode: AlphaMode::Blend, perceptual_roughness: 0.1, double_sided: true, cull_mode: None, ..default() });
    // the field's colliders (not the carpet slab), each as its shape
    for (h, c) in w.physics.colliders.iter() {
        let Some(parent) = c.parent() else { continue };
        let on_fixed = parent == w.field.fixed;
        let is_cage = w.field.cage_bodies.contains(&parent);
        if !on_fixed && !is_cage { continue }
        let g = c.collision_groups().memberships;
        if let TypedShape::Cuboid(cb) = c.shape().as_typed_shape() { if cb.half_extents.x > 20.0 { continue } }
        // (an ALLIANCE WALL: diamond plate to 36 in, clear polycarbonate over it, as the drivers see
        // the field through it; drawn whole it was a grey screen from the Driver Station)
        if let TypedShape::Cuboid(cb) = c.shape().as_typed_shape() {
            let p = c.translation();
            if on_fixed && (p.x.abs() - (sim::field::HL + 0.05)).abs() < 0.01 && (cb.half_extents.y - sim::field::WALL_H / 2.0).abs() < 0.01 {
                let low = 36.0 * 0.0254;
                let (hx, hz) = (cb.half_extents.x, cb.half_extents.z);
                commands.spawn((Mesh3d(meshes.add(Cuboid::new(2.0 * hx, low, 2.0 * hz))), MeshMaterial3d(structure.clone()), Transform::from_xyz(p.x, low / 2.0, p.z)));
                let up = sim::field::WALL_H - low;
                commands.spawn((Mesh3d(meshes.add(Cuboid::new(2.0 * hx * 0.2, up, 2.0 * hz))), MeshMaterial3d(clear.clone()), Transform::from_xyz(p.x, low + up / 2.0, p.z), bevy::light::NotShadowCaster));
                continue;
            }
        }
        let Some(mesh) = collider_mesh(c.shape().as_typed_shape()) else { continue };
        let m = if is_cage { cage.clone() } else if g.contains(group::REEF) { steel.clone() } else if c.restitution() < 0.06 && c.friction() > 0.85 { net.clone() } else { structure.clone() };
        commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(m), Transform::default(), ColliderView(h)));
    }
    // the robots: their frames, bumpers, mechanisms and rollers
    let frame = mat(&mut mats, Color::srgb(0.18, 0.18, 0.2), 0.6, 0.2);
    let alu = mat(&mut mats, Color::srgb(0.72, 0.73, 0.76), 0.4, 0.8);
    let roller = mat(&mut mats, Color::srgb(0.95, 0.45, 0.1), 0.6, 0.0);
    let blue = mat(&mut mats, Color::srgb(0.12, 0.3, 0.85), 0.9, 0.0);
    let red = mat(&mut mats, Color::srgb(0.85, 0.15, 0.15), 0.9, 0.0);
    let show_colliders = std::env::var("REEF_COLLIDERS").is_ok();
    for (ri, r) in w.robots.iter().enumerate() {
        // (from its team's CAD, where there's a model of it: assets/robots/<team>/<part>.glb, made by
        // tools/cadimport.py; its bumpers still drawn from their colliders, in its alliance's color)
        let dir = std::path::Path::new(&crate::assets_dir()).join("robots").join(r.team);
        let modeled = dir.join("chassis.glb").is_file();
        if modeled {
            commands.spawn((bevy::world_serialization::WorldAssetRoot(assets.load(format!("robots/{}/chassis.glb#Scene0", r.team))), Transform::default(), PartView { robot: ri, link: None }));
            for (k, j) in r.joints.iter().enumerate() {
                if dir.join(format!("{}.glb", j.name)).is_file() {
                    commands.spawn((bevy::world_serialization::WorldAssetRoot(assets.load(format!("robots/{}/{}.glb#Scene0", r.team, j.name))), Transform::default(), PartView { robot: ri, link: Some(k) }));
                }
            }
        }
        for (k, &h) in r.chassis_colliders.iter().enumerate() {
            if modeled && !show_colliders && !(1..=4).contains(&k) { continue }
            let c = &w.physics.colliders[h];
            if c.shape().as_ball().is_some() { continue }
            let Some(mesh) = collider_mesh(c.shape().as_typed_shape()) else { continue };
            let m = if k == 0 { frame.clone() } else if (1..=4).contains(&k) { if r.alliance == Alliance::Blue { blue.clone() } else { red.clone() } } else { alu.clone() };
            commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(m), Transform::default(), ColliderView(h)));
        }
        for cs in &r.link_colliders {
            if modeled && !show_colliders { continue }
            for &h in cs {
                let c = &w.physics.colliders[h];
                let Some(mesh) = collider_mesh(c.shape().as_typed_shape()) else { continue };
                let m = if r.rollers.iter().any(|p| p.collider == h) { roller.clone() } else { alu.clone() };
                commands.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(m), Transform::default(), ColliderView(h)));
            }
        }
    }
    // the pieces: a CORAL a white tube (its axis along x), an ALGAE a green ball
    let coral_mesh = {
        let mut m: Mesh = Cylinder::new(pieces::CORAL_OR, pieces::CORAL_LEN).mesh().resolution(24).into();
        m.rotate_by(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2));
        meshes.add(m)
    };
    let coral = mat(&mut mats, Color::srgb(0.93, 0.93, 0.9), 0.5, 0.0);
    let algae_mesh = meshes.add(Sphere::new(pieces::ALGAE_R).mesh().uv(24, 16));
    let algae = mat(&mut mats, Color::srgb(0.2, 0.75, 0.6), 0.55, 0.0);
    commands.insert_resource(Looks { coral: (coral_mesh, coral), algae: (algae_mesh, algae), made: 0 });
}

fn spawn_new_pieces(mut commands: Commands, sim: Res<Sim>, mut looks: ResMut<Looks>) {
    let w = &sim.0;
    while looks.made < w.pieces.len() {
        let i = looks.made;
        let (m, mt) = if w.pieces[i].kind == Kind::Coral { looks.coral.clone() } else { looks.algae.clone() };
        commands.spawn((Mesh3d(m), MeshMaterial3d(mt), Transform::default(), PieceView(i)));
        looks.made += 1;
    }
}

fn sync(sim: Res<Sim>, mut cols: Query<(&ColliderView, &mut Transform), (Without<PieceView>, Without<PartView>)>, mut pieces: Query<(&PieceView, &mut Transform), (Without<ColliderView>, Without<PartView>)>, mut parts: Query<(&PartView, &mut Transform), (Without<ColliderView>, Without<PieceView>)>) {
    let w = &sim.0;
    for (v, mut t) in &mut parts {
        let Some(r) = w.robots.get(v.robot) else { continue };
        let body = match v.link { None => r.body, Some(k) => r.links[k].body };
        let p = w.physics.bodies[body].position();
        t.translation = p.translation;
        t.rotation = p.rotation;
    }
    for (v, mut t) in &mut cols {
        let Some(c) = w.physics.colliders.get(v.0) else { continue };
        let p = c.position();
        t.translation = p.translation;
        t.rotation = p.rotation;
    }
    for (v, mut t) in &mut pieces {
        let Some(p) = w.pieces.get(v.0) else { continue };
        let b = &w.physics.bodies[p.body];
        t.translation = b.translation();
        t.rotation = *b.rotation();
    }
}
