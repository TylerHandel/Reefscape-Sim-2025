//! What the pieces' contacts are made of: every surface a piece can touch says what it is (its
//! friction on each piece is that pair's, sim::materials), and no hull a piece meets rigidly has a
//! face of more than four corners (Parry's contact manifolds take only a face's first four:
//! field::rigid_hulls).
//! `cargo test --release -p sim --test contacts`
use sim::field::group;
use sim::rapier3d::prelude::*;
use sim::World;

fn world() -> World {
    let builds = sim::robots::ALL.iter().map(|(k, _, _)| sim::robots::build(k)).collect();
    World::new(builds, vec![])
}

/// whether a collider meets a CORAL or an ALGAE's core rigidly (not a hull kept whole for the soft
/// contacts alone)
fn rigid_with_pieces(c: &Collider) -> bool {
    let g = c.collision_groups();
    let meets = |m: Group| g.filter.contains(m) && !c.is_sensor();
    let whole = sim::materials::hull_flags(c.user_data) & sim::materials::HULL_WHOLE != 0;
    !whole && (meets(group::CORAL) || meets(group::PIECE) || meets(group::BORE))
}

#[test]
fn every_surface_a_piece_touches_says_what_it_is() {
    let w = world();
    let pieces: Vec<RigidBodyHandle> = w.pieces.iter().map(|p| p.body).collect();
    let mut missing = Vec::new();
    for (h, c) in w.physics.colliders.iter() {
        if c.parent().is_some_and(|b| pieces.contains(&b)) { continue }
        // (a robot's wheels meet the field only)
        let g = c.collision_groups();
        if !(g.filter.contains(group::CORAL) || g.filter.contains(group::PIECE) || g.filter.contains(group::BORE)) { continue }
        if sim::materials::material(c).is_none() { missing.push((h, c.shape().shape_type(), c.translation())); }
    }
    assert!(missing.is_empty(), "colliders a piece can touch with no material: {missing:?}");
}

#[test]
fn no_rigid_hull_face_has_more_than_four_corners() {
    let w = world();
    let mut bad = Vec::new();
    for (h, c) in w.physics.colliders.iter() {
        if !rigid_with_pieces(c) { continue }
        if let Some(p) = c.shape().as_convex_polyhedron() {
            if p.faces().iter().any(|f| f.num_vertices_or_edges > 4) { bad.push((h, c.translation())); }
        }
    }
    assert!(bad.is_empty(), "hulls with a face of more than four corners met rigidly: {bad:?}");
    // (and there are such hulls, split: the REEFS' bases, and robots' gussets, floors and walls)
    let whole: Vec<_> = w.physics.colliders.iter().filter(|(_, c)| sim::materials::hull_flags(c.user_data) & sim::materials::HULL_WHOLE != 0).map(|(_, c)| c.parent()).collect();
    let on_robots = whole.iter().filter(|b| b.is_some_and(|b| b != w.field.fixed)).count();
    eprintln!("hulls split: {} ({} on robots)", whole.len(), on_robots);
    assert!(whole.len() >= 4 && on_robots >= 4);
}

#[test]
fn a_pair_with_a_piece_takes_the_tables_friction() {
    use sim::materials::{pair, Material::*};
    // (the ALGAE's rubber on aluminium is the table's, not averaged with the rubber's own)
    assert_eq!(pair(Some(Rubber), Some(Aluminium)), Some(sim::materials::on_rubber(Aluminium)));
    assert_eq!(pair(Some(Polycarbonate), Some(Pvc)), Some(sim::materials::on_pvc(Polycarbonate)));
    // (no piece: Rapier's own)
    assert_eq!(pair(Some(Aluminium), Some(Carpet)), None);
    // (softer treads grip harder)
    assert!(sim::materials::on_rubber(Tpe(35)) > sim::materials::on_rubber(Tpe(60)));
    assert!(sim::materials::on_pvc(Tpe(35)) > sim::materials::on_pvc(Tpe(60)));
}
