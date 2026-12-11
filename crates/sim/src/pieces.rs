//! The game pieces as bodies.
//!   - CORAL: 11 7/8 in of 4 in Schedule 40 cellular-core PVC (4.5 in outside, 4 in inside), about
//!     0.65 kg. Built from its wall: 12 segments round the bore, so a BRANCH really goes inside it,
//!     and capped hollow ends.
//!   - ALGAE: a 16.25 in rubber playground ball, inflated soft: it flattens where it's pressed
//!     (algae.rs).

use rapier3d::prelude::*;
use rapier3d::math::{Pose, Rotation, Vector};

use crate::field::{group, IN};
use crate::materials::{Material, WithMaterial};

pub const CORAL_LEN: f32 = 11.875 * IN;
pub const CORAL_OR: f32 = 4.5 * IN / 2.0;
pub const CORAL_IR: f32 = 4.0 * IN / 2.0;
pub const CORAL_MASS: f32 = 0.65;
pub const ALGAE_R: f32 = 16.25 * IN / 2.0;
/// (2.231 lb: one ball weighed, Chief Delphi "All the REEFSCAPE resources" #20, Jan 2025; AndyMark
/// ships it as 1134 g boxed)
pub const ALGAE_MASS: f32 = 1.01;
/// how many segments a CORAL's wall is made of
const SEGMENTS: usize = 12;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind { Coral, Algae }

/// A piece: its body, and what it is
#[derive(Debug, Clone, Copy)]
pub struct Piece { pub kind: Kind, pub body: RigidBodyHandle }

/// A CORAL at pose p (its axis along its local x): its outside a solid cylinder (what robots, the
/// field and other pieces meet: a mechanism can't end up inside its bore), and its wall round the
/// bore as 12 segments, which only the REEF's BRANCHES meet, so a BRANCH really goes inside it
pub fn coral(physics: &mut PhysicsWorld, p: Pose) -> RigidBodyHandle {
    let body = physics.insert_body(RigidBodyBuilder::dynamic().pose(p).linear_damping(0.05).angular_damping(0.2).ccd_enabled(true).can_sleep(true));
    physics.insert_collider(
        ColliderBuilder::round_cylinder(CORAL_LEN / 2.0 - 0.003, CORAL_OR - 0.003, 0.003)
            .rotation(Vector::new(0.0, 0.0, std::f32::consts::FRAC_PI_2))
            .mass(CORAL_MASS)
            .friction(0.45)
            .restitution(0.15)
            // (its PVC: its friction on each surface the table's, materials.rs, through the hook)
            .material(Material::Pvc).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
            .collision_groups(InteractionGroups::new(group::CORAL, group::not_branches(), InteractionTestMode::And)),
        Some(body),
    );
    let mid = (CORAL_OR + CORAL_IR) / 2.0;
    let t = CORAL_OR - CORAL_IR;
    let w = std::f32::consts::TAU * mid / SEGMENTS as f32 * 0.55;
    for k in 0..SEGMENTS {
        let a = k as f32 / SEGMENTS as f32 * std::f32::consts::TAU;
        // (each a slab of the wall: along the axis, round it, through it)
        let at = Vector::new(0.0, a.cos() * mid, a.sin() * mid);
        let rot = Rotation::from_rotation_x(a);
        physics.insert_collider(
            ColliderBuilder::cuboid(CORAL_LEN / 2.0, t / 2.0, w)
                .position(Pose::from_parts(at, rot))
                .density(0.0)
                .friction(0.4)
                .restitution(0.1)
                .material(Material::Pvc).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
                .collision_groups(InteractionGroups::new(group::BORE, group::REEF, InteractionTestMode::And)),
            Some(body),
        );
    }
    body
}

/// An ALGAE at position at: its shell (the whole ball, whose contacts are soft: algae.rs) and its
/// rigid core (the ball flattened most of the way). Hollow: its mass in its wall, so it turns as a
/// thin shell does (2/3 m R^2), not a solid ball.
pub fn algae(physics: &mut PhysicsWorld, at: Vector) -> RigidBodyHandle {
    let inertia = 2.0 / 3.0 * ALGAE_MASS * ALGAE_R * ALGAE_R;
    let body = physics.insert_body(RigidBodyBuilder::dynamic().translation(at).linear_damping(0.08).angular_damping(0.3).ccd_enabled(true).can_sleep(true)
        .additional_mass_properties(MassProperties::new(Vector::ZERO, ALGAE_MASS, Vector::splat(inertia))));
    let g = InteractionGroups::new(group::PIECE, Group::ALL - group::BORE, InteractionTestMode::And);
    physics.insert_collider(
        ColliderBuilder::ball(ALGAE_R).density(0.0).friction(crate::algae::MU).restitution(0.0).collision_groups(g)
            .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS).user_data(crate::algae::SHELL),
        Some(body),
    );
    physics.insert_collider(
        ColliderBuilder::ball(crate::algae::CORE_R).density(0.0).friction(crate::algae::MU).restitution(0.1).collision_groups(g).user_data(crate::algae::CORE)
            .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS),
        Some(body),
    );
    body
}

/// A CORAL's axis (unit, world) and its middle
pub fn coral_axis(b: &RigidBody) -> (Vector, Vector) { (*b.rotation() * Vector::X, b.translation()) }
