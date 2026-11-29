//! The robots' and field's materials, as the arena's light shows them (from REBUILT native's
//! materials.rs). The robots' GLBs carry their CAD's colors (tools/cadimport.py: metallic 0.6 for
//! metal, 0.1 for the rest); here, by what each material is:
//!   - aluminum (metallic): brushed (assets/shaders/brushed.wesl: a grain in each part's own frame),
//!     its finish showing the arena in it; anodized (darker) more muted;
//!   - black parts (rubber, belts, plastics): duller;
//!   - painted and plastic parts, and those black ones: worn (assets/shaders/worn.wesl: color and
//!     gloss uneven by a few percent, scuffed near the carpet);
//!   - the bumpers' cloth (bumpers.rs): assets/shaders/fabric.wesl's weave, seams and rubs;
//!   - polycarbonate (the field's, dressing.rs): clear, with a season's fine scratches and smudges.
//! The brushed and worn parts' sharp edges are rounded as they're drawn (bevel.rs, High and up).
//! Each material's tuned copy is made once and shared. Only the CAD's meshes are tuned here, and
//! only from Medium up (Low keeps the CAD's plain materials); the field's own are made worn by
//! dressing.rs, into `FieldMats` (all worn, so a cutaway of the alliance wall can drop their
//! fragments through the shader's `cut` and `eye`).

use std::collections::HashMap;

use bevy::pbr::{ExtendedMaterial, MaterialExtension};
use bevy::prelude::*;
use bevy::render::render_resource::AsBindGroup;
use bevy::shader::ShaderRef;

use crate::view::PartView;

/// Brushed aluminum: the standard material, its grain drawn over it (grain: how much shows)
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone, Default)]
pub struct Brushed {
    #[uniform(100)]
    pub grain: f32,
}
impl MaterialExtension for Brushed {
    fn fragment_shader() -> ShaderRef { "shaders/brushed.wesl".into() }
}
pub type BrushedMaterial = ExtendedMaterial<StandardMaterial, Brushed>;

/// Worn paint and plastic: the standard material, unevenness and scuffs over it (wear: how much).
/// cut and eye: a cutaway of the alliance wall (x how far faded 0..1, y which end +1/-1, z where it
/// starts: world x times y; eye the camera's position; all 0, nothing's cut); cut.w: how scratched a
/// clear part is
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone, Default)]
pub struct Worn {
    #[uniform(100)]
    pub wear: f32,
    #[uniform(101)]
    pub cut: Vec4,
    #[uniform(102)]
    pub eye: Vec4,
}
impl MaterialExtension for Worn {
    fn fragment_shader() -> ShaderRef { "shaders/worn.wesl".into() }
    fn prepass_fragment_shader() -> ShaderRef { "shaders/worn_prepass.wesl".into() }
}
pub type WornMaterial = ExtendedMaterial<StandardMaterial, Worn>;

/// The bumpers' cloth: its weave, seams and rubs (assets/shaders/fabric.wesl). fab: how worn, and
/// the bumpers' bottom and top (world y)
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone, Default)]
pub struct Fabric {
    #[uniform(100)]
    pub fab: Vec4,
}
impl MaterialExtension for Fabric {
    fn fragment_shader() -> ShaderRef { "shaders/fabric.wesl".into() }
}
pub type FabricMaterial = ExtendedMaterial<StandardMaterial, Fabric>;

pub struct MaterialsPlugin;

impl Plugin for MaterialsPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((MaterialPlugin::<BrushedMaterial>::default(), MaterialPlugin::<WornMaterial>::default(), MaterialPlugin::<FabricMaterial>::default()))
            .init_resource::<Tuned>().init_resource::<FieldMats>()
            .add_systems(PostUpdate, (tune, pieces));
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Kind { Metal, Dark, Painted, Other }

/// a tuned copy: brushed or worn
#[derive(Clone)]
enum Tune { Brushed(Handle<BrushedMaterial>), Worn(Handle<WornMaterial>) }
/// each original material's tuned copy, by its id
#[derive(Resource, Default)]
struct Tuned { map: HashMap<AssetId<StandardMaterial>, Tune>, coral: Option<Handle<WornMaterial>>, algae: Option<Handle<WornMaterial>> }

/// a mesh whose material is set as it should be (tuned, or the app's own): left alone
#[derive(Component)]
pub struct Look;

/// the field's materials (dressing.rs), all worn: for a cutaway to reach
#[derive(Resource, Default)]
pub struct FieldMats { pub mats: Vec<Handle<WornMaterial>> }

impl FieldMats {
    /// a field material: worn (wear), cut away with the rest; scratch: how scratched, for a clear one
    pub fn add(&mut self, worn: &mut Assets<WornMaterial>, base: StandardMaterial, wear: f32, scratch: f32) -> Handle<WornMaterial> {
        let h = worn.add(ExtendedMaterial { base, extension: Worn { wear, cut: Vec4::new(0.0, 0.0, 0.0, scratch), eye: Vec4::ZERO } });
        self.mats.push(h.clone());
        h
    }
}

fn kind(m: &StandardMaterial) -> Kind {
    if m.unlit || m.emissive != LinearRgba::BLACK || !matches!(m.alpha_mode, AlphaMode::Opaque) || m.base_color_texture.is_some() { return Kind::Other; }
    let c = m.base_color.to_linear();
    if m.metallic >= 0.6 { return Kind::Metal; }
    if c.red.max(c.green).max(c.blue) < 0.05 { return Kind::Dark; }
    Kind::Painted
}

/// newly in meshes of a robot's CAD: their materials swapped for their tuned copies
#[allow(clippy::type_complexity, clippy::too_many_arguments)]
fn tune(
    gfx: Res<super::gfx::Gfx>,
    new: Query<(Entity, &MeshMaterial3d<StandardMaterial>, &Mesh3d), (Added<MeshMaterial3d<StandardMaterial>>, Without<Look>)>,
    parents: Query<&ChildOf>,
    parts: Query<(), With<PartView>>,
    mats: Res<Assets<StandardMaterial>>,
    mut brushed: ResMut<Assets<BrushedMaterial>>,
    mut worn: ResMut<Assets<WornMaterial>>,
    mut tuned: ResMut<Tuned>,
    mut bevel: ResMut<super::bevel::BevelQueue>,
    mut commands: Commands,
) {
    if !gfx.arena() { return }
    for (e, h, mesh) in &new {
        // (only what's in a robot's model)
        if !parents.iter_ancestors(e).any(|a| parts.contains(a)) { continue }
        let id = h.0.id();
        let c = match tuned.map.get(&id) {
            Some(c) => c.clone(),
            None => {
                let Some(m) = mats.get(&h.0) else { continue };
                let k = kind(m);
                if k == Kind::Other { continue }
                let mut p = m.clone();
                let c = match k {
                    // (raw aluminum, light: all the grain; anodized, dark: its dyed oxide mutes it)
                    Kind::Metal => {
                        p.perceptual_roughness = p.perceptual_roughness.min(0.36);
                        let c = p.base_color.to_linear();
                        let grain = if c.red.max(c.green).max(c.blue) > 0.2 { 1.0 } else { 0.45 };
                        Tune::Brushed(brushed.add(ExtendedMaterial { base: p, extension: Brushed { grain } }))
                    }
                    Kind::Dark => {
                        p.perceptual_roughness = p.perceptual_roughness.max(0.78);
                        p.reflectance = 0.35;
                        Tune::Worn(worn.add(ExtendedMaterial { base: p, extension: Worn { wear: 0.7, ..default() } }))
                    }
                    _ => Tune::Worn(worn.add(ExtendedMaterial { base: p, extension: Worn { wear: 1.0, ..default() } })),
                };
                tuned.map.insert(id, c.clone());
                c
            }
        };
        if gfx.high() { bevel.todo.push(mesh.0.clone()); }
        let mut ec = commands.entity(e);
        ec.remove::<MeshMaterial3d<StandardMaterial>>().insert(Look);
        match c { Tune::Brushed(h) => { ec.insert(MeshMaterial3d(h)); } Tune::Worn(h) => { ec.insert(MeshMaterial3d(h)); } }
    }
}

/// The pieces, from Medium up: a CORAL's PVC worn and scuffed from the REEF and the chutes; an
/// ALGAE's rubber, matte, its color a little uneven
#[allow(clippy::type_complexity)]
fn pieces(gfx: Res<super::gfx::Gfx>, new: Query<(Entity, &crate::view::PieceView), Added<crate::view::PieceView>>, sim: Res<crate::Sim>, mut tuned: ResMut<Tuned>, mut worn: ResMut<Assets<WornMaterial>>, mut commands: Commands) {
    if !gfx.arena() || new.is_empty() { return }
    let coral = tuned.coral.get_or_insert_with(|| worn.add(ExtendedMaterial {
        base: StandardMaterial { base_color: Color::srgb(0.92, 0.92, 0.89), perceptual_roughness: 0.42, reflectance: 0.45, ..default() },
        extension: Worn { wear: 1.6, ..default() },
    })).clone();
    let algae = tuned.algae.get_or_insert_with(|| worn.add(ExtendedMaterial {
        base: StandardMaterial { base_color: Color::srgb(0.16, 0.66, 0.55), perceptual_roughness: 0.68, reflectance: 0.35, ..default() },
        extension: Worn { wear: 1.2, ..default() },
    })).clone();
    for (e, p) in &new {
        let Some(piece) = sim.0.pieces.get(p.0) else { continue };
        let m = if piece.kind == sim::pieces::Kind::Coral { coral.clone() } else { algae.clone() };
        commands.entity(e).remove::<MeshMaterial3d<StandardMaterial>>().insert((MeshMaterial3d(m), Look));
    }
}
