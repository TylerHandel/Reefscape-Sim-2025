//! The graphics presets (as REBUILT native's camera.rs `graphics`, as far as this game goes), and
//! the lighting each one gets:
//!   - Low: the plain sun and a flat fill, no shadows, no anti-aliasing, no venue round the field,
//!     none of the materials' surface detail: for low-end computers;
//!   - Medium: the arena's light (arena.rs: the environment's fill and reflections, the trusses'
//!     spot lights), the venue (venue.rs), shadows (two cascades) and FXAA, sharpened back a little;
//!   - High: 4x MSAA, bigger shadows (three cascades, 4K), bloom (what glows, glows: the trusses'
//!     lenses, the stack lights, the Robot Signal Lights), the CAD's edges rounded (bevel.rs);
//!   - Ultra: temporal anti-aliasing, shadows out further, and contact shadows where parts touch.
//! The preset is the `Gfx` resource, following the menu's Graphics setting (shell/settings.rs:
//! Low, Medium, High); REEF_GRAPHICS=low|medium|high|ultra overrides it (Ultra only there). The
//! shell's own preset system sets the lights' shadows, the shadow map and MSAA too; this runs after
//! it (PostUpdate), so where they differ (Medium: FXAA here, not 2x MSAA) this wins.
//! (What's built once at the start, the carpet's texture size, the CAD's and the field's materials,
//! goes by the preset then; the rest follows a change at once.)

use bevy::prelude::*;

use crate::cam::MainCam;

#[derive(Resource, Clone, Copy, PartialEq, Eq, Debug)]
pub enum Gfx { Low, Medium, High, Ultra }

impl Gfx {
    pub fn of(name: &str) -> Gfx {
        match name { "low" => Gfx::Low, "medium" => Gfx::Medium, "ultra" => Gfx::Ultra, _ => Gfx::High }
    }
    /// REEF_GRAPHICS, or the saved setting
    pub fn from_env() -> Gfx {
        match std::env::var("REEF_GRAPHICS") { Ok(v) => Gfx::of(&v), Err(_) => Gfx::of(&crate::shell::settings::Settings::load().graphics) }
    }
    #[allow(dead_code)]
    pub fn name(self) -> &'static str { match self { Gfx::Low => "low", Gfx::Medium => "medium", Gfx::High => "high", Gfx::Ultra => "ultra" } }
    /// the arena's light, the venue and the materials' detail: Medium up
    pub fn arena(self) -> bool { self != Gfx::Low }
    /// High and Ultra
    pub fn high(self) -> bool { matches!(self, Gfx::High | Gfx::Ultra) }
}

pub struct GfxPlugin;

impl Plugin for GfxPlugin {
    fn build(&self, app: &mut App) {
        if !app.world().contains_resource::<Gfx>() { app.insert_resource(Gfx::from_env()); }
        app.add_systems(Update, follow).add_systems(PostUpdate, (camera, key_light));
    }
}

/// The menu's Graphics setting, as it changes (unless REEF_GRAPHICS says)
fn follow(s: Option<Res<crate::shell::settings::Settings>>, mut gfx: ResMut<Gfx>) {
    let Some(s) = s else { return };
    if !s.is_changed() || std::env::var_os("REEF_GRAPHICS").is_some() { return }
    let want = Gfx::of(&s.graphics);
    if *gfx != want { *gfx = want; }
}

/// How bright the key light is with the arena's fill (lux), and without it (Low)
const KEY_LUX: f32 = 4500.0;
const PLAIN_LUX: f32 = 9000.0;
/// toward the key light: the gym's high-bay lights, a little off straight up
const KEY_DIR: Vec3 = Vec3::new(0.29, 0.86, 0.43);

/// The camera, as the preset has it: again when the preset changes, a camera's made, or the arena's
/// environment comes in (made in the background, arena.rs)
fn camera(
    gfx: Res<Gfx>,
    env: Option<Res<super::arena::ArenaEnv>>,
    cams: Query<Entity, With<MainCam>>,
    new: Query<(), Added<MainCam>>,
    mut truss: Query<&mut Visibility, With<super::arena::TrussLight>>,
    mut commands: Commands,
) {
    use bevy::anti_alias::{contrast_adaptive_sharpening::ContrastAdaptiveSharpening, fxaa::Fxaa, taa::TemporalAntiAliasing};
    use bevy::camera::{Exposure, Hdr};
    use bevy::core_pipeline::prepass::{DepthPrepass, MotionVectorPrepass, NormalPrepass};
    use bevy::core_pipeline::tonemapping::Tonemapping;
    use bevy::light::{DirectionalLightShadowMap, EnvironmentMapLight, ShadowFilteringMethod, Skybox};
    use bevy::post_process::bloom::{Bloom, BloomCompositeMode, BloomPrefilter};
    use bevy::render::camera::{MipBias, TemporalJitter};
    use bevy::render::view::{ColorGrading, ColorGradingGlobal, ColorGradingSection};
    if !gfx.is_changed() && !env.as_ref().is_some_and(|e| e.is_changed()) && new.is_empty() { return }
    let g = *gfx;
    let arena = g.arena() && env.is_some();
    for mut v in &mut truss { *v = if arena { Visibility::Visible } else { Visibility::Hidden }; }
    for c in &cams {
        let mut e = commands.entity(c);
        e.remove::<(Fxaa, TemporalAntiAliasing, TemporalJitter, MipBias, Bloom, Hdr)>()
            .remove::<(DepthPrepass, NormalPrepass, MotionVectorPrepass)>()
            .remove::<(EnvironmentMapLight, Skybox, ColorGrading, Tonemapping, Exposure, ContrastAdaptiveSharpening)>()
            .remove::<bevy::pbr::ContactShadows>();
        if let (true, Some(env)) = (arena, env.as_ref()) {
            let i = super::arena::ENV_INTENSITY;
            e.insert((
                // (filtered once at the start, arena.rs: nothing to do for it each frame)
                EnvironmentMapLight { diffuse_map: env.diffuse.clone(), specular_map: env.specular.clone(), intensity: i, ..default() },
                Skybox { image: Some(env.sky.clone()), brightness: i, ..default() },
                // (an arena's warmer light, a touch more contrast and color)
                ColorGrading {
                    global: ColorGradingGlobal { temperature: 0.01, post_saturation: 1.08, ..default() },
                    midtones: ColorGradingSection { contrast: 1.1, ..default() },
                    shadows: ColorGradingSection { contrast: 1.05, ..default() },
                    ..default()
                },
            ));
        }
        e.insert(ShadowFilteringMethod::Gaussian);
        e.insert(if g == Gfx::High { Msaa::Sample4 } else { Msaa::Off });
        if g == Gfx::Medium { e.insert(Fxaa::default()); }
        if g.high() {
            // (only what's brighter than a lit panel blooms: the lights)
            e.insert((Hdr, Bloom {
                intensity: 0.15,
                low_frequency_boost: 0.35,
                prefilter: BloomPrefilter { threshold: 4.0, threshold_softness: 0.2 },
                composite_mode: BloomCompositeMode::Additive,
                ..Bloom::NATURAL
            }));
        }
        if g == Gfx::Ultra {
            e.insert(TemporalAntiAliasing::default());
            e.insert(bevy::pbr::ContactShadows { linear_steps: 12, thickness: 0.05, length: 0.25 });
        }
        e.insert(Exposure { ev100: 9.7 });
        // (a neutral tone mapping that keeps colors as they are, and the anti-aliasing's softness
        // sharpened back: FXAA and TAA both soften a little)
        e.insert(Tonemapping::TonyMcMapface);
        if g.arena() { e.insert(ContrastAdaptiveSharpening { enabled: true, sharpening_strength: 0.4, denoise: false }); }
    }
    commands.insert_resource(DirectionalLightShadowMap { size: if g.high() { 4096 } else { 2048 } });
}

/// The key light (view.rs's sun) and the fill, as the preset has them: from Medium up the gym's
/// high-bay lights over the field, dimmer, as the environment fills in round them; Low, the plain
/// sun without shadows and a flat fill. Again whenever the sun's made anew (the match started over)
fn key_light(
    gfx: Res<Gfx>,
    env: Option<Res<super::arena::ArenaEnv>>,
    mut suns: Query<(Entity, &mut DirectionalLight, &mut Transform)>,
    mut ambient: ResMut<GlobalAmbientLight>,
    mut commands: Commands,
) {
    use bevy::light::CascadeShadowConfigBuilder;
    let g = *gfx;
    let arena = g.arena() && env.is_some();
    // (the fill: view.rs sets its own each time it draws the field; the arena's is far less, the
    // environment giving the rest)
    let want = if arena { 60.0 } else { 400.0 };
    if ambient.brightness != want { ambient.brightness = want; }
    let new = suns.iter_mut().any(|(_, s, _)| s.is_added());
    if !gfx.is_changed() && !env.as_ref().is_some_and(|e| e.is_changed()) && !new { return }
    for (e, mut s, mut tf) in &mut suns {
        if arena {
            *tf = Transform::from_translation(KEY_DIR.normalize() * 20.0).looking_at(Vec3::ZERO, Vec3::Y);
            s.illuminance = KEY_LUX;
            s.color = Color::WHITE;
            s.shadow_maps_enabled = true;
        } else {
            *tf = Transform::from_xyz(4.0, 12.0, 6.0).looking_at(Vec3::ZERO, Vec3::Y);
            s.illuminance = PLAIN_LUX;
            s.shadow_maps_enabled = false;
        }
        s.contact_shadows_enabled = g == Gfx::Ultra;
        // (each cascade draws every shadow caster again: Medium's two, out to the far wall)
        commands.entity(e).insert(match g {
            Gfx::Ultra => CascadeShadowConfigBuilder { num_cascades: 3, first_cascade_far_bound: 7.0, maximum_distance: 50.0, ..default() }.build(),
            Gfx::High => CascadeShadowConfigBuilder { num_cascades: 3, first_cascade_far_bound: 6.0, maximum_distance: 40.0, ..default() }.build(),
            _ => CascadeShadowConfigBuilder { num_cascades: 2, first_cascade_far_bound: 8.0, maximum_distance: 30.0, ..default() }.build(),
        });
    }
}
