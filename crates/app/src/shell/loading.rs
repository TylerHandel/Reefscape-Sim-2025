//! The loading screen (rebuilt-sim-native loading.rs): over everything at the start while every
//! robot's CAD models (all of them, so switching robots later is instant), the field's and the
//! scene's models and the fonts come in, with the update check's word and the credits. It fades
//! once they're in (a key, click or button skips the rest of its time). REEF_HOLD_LOADING=1 (or
//! REEF_SHELL=loading) keeps it up, for a screenshot.

use bevy::gltf::Gltf;
use bevy::prelude::*;
use bevy::world_serialization::WorldAssetRoot;

use super::update::UpdateStatus;
use super::{brand, color, radius, Face, Fonts};

/// The least it's shown, s (long enough to read who made what)
const MIN: f32 = 2.5;
/// How long it takes to fade, s
const FADE: f32 = 0.5;

pub struct LoadingPlugin;

impl Plugin for LoadingPlugin {
    fn build(&self, app: &mut App) {
        if super::bypassed() { return }
        app.insert_resource(Loading { ready_at: None, fade: 0.0 })
            .add_systems(Startup, (preload, spawn))
            .add_systems(Update, progress.run_if(resource_exists::<Loading>));
    }
}

/// While it's up (the menus wait for it)
#[derive(Resource)]
pub struct Loading {
    /// when everything was in (s since start)
    ready_at: Option<f32>,
    /// how far it's faded (0-1)
    fade: f32,
}

/// Every model in the assets folder, loaded at the start and kept (the robots' parts: a robot
/// switched to later is drawn from these at once)
#[derive(Resource)]
pub struct Preloaded(pub Vec<Handle<Gltf>>);

#[derive(Component)]
struct Root;
#[derive(Component)]
struct Step(usize);
#[derive(Component)]
struct Bar;
#[derive(Component)]
struct UpdateLine;
#[derive(Component)]
struct Hint;

const STEPS: [&str; 3] = ["Robot models", "Field and scene", "Update check"];

fn preload(mut commands: Commands, assets: Res<AssetServer>) {
    let root = std::path::PathBuf::from(crate::assets_dir());
    let mut found = Vec::new();
    let mut dirs = vec![root.clone()];
    while let Some(d) = dirs.pop() {
        let Ok(rd) = std::fs::read_dir(&d) else { continue };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() { dirs.push(p); }
            else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("glb") || x.eq_ignore_ascii_case("gltf")) {
                if let Ok(rel) = p.strip_prefix(&root) { found.push(rel.to_string_lossy().replace('\\', "/")); }
            }
        }
    }
    found.sort();
    commands.insert_resource(Preloaded(found.into_iter().map(|p| assets.load(p)).collect()));
}

/// Who to thank, and the notices that go with them
fn credits() -> Vec<(&'static str, String)> {
    let teams: Vec<String> = sim::robots::ALL.iter().map(|r| format!("{} {}", r.0, r.1)).collect();
    vec![
        ("The robots", format!("Modeled from the public CAD, code and technical binders of FRC teams {}. Thank you for sharing them.", teams.join(", "))),
        ("The field", "From the 2025 FRC game manual and WPILib's welded-field AprilTag layout.".to_string()),
        ("Built with", "Bevy (game engine), Rapier by Dimforge (physics), Velopack (updates). Fonts: Inter and Barlow Condensed (SIL Open Font License).".to_string()),
        ("", "FIRST®, FIRST® Robotics Competition and REEFSCAPE are trademarks of FIRST. This simulator is an unofficial fan project, not affiliated with or endorsed by FIRST or the teams.".to_string()),
    ]
}

fn spawn(mut commands: Commands, fonts: Res<Fonts>) {
    let f = fonts.clone();
    commands.spawn((
        Root,
        Node { width: Val::Percent(100.0), height: Val::Percent(100.0), position_type: PositionType::Absolute, flex_direction: FlexDirection::Column, align_items: AlignItems::Center, justify_content: JustifyContent::Center, row_gap: Val::Px(18.0), padding: UiRect::all(Val::Px(32.0)), ..default() },
        BackgroundColor(Color::srgb(0.03, 0.035, 0.05)),
        GlobalZIndex(1000),
    )).with_children(|o| {
        brand(o, &f, 72.0);
        // what's loading, and a bar
        o.spawn(Node { width: Val::Px(520.0), max_width: Val::Percent(90.0), flex_direction: FlexDirection::Column, row_gap: Val::Px(8.0), ..default() }).with_children(|p| {
            p.spawn((Node { height: Val::Px(6.0), border_radius: radius(3.0), overflow: Overflow::clip(), ..default() }, BackgroundColor(color::tint(0.08)))).with_children(|b| {
                b.spawn((Bar, Node { width: Val::Percent(0.0), height: Val::Percent(100.0), ..default() }, BackgroundColor(color::ACCENT)));
            });
            p.spawn(Node { flex_direction: FlexDirection::Row, justify_content: JustifyContent::SpaceBetween, ..default() }).with_children(|r| {
                for (i, s) in STEPS.iter().enumerate() {
                    r.spawn((Step(i), f.text(format!("○ {s}"), Face::Inter(600), 13.0, color::MUTED)));
                }
            });
            p.spawn((UpdateLine, f.text("Checking for updates…", Face::Inter(400), 13.0, color::MUTED)));
        });
        // the credits
        o.spawn(Node { width: Val::Px(760.0), max_width: Val::Percent(94.0), flex_direction: FlexDirection::Column, row_gap: Val::Px(9.0), margin: UiRect::top(Val::Px(14.0)), padding: UiRect::all(Val::Px(18.0)), border: UiRect::all(Val::Px(1.0)), border_radius: radius(12.0), ..default() })
            .insert((BackgroundColor(color::tint(0.03)), BorderColor::all(color::LINE)))
            .with_children(|c| {
                for (head, body) in credits() {
                    c.spawn(Node { flex_direction: FlexDirection::Column, row_gap: Val::Px(2.0), ..default() }).with_children(|e| {
                        if !head.is_empty() { e.spawn(f.text(head.to_uppercase(), Face::Barlow(700), 14.0, color::ACCENT)); }
                        e.spawn(f.text(body, Face::Inter(400), 12.5, if head.is_empty() { color::MUTED } else { color::TEXT }));
                    });
                }
            });
        o.spawn((Hint, f.text("", Face::Inter(600), 13.0, color::MUTED)));
    });
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn progress(
    mut commands: Commands,
    mut loading: ResMut<Loading>,
    time: Res<Time<Real>>,
    (assets, pre, fonts, update, scenes): (Res<AssetServer>, Option<Res<Preloaded>>, Res<Fonts>, Res<UpdateStatus>, Query<&WorldAssetRoot>),
    (keys, mouse, pads): (Res<ButtonInput<KeyCode>>, Res<ButtonInput<MouseButton>>, Query<&Gamepad>),
    roots: Query<Entity, With<Root>>,
    mut steps: Query<(&Step, &mut Text, &mut TextColor), (Without<UpdateLine>, Without<Hint>)>,
    mut bar: Query<&mut Node, With<Bar>>,
    mut line: Query<&mut Text, (With<UpdateLine>, Without<Step>, Without<Hint>)>,
    mut hint: Query<&mut Text, (With<Hint>, Without<Step>, Without<UpdateLine>)>,
    mut colors: Query<(Option<&mut BackgroundColor>, Option<&mut TextColor>, Option<&mut BorderColor>), Without<Step>>,
    children: Query<&Children>,
) {
    let t = time.elapsed_secs();
    // (a model that failed to load counts as in: the game goes on without it)
    let settled = |id: bevy::asset::UntypedAssetId| assets.is_loaded_with_dependencies(id) || matches!(assets.get_load_state(id), Some(bevy::asset::LoadState::Failed(_)) | None);
    let models = pre.as_ref().map(|p| (p.0.iter().filter(|h| settled(h.id().untyped())).count(), p.0.len())).unwrap_or((0, 1));
    let scene = scenes.iter().all(|s| settled(s.0.id().untyped()))
        && fonts.barlow.iter().all(|h| settled(h.id().untyped())) && settled(fonts.inter.id().untyped());
    let done = [models.0 == models.1, scene, update.settled()];
    for (s, mut text, mut c) in &mut steps {
        let want = if s.0 == 0 && !done[0] { format!("○ {} ({}/{})", STEPS[0], models.0, models.1) } else { format!("{} {}", if done[s.0] { "●" } else { "○" }, STEPS[s.0]) };
        if text.0 != want { text.0 = want; c.0 = if done[s.0] { color::TEXT } else { color::MUTED }; }
    }
    // (the bar: each model, then the scene, then the update check)
    let frac = (models.0 as f32 / models.1.max(1) as f32) * 0.8 + if done[1] { 0.1 } else { 0.0 } + if done[2] { 0.1 } else { 0.0 };
    for mut b in &mut bar { let w = Val::Percent(100.0 * frac); if b.width != w { b.width = w; } }
    let msg = update.text();
    for mut l in &mut line { let want = if msg.is_empty() { "Checking for updates…".to_string() } else { msg.clone() }; if l.0 != want { l.0 = want; } }
    // (the game's ready once the models are; the update check needn't hold it up)
    if done[0] && done[1] && loading.ready_at.is_none() { loading.ready_at = Some(t); }
    let Some(ready) = loading.ready_at else { return };
    for mut h in &mut hint { if h.0.is_empty() { h.0 = "Press any key to continue".into(); } }
    let skip = keys.get_just_pressed().next().is_some() || mouse.get_just_pressed().next().is_some()
        || pads.iter().any(|p| p.get_just_pressed().next().is_some());
    let hold = std::env::var("REEF_HOLD_LOADING").is_ok_and(|v| !v.is_empty()) || super::shot_screen().as_deref() == Some("loading");
    let go = (skip || t >= MIN.max(ready + 0.8)) && !hold;
    if !go && loading.fade == 0.0 { return }
    loading.fade = (loading.fade + time.delta_secs() / FADE).min(1.0);
    let a = 1.0 - loading.fade;
    for root in &roots {
        for e in std::iter::once(root).chain(children.iter_descendants(root)) {
            let Ok((bg, tc, bc)) = colors.get_mut(e) else { continue };
            if let Some(mut bg) = bg { let c = bg.0; bg.0 = c.with_alpha(c.alpha().min(a)); }
            if let Some(mut tc) = tc { let c = tc.0; tc.0 = c.with_alpha(c.alpha().min(a)); }
            if let Some(mut bc) = bc { let c = bc.top; *bc = BorderColor::all(c.with_alpha(c.alpha().min(a))); }
        }
    }
    if loading.fade >= 1.0 {
        for e in &roots { commands.entity(e).despawn(); }
        commands.remove_resource::<Loading>();
    }
}
