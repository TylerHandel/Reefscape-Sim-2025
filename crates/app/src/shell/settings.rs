//! The player's settings (rebuilt-sim-native settings.rs), kept between runs in settings.json in
//! the user's config folder (%APPDATA%\ReefscapeSim on Windows, $XDG_CONFIG_HOME/reefscape-sim or
//! ~/.config/reefscape-sim elsewhere), and what they change as they change: the graphics preset
//! (shadows, their map's size, anti-aliasing), the window (fullscreen, vsync), the starting camera
//! and its field of view, the frame-rate readout.

use bevy::light::DirectionalLightShadowMap;
use bevy::prelude::*;
use bevy::window::{MonitorSelection, PresentMode, PrimaryWindow, WindowMode};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

use super::{Face, Fonts};
use crate::cam::{MainCam, Rig, MODES};

#[derive(Resource, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Settings {
    /// your robot (sim::robots::ALL's key)
    pub robot: String,
    /// "blue" or "red"
    pub alliance: String,
    /// "high", "medium" or "low"
    pub graphics: String,
    /// the camera a match starts with (cam::MODES, by name)
    pub camera: String,
    /// the camera's vertical field of view, degrees
    pub fov: u32,
    pub fullscreen: bool,
    pub vsync: bool,
    /// the frame rate in the corner
    pub fps: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings { robot: "2910".into(), alliance: "blue".into(), graphics: "high".into(), camera: camera_key(MODES[0]), fov: 55, fullscreen: false, vsync: true, fps: false }
    }
}

/// FOV choices, degrees
pub const FOVS: [u32; 6] = [45, 50, 55, 60, 70, 80];

pub fn camera_key(m: crate::cam::Mode) -> String { format!("{m:?}").to_lowercase() }

pub fn path() -> Option<PathBuf> {
    let base = std::env::var_os("APPDATA").map(|p| PathBuf::from(p).join("ReefscapeSim")).or_else(|| {
        std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))
            .map(|p| p.join("reefscape-sim"))
    })?;
    Some(base.join("settings.json"))
}

impl Settings {
    pub fn load() -> Self {
        // (REEF_SETTINGS=<file>: another file, e.g. for screenshots that mustn't touch yours)
        let p = std::env::var_os("REEF_SETTINGS").map(PathBuf::from).or_else(path);
        let s: Settings = p.and_then(|p| std::fs::read_to_string(p).ok()).and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default();
        s.valid()
    }

    /// what was saved, with anything this version doesn't know put back to its default
    fn valid(mut self) -> Self {
        let d = Settings::default();
        if !sim::robots::ALL.iter().any(|r| r.0 == self.robot) { self.robot = d.robot.clone(); }
        if self.alliance != "blue" && self.alliance != "red" { self.alliance = d.alliance.clone(); }
        if !["high", "medium", "low"].contains(&self.graphics.as_str()) { self.graphics = d.graphics.clone(); }
        if !MODES.iter().any(|m| camera_key(*m) == self.camera) { self.camera = d.camera.clone(); }
        if !FOVS.contains(&self.fov) { self.fov = d.fov; }
        self
    }

    pub fn save(&self) {
        let Some(p) = std::env::var_os("REEF_SETTINGS").map(PathBuf::from).or_else(path) else { return };
        if let Some(dir) = p.parent() { let _ = std::fs::create_dir_all(dir); }
        if let Ok(t) = serde_json::to_string_pretty(self) { let _ = std::fs::write(p, t); }
    }

    pub fn alliance(&self) -> sim::field::Alliance {
        if self.alliance == "red" { sim::field::Alliance::Red } else { sim::field::Alliance::Blue }
    }

    pub fn camera_mode(&self) -> crate::cam::Mode { MODES.iter().copied().find(|m| camera_key(*m) == self.camera).unwrap_or(MODES[0]) }

    /// the key in sim::robots::ALL (a &'static str, for main.rs's Switch)
    pub fn robot_key(&self) -> &'static str { sim::robots::ALL.iter().find(|r| r.0 == self.robot).map(|r| r.0).unwrap_or(sim::robots::ALL[0].0) }
}

pub struct SettingsPlugin;

impl Plugin for SettingsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, (start_camera, spawn_fps))
            .add_systems(Update, (window, graphics, camera, fps));
    }
}

/// a light's own shadow setting, kept while the Low preset turns its shadows off
#[derive(Component)]
struct OwnShadows(bool);
/// a camera given the preset's anti-aliasing
#[derive(Component)]
struct PresetAa;

/// The graphics preset, on every light and camera (and on those spawned later, by whoever spawns
/// them): Low no shadows and no anti-aliasing; Medium shadows (a 2048 map) and 2x MSAA; High a
/// 4096 shadow map and 4x MSAA
#[allow(clippy::type_complexity)]
fn graphics(
    mut commands: Commands,
    s: Res<Settings>,
    mut last: Local<Option<String>>,
    mut dirs: Query<(Entity, &mut DirectionalLight, Option<&OwnShadows>)>,
    mut points: Query<(Entity, &mut PointLight, Option<&OwnShadows>), Without<DirectionalLight>>,
    mut spots: Query<(Entity, &mut SpotLight, Option<&OwnShadows>), (Without<DirectionalLight>, Without<PointLight>)>,
    fresh: Query<(), (Or<(With<DirectionalLight>, With<PointLight>, With<SpotLight>)>, Without<OwnShadows>)>,
    cams: Query<(Entity, Has<PresetAa>), With<Camera3d>>,
    mut map: ResMut<DirectionalLightShadowMap>,
) {
    let changed = last.as_deref() != Some(s.graphics.as_str());
    if !changed && fresh.is_empty() && cams.iter().all(|(_, done)| done) { return }
    *last = Some(s.graphics.clone());
    let low = s.graphics == "low";
    let mut set = |e: Entity, on: &mut bool, own: Option<&OwnShadows>| {
        let mine = own.map(|o| o.0).unwrap_or(*on);
        if own.is_none() { commands.entity(e).insert(OwnShadows(mine)); }
        let want = mine && !low;
        if *on != want { *on = want; }
    };
    for (e, mut l, own) in &mut dirs { if changed || own.is_none() { set(e, &mut l.shadow_maps_enabled, own); } }
    for (e, mut l, own) in &mut points { if changed || own.is_none() { set(e, &mut l.shadow_maps_enabled, own); } }
    for (e, mut l, own) in &mut spots { if changed || own.is_none() { set(e, &mut l.shadow_maps_enabled, own); } }
    let size = if s.graphics == "high" { 4096 } else { 2048 };
    if map.size != size { map.size = size; }
    let msaa = match s.graphics.as_str() { "high" => Msaa::Sample4, "medium" => Msaa::Sample2, _ => Msaa::Off };
    for (e, done) in &cams { if changed || !done { commands.entity(e).insert((msaa, PresetAa)); } }
}

/// fullscreen and vsync
fn window(s: Res<Settings>, mut windows: Query<&mut Window, With<PrimaryWindow>>) {
    if !s.is_changed() { return }
    let Ok(mut w) = windows.single_mut() else { return };
    let mode = if s.fullscreen { WindowMode::BorderlessFullscreen(MonitorSelection::Current) } else { WindowMode::Windowed };
    if w.mode != mode { w.mode = mode; }
    let pm = if s.vsync { PresentMode::AutoVsync } else { PresentMode::AutoNoVsync };
    if w.present_mode != pm { w.present_mode = pm; }
}

/// the field of view, on the main camera
fn camera(s: Res<Settings>, mut cams: Query<&mut Projection, With<MainCam>>, added: Query<(), Added<MainCam>>) {
    if !s.is_changed() && added.is_empty() { return }
    for mut p in &mut cams {
        if let Projection::Perspective(pp) = &mut *p {
            let fov = (s.fov as f32).to_radians();
            if (pp.fov - fov).abs() > 1e-4 { pp.fov = fov; }
        }
    }
}

fn start_camera(s: Res<Settings>, mut rig: ResMut<Rig>) {
    if super::bypassed() { return }
    rig.mode = s.camera_mode();
    rig.snap = true;
}

#[derive(Component)]
struct FpsText;

fn spawn_fps(mut commands: Commands, fonts: Res<Fonts>) {
    commands.spawn((
        FpsText,
        fonts.text("", Face::Inter(600), 12.0, super::color::MUTED),
        Node { position_type: PositionType::Absolute, right: Val::Px(10.0), bottom: Val::Px(8.0), ..default() },
        GlobalZIndex(900),
    ));
}

/// the frame rate, smoothed, when it's asked for
fn fps(s: Res<Settings>, time: Res<Time<Real>>, mut avg: Local<f32>, mut q: Query<&mut Text, With<FpsText>>) {
    let dt = time.delta_secs();
    if dt > 0.0 { *avg = if *avg == 0.0 { dt } else { *avg * 0.95 + dt * 0.05 }; }
    let want = if s.fps && *avg > 0.0 { format!("{:.0} fps  {:.1} ms", 1.0 / *avg, *avg * 1000.0) } else { String::new() };
    for mut t in &mut q { if t.0 != want { t.0 = want.clone(); } }
}
