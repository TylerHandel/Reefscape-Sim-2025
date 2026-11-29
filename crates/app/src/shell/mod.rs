//! The game around the match (from rebuilt-sim-native's ui/mod.rs, menu.rs, overlays.rs,
//! settings.rs, loading.rs and update.rs): the loading screen, the main menu (play a match with
//! the robot and alliance you choose, settings, controls, quit), the pause menu, the settings kept
//! on disk, and updates found and downloaded in the background.
//!
//! Which screen is up is `Screen`. The match itself (main.rs's World) is there behind every screen:
//! under the menu it waits in PRE-MATCH with the robot you last chose; PLAY starts it over with
//! the one you choose now. Paused, the physics doesn't step.
//!
//! For checking without a person (shot.rs): with REEF_SHOT, REEF_SCRIPT or REEF_START set the shell
//! stays out of the way (no loading screen or menu, straight to the match, as before it). REEF_SHELL
//! brings it back for a screenshot of one of its screens: `loading` (held up), `home`, `match`,
//! `settings`, `controls` or `pause` (over a running match).

pub mod loading;
pub mod menu;
pub mod pause;
pub mod settings;
pub mod update;

use bevy::prelude::*;
use sim::field::Alliance;

use settings::Settings;

/// The version shown (the release build's, set by the release workflow; else the crate's)
pub const VERSION: &str = match option_env!("REEF_VERSION") { Some(v) => v, None => env!("CARGO_PKG_VERSION") };

/// Which screen is up
#[derive(States, Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Screen {
    #[default]
    Menu,
    Playing,
    Paused,
}

/// How the next match main.rs's `switch` builds is set up: which alliance your robot is on, and
/// whether it waits in PRE-MATCH (behind the menu) rather than starting at once (taken by the
/// rebuild that uses it)
#[derive(Resource, Clone, Copy)]
pub struct MatchSetup { pub alliance: Alliance, pub wait: bool }

/// The HUD's parts (hud.rs): hidden while the menu's up
#[derive(Component)]
pub struct HudRoot;

/// A new match: your robot (its key, sim::robots::ALL) on its alliance, the field to itself
pub fn new_world(key: &str, alliance: Alliance) -> sim::World {
    let b = sim::robots::build(key);
    if alliance == Alliance::Red { sim::World::new(vec![], vec![b]) } else { sim::World::new(vec![b], vec![]) }
}

/// Headless checks (REEF_SHOT, REEF_SCRIPT, REEF_START) without REEF_SHELL: no shell
pub fn bypassed() -> bool {
    std::env::var_os("REEF_SHELL").is_none()
        && ["REEF_SHOT", "REEF_SCRIPT", "REEF_START"].iter().any(|k| std::env::var_os(k).is_some())
}

/// REEF_SHELL, for a screenshot of one of the shell's screens
pub fn shot_screen() -> Option<String> { std::env::var("REEF_SHELL").ok().filter(|v| !v.is_empty()) }

/// Run condition: you're driving (main.rs / controls.rs)
pub fn driving(s: Res<State<Screen>>) -> bool { *s.get() == Screen::Playing }
/// Run condition: the physics steps (not while paused)
pub fn running(s: Res<State<Screen>>) -> bool { *s.get() != Screen::Paused }

pub struct ShellPlugin;

impl Plugin for ShellPlugin {
    fn build(&self, app: &mut App) {
        let s = Settings::load();
        let start = if bypassed() || shot_screen().as_deref() == Some("pause") { Screen::Playing } else { Screen::Menu };
        let alliance = if bypassed() { Alliance::Blue } else { s.alliance() };
        app.insert_resource(MatchSetup { alliance, wait: false })
            .insert_resource(s)
            .insert_state(start)
            .add_systems(PreStartup, load_fonts)
            .add_systems(Update, hud_shown)
            .add_plugins((settings::SettingsPlugin, update::UpdatePlugin, loading::LoadingPlugin, menu::MenuPlugin, pause::PausePlugin));
    }
}

fn hud_shown(screen: Res<State<Screen>>, mut q: Query<&mut Visibility, With<HudRoot>>) {
    let want = if *screen.get() == Screen::Menu { Visibility::Hidden } else { Visibility::Inherited };
    for mut v in &mut q { if *v != want { *v = want; } }
}

/// The colors (rebuilt-sim-native's stylesheet's, its accent a REEF teal)
pub mod color {
    use bevy::prelude::Color;
    pub const BLUE: Color = Color::srgb(0x2f as f32 / 255.0, 0x6f as f32 / 255.0, 0xf0 as f32 / 255.0);
    pub const RED: Color = Color::srgb(0xe0 as f32 / 255.0, 0x34 as f32 / 255.0, 0x34 as f32 / 255.0);
    /// the accent: buttons, the brand, what's chosen
    pub const ACCENT: Color = Color::srgb(0x35 as f32 / 255.0, 0xd0 as f32 / 255.0, 0xc0 as f32 / 255.0);
    pub const BG: Color = Color::srgba(12.0 / 255.0, 14.0 / 255.0, 20.0 / 255.0, 0.95);
    pub const LINE: Color = Color::srgb(41.0 / 255.0, 43.0 / 255.0, 48.0 / 255.0);
    pub const TEXT: Color = Color::srgb(0xee as f32 / 255.0, 0xf1 as f32 / 255.0, 0xf6 as f32 / 255.0);
    pub const MUTED: Color = Color::srgb(0x9a as f32 / 255.0, 0xa3 as f32 / 255.0, 0xb2 as f32 / 255.0);
    pub const DARK: Color = Color::srgb(0x11 as f32 / 255.0, 0x11 as f32 / 255.0, 0x11 as f32 / 255.0);
    /// A css rgba(r, g, b, a) over the menus' dark background (#0c0e14), mixed in sRGB as a browser
    /// mixes it, as an opaque color (Bevy blends translucent UI in linear light, where a faint tint
    /// over a dark background comes out much brighter)
    pub fn over(r: u8, g: u8, b: u8, a: f32) -> Color {
        let m = |c: u8, k: f32| (c as f32 * a + k * (1.0 - a)) / 255.0;
        Color::srgb(m(r, 12.0), m(g, 14.0), m(b, 20.0))
    }
    /// over() for white
    pub fn tint(a: f32) -> Color { over(255, 255, 255, a) }
    /// over() for the accent
    pub fn accent(a: f32) -> Color { over(0x35, 0xd0, 0xc0, a) }
    pub fn rgba(r: u8, g: u8, b: u8, a: f32) -> Color { Color::srgba(r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0, a) }
}

/// The two faces: Barlow Condensed (headings, numbers, buttons) and Inter (the rest)
#[derive(Resource, Clone)]
pub struct Fonts {
    pub barlow: [Handle<Font>; 3],
    pub inter: Handle<Font>,
}

/// A font face and weight
#[derive(Clone, Copy)]
pub enum Face {
    /// Barlow Condensed 600 / 700 / 800
    Barlow(u16),
    /// Inter, any weight
    Inter(u16),
}

impl Fonts {
    pub fn font(&self, face: Face, size: f32) -> TextFont {
        match face {
            Face::Barlow(w) => {
                let i = if w >= 800 { 2 } else if w >= 700 { 1 } else { 0 };
                TextFont { font: self.barlow[i].clone().into(), font_size: FontSize::Px(size), ..default() }
            }
            Face::Inter(w) => TextFont { font: self.inter.clone().into(), font_size: FontSize::Px(size), weight: FontWeight(w), ..default() },
        }
    }

    /// A text node
    pub fn text(&self, s: impl Into<String>, face: Face, size: f32, color: Color) -> impl Bundle {
        (Text::new(s), self.font(face, size), TextColor(color))
    }
}

pub fn radius(px: f32) -> BorderRadius { BorderRadius::all(Val::Px(px)) }

fn load_fonts(mut commands: Commands, assets: Res<AssetServer>) {
    commands.insert_resource(Fonts {
        barlow: [
            assets.load("fonts/BarlowCondensed-SemiBold.ttf"),
            assets.load("fonts/BarlowCondensed-Bold.ttf"),
            assets.load("fonts/BarlowCondensed-ExtraBold.ttf"),
        ],
        inter: assets.load("fonts/Inter.ttf"),
    });
}

/// Menu-style input from the keyboard and every controller: one step per press, repeating while
/// held (arrows / WASD / D-pad / left stick to move, Enter / Space / A to choose, Esc / Backspace /
/// B to go back)
#[derive(Default, Clone, Copy)]
pub struct Nav { pub up: bool, pub down: bool, pub left: bool, pub right: bool, pub ok: bool, pub back: bool }

pub fn read_nav(keys: &ButtonInput<KeyCode>, pads: &Query<&Gamepad>, held: &mut NavRepeat, dt: f32) -> Nav {
    let k = |c: &[KeyCode]| c.iter().any(|c| keys.just_pressed(*c));
    let kh = |c: &[KeyCode]| c.iter().any(|c| keys.pressed(*c));
    let mut n = Nav {
        ok: k(&[KeyCode::Enter, KeyCode::NumpadEnter, KeyCode::Space]),
        back: k(&[KeyCode::Escape, KeyCode::Backspace]),
        ..default()
    };
    let mut dirs = [
        kh(&[KeyCode::ArrowUp, KeyCode::KeyW]), kh(&[KeyCode::ArrowDown, KeyCode::KeyS]),
        kh(&[KeyCode::ArrowLeft, KeyCode::KeyA]), kh(&[KeyCode::ArrowRight, KeyCode::KeyD]),
    ];
    for p in pads {
        n.ok |= p.just_pressed(GamepadButton::South);
        n.back |= p.just_pressed(GamepadButton::East);
        let (x, y) = (p.get(GamepadAxis::LeftStickX).unwrap_or(0.0), p.get(GamepadAxis::LeftStickY).unwrap_or(0.0));
        dirs[0] |= p.pressed(GamepadButton::DPadUp) || y > 0.6;
        dirs[1] |= p.pressed(GamepadButton::DPadDown) || y < -0.6;
        dirs[2] |= p.pressed(GamepadButton::DPadLeft) || x < -0.6;
        dirs[3] |= p.pressed(GamepadButton::DPadRight) || x > 0.6;
    }
    let mut fire = [false; 4];
    for i in 0..4 {
        if dirs[i] {
            held.t[i] += dt;
            // (a press, then repeats after 0.4 s every 0.09 s)
            if held.t[i] == dt || (held.t[i] > 0.4 && held.t[i] - held.last[i] > 0.09) {
                fire[i] = true;
                if held.t[i] > 0.4 { held.last[i] = held.t[i]; }
            }
        } else {
            held.t[i] = 0.0;
            held.last[i] = 0.0;
        }
    }
    [n.up, n.down, n.left, n.right] = fire;
    n
}

#[derive(Default)]
pub struct NavRepeat { t: [f32; 4], last: [f32; 4] }

/// The box the menus and overlays sit in, over a darkened screen (css .overlay + .menuBox)
pub fn overlay(commands: &mut Commands, marker: impl Component, width: f32, z: i32, body: impl FnOnce(&mut ChildSpawnerCommands)) {
    commands.spawn((
        marker,
        Node { position_type: PositionType::Absolute, width: Val::Percent(100.0), height: Val::Percent(100.0), align_items: AlignItems::Center, justify_content: JustifyContent::Center, ..default() },
        BackgroundColor(color::rgba(5, 6, 10, 0.72)), GlobalZIndex(z),
    )).with_children(|o| {
        o.spawn((
            Node { width: Val::Px(width), max_width: Val::Percent(94.0), max_height: Val::Percent(94.0), flex_direction: FlexDirection::Column, padding: UiRect::axes(Val::Px(26.0), Val::Px(22.0)), border: UiRect::all(Val::Px(1.0)), border_radius: radius(16.0), overflow: Overflow::clip(), ..default() },
            // (solid: an overlay can open over the menu, whose text would show through)
            BackgroundColor(color::over(12, 14, 20, 1.0)), BorderColor::all(color::LINE),
        )).with_children(body);
    });
}

/// The brand: REEFSCAPE 2025 SIM and the version
pub fn brand(p: &mut ChildSpawnerCommands, f: &Fonts, size: f32) {
    p.spawn(Node { flex_direction: FlexDirection::Row, column_gap: Val::Px(size * 0.18), align_items: AlignItems::Baseline, ..default() }).with_children(|l| {
        l.spawn(f.text("REEFSCAPE", Face::Barlow(800), size, color::TEXT));
        l.spawn(f.text("2025", Face::Barlow(800), size, color::ACCENT));
        l.spawn(f.text(format!("SIM {VERSION}"), Face::Barlow(700), size * 0.38, color::MUTED));
    });
}
