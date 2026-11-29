//! The main menu (rebuilt-sim-native ui/menu.rs): the home page (PLAY MATCH, CONTROLS, SETTINGS,
//! QUIT, and RESTART TO UPDATE once an update's downloaded), the match page (the robot picker and
//! your alliance, then START MATCH) and Settings. Each page is a list of items, rebuilt whenever
//! anything changes; the keyboard (arrows or WASD, Enter / Space, Esc / Backspace), a controller
//! (D-pad or left stick to move, left / right to change, A to choose, B to go back) and the mouse
//! (hover focuses, click acts) all work it. What's chosen is saved as it changes (settings.rs).

use bevy::prelude::*;

use super::pause::ControlsOpen;
use super::settings::{camera_key, Settings, FOVS};
use super::update::UpdateStatus;
use super::{brand, color, radius, read_nav, Face, Fonts, MatchSetup, NavRepeat, Screen};
use crate::cam::{Rig, MODES};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Page { Home, Match, Settings }

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OptId { Alliance, Camera, Fov, Graphics, Fullscreen, Vsync, Fps }

#[derive(Clone, Copy, PartialEq, Debug)]
enum Item {
    Section(&'static str),
    Robot,
    Opt(OptId),
    Btn { label: &'static str, act: Act, secondary: bool, half: bool, foot: bool },
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Act { Open(Page), Start, Controls, Quit, Update, StepRobot(i32), SetRobot(usize), Step(OptId, i32), Set(OptId, usize) }

/// The menu's state: its page and what's focused
#[derive(Resource)]
pub struct Menu {
    pub page: Page,
    pub focus: usize,
    pub dirty: bool,
}

impl Default for Menu { fn default() -> Self { Menu { page: Page::Home, focus: 0, dirty: true } } }

fn items(page: Page, update_ready: bool) -> Vec<Item> {
    let btn = |label, act, secondary, half, foot| Item::Btn { label, act, secondary, half, foot };
    match page {
        Page::Home => {
            let mut v = vec![
                btn("PLAY MATCH", Act::Open(Page::Match), false, false, false),
                btn("CONTROLS", Act::Controls, true, true, false),
                btn("SETTINGS", Act::Open(Page::Settings), true, true, false),
            ];
            if update_ready { v.push(btn("RESTART TO UPDATE", Act::Update, true, false, false)); }
            v.push(btn("QUIT", Act::Quit, true, false, false));
            v
        }
        Page::Match => vec![
            Item::Section("Your robot"), Item::Robot,
            Item::Section("Match"), Item::Opt(OptId::Alliance), Item::Opt(OptId::Camera),
            btn("START MATCH", Act::Start, false, false, true), btn("BACK", Act::Open(Page::Home), true, false, true),
        ],
        Page::Settings => vec![
            Item::Section("Graphics"), Item::Opt(OptId::Graphics), Item::Opt(OptId::Fps), Item::Opt(OptId::Fullscreen), Item::Opt(OptId::Vsync),
            Item::Section("Camera"), Item::Opt(OptId::Camera), Item::Opt(OptId::Fov),
            btn("BACK", Act::Open(Page::Home), true, false, true),
        ],
    }
}

fn focusables(page: Page, ready: bool) -> Vec<Item> { items(page, ready).into_iter().filter(|i| !matches!(i, Item::Section(_))).collect() }

/// What the robots say of themselves (their modules' docs in crates/sim/src/robots)
fn blurb(key: &str) -> &'static str {
    match key {
        "2910" => "2025 world champions. A pivoting, telescoping arm on a low A-frame, and a wrist whose pass-through intake is also its scorer: CORAL from the ground or the CORAL STATION, ALGAE from the ground or the REEF.",
        "5940" => "A full-width ground intake that deploys over the bumper, an indexer that turns a CORAL end first, and a fast two-stage elevator carrying a pivoting end effector for CORAL and ALGAE.",
        "1678" => "A full-width ground intake and an indexer feeding an elevator at the back, whose arm's claw grips a CORAL by its end and scores it at the angles their code uses.",
        "1690" => "A ground intake on long arms, an indexer, and an elevator carrying a wand whose vacuum cup lifts a CORAL by its side and stands it up over a BRANCH.",
        _ => "",
    }
}

/// What each one's built with, as tags
fn tags(key: &str) -> &'static [&'static str] {
    match key {
        "2910" => &["ARM + WRIST", "PASS-THROUGH INTAKE"],
        "5940" => &["ELEVATOR + PIVOT", "GROUND INTAKE"],
        "1678" => &["ELEVATOR + CLAW", "GROUND INTAKE"],
        "1690" => &["ELEVATOR + VACUUM WAND", "GROUND INTAKE"],
        _ => &[],
    }
}

// ------------------------------------------------------------------ options
fn opt_label(id: OptId) -> &'static str {
    match id {
        OptId::Alliance => "Alliance", OptId::Camera => "Starting camera", OptId::Fov => "Field of view",
        OptId::Graphics => "Graphics", OptId::Fullscreen => "Fullscreen", OptId::Vsync => "VSync", OptId::Fps => "Show FPS",
    }
}

fn camera_name(m: crate::cam::Mode) -> String {
    let k = format!("{m:?}");
    match k.as_str() { "Driver" => "Driver station".into(), "Follow" => "Follow".into(), "Overhead" => "Overhead".into(), "Side" => "Side".into(), _ => k }
}

fn opt_values(id: OptId) -> Vec<(String, String)> {
    let v = |a: &str, b: &str| (a.to_string(), b.to_string());
    let onoff = || vec![v("off", "Off"), v("on", "On")];
    match id {
        OptId::Alliance => vec![v("blue", "Blue"), v("red", "Red")],
        OptId::Camera => MODES.iter().map(|m| (camera_key(*m), camera_name(*m))).collect(),
        OptId::Fov => FOVS.iter().map(|f| (f.to_string(), format!("{f}°"))).collect(),
        OptId::Graphics => vec![v("high", "High"), v("medium", "Medium"), v("low", "Low")],
        OptId::Fullscreen | OptId::Vsync | OptId::Fps => onoff(),
    }
}

fn onoff(b: bool) -> String { if b { "on".into() } else { "off".into() } }

fn opt_get(id: OptId, s: &Settings) -> String {
    match id {
        OptId::Alliance => s.alliance.clone(), OptId::Camera => s.camera.clone(), OptId::Fov => s.fov.to_string(),
        OptId::Graphics => s.graphics.clone(), OptId::Fullscreen => onoff(s.fullscreen), OptId::Vsync => onoff(s.vsync), OptId::Fps => onoff(s.fps),
    }
}

fn opt_set(id: OptId, s: &mut Settings, v: &str) {
    match id {
        OptId::Alliance => s.alliance = v.into(), OptId::Camera => s.camera = v.into(), OptId::Fov => s.fov = v.parse().unwrap_or(55),
        OptId::Graphics => s.graphics = v.into(), OptId::Fullscreen => s.fullscreen = v == "on", OptId::Vsync => s.vsync = v == "on", OptId::Fps => s.fps = v == "on",
    }
}

fn opt_desc(id: OptId, s: &Settings) -> String {
    match id {
        OptId::Alliance => "Which ALLIANCE you drive for: you start behind its starting line, its CORAL STATIONS and PROCESSOR yours.".into(),
        OptId::Camera => "The camera a match starts with. Change it any time in a match with D-pad left (V); right stick click (T) turns it around.".into(),
        OptId::Fov => "How wide the camera sees (vertical field of view).".into(),
        OptId::Graphics => match s.graphics.as_str() {
            "high" => "High: sharp shadows (a 4096 shadow map) and 4x anti-aliasing.",
            "medium" => "Medium: shadows (a 2048 shadow map) and 2x anti-aliasing.",
            _ => "Low: no shadows or anti-aliasing, for slower PCs.",
        }.into(),
        OptId::Fullscreen => "Fill the screen (borderless), or play in a window.".into(),
        OptId::Vsync => "Frames in step with the display (no tearing), or as fast as the PC can draw them.".into(),
        OptId::Fps => "The frame rate and frame time in the bottom right corner.".into(),
    }
}

/// a few short values side by side; longer lists get a stepper
fn segmented(id: OptId) -> bool {
    let vals = opt_values(id);
    vals.len() <= 4 && vals.iter().map(|v| v.1.chars().count() + 3).sum::<usize>() <= 30
}

fn cycle(id: OptId, s: &mut Settings, dir: i32) {
    let vals = opt_values(id);
    let cur = opt_get(id, s);
    let i = vals.iter().position(|v| v.0 == cur).unwrap_or(0) as i32;
    let n = vals.len() as i32;
    let j = ((i + dir) % n + n) % n;
    opt_set(id, s, &vals[j as usize].0);
}

// ------------------------------------------------------------------ plugin
pub struct MenuPlugin;

impl Plugin for MenuPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Menu>()
            .init_resource::<Acts>()
            .add_systems(Startup, shot_page)
            .add_systems(OnEnter(Screen::Menu), |mut m: ResMut<Menu>| m.dirty = true)
            .add_systems(OnExit(Screen::Menu), despawn_menu)
            .add_systems(Update, (input, apply_acts, rebuild, foot_status).chain().run_if(in_state(Screen::Menu)));
    }
}

/// REEF_SHELL=match / settings / controls: open that page, for a screenshot
fn shot_page(mut menu: ResMut<Menu>, mut controls: ResMut<ControlsOpen>) {
    match super::shot_screen().as_deref() {
        Some("match") => menu.page = Page::Match,
        Some("settings") => menu.page = Page::Settings,
        Some("controls") => controls.0 = true,
        _ => {}
    }
}

#[derive(Component)]
struct MenuRoot;
#[derive(Component)]
struct Focus(usize);
#[derive(Component)]
struct Click(Act);
#[derive(Component)]
struct FootStatus;

/// What the mouse asked for this frame
#[derive(Resource, Default)]
struct Acts(Vec<Act>);

fn despawn_menu(mut commands: Commands, q: Query<Entity, With<MenuRoot>>) {
    for e in &q { commands.entity(e).despawn(); }
}

#[allow(clippy::too_many_arguments)]
fn input(
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    time: Res<Time>,
    mut rep: Local<NavRepeat>,
    mut menu: ResMut<Menu>,
    mut settings: ResMut<Settings>,
    mut acts: ResMut<Acts>,
    controls: Res<ControlsOpen>,
    loading: Option<Res<super::loading::Loading>>,
    upd: Res<UpdateStatus>,
) {
    let nav = read_nav(&keys, &pads, &mut rep, time.delta_secs());
    // (and not on the press that closed the Controls, nor under the loading screen)
    if controls.0 || controls.is_changed() || loading.is_some() { return }
    let f = focusables(menu.page, upd.ready().is_some());
    let n = f.len();
    if nav.up && menu.focus > 0 { menu.focus -= 1; menu.dirty = true; }
    if nav.down && menu.focus + 1 < n { menu.focus += 1; menu.dirty = true; }
    let cur = f.get(menu.focus.min(n.saturating_sub(1))).copied();
    let dir = nav.right as i32 - nav.left as i32;
    if dir != 0 {
        match cur {
            Some(Item::Robot) => acts.0.push(Act::StepRobot(dir)),
            Some(Item::Opt(id)) => { cycle(id, &mut settings, dir); settings.save(); menu.dirty = true; }
            Some(Item::Btn { half: true, .. }) => {
                let j = menu.focus as i32 + dir;
                if j >= 0 && (j as usize) < n && matches!(f[j as usize], Item::Btn { half: true, .. }) { menu.focus = j as usize; menu.dirty = true; }
            }
            _ => {}
        }
    }
    if nav.ok {
        match cur {
            Some(Item::Robot) => { menu.focus += 1; menu.dirty = true; }
            Some(Item::Opt(id)) => acts.0.push(Act::Step(id, 1)),
            Some(Item::Btn { act, .. }) => acts.0.push(act),
            _ => {}
        }
    }
    if nav.back && menu.page != Page::Home {
        let from = menu.page;
        open(&mut menu, Page::Home);
        // (back on the button that opened it)
        menu.focus = if from == Page::Settings { 2 } else { 0 };
    }
}

fn open(menu: &mut Menu, page: Page) {
    menu.page = page;
    menu.focus = 0;
    menu.dirty = true;
}

#[allow(clippy::too_many_arguments)]
fn apply_acts(
    mut acts: ResMut<Acts>,
    mut menu: ResMut<Menu>,
    mut settings: ResMut<Settings>,
    mut controls: ResMut<ControlsOpen>,
    mut exit: MessageWriter<AppExit>,
    mut next_screen: ResMut<NextState<Screen>>,
    (mut switch, mut setup, mut rig, upd): (ResMut<crate::Switch>, ResMut<MatchSetup>, ResMut<Rig>, Res<UpdateStatus>),
) {
    let all = sim::robots::ALL;
    for a in std::mem::take(&mut acts.0) {
        match a {
            Act::Open(p) => open(&mut menu, p),
            Act::Start => {
                // (the match starts over with your robot, on your alliance, from your camera)
                *setup = MatchSetup { alliance: settings.alliance(), wait: false };
                switch.0 = Some(settings.robot_key());
                rig.mode = settings.camera_mode();
                rig.flip = false;
                rig.snap = true;
                next_screen.set(Screen::Playing);
            }
            Act::Controls => controls.0 = true,
            Act::Quit => { exit.write(AppExit::Success); }
            Act::Update => super::update::apply(&upd),
            Act::StepRobot(d) => {
                let n = all.len() as i32;
                let i = all.iter().position(|r| r.0 == settings.robot).unwrap_or(0) as i32;
                settings.robot = all[(((i + d) % n + n) % n) as usize].0.into();
                settings.save();
                menu.dirty = true;
            }
            Act::SetRobot(i) => { settings.robot = all[i].0.into(); settings.save(); menu.dirty = true; }
            Act::Step(id, d) => { cycle(id, &mut settings, d); settings.save(); menu.dirty = true; }
            Act::Set(id, j) => {
                if let Some(v) = opt_values(id).get(j) { opt_set(id, &mut settings, &v.0); settings.save(); }
                menu.dirty = true;
            }
        }
    }
}

fn on_click(mut ev: On<PointerClick>, q: Query<&Click>, mut acts: ResMut<Acts>) {
    if let Ok(c) = q.get(ev.entity) {
        acts.0.push(c.0);
        ev.propagate(false);
    }
}

fn on_over(ev: On<PointerOver>, q: Query<&Focus>, mut menu: ResMut<Menu>) {
    if let Ok(f) = q.get(ev.entity) {
        if menu.focus != f.0 { menu.focus = f.0; menu.dirty = true; }
    }
}

fn team_line(key: &str) -> String {
    sim::robots::ALL.iter().find(|r| r.0 == key).map(|r| format!("{} {}", r.0, r.1)).unwrap_or_default()
}

/// the line under the page about what's focused
fn describe(item: Option<Item>, s: &Settings) -> String {
    match item {
        Some(Item::Robot) => "Your robot. ←/→ (or the arrows) step through them; click any team to jump to it. To change it in a match: pause, Main menu.".into(),
        Some(Item::Opt(id)) => opt_desc(id, s),
        Some(Item::Btn { act: Act::Open(Page::Match), .. }) => format!("A match with the field to yourself: {} on the {} ALLIANCE. Choose your robot and alliance next.", team_line(&s.robot), s.alliance.to_uppercase()),
        Some(Item::Btn { act: Act::Start, .. }) => format!("{} on the {} ALLIANCE, field to yourself. AUTO starts at once.", team_line(&s.robot), s.alliance.to_uppercase()),
        Some(Item::Btn { act: Act::Controls, .. }) => "The controller and keyboard controls.".into(),
        Some(Item::Btn { act: Act::Open(Page::Settings), .. }) => "Graphics, the window and the camera. Saved as you change them.".into(),
        Some(Item::Btn { act: Act::Update, .. }) => "Close the game, install the update and start it again (it installs by itself next time you start the game, too).".into(),
        Some(Item::Btn { act: Act::Quit, .. }) => "Close the game. A downloaded update installs the next time you start it.".into(),
        _ => String::new(),
    }
}

// ------------------------------------------------------------------ drawing
fn rebuild(
    mut commands: Commands,
    mut menu: ResMut<Menu>,
    settings: Res<Settings>,
    fonts: Res<Fonts>,
    upd: Res<UpdateStatus>,
    roots: Query<Entity, With<MenuRoot>>,
    mut had_update: Local<bool>,
) {
    let ready = upd.ready().is_some();
    if ready != *had_update { *had_update = ready; menu.dirty = true; }
    if !menu.dirty { return }
    menu.dirty = false;
    for e in &roots { commands.entity(e).despawn(); }
    let page = menu.page;
    let all = items(page, ready);
    let n = all.iter().filter(|i| !matches!(i, Item::Section(_))).count();
    menu.focus = menu.focus.min(n.saturating_sub(1));
    let focus = menu.focus;
    let cur = focusables(page, ready).get(focus).copied();
    let desc = describe(cur, &settings);
    let f = fonts.clone();
    let width = if page == Page::Home { 620.0 } else { 900.0 };

    commands.spawn((
        MenuRoot,
        Node { width: Val::Percent(100.0), height: Val::Percent(100.0), position_type: PositionType::Absolute, align_items: AlignItems::Center, justify_content: JustifyContent::Center, ..default() },
        BackgroundColor(color::rgba(5, 6, 10, 0.6)),
        GlobalZIndex(10),
    )).with_children(|o| {
        o.spawn((
            Node {
                width: Val::Px(width), max_width: Val::Percent(94.0), max_height: Val::Percent(94.0),
                flex_direction: FlexDirection::Column, padding: UiRect::axes(Val::Px(26.0), Val::Px(22.0)),
                border: UiRect::all(Val::Px(1.0)), border_radius: radius(16.0), ..default()
            },
            BackgroundColor(color::BG), BorderColor::all(color::LINE),
        )).with_children(|b| {
            // title: the brand on the home page, else "‹ Menu  Page"
            if page == Page::Home {
                b.spawn(Node { flex_direction: FlexDirection::Column, row_gap: Val::Px(4.0), margin: UiRect::bottom(Val::Px(16.0)), ..default() })
                    .with_children(|t| {
                        brand(t, &f, 48.0);
                        t.spawn(f.text("FRC REEFSCAPE robot simulator · real mechanisms, physical CORAL and ALGAE · Xbox controller ready", Face::Inter(400), 14.0, color::MUTED));
                    });
            } else {
                b.spawn(Node { flex_direction: FlexDirection::Row, align_items: AlignItems::Center, column_gap: Val::Px(14.0), margin: UiRect::bottom(Val::Px(12.0)), ..default() })
                    .with_children(|t| {
                        t.spawn((f.text("‹ Menu", Face::Inter(700), 15.0, color::MUTED), Click(Act::Open(Page::Home)))).observe(on_click);
                        t.spawn(f.text(match page { Page::Match => "Play a match", Page::Settings => "Settings", Page::Home => "" }, Face::Barlow(800), 34.0, color::TEXT));
                    });
            }
            // the page: a two-column grid
            let mut foot = Vec::new();
            b.spawn(Node {
                display: Display::Grid, grid_template_columns: vec![GridTrack::flex(1.0), GridTrack::flex(1.0)],
                column_gap: Val::Px(16.0), row_gap: Val::Px(if page == Page::Home { 10.0 } else { 6.0 }), overflow: Overflow::clip(), ..default()
            }).with_children(|g| {
                let mut fi = 0;
                for it in &all {
                    let idx = if matches!(it, Item::Section(_)) { usize::MAX } else { fi += 1; fi - 1 };
                    let focused = idx == focus;
                    match *it {
                        Item::Section(label) => section(g, &f, label),
                        Item::Robot => picker(g, &f, &settings, focused, idx),
                        Item::Opt(id) => opt_row(g, &f, &settings, id, focused, idx),
                        Item::Btn { label, act, secondary, half, foot: true } => foot.push((label, act, secondary, half, focused, idx)),
                        Item::Btn { label, act, secondary, half, .. } => button(g, &f, label, act, secondary, half, focused, idx),
                    }
                }
            });
            // the footer: what's focused, then START / BACK
            b.spawn(Node { flex_direction: FlexDirection::Column, border: UiRect::top(Val::Px(1.0)), padding: UiRect::top(Val::Px(10.0)), margin: UiRect::top(Val::Px(12.0)), ..default() })
                .insert(BorderColor::all(color::LINE))
                .with_children(|a| {
                    a.spawn((Node { min_height: Val::Px(36.0), padding: UiRect::bottom(Val::Px(8.0)), ..default() },)).with_children(|d| {
                        d.spawn(f.text(desc, Face::Inter(400), 13.0, color::TEXT));
                    });
                    if !foot.is_empty() {
                        a.spawn(Node { display: Display::Grid, grid_template_columns: vec![GridTrack::flex(1.0), GridTrack::px(200.0)], column_gap: Val::Px(10.0), ..default() })
                            .with_children(|r| {
                                for (label, act, secondary, _, focused, idx) in foot {
                                    // (BACK alone in the footer takes the whole row)
                                    button(r, &f, label, act, secondary, page == Page::Match, focused, idx);
                                }
                            });
                    }
                    a.spawn((f.text("", Face::Inter(400), 13.0, color::MUTED), Node { margin: UiRect::top(Val::Px(10.0)), ..default() }, FootStatus));
                });
        });
    });
}

fn foot_status(mut q: Query<&mut Text, With<FootStatus>>, pads: Query<&Name, With<Gamepad>>, upd: Res<UpdateStatus>) {
    // (every controller Windows reports: one Xbox controller can show up as more than one device)
    let names: Vec<String> = pads.iter().map(|n| n.to_string()).collect();
    let pad = if names.is_empty() { "Press any button on your Xbox controller to connect it (keyboard works too)".into() }
        else if names.len() == 1 { format!("Controller connected: {}", names[0]) }
        else { format!("{} controllers connected: {}", names.len(), names.join(", ")) };
    let u = upd.text();
    let s = if u.is_empty() { pad } else { format!("{pad} · {u}") };
    for mut t in &mut q { if t.0 != s { t.0 = s.clone(); } }
}

fn section(g: &mut ChildSpawnerCommands, f: &Fonts, label: &str) {
    g.spawn((
        Node { grid_column: GridPlacement::span(2), border: UiRect::bottom(Val::Px(1.0)), padding: UiRect::bottom(Val::Px(3.0)), margin: UiRect::top(Val::Px(10.0)), ..default() },
        BorderColor::all(color::LINE),
    )).with_children(|s| { s.spawn(f.text(label.to_uppercase(), Face::Barlow(700), 15.0, color::MUTED)); });
}

/// a button: the main one in the accent, the rest dark
#[allow(clippy::too_many_arguments)]
fn button(g: &mut ChildSpawnerCommands, f: &Fonts, label: &str, act: Act, secondary: bool, half: bool, focused: bool, idx: usize) {
    // (a half button takes one of the page's two columns; the footer's grid has a column each)
    let span = if half { 1 } else { 2 };
    let (bg, fg, size) = if secondary { (color::tint(0.08), color::TEXT, 18.0) } else { (color::ACCENT, color::DARK, 26.0) };
    g.spawn((
        Node { grid_column: GridPlacement::span(span), justify_content: JustifyContent::Center, align_items: AlignItems::Center, padding: UiRect::all(Val::Px(if secondary { 12.0 } else { 12.0 })), border: UiRect::all(Val::Px(3.0)), border_radius: radius(10.0), ..default() },
        BackgroundColor(bg), BorderColor::all(if focused { color::tint(0.9) } else { Color::NONE }), Focus(idx), Click(act),
    )).observe(on_over).observe(on_click).with_children(|b| { b.spawn(f.text(label, Face::Barlow(800), size, fg)); });
}

/// an option: its label, and its values as segments or a stepper
fn opt_row(g: &mut ChildSpawnerCommands, f: &Fonts, s: &Settings, id: OptId, focused: bool, idx: usize) {
    let vals = opt_values(id);
    let cur = opt_get(id, s);
    let ci = vals.iter().position(|v| v.0 == cur).unwrap_or(0);
    g.spawn((
        Node { flex_direction: FlexDirection::Row, align_items: AlignItems::Center, justify_content: JustifyContent::SpaceBetween, column_gap: Val::Px(10.0), min_height: Val::Px(46.0), padding: UiRect::new(Val::Px(12.0), Val::Px(8.0), Val::Px(6.0), Val::Px(6.0)), border: UiRect::all(Val::Px(1.0)), border_radius: radius(8.0), ..default() },
        BackgroundColor(if focused { color::over(47, 111, 240, 0.12) } else { color::tint(0.03) }),
        BorderColor::all(if focused { color::BLUE } else { Color::NONE }), Focus(idx),
    )).observe(on_over).with_children(|o| {
        o.spawn(f.text(opt_label(id), Face::Inter(400), 13.0, color::MUTED));
        if segmented(id) {
            o.spawn((Node { flex_direction: FlexDirection::Row, padding: UiRect::all(Val::Px(2.0)), column_gap: Val::Px(2.0), border: UiRect::all(Val::Px(1.0)), border_radius: radius(8.0), ..default() }, BackgroundColor(color::over(0, 0, 0, 0.28)), BorderColor::all(color::LINE)))
                .with_children(|sg| {
                    for (j, (v, label)) in vals.iter().enumerate() {
                        let on = j == ci;
                        let (bg, fg) = match (on, v.as_str()) {
                            (true, "blue") => (color::BLUE, Color::WHITE),
                            (true, "red") => (color::RED, Color::WHITE),
                            (true, _) => (color::tint(0.9), color::DARK),
                            _ => (Color::NONE, color::MUTED),
                        };
                        sg.spawn((Node { padding: UiRect::axes(Val::Px(12.0), Val::Px(6.0)), border_radius: radius(6.0), ..default() }, BackgroundColor(bg), Click(Act::Set(id, j))))
                            .observe(on_click)
                            .with_children(|t| { t.spawn(f.text(label.clone(), Face::Inter(600), 13.5, fg)); });
                    }
                });
        } else {
            stepper(o, f, &vals[ci].1, Act::Step(id, -1), Act::Step(id, 1));
        }
    });
}

/// ‹ value ›
fn stepper(o: &mut ChildSpawnerCommands, f: &Fonts, value: &str, prev: Act, next: Act) {
    o.spawn(Node { display: Display::Grid, grid_template_columns: vec![GridTrack::px(32.0), GridTrack::flex(1.0), GridTrack::px(32.0)], align_items: AlignItems::Center, column_gap: Val::Px(4.0), width: Val::Px(220.0), max_width: Val::Percent(64.0), ..default() })
        .with_children(|st| {
            let arrow = |st: &mut ChildSpawnerCommands, glyph: &str, act: Act| {
                st.spawn((Node { height: Val::Px(32.0), justify_content: JustifyContent::Center, align_items: AlignItems::Center, border: UiRect::all(Val::Px(1.0)), border_radius: radius(7.0), ..default() }, BackgroundColor(color::tint(0.08)), BorderColor::all(color::LINE), Click(act)))
                    .observe(on_click).with_children(|a| { a.spawn(f.text(glyph, Face::Inter(600), 20.0, color::TEXT)); });
            };
            arrow(st, "‹", prev);
            st.spawn((Node { justify_content: JustifyContent::Center, padding: UiRect::all(Val::Px(6.0)), overflow: Overflow::clip(), ..default() }, Click(next)))
                .observe(on_click)
                .with_children(|t| { t.spawn((f.text(value, Face::Inter(600), 14.0, color::TEXT), TextLayout::no_wrap())); });
            arrow(st, "›", next);
        });
}

/// the robot's card between big arrows, and every robot in a strip under it
fn picker(g: &mut ChildSpawnerCommands, f: &Fonts, s: &Settings, focused: bool, idx: usize) {
    let all = sim::robots::ALL;
    let n = all.iter().position(|x| x.0 == s.robot).unwrap_or(0);
    let (team, team_name, robot_name) = all[n];
    g.spawn((
        Node { grid_column: GridPlacement::span(2), flex_direction: FlexDirection::Column, padding: UiRect::all(Val::Px(8.0)), border: UiRect::all(Val::Px(1.0)), border_radius: radius(14.0), ..default() },
        BackgroundColor(color::tint(0.02)), BorderColor::all(if focused { color::BLUE } else { color::LINE }), Focus(idx),
    )).observe(on_over).with_children(|p| {
        p.spawn(Node { display: Display::Grid, grid_template_columns: vec![GridTrack::px(48.0), GridTrack::flex(1.0), GridTrack::px(48.0)], column_gap: Val::Px(8.0), ..default() })
            .with_children(|m| {
                let arrow = |m: &mut ChildSpawnerCommands, glyph: &str, act: Act| {
                    m.spawn((Node { justify_content: JustifyContent::Center, align_items: AlignItems::Center, border: UiRect::all(Val::Px(1.0)), border_radius: radius(10.0), ..default() }, BackgroundColor(color::tint(0.06)), BorderColor::all(color::LINE), Click(act)))
                        .observe(on_click).with_children(|a| { a.spawn(f.text(glyph, Face::Inter(300), 40.0, color::TEXT)); });
                };
                arrow(m, "‹", Act::StepRobot(-1));
                // the card
                m.spawn((Node { flex_direction: FlexDirection::Column, min_height: Val::Px(150.0), padding: UiRect::axes(Val::Px(16.0), Val::Px(12.0)), border: UiRect::all(Val::Px(2.0)), border_radius: radius(12.0), ..default() }, BackgroundColor(color::accent(0.06)), BorderColor::all(color::accent(0.55))))
                    .with_children(|c| {
                        c.spawn(Node { flex_direction: FlexDirection::Row, align_items: AlignItems::Center, column_gap: Val::Px(14.0), ..default() }).with_children(|h| {
                            h.spawn(f.text(team, Face::Barlow(800), 52.0, color::TEXT));
                            h.spawn(Node { flex_direction: FlexDirection::Column, flex_grow: 1.0, row_gap: Val::Px(4.0), ..default() }).with_children(|t| {
                                t.spawn(f.text(format!("{team_name} · {robot_name}"), Face::Inter(600), 16.0, color::TEXT));
                                t.spawn(Node { flex_direction: FlexDirection::Row, column_gap: Val::Px(6.0), flex_wrap: FlexWrap::Wrap, ..default() }).with_children(|tg| {
                                    for k in tags(team) { tag(tg, f, k, color::tint(0.1), color::TEXT); }
                                    tag(tg, f, "FULL PHYSICS", color::over(55, 214, 122, 0.18), color::over(0x9f, 0xf0, 0xc0, 1.0));
                                });
                            });
                            h.spawn(f.text(format!("{} / {}", n + 1, all.len()), Face::Inter(600), 12.5, color::MUTED));
                        });
                        c.spawn((Node { margin: UiRect::top(Val::Px(10.0)), ..default() },)).with_children(|d| {
                            d.spawn(f.text(blurb(team), Face::Inter(400), 13.0, color::MUTED));
                        });
                    });
                arrow(m, "›", Act::StepRobot(1));
            });
        // every robot
        p.spawn(Node { flex_direction: FlexDirection::Row, justify_content: JustifyContent::Center, column_gap: Val::Px(6.0), margin: UiRect::top(Val::Px(8.0)), padding: UiRect::all(Val::Px(2.0)), ..default() })
            .with_children(|strip| {
                for (i, q) in all.iter().enumerate() {
                    let sel = i == n;
                    strip.spawn((
                        Node { width: Val::Px(120.0), flex_direction: FlexDirection::Column, align_items: AlignItems::Center, padding: UiRect::axes(Val::Px(8.0), Val::Px(6.0)), border: UiRect::all(Val::Px(2.0)), border_radius: radius(9.0), ..default() },
                        BackgroundColor(if sel { color::accent(0.14) } else { color::tint(0.03) }),
                        BorderColor::all(if sel { color::ACCENT } else { color::LINE }), Click(Act::SetRobot(i)),
                    )).observe(on_click).with_children(|c| {
                        c.spawn(f.text(q.0, Face::Barlow(800), 22.0, color::TEXT));
                        c.spawn((f.text(q.1, Face::Inter(400), 10.5, if sel { color::TEXT } else { color::MUTED }), TextLayout::no_wrap()));
                        c.spawn((f.text(format!("F{}", i + 1), Face::Inter(600), 9.5, color::MUTED), Node { position_type: PositionType::Absolute, top: Val::Px(3.0), right: Val::Px(6.0), ..default() }));
                    });
                }
            });
    });
}

fn tag(p: &mut ChildSpawnerCommands, f: &Fonts, label: &str, bg: Color, fg: Color) {
    p.spawn((Node { padding: UiRect::axes(Val::Px(8.0), Val::Px(2.0)), border_radius: radius(99.0), ..default() }, BackgroundColor(bg)))
        .with_children(|t| { t.spawn(f.text(label, Face::Inter(700), 11.0, fg)); });
}
