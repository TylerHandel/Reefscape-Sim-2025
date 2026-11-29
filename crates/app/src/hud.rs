//! The HUD: a scoreboard at the top (each alliance's score and how it's made up: CORAL on each level,
//! ALGAE in the NET and the PROCESSOR, LEAVE and BARGE points; the period and the time left in it),
//! your robot at the bottom left (which one, the others F1-F4 picks, its mode, the level it's set to
//! and what it holds), and a banner before the match (Enter / START begins it) and after it (the
//! result; Enter / START plays again).

use bevy::prelude::*;
use sim::world::{Phase, AUTO, TELEOP};

use crate::controls::Modes;
use crate::{Sim, You};

pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, spawn).add_systems(Update, update.after(crate::step));
    }
}

/// a piece of text the HUD keeps up to date
#[derive(Component, Clone, Copy, PartialEq)]
enum Slot { Score(usize), Breakdown(usize), Phase, Clock, Robot, State, Banner }
/// one of the robot picks (F1-F4), lit when it's yours
#[derive(Component)]
struct Pick(usize);
#[derive(Component)]
struct BannerBox;

const ALLIANCE: [Color; 2] = [Color::srgba(0.1, 0.25, 0.75, 0.82), Color::srgba(0.75, 0.12, 0.12, 0.82)];
const PANEL: Color = Color::srgba(0.03, 0.03, 0.05, 0.72);
const DIM: Color = Color::srgb(0.62, 0.64, 0.68);
const TEXT: Color = Color::srgb(0.95, 0.95, 0.95);
const LIT: Color = Color::srgb(1.0, 0.82, 0.25);

fn font(size: f32) -> TextFont { TextFont { font_size: bevy::text::FontSize::Px(size), ..default() } }

fn spawn(mut commands: Commands) {
    // the scoreboard, top center: blue, the clock, red
    commands.spawn((Node { position_type: PositionType::Absolute, top: px(10.0), width: percent(100.0), justify_content: JustifyContent::Center, ..default() }, crate::shell::HudRoot)).with_children(|bar| {
        bar.spawn(Node { flex_direction: FlexDirection::Row, align_items: AlignItems::Stretch, column_gap: px(4.0), ..default() }).with_children(|row| {
            side(row, 0);
            row.spawn((Node { flex_direction: FlexDirection::Column, align_items: AlignItems::Center, justify_content: JustifyContent::Center, padding: UiRect::axes(px(16.0), px(4.0)), min_width: px(130.0), border_radius: BorderRadius::all(px(6.0)), ..default() }, BackgroundColor(PANEL))).with_children(|c| {
                c.spawn((Text::new(""), font(14.0), TextColor(DIM), Slot::Phase));
                c.spawn((Text::new(""), font(36.0), TextColor(TEXT), Slot::Clock));
            });
            side(row, 1);
        });
    });
    // your robot, bottom left
    commands.spawn((Node { position_type: PositionType::Absolute, bottom: px(12.0), left: px(12.0), flex_direction: FlexDirection::Column, row_gap: px(3.0), padding: UiRect::axes(px(12.0), px(8.0)), border_radius: BorderRadius::all(px(6.0)), ..default() }, BackgroundColor(PANEL), crate::shell::HudRoot)).with_children(|p| {
        p.spawn((Text::new(""), font(20.0), TextColor(TEXT), Slot::Robot));
        p.spawn((Text::new(""), font(17.0), TextColor(TEXT), Slot::State));
        p.spawn((Text::new(""), font(14.0), TextColor(DIM))).with_children(|t| {
            for (i, r) in sim::robots::ALL.iter().enumerate() {
                t.spawn((TextSpan::new(format!("F{} {}   ", i + 1, r.0)), font(14.0), TextColor(DIM), Pick(i)));
            }
            t.spawn((TextSpan::new("Enter: start or restart   Esc / Menu: pause"), font(14.0), TextColor(DIM)));
        });
    });
    // the banner, center: before the match and after it
    commands.spawn((Node { position_type: PositionType::Absolute, top: percent(34.0), width: percent(100.0), justify_content: JustifyContent::Center, ..default() }, BannerBox, crate::shell::HudRoot)).with_children(|b| {
        b.spawn((Node { padding: UiRect::axes(px(28.0), px(16.0)), border_radius: BorderRadius::all(px(8.0)), ..default() }, BackgroundColor(PANEL))).with_children(|b| {
            b.spawn((Text::new(""), font(28.0), TextColor(TEXT), TextLayout::justify(Justify::Center), Slot::Banner));
        });
    });
}

/// an alliance's side of the scoreboard (0 blue, 1 red): its score, and under it how it's made up
fn side(row: &mut ChildSpawnerCommands, k: usize) {
    let align = if k == 0 { AlignItems::FlexEnd } else { AlignItems::FlexStart };
    row.spawn((Node { flex_direction: FlexDirection::Column, align_items: align, padding: UiRect::axes(px(14.0), px(4.0)), min_width: px(200.0), border_radius: BorderRadius::all(px(6.0)), ..default() }, BackgroundColor(ALLIANCE[k]))).with_children(|s| {
        s.spawn((Text::new(""), font(30.0), TextColor(TEXT), Slot::Score(k)));
        s.spawn((Text::new(""), font(13.0), TextColor(Color::srgb(0.88, 0.9, 0.95)), TextLayout::justify(if k == 0 { Justify::Right } else { Justify::Left }), Slot::Breakdown(k)));
    });
}

fn mmss(t: f32) -> String { let s = t.max(0.0).ceil() as i32; format!("{}:{:02}", s / 60, s % 60) }

fn update(sim: Res<Sim>, you: Res<You>, modes: Res<Modes>, mut texts: Query<(&Slot, &mut Text, &mut TextColor)>, mut picks: Query<(&Pick, &mut TextColor), Without<Slot>>, mut banner: Query<&mut Node, With<BannerBox>>) {
    let w = &sim.0;
    let s = &w.score;
    let (phase, left) = match w.phase {
        Phase::Pre => ("PRE-MATCH", AUTO),
        Phase::Auto => ("AUTO", AUTO - w.clock),
        Phase::Teleop => (if TELEOP - w.clock <= 20.0 { "TELEOP  ENDGAME" } else { "TELEOP" }, TELEOP - w.clock),
        Phase::Done => ("FINAL", 0.0),
    };
    let r = w.robots.get(you.0);
    for (slot, mut t, mut col) in &mut texts {
        let text = match *slot {
            Slot::Score(k) => {
                let pts = if k == 0 { s.blue } else { s.red };
                if k == 0 { format!("BLUE  {pts}") } else { format!("{pts}  RED") }
            }
            Slot::Breakdown(k) => {
                let c = s.coral[k];
                format!("CORAL  L1 {}  L2 {}  L3 {}  L4 {}\nALGAE  NET {}  PROC {}\nLEAVE {}  BARGE {}", c[0], c[1], c[2], c[3], s.algae_net[k], s.algae_processor[k], s.leave[k], s.barge[k])
            }
            Slot::Phase => {
                col.0 = match w.phase { Phase::Auto => Color::srgb(1.0, 0.8, 0.3), Phase::Teleop => Color::srgb(0.5, 0.9, 0.55), _ => DIM };
                phase.into()
            }
            Slot::Clock => {
                // (the last 20 s of TELEOP, the endgame, in amber)
                col.0 = if w.phase == Phase::Teleop && left <= 20.0 { LIT } else { TEXT };
                mmss(left)
            }
            Slot::Robot => match r {
                Some(r) => {
                    let team = sim::robots::ALL.iter().find(|a| a.0 == r.team).map(|a| a.1).unwrap_or("");
                    format!("{} {}  {}", r.team, team, r.name)
                }
                None => String::new(),
            },
            Slot::State => match r {
                Some(r) => {
                    let (c, a) = r.brain.holding();
                    let holding = match (c, a) { (true, true) => "CORAL + ALGAE", (true, false) => "CORAL", (false, true) => "ALGAE", _ => "nothing" };
                    let level = r.brain.level();
                    // (holding an ALGAE, Y is the NET and A the PROCESSOR)
                    let target = match (a, level) { (true, 4) => format!("L{level} / NET"), (true, 1) => format!("L{level} / PROCESSOR"), _ => format!("L{level}") };
                    format!("{} mode   target {}   holding {}", if modes.algae { "ALGAE" } else { "CORAL" }, target, holding)
                }
                None => String::new(),
            },
            Slot::Banner => match w.phase {
                Phase::Pre => "Press Enter / START to begin the match".into(),
                Phase::Done => {
                    let result = if s.blue > s.red { "BLUE wins" } else if s.red > s.blue { "RED wins" } else { "Tie" };
                    format!("MATCH OVER   {result}\nBLUE {}  -  {} RED\nEnter / START to play again", s.blue, s.red)
                }
                _ => String::new(),
            },
        };
        if t.0 != text { t.0 = text; }
    }
    let mine = r.and_then(|r| sim::robots::ALL.iter().position(|a| a.0 == r.team));
    for (p, mut col) in &mut picks { col.0 = if Some(p.0) == mine { LIT } else { DIM }; }
    let show = matches!(w.phase, Phase::Pre | Phase::Done);
    for mut n in &mut banner { let d = if show { Display::Flex } else { Display::None }; if n.display != d { n.display = d; } }
}
