# Reefscape sim: design

A native (Rust, Bevy, Rapier) simulator of an FRC REEFSCAPE-style match, built on what
rebuilt-sim-native taught: the robots are their real mechanisms, and the game pieces are physical
bodies that those mechanisms move. **Nothing teleports.** If a robot only works when a piece is
moved by code, the robot isn't modeled right yet.

## Physics rules

- **Game pieces** are rigid bodies, an ALGAE's contacts soft: CORAL is a hollow PVC tube (4.5 in OD,
  4 in ID, 11 7/8 in long, ~0.65 kg), built from wall segments so a BRANCH really goes inside it;
  ALGAE is a 16.25 in rubber playground ball (~1.01 kg) inflated soft (~0.3 psi): it flattens where
  it's pressed, its air its stiffness, its rubber losing some of each squash (crates/sim/src/algae.rs).
- **Mechanisms** (elevator stages, arms, wrists, intake pivots, funnels) are bodies that follow their
  motors: each joint moves toward its target no faster than its motor and gearing allow, and its
  parts are colliders that pieces meet.
- **Every roller is modeled**: a roller is a collider whose surface moves (Rapier's contact hook
  sets the contact's tangent velocity to the roller's surface speed), so a piece is pulled in and
  pushed out by friction and contact. Intakes, handoffs, indexers and end effectors are chains of
  these. A roller a robot gives a motor (`Roller::motor`: Kraken X60/X44, NEO, NEO
  550, NEO Vortex, Falcon 500, Minion, from their datasheets, with its gearing, count and its
  controller's stator and supply current limits) turns as that DC motor does: free speed at its
  volts, slowing under what its rollers grip until it stalls, and its code reads its speed and
  currents (`Io::load`), as a team's code detects a held piece by its roller slowing. A roller
  without one runs at its set speed whatever the load.
- **A gripper's hold is the sum of its wheels** (`Hold`, crates/sim/src/robot.rs). Compliant wheels
  squeezing a piece hold it through an arm's full swing; rigid rollers on a moving link, touching it
  at points, can't, and a robot slowed down until they could isn't the robot. So once a piece is in
  among a gripper's wheels (touching them, in line with them, and them not putting one out), that
  gripper's own parts stop colliding with it and one push each step stands for all of them: the
  piece is carried with the gripper, rolled along its wheels at their surface speed, and drawn onto
  their line, with no more force than the wheels could give. Along them that's their grip (past it
  they slip); across them, their squeeze (past it the piece is pulled out and let go). A ball they
  squeeze springs back out as they let it. Everything else still meets the piece by contact, the
  wheels' motor turns against what moving it takes (and stalls on a ball pulled onto its stop, as
  the real one does), and where the wheels end it's let go, moving as it was. It's taken where it
  is: nothing jumps. Wheels rolling a piece in off the carpet reach it a little ahead of where
  they could hold one up, and an intake whose wheels turn a CORAL lying across its mouth end first
  (2910's) turns it, at the rate they would, before it goes in. An indexer's wheels hold the same
  way, and give the piece up to whatever takes it from them: the end effector's wheels, or a cup.
  Up to the wheels, and from them on, a piece moves by contact alone.
- **A cup holds what its lip is on, and no harder than a cup could.** A vacuum cup (1690's) seals
  only once its lip is on a piece, and holds it where it is against it. Its link can't force the
  piece it carries into anything: forced more than 6 mm off its place on the cup (pressed on the
  robot's own tray, a BRANCH, the PROCESSOR's frame) the mechanism stalls, as any other does
  rather than crush a piece, and past 3 cm the cup has lost it. Sealed from where the engine first
  sees the pair coming together (2 cm apart), with the wand still on its way down, every CORAL
  taken was driven into the tray, and now and then one was shot out hard enough to throw the
  robot across the field.
- **Friction is by what the two surfaces are** (crates/sim/src/materials.rs). Every surface a piece
  can touch says what it's made of (aluminium, polycarbonate, HDPE, painted steel, carpet, bumper
  fabric, compliant wheels by their durometer, silicone, squish wheels, a vacuum cup's lip and so
  on), and a contact with a piece takes that pair's coefficient from a table whose every value
  names its source or says it's an estimate: the ALGAE's soft rubber is sticky on almost
  everything, the CORAL's hard PVC slides on almost everything. Contacts with no piece in them
  keep the engine's own.
- **No collision hull has a face of more than four corners.** The engine's contact code uses only a
  face's first four, so a CORAL on the REEF's hexagonal base sank 2 cm into it; such hulls are cut
  into hulls of quads for rigid contacts and kept whole for the ALGAE's soft ones.
- **An ALGAE wraps what presses it**: on a roller, pipe or edge its skin lies round the part's
  curve (as far as the part's inside the ball, to its sides, and no further than an edge's faces);
  pressed on evenly all along that arc, its friction there sums, round the part, to the same as a
  flat patch's (the two sides' radial pulls cancel, so a driven roller pulls a ball into a gap only
  as its contact angle allows: mu over the cotangent of the angle off the pull), and along the
  part to more (the arc over its chord): the wrapped skin grips a roller harder against sliding
  along it. A thin plate or a hull's edge is as narrow as it is.
- **Sensors** are what the teams' code reads (beam breaks, current spikes): a geometric check that a
  piece is in a zone, never a shortcut that moves it.
- **Human players** add CORAL from their supply by dropping it into the CORAL STATION's chute; it
  slides down the 55-degree chute and out of the opening like the real one.
- **Scoring** is judged from where the pieces physically are, as the referees and FMS do.

## Field

From the 2025 game manual (section 5) and WPILib's welded-field AprilTag layout
(assets/apriltags-2025.json): 17.548 m x 8.052 m; REEFs centered 12 ft from each ALLIANCE WALL
(blue at x = 4.489 m), 65.5 in across flats; BRANCH pipes 1-1/4 in steel, 13 in apart on a face;
L2 and L3 angled up 35 degrees with tips at 31 7/8 in and 47 5/8 in, L4 vertical to 72 in, L1 trough
front edge at 18 in; CORAL STATION opening 6 ft 4 in x 7 in at 37 1/2 in, 55-degree chute; PROCESSOR
opening 28 x 20 in at 7 in; BARGE 29 ft 2 in x 3 ft 8 in x 8 ft 5 in, truss at 5 ft 2 in, CAGES 2 ft x
7 3/8 in at 3 ft 5 1/2 in, 7 ft 3/8 in and 10 ft 7 3/8 in from mid-field, NET low point 6 ft 4 in;
CORAL MARKS 48 in from the ALLIANCE WALL at 86.5, 158.5 and 230.5 in.

World frame: x along the field (blue wall at -L/2), y up, z across (field y = 0 at z = +W/2).

## Controls (the user's spec)

Driving as in MoSimulator / FRSim (left stick translate field-relative, right stick rotate), plus:

| Input | Action |
| --- | --- |
| LB / RB | Auto-align to the nearest REEF face's left / right BRANCH (left and right as the camera sees it) |
| Y | L4 (holding ALGAE: BARGE / NET) |
| X | L3 (no CORAL: takes the REEF's ALGAE) |
| B | L2 (no CORAL: takes the REEF's ALGAE) |
| A | L1 (holding ALGAE: PROCESSOR) |
| RT | Score |
| LT | Intake (CORAL or ALGAE, by the mode) |
| D-pad up / down | CORAL mode / ALGAE mode |
| D-pad left | Cycle the camera |
| Left stick press | Climb |
| Right stick press | Swap the camera's orientation |
| Select (View) | Pause menu (resume, restart, controls, main menu: where the robot is chosen) |
| Start (Menu) / Enter | Start the match (robots disabled until then); once it's over, start it over with the same robot. While it's on, Enter starts it over, and so does Menu held 1 s |

Robots built for it can take a CORAL while holding an ALGAE. With no CORAL, X and B do the same
thing: the robot takes the ALGAE off the face in front at the level that face has it, which a
team's code knows from the face's tag.

Start (Menu) and Select (View) aren't in the original spec; the user chose them: Menu starts the match and
restarts it (held a second while it's on, so a brush of it doesn't throw a match away), View opens the
pause menu, where Main menu leads to choosing a robot.

Menu and pause bindings (on top of the table, only where they're free):

| Input | Action |
| --- | --- |
| Esc (keyboard) / Select (View) | Pause: Resume, Restart match, Controls, Main menu |
| In a menu: D-pad / left stick, arrows / WASD | Move; left / right change a setting or the robot |
| In a menu: A / Enter / Space | Choose |
| In a menu: B / Esc / Backspace | Back (in the pause menu: resume; View resumes too) |
| Mouse | Hover focuses, click acts |

## The game around the match

From rebuilt-sim-native's shell (crates/app/src/shell):

- **Loading screen** at launch while every robot's CAD models (all of them, so a robot switched to
  later is drawn at once), the scene's models and the fonts load, with the update check's status and
  the credits. Any key skips the rest of it once everything's in.
- **Main menu**: PLAY MATCH (choose your robot, 2910 / 5940 / 1678 / 1690, your ALLIANCE and the
  starting camera, then START MATCH: AUTO starts at once), CONTROLS, SETTINGS, QUIT, and RESTART TO
  UPDATE once an update's downloaded. Behind it the field, your robot waiting in PRE-MATCH.
- **Pause menu** (the physics stops): Resume, Restart match, Controls, Main menu.
- **Settings**, saved as they change to settings.json (`%APPDATA%\ReefscapeSim` on Windows,
  `~/.config/reefscape-sim` elsewhere), with the robot and ALLIANCE last chosen: the graphics preset
  (High: 4096 shadow map, 4x MSAA; Medium: 2048, 2x; Low: no shadows or anti-aliasing), fullscreen,
  vsync, an FPS readout, the starting camera and its field of view. (There's no audio yet, so no
  volume.)
- **Updates**: an installed release checks this repository's latest GitHub release at launch, in the
  background, downloads a newer one and installs it on the next start (README.md, "CI and
  releases"). Nothing happens in a development build or offline.

For headless checks (crates/app/src/shot.rs) the shell stays out of the way when REEF_SHOT,
REEF_SCRIPT or REEF_START is set: straight to the match, as before it. REEF_SHELL=loading / home /
match / settings / controls / pause shows one of its screens for a screenshot (REEF_SETTINGS=<file>
keeps the screenshot's settings out of yours).

AUTO is driven by hand for now, with the same controls as TELEOP (pieces scored in it count at AUTO's
values, and LEAVE is judged at its end): until each robot has its team's autos, the 15 s are yours.

## Cameras

As REBUILT's (D-pad left / V cycles them; the right stick's click / T turns the view round 180°,
the same shot from the other side of your robot, and the drive turns with it):

- **Driver Station**: your eyes at the glass of your DRIVER STATION (DS 2, the middle one; each is
  72 in wide, 3 across the wall between the CORAL STATIONS), turning to follow your robot. Driving is
  field-centric, as a real driver's: up is always straight downfield, away from your ALLIANCE WALL.
  Turned round: from straight across the field, behind the other wall.
- **Follow** (behind and above your robot, toward your wall), **Robot Chase** (behind it as it
  faces), **Overhead** (the whole field, downfield up the screen), **Broadcast** (high on the long
  side). In these, up drives away from the camera, toward your robot (Overhead: up the screen).

When an end's solid part (the DRIVER STATIONS' diamond plate under their glass, the CORAL STATIONS)
is about to come between the camera and your robot, that whole end fades out over a short ramp, so
it's gone before it would hide your robot. The BARGE's trusses and a REEF's solid base fade to a
ghost the same way when they're in the way.

## HUD

A scoreboard at the top: each alliance's score with how it's made up (CORAL on L1-L4, ALGAE in the
NET and the PROCESSOR, LEAVE, BARGE), and between them the period (PRE-MATCH, AUTO, TELEOP, FINAL)
and the time left in it, amber in the last 20 s (the endgame). At the bottom left, your robot: its
team and name, the F1-F4 picks with yours lit, CORAL / ALGAE mode, the level it's set to (holding an
ALGAE, L4 is the NET and L1 the PROCESSOR) and what it holds. Before the match and after it, a banner
says how to start it, or the result.

## Human player feeding

The human player drops a CORAL into the chute when the robot at that station wants one: it's
intaking near the station, or it's driving toward the station without a CORAL. One at a time, with a
short reach-and-drop delay, so a robot that sits there and intakes gets a steady feed and nothing
piles up in the chute.

## Robots (first set)

2910 Jack in the Bot (Spectre), 5940 BREAD (Taiyaki), 1678 Citrus Circuits, 1690 Orbit: each from its
team's published CAD, binder and code where public, mechanism by mechanism.

Each is drawn from its team's public 2025 CAD (STEP export, tessellated with normals from the true
surfaces so curved parts shade smoothly, decimated, split by moving part; tools/cad). The physics follows the same CAD where the CAD can be read with confidence: joints,
pivots, elevator travel, wheel and roller positions and sizes. Where it can't, it's a stated
heuristic: 1678's end effector and the 1678/1690 intakes' roller layout (5940's), and a belt-driven
far side standing in for 5940's plate. Wheel compliance follows the wheel type: stars, whose spokes
bend, are far softer than a compliant wheel of the same durometer. 1690's wand holds a CORAL by
suction: a cup that's switched on holds what it touches until switched off.
