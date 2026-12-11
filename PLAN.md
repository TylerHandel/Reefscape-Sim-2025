# Reefscape: what to improve, and how

An analysis from 10 December 2026: where the game stands, how each robot compares with the real
one, what the REBUILT game does well that this one should take, and an order of work.

It was made by reading both games' code and docs, each team's published code, and what the teams
themselves wrote about their robots (links at the end). Only three short timing runs were
simulated. Videos weren't watched; where a fact comes from a forum post it says so.

## In short

1. **The weak point is how robots hold pieces.** A held CORAL or ALGAE stays in a gripper only by
   friction on its wheel contacts, solved by the general physics engine. That is why pieces fall
   out at real arm speeds, why results shift every time the shared physics changes, and why
   checking a change takes hundreds of runs. 1690 is the exception: its suction cup holds a piece
   with a joint, and it is the only robot near 100% at everything.
2. **The fix: every gripper holds the way the suction cup does, limited by what its wheels could
   really hold.** A piece still has to be driven into the gripper by the rollers. Once it's
   seated, a joint carries it, as strong as the real grip and no stronger, and the rollers still
   drive it in and out (section 2).
3. **Each robot differs from the real one in a few specific ways** (section 3). The largest: 1678
   really grips a CORAL from the inside; 2910's two funnel wheels are deliberately different and
   the sim's are identical; 5940 scores L1 from its intake; 1690 drops an ALGAE into the NET from
   a standstill; and no robot climbs.
4. **REBUILT is a game; Reefscape is one robot on a field.** It has no other robots, AI drivers,
   autos, climbing, fouls, ranking points, sound or campaign. REBUILT has all of these, and its
   campaign logic can be reused as it is (section 4).
5. **Testing should take minutes.** One 8 s scene runs in 0.3 to 1.1 s. The hours went on running
   thousands of them across solver settings, six jobs at once. One built-in test run with fixed
   settings and seeded starting positions replaces that (section 5).

## Progress

**Step 1, the test run: done** (10 December). `cargo run --release -p sim --example bench`; the
README says how to use it. `crates/sim/bench/baseline.tsv` is the last saved table.

**Step 2, grips: done on all four** (11 December). Next is step 3 of section 7: the real-robot
fixes, of which 2910's crosswise pickup is already in.

| the 20 tasks measured before | before | after |
| --- | --- | --- |
| 2910 | 257 of 400 (64%) | 400 of 400 |
| 5940 | 333 of 400 (83%) | 394 of 400 (98%) |
| 1678 | 249 of 400 (62%) | 394 of 400 (98%) |
| 1690 | 374 of 400 (94%) | 399 of 400 |
| all four | 1,213 of 1,600 (76%) | 1,587 of 1,600 (99%) |

| 2910, of 20 | before | after |
| --- | --- | --- |
| CORAL off the carpet, driven at fast | 10 | 20 |
| L1 / L2 / L3 / L4 | 16 / 17 / 15 / 13 | 20 / 20 / 20 / 20 |
| the same, turned round | 7 / 12 / 11 / 16 | 20 / 20 / 20 / 20 |
| low REEF ALGAE | 0 | 20 |
| REEF ALGAE into the PROCESSOR | 1 | 20 |
| low REEF ALGAE into the NET, the PROCESSOR | 0, 0 | 20, 20 |

Over 60 starts a task, most of them not the ones it was worked on with, 2910 passes 1,318 of
1,320.

| 5940, of 20 | before | after |
| --- | --- | --- |
| REEF ALGAE, high / low | 15 / 14 | 20 / 20 |
| ALGAE off the carpet into the NET / the PROCESSOR | 6 / 5 | 20 / 20 |
| low REEF ALGAE into the NET | 12 | 20 |
| CORAL off the carpet, driven at gently | 17 | 18 |
| CORAL from the station | 15 | 20 |

| 1678, of 20 | before | after |
| --- | --- | --- |
| ALGAE into the NET (off the carpet, off the REEF high, low) | 0 / 0 / 0 | 20 / 20 / 20 |
| REEF ALGAE into the PROCESSOR (high, low) | 0 / 0 | 20 / 20 |
| ALGAE off the carpet into the PROCESSOR | 8 | 19 |
| L1, and turned round | 12 / 10 | 19 / 17 |
| L2 turned round | 9 | 20 |
| CORAL from the station | 16 | 20 |
| L4, taking the CORAL to scoring it | 5.3 s | 3.9 s |

| 1690, of 20 | before | after |
| --- | --- | --- |
| CORAL off the carpet, driven at gently / fast | 17 / 17 | 20 / 20 |
| CORAL from the station | 12 | 20 |
| L2 / L3 | 17 / 18 | 20 / 19 |

What was built, where it differs from section 2:

- **The grip is one push each step, not an engine joint.** A joint from a piece to a moving
  mechanism lags in this engine (it solves in sub-steps with the mechanism frozen), and the piece
  crept and jumped. The push is worked out from where the gripper will be at the end of the step,
  so the piece stays exactly with it. Everything else in section 2 is as planned: it engages by
  touch, starts where the piece is, rolls with the wheels, slips past their grip, and breaks free
  sideways past their squeeze.
- **A held ball springs back out of the rollers** that squeeze it. That, with the motor now turning
  against the ball's real mass, gives 2910's NET throw 3.5 m/s where contact gave 3.6.
- **All three robots' arms move at their real speeds with a piece.** The carry caps are gone.
- **1678's NET was failing because its code gave the ball up for lost.** Held by contact alone it
  sat a little out of its seat, out of the beam break's sight, and after half a second the code
  stowed the arm with the ball still in it. Held at its seat, it's seen. Its throw then needs the
  ball to leave at nearly its wheels' speed to reach the NET from where their code shoots, which
  says their far bar lets the ball slide: an inference from their numbers.
- **2910's L4 over the front and REEF ALGAE over the back are on**, at their code's poses.
- **The level of a face's ALGAE comes from the face**, as the teams' code takes it from the tag or
  the face's angle. Before, all four guessed it from what their sensing zones swept past;
  2910 went to the wrong level every time for a low one. So with no CORAL, X and B now do the
  same thing: take the ALGAE off the face in front, wherever on it it is.
- **2910's pickup is part of its grip.** Its top wheels have a CORAL anywhere under them across the
  mouth, from where its end comes under them, and one lying across the mouth is turned end first
  before it goes in, as the real intake's two wheel durometers do. This was step 3's item; it
  turned out to be what the last misses needed.
- **1690's indexer has a hold too, and hands the CORAL to the cup.** Its cup already held by a
  joint; what failed was upstream: a CORAL fed back fast went over the low stop and out of the
  back of the robot, or sat jammed across the tray and was thrown out of the side. The indexer's
  wheels now have one that's come onto the tray: it's turned end first, centered, fed back and
  stopped at the stop, and given up to the cup when the cup takes it (`Hold::gives`). 5940's
  indexer has the same, giving the CORAL up to its end effector's wheels: that took its station
  pickup from 16 to 20 of 20.
- Two test rows were added (REEF ALGAE taken turned round), so each robot now has 22 tasks.

**The friction table and the four-corner fix are in** (11 December), from `work-grip`. With the
grips holding the pieces, friction from published data now moves almost nothing: 2910 is
unchanged at 440 of 440, and the four robots together are at 1,747 of 1,760, as before it. In
November the same change needed a retune of every robot. One thing did move: 1678's L1, where a
CORAL let out at their 2 V (0.45 m/s) is left perched on the trough's lip and slid off it on
the table's PVC on polycarbonate. It's let out at 0.9 m/s here (0.7 to 1.1 all lay it in the
trough, 40 of 40), a stand-in until its real inside grip is modelled. 1678 is then 439 of 440.

**Then the test run found three more things** (11 December), each of which a driver would
have met:

- **5940's ramp stopped a CORAL coming in end first, one time in three.** Its front edge stood
  6 mm under the flex wheels' tops and ahead of their middle, and a CORAL's end riding up the
  wheels butted into it. 1678 and 1690, on the same rollers, were given a lower, set-back edge in
  November; 5940 now has it too. Over 60 starts a task its pickups went from 173 to 180 of 180,
  and it takes one driven at gently in 2.4 s where it took 3.1.
- **1690's cup crushed every CORAL it took, and one fast pickup in thirty threw the robot across
  the field.** The cup sealed as soon as the engine had the pair in hand, which is 2 cm before
  they touch: 12 mm off the CORAL, the wand still coming down at 0.7 m/s. The wand then drove the
  sealed CORAL into the tray (a joint to a mechanism has all the force there is), and now and
  then it shot out from under the cup at up to 170 m/s, taking the robot with it. A cup now
  seals only with its lip on the piece; the mechanism stalls if a piece on the cup is forced
  more than 6 mm off its place there (it was also jamming an ALGAE 23 cm into the PROCESSOR's
  frame, at 2 kN); and past 3 cm the cup has lost the piece. So the hold can now be broken, by
  force though not yet by a hard swing (section 3).
- **1690 left one L3 CORAL in four standing on the BRANCH's tip.** It dropped the CORAL upright
  over the slanted tip, and with L4's post just behind, it often stayed standing there against
  the post (scored by the rules, the tip being in its mouth, but not what anyone means by
  scored). At L3 it now leans the CORAL back 27 degrees toward the BRANCH's own slant, and let
  go, it slides down onto it: 60 of 60 from either end, none left standing.

Two things were added to the test run on the way, both worth keeping:

- **`intake wide`**: a CORAL anywhere across the intake's width, not just in front of its
  middle. All four take it (over 60 starts: 60, 60, 59 and 60 of 60).
- **A run in which anything is flung fails**, whatever else it did (a piece or the robot over
  20 m/s). That's what turned the cup's fault from two odd misses into a finding.

| all 23 tasks, 20 starts each | with the grips | now |
| --- | --- | --- |
| 2910 | 440 of 440 | 460 of 460 |
| 5940 | 434 of 440 | 458 of 460 |
| 1678 | 434 of 440 | 459 of 460 |
| 1690 | 439 of 440 | 460 of 460 |
| all four | 1,747 of 1,760 | 1,837 of 1,840 |

What's left: three misses. Two are 5940's L1 from its end effector, which leaves the CORAL
perched on the trough's lip (the real robot scores L1 from its intake: step 3). One is a
station pickup of 1678's, which over 60 starts is its weakest thing (57 of 60: the others take
59 or 60): its way of taking one at the station is a stand-in for the real robot's, which backs
up and takes it straight into the end effector (step 3 too).

## 1. Where it stands

Last measured on 30 November, over 20 solver settings for ALGAE and 5 for CORAL (the later merges
were spot-checked at 5 settings and agreed):

| Robot | CORAL picked up | CORAL scored (L1 to L4) | A whole CORAL cycle | ALGAE tests |
|---|---|---|---|---|
| 1690 | 95% | 97% | about 92% | 100% |
| 1678 | 100% | 95% | about 95% | 60% (NET: 0%) |
| 5940 | 99% | 88% | about 87% | 88% |
| 2910 | 83% | 78% | about 65% | 81% |

These are a scripted driver approaching squarely. A person driving at odd angles will do worse.
REEFSCAPE is a game of single pieces placed on a 1 1/4 in pipe, so each step needs to be near 99%
to feel right; REBUILT can live with 85% because it has hundreds of balls.

What exists: the field with its pieces staged, scoring judged from where pieces are, the match
clock, a human player feeding CORAL, four robots, cameras, menus, settings, the HUD, auto-updating
releases. What doesn't: section 4.

Sim speed on this 4-core machine, one robot, 8 s of match: 2910 0.31 s, 1690 0.33 s, 5940 1.13 s.
5940 costs 3.5 times the others, which matters once six robots share the field.

## 2. Holding pieces: the main change

### Why raw contact isn't working

- **Real speeds drop pieces.** Every joint now has its real top speed, but moves while carrying
  are still capped below it, because without the caps 2910 kept 80 of 120 CORAL (109 with them)
  and 1 ALGAE in 20, and 1678 at its real pivot speed scored 0 of 24. So cycle times didn't get
  faster.
- **Real features are switched off.** 2910's L4 over the front and its REEF ALGAE over the back
  are disabled because the piece slides out of its open channel. The real robot does both.
- **Every physics change moves every robot.** Changing which way the ball's friction acts on a
  roller dropped 2910 from 115 of 140 to between 55 and 90, depending on the version, until its
  grip number was retuned. Fixing a real collision bug on the REEF base cost 5940's L1 12 of 30
  when it was tried. Each fix has needed a retune of all four robots.
- **The one joint-held robot is the reliable one.** 1690's cup holds with a joint made where the
  piece touches it. It scores 97% and passes every ALGAE test.

A real compliant-wheel gripper squeezes a piece hard enough that it doesn't move in the gripper
under normal arm motion. A joint with a force limit describes that better than a handful of
rigid contact points solved in six passes.

### What to build

A **grip**: what a gripper's wheels do to a piece they have hold of, as one joint.

1. **It engages only by touch.** The piece must be inside the gripper's mouth, touching its
   rollers, with the rollers running inward, and (for a CORAL) lined up within what the real
   funnel accepts. Until then everything is contact physics, as now. A bad approach still misses.
2. **It starts where the piece is.** The joint is made at the piece's current position (as the
   suction cup's is), so nothing jumps. The rollers then pull it to its seat at their real
   surface speed.
3. **Along the rollers it's driven, not locked.** The joint's free direction is the way the
   wheels roll the piece. The roller motor drives it there with no more force than its grip
   (friction times squeeze) and its motor's torque. So the team's code still nudges a CORAL
   between its two sensors, the motor still slows and stalls under load, and ejecting is the
   rollers driving the piece out until it leaves their reach.
4. **Sideways it's sprung and can break.** Stiffness from the wheels' give; a holding limit from
   the real squeeze. A hard enough hit, or a branch in the way, pulls the piece out and it falls.
5. **The gripper's own parts stop colliding with a piece it holds** (they'd fight the joint).
   Everything else still collides: the REEF, the field, other robots, the rest of this robot.
6. **An ALGAE's grip** holds its middle at the seat with the ball's own air stiffness, and the
   squeeze it implies feeds the drawn squash.

The robots' code (the brains) barely changes: it already commands roller volts and reads sensors.
Each robot declares its grips (seat, direction, reach, hold force) from its CAD.

### What it should give

- Carry caps removed, so real cycle times.
- 2910's L4 front and REEF ALGAE back switched on.
- Far less sensitivity to solver settings, so results stop moving with every shared change.
- A target of 98% or better on every step in the test run of section 5.

### What stays as it is

Ground pickup, funnels, indexers and handoffs stay contact physics: three of four intakes are
already at 95 to 100%. If a handoff proves flaky, the same grip can be used there (the indexer's
wheels holding a CORAL until the end effector's take it).

`DESIGN.md` says "nothing teleports". That still holds. The rule to add: a grip is the sum of its
wheels' contacts, limited by what they could really hold.

## 3. Each robot against the real one

### 2910 Jack in the Bot, Spectre

Right: the pivoting, telescoping arm and wrist; the intake that is also the scorer; its states and
volts from their code; scoring L2 and L3 with either end (the team: "We decided to do both and
added the front facing cameras").

Wrong or missing:

- **The two funnel wheels are identical in the sim.** The real ones are green and blue AndyMark
  compliant wheels of different grip, because "with the same wheels on both sides the coral would
  sometimes not go into the intake"; the difference lets it "move sideways and rotate into the
  middle" (PatrickW, 2910). The sim shows exactly that failure: a CORAL lying across the mouth is
  most of its 17% of missed pickups. Fix: give the two wheels their real durometers.
- **L4 over the front and REEF ALGAE over the back are off** (section 2).
- **L1.** The real robot can take a CORAL sideways and lay it across the trough, and stack a
  second on it (their code's `INTAKE_CORAL_FROM_GROUND_HORIZONTALLY`, `SCORE_L1_*_BASE` and
  `_TOP`; its last intake added two sensors "to enable easy horizontal scoring on L1"). The sim
  only puts one in lengthwise.
- **The marks.** Their code takes the CORAL and ALGAE standing on the marks
  (`INTAKE_CORAL_FROM_MARK`, `INTAKE_ALGAE_FROM_MARK`, `MARK_PUNCH`). The pieces are staged there
  but the robot has no way to take them.
- **REEF to PROCESSOR** passes about half the time.
- **No climber.** The real one is automatic once the cage is in its latches: it knows "based on
  the RPS and current of the motor driving the climber intake wheels" (Sudhir, 2910).
- Their autos use no paths ("There are no trajectories"): drive to a point, which is easy to port.

### 5940 BREAD, Taiyaki

Right: the any-orientation ground intake; the "gut" whose star wheels centre a CORAL for the
handoff; one motor for the whole end effector; a CORAL kept in the gut while it holds an ALGAE;
the NET scored with the elevator's momentum; its angles and sensing from their code.

Wrong or missing:

- **L1.** Late in the season they added "a deployable bar in the intake to be able to score L1"
  (ianh, 5940): the intake holds the CORAL against the bar and spits it into the trough (their
  code's `L1_INTAKE_HOLD` and `L1_SPIT_PIECE`). The sim scores L1 with the end effector only.
- **The indexer is a stand-in.** Belts do what their asymmetric star wheels do. It works (99%
  pickup), so it can stay, but the wheels drawn aren't what moves the piece.
- **No climber.** Theirs "lowers spear to grab and centre cage", then winches in to twist it.
- **It costs 3.5 times the other robots' computing.** Find out why before six robots play.

### 1678 Citrus Circuits, SubLime

Right: the full-width four-bar intake and funnel; the two-stage elevator with a pivoting end
effector that has a CORAL side and an ALGAE side; the ALGAE intake on the other end, used for
ground pickup and the PROCESSOR; the order it moves in, from their code.

Wrong or missing:

- **The CORAL grip.** Their page: "Two 2" compliance wheels grip the coral from the inside." The
  sim grips the outside with a made-up claw, because only a BRANCH can enter the sim's CORAL.
  Fix: let these two wheels into the bore (a collision group, as the BRANCHES have) and hold
  with a grip along the CORAL's own axis. A CORAL on a mandrel can't fall off sideways, which is
  why the real one is dependable.
- **The NET never scores** (0 of 40). The ball leaves at about 2 m/s, which is about what the
  real wheels would give it (9 V through 6:1 onto 3 in wheels, the ball rolling on the far bar).
  The real robot makes that enough by releasing from under the NET at full height (their code:
  62 in up, the robot's middle 34 in from the middle of the field). In the sim the shot peaks at
  about 1.6 m, so the pose or the moment of release is wrong.
- **Starting turned round it loses pieces** (L2: 9 of 30), since its hold fails in a turn.
- **No climber.** Theirs "engages one of the deep cage bars using two spinning compliance wheels
  and a latch system" and "pulls the cage back and down towards the center of the robot".
- Their code finds CORAL on the carpet with a camera and uses that in its autos; the sim has no
  such aid.

### 1690 Orbit, Whisper

Right: the vacuum wand. The team confirms it: "a small off-the-shelf suction cup" for CORAL and
"a larger custom molded silicone cup that seals against the algae" (Korny, 1690). The sim has one
cup for both.

Wrong or missing:

- **The intake is 5940's, borrowed.** The real one has "4 spinning top rollers", two of them
  floating, "1 spinning kick up roller" and a ramp, on a folding four-bar, and is "not full robot
  width". The CAD drawn is theirs; the physics under it isn't.
- **The NET.** The real robot waits "for the robot to stop and everything to settle down", then
  opens the valve; the ball leaves "at a very shallow angle", and their ALGAE succeeded 78 to
  88% of the time at events. The sim lobs it on the swing and never misses.
- **Ground ALGAE.** The team: "It's not good but it exists." The sim's works every time. Keeping
  that is a choice; it's better than the real robot.
- **The release is instant.** The real valve is at the bottom of the elevator, the delay before
  the piece drops is "inconsistent", and a vacuum sensor tells the code whether it has a piece.
- **The hold can't be broken by a swing.** The real one occasionally dropped an ALGAE on the
  backswing. (Forced off the cup against something, it now comes off: Progress.)
- **The elevator and wand.** The real one is a "closed belt differential elevator" (yan, 1690),
  which would explain why their CAD shows no motor on the wand: two motors at the base appear to
  drive the lift and the swing together. The sim moves them separately, with an estimated wand
  speed.
- **Scoring with either end** comes from reading the CAD. Nothing the team wrote confirms it.
- **Its real driver aids** aren't there: the robot picks the highest free level on the nearest
  face by itself, L1 has "3 placing positions per face", and it drives itself to a REEF ALGAE.
- Its climber isn't described anywhere public; it would come from the CAD.

A yardstick from the team's own table: on Einstein the real robot averaged 32 pieces a match, 4.8
of them in auto, and climbed every time.

## 4. What REBUILT does well, and what to take

| REBUILT has | Reefscape today | How to bring it over |
|---|---|---|
| Pieces inside a robot solved by a purpose-built solver in the robot's own frame, through the foam's measured force curve, stepped up to 960 times a second | Everything in the general engine, at 120 | The grip of section 2 is the same idea sized for one held piece |
| A test bench per mechanism, with numbers set against what the team published (capacity, FUEL per second, range) | Whole scenes run across solver settings | Section 5, with the teams' numbers as targets |
| "A match is the same every time from its seed" | The same per machine, but judged across solver settings | Fix the settings; vary seeded starting positions |
| AI drivers, 1 v 1 and 3 v 3, AI against AI | One robot | The scripted scenes already drive every task; join them under a chooser, with REBUILT's `ai.rs` and `nav.rs` as the pattern |
| Each team's autos, and an auto editor | AUTO driven by hand | 2910's (drive to a point) first, then 1678's and 5940's from their code |
| Climbing | CAGES hang and score; no robot can climb | A climber per robot, its latch a grip on the CAGE |
| Fouls and rules called | None | Pinning, the zones, CAGE protection; then ranking points, coopertition, and the human player throwing a PROCESSOR ALGAE at the NET |
| Road to Einstein (`crates/campaign`: pure logic, only serde) | None | Copy the crate; give it ratings from headless AI matches |
| 17 robots, in two tiers: full mechanisms, and a simpler physical hopper | 4, each months of work | A generic elevator-and-pivot robot built from grips, so a new robot is mostly its CAD and its poses |
| Swerve from motor and tyre models, and sliding along a wall you push into | Motor-limited swerve | Take the wall slide |
| A measured budget (CPU per simulated second), kept in the README | Not measured | Add it to the test run for 1 and 6 robots |
| Sound, rumble and LEDs (browser version) | None | After the match exists |

## 5. Testing in minutes

One command, in the sim crate, that:

- runs every robot through every task: ground and station pickup, L1 to L4 with each end, each
  ALGAE task, and climbing once it exists;
- uses fixed solver settings and 20 seeds a task, each seed moving the start a few centimetres
  and degrees, the approach speed, and where the piece lies. That measures what a driver meets;
  solver settings measure the engine;
- stops a run as soon as its result is known, and uses every core;
- prints one table and compares it with a saved baseline, so CI fails on a drop.

About 1,000 runs at half a second each is a few minutes on four cores. Targets: 98% a step, and
cycle times against the real robots' (1690's 32 pieces a match is the clearest).

## 6. Looks

- **Finish the ALGAE drawn squashed on the graphics card** (branch `work-squash`: one commit, two
  of its six tests failing). After the grip, since the grip sets how a held ball is squeezed.
- **Finish the wheel data fix** (branch `work-spinfix`, unsaved): 2910's four end-effector wheels
  wobble about 6 mm, and several wheels turn too slowly because their sizes were measured off
  the old broken meshes.
- **Check every robot's collision shapes against its CAD**, as REBUILT did by slicing each hopper.
  A tool that lists where the two differ by more than a centimetre in the mechanisms would find
  the "touches a piece outside the end effector" and "passes through" cases in one go.
- **A held piece sits where the CAD says** once grips exist, which fixes pieces held in the
  wrong spot.
- 1690's, 1678's and 5940's stand-in rollers: either model the real ones or accept that what's drawn
  isn't what moves the piece.
- Later: LEDs, a NET that moves, a flash when a piece scores, sound.

## 7. Order of work

1. **The test run** (section 5). Everything after is judged by it.
2. **Grips on all four robots**, with the two finished parts of `work-grip`: friction by material
   (sticky ALGAE rubber, from published data) and no collision face with more than four corners.
   Then remove the carry caps, switch 2910's two features on, fix 1678's NET.
3. **The real-robot fixes**: 2910's two wheel durometers, sideways L1 and the marks; 5940's L1
   bar; 1678's inside grip; 1690's own intake, its NET drop and its level picker.
4. **Climbing** for all four.
5. **AI drivers, then 3 v 3 and autos**, with 5940's cost dealt with first.
6. **Rules, ranking points and a results screen.**
7. **The campaign, sound and rumble.**

The looks items are small and can go alongside any step.

## 8. Unfinished work from 30 November

Three jobs were cut off by the usage limit. Their work is saved but not merged:

- `work-grip`: two finished commits (the friction table; the four-corner fix) and an unfinished
  retune of all four robots. **The two commits are in** (11 December, after the grips: see
  Progress). The retune is dropped: it's the treadmill section 2 ended.
- `work-squash`: one commit, tests failing. Finish after step 2.
- `work-spinfix`: wheel data edits, unsaved and unchecked. Small; finish any time.

## Sources

- 2910: [reveal thread](https://www.chiefdelphi.com/t/2910-robot-reveal-2025-spectre/494648),
  [CAD and tech binder release](https://www.chiefdelphi.com/t/2910-cad-and-tech-binder-release-2025/500310),
  [code](https://github.com/FRCTeam2910/2025CompetitionRobot-Public)
- 5940: [team page](https://www.team5940.org/2025),
  [CAD release thread](https://www.chiefdelphi.com/t/team-5940-bread-2025-cad-release/501347),
  [code](https://github.com/BREAD5940/2025-Public)
- 1678: [robot page](https://www.citruscircuits.org/2025-robot),
  [code](https://github.com/frc1678/C2025-Public)
- 1690: [reveal thread](https://www.chiefdelphi.com/t/orbit-1690-2025-robot-reveal-whisper/492064),
  [CAD release thread](https://www.chiefdelphi.com/t/frc-orbit-1690-2025-robot-cad-release/501057)
- REBUILT: [browser game](https://github.com/TylerHandel/rebuilt-sim-2026) (README, "Physical
  mechanisms" and "What's simulated"), [native game](https://github.com/TylerHandel/rebuilt-sim-native)
  (PLAN.md, docs/CAMPAIGN.md)

The forum and page facts were read for this analysis by page readers and are quoted briefly. The
tech binders (PDFs on Google Drive) and videos weren't read; they would settle the points marked
as unconfirmed.
