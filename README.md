# REEFSCAPE sim

A native (Rust, Bevy, Rapier) FRC REEFSCAPE-style robot simulator with full physics: the game pieces
are physical bodies, every roller is modeled, and the robots are their real mechanisms. See
DESIGN.md for the rules it follows and the controls.

    cargo run --release -p app            # play (REEF_ROBOT=2910; F1-F4 or Select switch robots)
    SCENE=intake cargo run --release -p sim --example scene   # a scripted check, headless

Field data: the 2025 FRC game manual (section 5) and WPILib's welded-field AprilTag layout
(assets/apriltags-2025.json, from wpilibsuite/allwpilib, BSD license). Robot designs are credited to
their teams and built from their published tech binders and CAD. The robots are drawn with meshes
derived from each team's public CAD release (simplified, credited in assets/robots/<team>); the
original CAD files are not committed.
