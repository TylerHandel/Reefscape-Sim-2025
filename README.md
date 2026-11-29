# REEFSCAPE sim

A native (Rust, Bevy, Rapier) FRC REEFSCAPE-style robot simulator with full physics: the game pieces
are physical bodies, every roller is modeled, and the robots are their real mechanisms. See
DESIGN.md for the rules it follows and the controls.

    cargo run --release -p app            # play (REEF_ROBOT=2910; F1-F4 or Select switch robots;
                                          # Enter / Start starts the match, and restarts it)
    SCENE=intake cargo run --release -p sim --example scene   # a scripted check, headless

Field data: the 2025 FRC game manual (section 5) and WPILib's welded-field AprilTag layout
(assets/apriltags-2025.json, from wpilibsuite/allwpilib, BSD license). Robot designs are credited to
their teams and built from their published tech binders and CAD. The robots are drawn with meshes
derived from each team's public CAD release (simplified, credited in assets/robots/<team>); the
original CAD files are not committed.

## CI and releases

Every push and pull request runs `.github/workflows/ci.yml`: the workspace builds and its tests run
on Linux, a headless scripted scene (2910 scores a CORAL on L4) must end with points, and the app is
compile-checked on Windows.

Releases are built by `.github/workflows/release.yml` and packaged with
[Velopack](https://velopack.io) (vpk 1.2.161): a Windows installer (`ReefscapeSim-win-Setup.exe`) and
portable zip, and a Linux AppImage, each with its update feed, on the tag's GitHub release. To cut
one:

1. Set the version in the workspace `Cargo.toml` (`[workspace.package] version`) to match the tag
   you'll push, and commit it on `main`. (The package's version is taken from the tag.)
2. Tag that commit and push the tag: `git tag v0.2.0 && git push origin v0.2.0`. (A tag with a
   suffix, `v0.2.0-beta.1`, makes a pre-release.)
3. The Release workflow builds the app (`--features velopack`, which runs Velopack's install and
   update hooks at startup), packs it with the assets, and publishes the release with both
   channels' files. Earlier releases' packages are fetched first, so updates are deltas.

A local package, for checking: `cargo build --release -p app --features velopack`, copy the binary,
`assets/`, README.md and DESIGN.md into a folder, then `dotnet tool install -g vpk --version 1.2.161`
and `vpk pack --packId ReefscapeSim --packVersion 0.2.0 --packDir <folder> --mainExe
reefscape-sim[.exe] --icon packaging/icon.png` (`.ico` on Windows; on Linux it needs `mksquashfs`, from
squashfs-tools).
