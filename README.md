# REEFSCAPE sim

A native (Rust, Bevy, Rapier) FRC REEFSCAPE-style robot simulator with full physics: the game pieces
are physical bodies, every roller is modeled, and the robots are their real mechanisms. See
DESIGN.md for the rules it follows and the controls.

    cargo run --release -p app            # play: the main menu, then a match (Esc or View
                                          # pauses; Menu starts, hold it to restart)
    SCENE=intake cargo run --release -p sim --example scene   # a scripted check, headless
    cargo run --release -p sim --example bench                # the test run (below)

## The test run

`cargo run --release -p sim --example bench` puts every robot through every task (taking a CORAL
off the carpet and from the CORAL STATION, scoring L1 to L4 as it faces and turned round, each
ALGAE task) 20 times each, every time from a slightly different start: where the robot stands, where
the piece lies and how it's turned, how fast it's driven at. It prints how often each task works and
how long it takes: about 1,800 runs in three or four minutes on four cores, the same every time on
one machine. A run in which a piece or the robot is ever flung (over 20 m/s) fails, whatever else
it did. `AGAINST=crates/sim/bench/baseline.tsv` shows each task's count beside the saved one,
`SAVE=<file>` writes a new one, `FAILS=1` lists the starts that failed, and
`ONLY=<robot>:<task>:<seed> TRACE=1` runs one of them over again step by step (`TRACE=3`: what the
piece touches as well; `TRACE=4`: a CORAL against the BRANCH it's put on). The solver's settings
stay the game's: what's measured is what a driver meets. Judge a change to a robot or to the physics
by this table before and after (examples/bench.rs says what each task is).

Field data: the 2025 FRC game manual (section 5) and WPILib's welded-field AprilTag layout
(assets/apriltags-2025.json, from wpilibsuite/allwpilib, BSD license). Robot designs are credited to
their teams and built from their published tech binders and CAD. The robots are drawn with meshes
derived from each team's public CAD release (simplified, credited in assets/robots/<team>); the
original CAD files are not committed. The menus' fonts, Inter and Barlow Condensed, are under the SIL Open Font
License (assets/fonts).

## CI and releases

Every push and pull request runs `.github/workflows/ci.yml`: the workspace builds and its tests run
on Linux, a headless scripted scene (2910 scores a CORAL on L4) must end with points, and the app is
compile-checked on Windows.

Releases are built by `.github/workflows/release.yml` and packaged with
[Velopack](https://velopack.io) (vpk 1.2.161): a Windows installer (`ReefscapeSim-win-Setup.exe`) and
portable zip, and a Linux AppImage, each with its update feed, on a GitHub release. **Every push to
`main` is released**, and so is every version tag:

- A push to `main` is released as the next patch version after the highest `vX.Y.Z` tag (v0.1.0,
  then 0.1.1, 0.1.2, ...), or as the workspace `Cargo.toml`'s version (`[workspace.package]
  version`) when that's higher: set it to 0.2.0 and the next push is 0.2.0, then 0.2.1, ... The
  workflow tags the commit it built (`v0.1.1`, ...). A commit message with `[skip release]` isn't
  released.
- A pushed tag (`git tag v0.2.0 && git push origin v0.2.0`) is released as its version, which must
  be higher than every other release tag (the workflow fails otherwise). A tag with a suffix,
  `v0.2.0-beta.1`, makes a pre-release, which installed copies don't update to.
- Versions only go up, as Velopack's updates need: a release that finds a higher one published
  while it was being built isn't published.

Each release builds the app with `--features velopack` (Velopack's install and update hooks, and
the updater), packs it with the assets, and publishes both channels' files. Earlier releases'
packages are fetched first, so updates are deltas.

Installed copies update themselves: at launch the game asks the latest GitHub release's update feed
(`releases/latest/download`, no API calls) for a newer version on a background thread, downloads it,
and Velopack installs it the next time the game starts (the main menu also offers RESTART TO UPDATE).
A development build, or one not installed by Velopack, doesn't check; offline, the check just fails
quietly and is tried again later. `REEF_NO_UPDATE=1` turns it off.

A local package, for checking: `cargo build --release -p app --features velopack`, copy the binary,
`assets/`, README.md and DESIGN.md into a folder, then `dotnet tool install -g vpk --version 1.2.161`
and `vpk pack --packId ReefscapeSim --packVersion 0.2.0 --packDir <folder> --mainExe
reefscape-sim[.exe] --icon packaging/icon.png` (`.ico` on Windows; on Linux it needs `mksquashfs`, from
squashfs-tools).
