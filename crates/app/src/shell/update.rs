//! Updates (rebuilt-sim-native update.rs): an installed release asks this repository's GitHub
//! releases for a newer version on a background thread when the game starts (and every few
//! minutes after, until one is found), downloads it, and Velopack installs it the next time the
//! game starts (VelopackApp's auto-apply, main.rs); the menu offers to restart into it now.
//!
//! A no-op in a development build (without the `velopack` feature, or not installed by Velopack:
//! there's no update manager) and offline (the check fails quietly and is tried again later).
//! REEF_NO_UPDATE=1 turns it off; REEF_FAKE_UPDATE=<version> pretends one is ready, to see how the
//! menu shows it.

use bevy::prelude::*;
use std::sync::{Arc, Mutex};

#[cfg_attr(not(feature = "velopack"), allow(dead_code))]
const REPO: &str = "https://github.com/TylerHandel/Reefscape-Sim-2025";

#[derive(Default)]
struct State {
    text: String,
    /// the version downloaded and waiting
    ready: Option<String>,
    #[cfg(feature = "velopack")]
    info: Option<velopack::UpdateInfo>,
}

/// What the updater is doing, for the menu and the loading screen
#[derive(Resource, Clone, Default)]
pub struct UpdateStatus(Arc<Mutex<State>>);

impl UpdateStatus {
    pub fn text(&self) -> String { self.0.lock().map(|s| s.text.clone()).unwrap_or_default() }
    /// whether the check has an answer (or there's nothing to check)
    pub fn settled(&self) -> bool { let t = self.text(); !t.is_empty() && !t.contains("checking") && !t.contains("downloading") }
    pub fn ready(&self) -> Option<String> { self.0.lock().ok()?.ready.clone() }
    fn set(&self, s: impl Into<String>) { if let Ok(mut g) = self.0.lock() { g.text = s.into(); } }
}

pub struct UpdatePlugin;

impl Plugin for UpdatePlugin {
    fn build(&self, app: &mut App) {
        let status = UpdateStatus::default();
        let s = status.clone();
        if std::env::var_os("REEF_NO_UPDATE").is_some() || super::bypassed() {
            s.set("updates off");
        } else {
            std::thread::Builder::new().name("updates".into()).spawn(move || watch(&s)).ok();
        }
        app.insert_resource(status);
    }
}

/// The latest release's update feed, straight from its download links (no GitHub API calls, so
/// no rate limit). Its channel ("win", "linux") is the one the installed copy was packed with.
#[cfg(feature = "velopack")]
fn manager() -> Option<velopack::UpdateManager> {
    let source = velopack::sources::HttpSource::new(format!("{REPO}/releases/latest/download"));
    velopack::UpdateManager::new(source, None, None).ok()
}

fn fake(status: &UpdateStatus) -> bool {
    let Ok(v) = std::env::var("REEF_FAKE_UPDATE") else { return false };
    if let Ok(mut g) = status.0.lock() { g.ready = Some(v.clone()); g.text = format!("v{v} is ready: it installs when you next start the game"); }
    true
}

#[cfg(not(feature = "velopack"))]
fn watch(status: &UpdateStatus) {
    if !fake(status) { status.set("development build (no updates)"); }
}

/// checks now and every few minutes, until one is downloaded
#[cfg(feature = "velopack")]
fn watch(status: &UpdateStatus) {
    use velopack::UpdateCheck;
    // (not installed by Velopack, a `cargo run`: nothing to update)
    let Some(um) = manager() else {
        if !fake(status) { status.set("development build (no updates)"); }
        return;
    };
    let v = um.get_current_version_as_string();
    // (one downloaded before and not yet installed: it's ready already)
    if let Some(p) = um.get_update_pending_restart() {
        let to = p.Version.clone();
        if let Ok(mut g) = status.0.lock() { g.ready = Some(to.clone()); g.text = format!("v{v} | v{to} is ready: it installs when you next start the game"); }
        return;
    }
    let mut wait = std::time::Duration::from_secs(300);
    loop {
        status.set(format!("v{v} | checking for updates"));
        match um.check_for_updates() {
            Ok(UpdateCheck::UpdateAvailable(info)) => {
                let to = info.TargetFullRelease.Version.clone();
                status.set(format!("v{v} | downloading v{to}"));
                match um.download_updates(&info, None) {
                    Ok(()) => {
                        if let Ok(mut g) = status.0.lock() {
                            g.text = format!("v{v} | v{to} is ready: it installs when you next start the game");
                            g.ready = Some(to);
                            g.info = Some(*info);
                        }
                        return;
                    }
                    Err(e) => status.set(format!("v{v} | update download failed ({e})")),
                }
            }
            Ok(_) => status.set(format!("v{v} | up to date")),
            // (offline, or GitHub unreachable: say so, try again later)
            Err(_) => { status.set(format!("v{v} | couldn't check for updates (offline?)")); wait = std::time::Duration::from_secs(600); }
        }
        std::thread::sleep(wait);
    }
}

/// Restarts into the downloaded update now (the menu's button): exits the game, installs it and
/// starts the new version. Returns only if there's none or it fails.
pub fn apply(status: &UpdateStatus) {
    #[cfg(feature = "velopack")]
    {
        let info = status.0.lock().ok().and_then(|g| g.info.clone());
        let Some(um) = manager() else { return };
        let asset = info.map(|i| i.TargetFullRelease).or_else(|| um.get_update_pending_restart());
        if let Some(a) = asset {
            status.set("restarting into the update");
            if let Err(e) = um.apply_updates_and_restart(&a) { status.set(format!("update failed: {e}")); }
        }
    }
    #[cfg(not(feature = "velopack"))]
    let _ = status;
}
