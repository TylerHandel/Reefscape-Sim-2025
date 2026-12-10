//! Every roller, belt and wheel that touches a game piece: a collider whose surface moves. The
//! contact hook gives each contact between a roller and what it touches the roller's surface
//! velocity as the contact's tangent velocity, so the solver's friction drags the piece along (or
//! holds it, stalled) exactly as far as friction and the normal force allow. Nothing is moved by
//! code: a roller that isn't pressing on a piece doesn't move it.
//!
//! Their tread is compliant: a roller rides on its own light body on a short slide in its mechanism
//! (robot.rs), sprung (`k`) the way a piece presses it and rigid every other way, so a piece
//! squeezed between two rollers is gripped, as by real compliant wheels, instead of being shot out
//! by two rigid surfaces.

use std::collections::HashMap;
use std::sync::RwLock;

use rapier3d::prelude::*;
use rapier3d::math::Vector;

/// A roller: its axis (in its collider's frame, unit) and a point on it (local), its surface speed
/// (m/s, turning right-handed about the axis), its tread's give (m) and spring (N/m). A belt: the
/// way its surface moves (local, unit) instead of an axis.
#[derive(Debug, Clone, Copy)]
pub struct Roller { pub axis: Vector, pub center: Vector, pub radius: f32, pub belt: Option<Vector>, pub speed: f32, pub give: f32, pub k: f32, pub press: Vector, pub travel: f32, pub grip: f32,
    /// its surface's friction on an ALGAE's rubber, if not `grip` (the ALGAE's patches, algae.rs, and
    /// its core: a tread grips the soft rubber ball and the hard PVC CORAL differently)
    pub grip_algae: Option<f32>, pub suction: bool,
    /// what turns it, if the robot says (`motor`): without one its surface runs at whatever speed
    /// its group is set to, whatever the load, as an infinitely strong motor would
    pub drive: Option<Drive> }

/// A DC motor's datasheet curve at 12 V: free speed (rpm), stall torque (N m), stall and free current
/// (A). Its torque falls linearly from stall to nothing at free speed (and less volts, the line
/// moved down in proportion): the brushless motors' own controllers commutate them as a DC motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorKind { pub name: &'static str, pub free_rpm: f32, pub stall_nm: f32, pub stall_a: f32, pub free_a: f32 }

impl MotorKind {
    /// WCP's Kraken X60 and X44 motor-performance tables (docs.wcproducts.com, Kraken X60 / X44
    /// motor, "Motor Performance"): trapezoidal commutation, and FOC (a Talon FX with Phoenix Pro;
    /// Phoenix 6's control requests ask for FOC by default)
    pub const KRAKEN_X60: MotorKind = MotorKind { name: "Kraken X60", free_rpm: 6000.0, stall_nm: 7.09, stall_a: 366.0, free_a: 2.0 };
    pub const KRAKEN_X60_FOC: MotorKind = MotorKind { name: "Kraken X60 (FOC)", free_rpm: 5800.0, stall_nm: 9.37, stall_a: 483.0, free_a: 2.0 };
    pub const KRAKEN_X44: MotorKind = MotorKind { name: "Kraken X44", free_rpm: 7758.0, stall_nm: 4.11, stall_a: 279.0, free_a: 3.0 };
    pub const KRAKEN_X44_FOC: MotorKind = MotorKind { name: "Kraken X44 (FOC)", free_rpm: 7368.0, stall_nm: 5.01, stall_a: 329.0, free_a: 3.0 };
    /// REV's NEO V1.1 datasheet (REV-21-1650-DS, empirical: 5676 rpm, 2.6 N m, 105 A, 1.8 A free)
    /// and the NEO 550's (docs.revrobotics.com/brushless/neo/550: 11000 rpm, 0.97 N m, 100 A,
    /// 1.4 A free), the NEO Vortex's (REV-21-1652: 6784 rpm, 3.6 N m, 211 A, 3.6 A free)
    pub const NEO: MotorKind = MotorKind { name: "NEO", free_rpm: 5676.0, stall_nm: 2.6, stall_a: 105.0, free_a: 1.8 };
    pub const NEO_550: MotorKind = MotorKind { name: "NEO 550", free_rpm: 11000.0, stall_nm: 0.97, stall_a: 100.0, free_a: 1.4 };
    pub const NEO_VORTEX: MotorKind = MotorKind { name: "NEO Vortex", free_rpm: 6784.0, stall_nm: 3.6, stall_a: 211.0, free_a: 3.6 };
    /// VEX/CTRE's Falcon 500 (trapezoidal: 6380 rpm, 4.69 N m, 257 A, 1.5 A free; FOC: 6080 rpm,
    /// 5.84 N m, 304 A)
    pub const FALCON_500: MotorKind = MotorKind { name: "Falcon 500", free_rpm: 6380.0, stall_nm: 4.69, stall_a: 257.0, free_a: 1.5 };
    pub const FALCON_500_FOC: MotorKind = MotorKind { name: "Falcon 500 (FOC)", free_rpm: 6080.0, stall_nm: 5.84, stall_a: 304.0, free_a: 1.5 };
    /// CTRE's Minion (its store page: 3.1 N m stall, 610 W peak; 7200 rpm free as FRC motor tables
    /// list it). CTRE publishes no stall current for it: 200 A here is an estimate (its torque
    /// constant taken as the Kraken X44's), which only matters under a current limit
    pub const MINION: MotorKind = MotorKind { name: "Minion", free_rpm: 7200.0, stall_nm: 3.1, stall_a: 200.0, free_a: 2.0 };

    /// its free speed (rad/s at 12 V), torque constant (N m / A), winding resistance (ohm) and speed
    /// constant (rad/s per V), as WPILib's DCMotor takes them from the same four numbers
    pub fn free(&self) -> f32 { self.free_rpm / 60.0 * std::f32::consts::TAU }
    pub fn kt(&self) -> f32 { self.stall_nm / self.stall_a }
    pub fn r(&self) -> f32 { 12.0 / self.stall_a }
    pub fn kv(&self) -> f32 { self.free() / (12.0 - self.r() * self.free_a) }
}

/// What turns a roller: `count` motors of a kind, geared `ratio` motor turns to one of the roller
/// (negative: it turns the other way), their controller's current limits (A: stator, and supply)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drive { pub kind: MotorKind, pub ratio: f32, pub count: f32, pub stator: f32, pub supply: f32 }

impl Roller {
    /// a roller of radius r turning about `axis` through `center` (its link's frame)
    pub fn about(axis: Vector, center: Vector, r: f32, give: f32, k: f32) -> Self { Roller { axis: axis.normalize(), center, radius: r, belt: None, speed: 0.0, give, k, press: Vector::ZERO, travel: 0.015, grip: 1.4, grip_algae: None, suction: false, drive: None } }
    /// a belt (or a plate of wheels) whose surface moves along `dir` (its link's frame)
    pub fn belt(dir: Vector, give: f32, k: f32) -> Self { Roller { axis: Vector::X, center: Vector::ZERO, radius: 0.0, belt: Some(dir.normalize()), speed: 0.0, give, k, press: Vector::ZERO, travel: 0.015, grip: 1.4, grip_algae: None, suction: false, drive: None } }

    /// the way its tread gives when a piece presses on it (its link's frame: from the piece toward
    /// the roller): it rides on a slide that way, sprung (k), rigid every other way
    pub fn press(mut self, dir: Vector) -> Self { self.press = dir.normalize(); self }
    /// how far its slide lets it give (m; 15 mm unless set)
    pub fn travel(mut self, t: f32) -> Self { self.travel = t; self }
    /// its surface's friction (1.4, a grippy tread, unless set: a sprung plate is slicker)
    pub fn grip(mut self, g: f32) -> Self { self.grip = g; self }
    /// its surface's friction on an ALGAE, where it isn't `grip`: `grip` is then what it has on
    /// everything else (a CORAL)
    pub fn grip_algae(mut self, g: f32) -> Self { self.grip_algae = Some(g); self }
    /// a suction cup, not a roller: its surface doesn't move; run (speed over 0.5), a piece it's
    /// against is held to it where it touches, as the vacuum holds it, until it's switched off
    pub fn suction(mut self) -> Self { self.suction = true; self }
    /// turned by `count` motors of `kind` through `ratio` (motor turns per turn of the roller;
    /// negative, the other way), so its surface sags with load and stalls as a real motor's does.
    /// Every roller of a group set this way shares its group's motor (each with its own ratio);
    /// its group's speed set by the robot's code is then that motor's volts (`Io::volts`), or a
    /// surface speed asked of it (`Io::spin`) the volts that give it unloaded
    pub fn motor(mut self, kind: MotorKind, ratio: f32, count: f32) -> Self { self.drive = Some(Drive { kind, ratio, count, stator: f32::INFINITY, supply: f32::INFINITY }); self }
    /// its motor controller's current limits (A): on the motor's windings (stator) and drawn from
    /// the battery (supply)
    pub fn limits(mut self, stator: f32, supply: f32) -> Self { if let Some(d) = &mut self.drive { d.stator = stator; d.supply = supply; } self }
    /// a belt's (or a plate of wheels') pulley radius, for its motor's gearing
    pub fn pulley(mut self, r: f32) -> Self { self.radius = r; self }
    /// its surface speed (m/s) with its motor turning at w (rad/s)
    pub fn surface_at(&self, w: f32) -> f32 { self.drive.map(|d| w / d.ratio * self.radius).unwrap_or(0.0) }

    /// the way its surface moves at world point p (unit, world; zero on a flat end, or a suction
    /// cup), turning forward
    pub fn dir(&self, col: &Collider, p: Vector) -> Vector { Roller { speed: 1.0, ..*self }.surface(col, p) }

    /// its surface's velocity at world point p (relative to its own body), world frame
    pub fn surface(&self, col: &Collider, p: Vector) -> Vector {
        if self.suction { return Vector::ZERO; }
        let pose = col.position();
        if let Some(d) = self.belt { return pose.rotation * d * self.speed; }
        let axis = pose.rotation * self.axis;
        let rel = p - pose * self.center;
        let rel = rel - axis * rel.dot(axis);
        // (only its tread drives: a contact on its flat end, near the axis, doesn't)
        if rel.length() < 0.6 * self.radius { return Vector::ZERO; }
        axis.cross(rel).normalize_or_zero() * self.speed
    }
}

/// One touch on a motor's roller, as of the last step: how hard it can grip there (N: its normal
/// force times the friction), how fast the piece's surface there moves along the roller's (m/s,
/// relative to the roller, the way it turns forward), how stiffly it sticks once it's not
/// slipping (N per m/s), and what the piece pushes the roller round with whatever its speed (N at
/// its surface, + the way it turns forward: a squeezed ball springing back out of a hold)
#[derive(Debug, Clone, Copy)]
pub struct Grip { pub collider: ColliderHandle, pub cap: f32, pub v: f32, pub stiff: f32, pub push: f32 }

/// a motor's rotor (and what it turns, reflected through its gearing): an estimate (kg m^2): the
/// datasheets give none, a Kraken X60's rotor is roughly a 0.25 kg, 2 cm radius cylinder. It only
/// sets how fast a roller spins up (a few ms), not where it settles
pub const ROTOR_J: f32 = 5e-5;
/// the battery's volts, as the motors' curves are given at
pub const BATTERY: f32 = 12.0;

/// A group's motor (rollers.rs `Roller::motor`), turning each of its rollers through its own ratio
#[derive(Debug, Clone)]
pub struct Motor {
    pub group: &'static str,
    pub drive: Drive,
    /// its rollers: collider, ratio, radius
    pub members: Vec<(ColliderHandle, f32, f32)>,
    /// its speed (rad/s at the motor), the volts it's set to, and per motor: its winding (stator)
    /// current and what it draws from the battery (A), and the torque all of them make (N m)
    pub w: f32, pub volts: f32, pub current: f32, pub supply: f32, pub torque: f32,
    /// the touches on its rollers last step
    pub grips: Vec<Grip>,
}

/// What a robot's code reads of a group's motor (as a Talon FX or a SPARK reports it)
#[derive(Debug, Clone, Copy, Default)]
pub struct Load {
    /// the motor's speed (rotations per second, as a Talon FX reports its rotor's: + forward)
    pub rps: f32,
    /// the fraction of its free speed at the volts it's set to it has slowed by (0 unloaded, 1
    /// stalled)
    pub sag: f32,
    /// each motor's winding (stator) current and supply current (A), and their torque (N m)
    pub stator: f32,
    pub supply: f32,
    pub torque: f32,
}

impl Motor {
    pub fn new(group: &'static str, drive: Drive) -> Self { Motor { group, drive, members: Vec::new(), w: 0.0, volts: 0.0, current: 0.0, supply: 0.0, torque: 0.0, grips: Vec::new() } }

    /// one motor's current and its supply current at speed w (rad/s) set to v volts, its
    /// controller's limits applied (it lowers the volts it applies until both are within them)
    pub fn current_at(&self, w: f32, v: f32) -> (f32, f32) {
        let k = self.drive.kind;
        let (r, emf) = (k.r(), w / k.kv());
        let mut i = ((v - emf) / r).clamp(-self.drive.stator, self.drive.stator);
        // (the supply current: what it applies times its current, over the battery's volts)
        if ((emf + i * r) * i).abs() > self.drive.supply * BATTERY {
            // (the current, of the same sign, at which it draws just the limit: (emf + i r) i = +-S V,
            // + drawing, - giving back)
            let s = self.drive.supply * BATTERY * ((emf + i * r) * i).signum();
            let disc = (emf * emf + 4.0 * r * s).max(0.0);
            let roots = [(-emf + disc.sqrt()) / (2.0 * r), (-emf - disc.sqrt()) / (2.0 * r)];
            i = roots.into_iter().filter(|x| x.signum() == i.signum() || *x == 0.0).min_by(|a, b| a.abs().total_cmp(&b.abs())).unwrap_or(0.0);
        }
        (i, (emf + i * r) * i / BATTERY)
    }

    /// all its motors' torque at speed w set to v volts (less their own friction: what they draw
    /// turning free)
    pub fn torque_at(&self, w: f32, v: f32) -> f32 {
        let k = self.drive.kind;
        let (i, _) = self.current_at(w, v);
        self.drive.count * k.kt() * (i - k.free_a * (w / 2.0).clamp(-1.0, 1.0))
    }

    /// its free speed at v volts (rad/s)
    pub fn free_at(&self, v: f32) -> f32 { let k = self.drive.kind; k.kv() * (v - k.r() * k.free_a * v.signum()) }

    /// One step at v volts: its speed at the step's end, with its rotor's inertia and the touches on
    /// its rollers as of the last step, found implicitly (each touch slips at its grip, or sticks,
    /// turning with the piece), so a roller stalled by what it holds turns with it, as a real one does
    pub fn step(&mut self, v: f32, dt: f32) {
        self.volts = v.clamp(-BATTERY, BATTERY);
        let v = self.volts;
        let j = ROTOR_J * self.drive.count;
        let member = |c: ColliderHandle| self.members.iter().find(|m| m.0 == c).copied();
        // (what the touches take from it at speed w: each one's force times its radius, through its
        // ratio)
        let load = |w: f32| -> f32 {
            self.grips.iter().map(|g| {
                let Some((_, ratio, r)) = member(g.collider) else { return 0.0 };
                let s = w / ratio * r;
                (g.stiff * (s - g.v) - g.push).clamp(-g.cap, g.cap) * r / ratio
            }).sum()
        };
        let f = |w: f32| self.torque_at(w, v) - load(w) - j * (w - self.w) / dt;
        let top = 3.0 * self.drive.kind.free();
        let (mut lo, mut hi) = (-top, top);
        for _ in 0..48 { let m = 0.5 * (lo + hi); if f(m) > 0.0 { lo = m } else { hi = m } }
        self.w = 0.5 * (lo + hi);
        let (i, s) = self.current_at(self.w, v);
        self.current = i;
        self.supply = s;
        self.torque = self.torque_at(self.w, v);
    }

    /// what the robot's code reads of it
    pub fn load(&self) -> Load {
        let free = self.free_at(self.volts);
        let sag = if free.abs() > 1.0 { (1.0 - self.w / free).clamp(0.0, 1.0) } else { 0.0 };
        Load { rps: self.w / std::f32::consts::TAU, sag, stator: self.current, supply: self.supply, torque: self.torque }
    }
}

/// The rollers, by collider (shared with the physics step's hook)
#[derive(Default)]
pub struct Rollers { pub map: RwLock<HashMap<ColliderHandle, Roller>> }

impl Rollers {
    pub fn set(&self, h: ColliderHandle, r: Roller) { self.map.write().unwrap().insert(h, r); }
    pub fn speed(&self, h: ColliderHandle, s: f32) { if let Some(r) = self.map.write().unwrap().get_mut(&h) { r.speed = s; } }
    pub fn get(&self, h: ColliderHandle) -> Option<Roller> { self.map.read().unwrap().get(&h).copied() }
    pub fn remove(&self, h: ColliderHandle) { self.map.write().unwrap().remove(&h); }
}

impl PhysicsHooks for Rollers {
    fn modify_solver_contacts(&self, ctx: &mut ContactModificationContext) {
        let map = self.map.read().unwrap();
        let (r1, r2) = (map.get(&ctx.collider1).copied(), map.get(&ctx.collider2).copied());
        if r1.is_none() && r2.is_none() { return }
        let (c1, c2) = (&ctx.colliders[ctx.collider1], &ctx.colliders[ctx.collider2]);
        let Some(m) = ctx.rigid_mut() else { return };
        let n = *m.normal;
        for sc in m.solver_contacts.iter_mut() {
            // (the anchors are world points while the hook runs; the tangent velocity is body 1's
            // surface relative to body 2's: examples/belt.rs)
            let mut v = Vector::ZERO;
            if let Some(r) = r1 { v += r.surface(c1, sc.anchor1); }
            if let Some(r) = r2 { v -= r.surface(c2, sc.anchor2); }
            sc.tangent_velocity = v - n * v.dot(n);
        }
    }
}
