//! What the surfaces are made of, and the friction between a game piece and each.
//!
//! Rapier combines two colliders' coefficients by a rule (average, unless one says otherwise), which
//! can't say that the ALGAE's soft rubber skin is sticky on almost everything while the CORAL's hard
//! PVC slides on almost everything: averaged with an aluminium plate's 0.5 the rubber came out 0.75,
//! with a 0.1 "slick" plate 0.55, and a roller's tread took the larger of the two. So every surface a
//! piece can touch says what it is (`Material`, in its collider's user data: `WithMaterial`), and a
//! contact with a piece gets the friction of that pair from the table here (`pair`): an ALGAE's soft
//! patches and its core (algae.rs, world.rs's hook), a CORAL's outside and its bore, and the rollers'
//! treads (and the load their motors feel: robot.rs `grips`). Contacts with no piece in them keep
//! Rapier's own combined coefficients (the chassis on the field, a climber on a CAGE).
//!
//! Rapier has one coefficient per contact (it sticks until it slips at mu N, and slides at mu N):
//! the values here are the static ones, a gripper's job being to keep a piece from starting to slip.
//!
//! Sources (each value below says which, or that it's an estimate):
//!   [ETB] Engineering ToolBox, "Friction and Friction Coefficients for various Materials": rubber on
//!     rubber 1.16; rubber on dry concrete 0.6-0.85, on dry asphalt 0.9; polyethylene on itself and
//!     on steel 0.2; Plexiglas on steel 0.4-0.5; polystyrene on steel 0.3-0.35; nylon on steel 0.4.
//!   [LT] Lube-Tech plastics-on-steel table (as quoted with the Machinery's Handbook and Misumi's
//!     tables): PVC 0.30, HDPE 0.28, acetal homopolymer 0.20, copolymer 0.18, UHMWPE 0.12.
//!   [G63] K. A. Grosch, "The relation between the friction and visco-elastic properties of rubber",
//!     Proc. R. Soc. A 274 (1963): soft rubbers on smooth, hard, clean surfaces (glass, polished
//!     metal) reach friction coefficients of 1 to 3, by adhesion; less on rough or low-energy ones.
//!   [GAL] Gallagher Corp., "Polyurethane's coefficient of friction": urethane elastomers 0.2-2.5
//!     kinetic, softer (lower durometer) higher; Sunray Inc., the same trend.
//!   [AM] AndyMark's wheel pages: HiGrip wheel (am-0940) 0.95-1.0 on tight-pile carpet; compliant
//!     wheels (TPU tread on a polycarbonate core) 35A green, 40A orange, 50A blue, 60A black, "the
//!     softer, the grippier".
//!   [846] FRC 846, "Shooter Wheel Friction" (2012): a tilting-plate test of the Rebound Rumble
//!     ball (a rubber-covered foam basketball) gave 0.42 on bare aluminium, 0.83 on grooved.
//!   [CD25] Chief Delphi, "Reefscape intake wheels" and 2025 build threads: 35A wheels slip on the
//!     ALGAE where 50A ones grab it (as much about how far each squashes as their rubber), CORAL
//!     intakes work from 30A to 60A.
//!   [USER] the people who handled the pieces: "the ALGAE's rubber is super sticky on anything it
//!     touches, including compliant wheels".
//! No published measurement of the 2025 ALGAE's rubber (a Baden playground ball: soft, smooth,
//! slightly tacky) or the CORAL's cellular PVC against these surfaces was found. The rubber's values
//! follow [G63] (a soft rubber on smooth hard surfaces is well over 1), [ETB]'s rubber on rubber and
//! [USER]; the PVC's follow [LT]/[ETB] for a hard, glassy plastic. Where a value is an estimate it
//! says so.

use rapier3d::prelude::*;

/// A surface a game piece can touch
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Material {
    /// an ALGAE's skin: a soft, smooth natural-rubber playground ball (its shell and its core)
    Rubber,
    /// a CORAL: Schedule 40 cellular-core PVC, smooth, hard
    Pvc,
    /// bare or anodized aluminium: plates, tubes, standoffs, a robot's frame
    Aluminium,
    /// polycarbonate sheet: robots' plates, trays, guides; the field's panels
    Polycarbonate,
    /// HDPE (and UHMW) sheet
    Hdpe,
    /// acetal (Delrin)
    Acetal,
    /// painted steel: the REEF's pipes, the CAGES, the BARGE's truss
    Steel,
    /// the field's low-pile carpet
    Carpet,
    /// a bumper's cover (Cordura nylon fabric)
    Bumper,
    /// the NET's sling (nylon netting)
    Net,
    /// a compliant (TPU or TPE) wheel or star, molded flex wheel or Stealth wheel, of the
    /// durometer (Shore A) the CAD names
    Tpe(u8),
    /// a silicone tube over a roller
    Silicone,
    /// The Thrifty Bot's squish wheels (a soft TPE foam tread)
    Squish,
    /// a vacuum cup's lip (nitrile)
    Cup,
    /// grip tape (abrasive grit on a film)
    GripTape,
    /// a row of free-turning rollers (a bearing-mounted tube): it turns with what rolls over it, so it
    /// holds nothing back along it (friction all but none, standing for its turning)
    Idler,
}

/// how a material is kept in a collider's user data: this tag, the material's number and its
/// durometer, and the hull flags (field::rigid_hulls)
const TAG: u128 = 0x4D41_5452_u128 << 96;
const TAG_MASK: u128 = 0xFFFF_FFFF_u128 << 96;
/// a hull kept whole for the ALGAE's soft contacts, its rigid contacts made by its pieces
pub const HULL_WHOLE: u128 = 1 << 16;
/// a piece of such a hull (rigid contacts only: no ALGAE shell)
pub const HULL_PIECE: u128 = 1 << 17;

impl Material {
    fn code(self) -> (u8, u8) {
        match self {
            Material::Rubber => (1, 0), Material::Pvc => (2, 0), Material::Aluminium => (3, 0), Material::Polycarbonate => (4, 0),
            Material::Hdpe => (5, 0), Material::Acetal => (6, 0), Material::Steel => (7, 0), Material::Carpet => (8, 0),
            Material::Bumper => (9, 0), Material::Net => (10, 0), Material::Tpe(d) => (11, d), Material::Silicone => (12, 0),
            Material::Squish => (13, 0), Material::Cup => (14, 0), Material::GripTape => (15, 0), Material::Idler => (16, 0),
        }
    }
    fn from_code(k: u8, d: u8) -> Option<Material> {
        Some(match k {
            1 => Material::Rubber, 2 => Material::Pvc, 3 => Material::Aluminium, 4 => Material::Polycarbonate, 5 => Material::Hdpe,
            6 => Material::Acetal, 7 => Material::Steel, 8 => Material::Carpet, 9 => Material::Bumper, 10 => Material::Net,
            11 => Material::Tpe(d), 12 => Material::Silicone, 13 => Material::Squish, 14 => Material::Cup, 15 => Material::GripTape, 16 => Material::Idler,
            _ => return None,
        })
    }
    /// its user data (flags kept)
    pub fn tag(self, flags: u128) -> u128 { let (k, d) = self.code(); TAG | (flags & (HULL_WHOLE | HULL_PIECE)) | ((d as u128) << 8) | k as u128 }
}

/// a collider's material: an ALGAE's shell and core are rubber; anything else what its user data says
pub fn material(c: &Collider) -> Option<Material> { material_of(c.user_data) }

/// the material in user data
pub fn material_of(u: u128) -> Option<Material> {
    if u == crate::algae::SHELL || u == crate::algae::CORE { return Some(Material::Rubber) }
    if u & TAG_MASK != TAG { return None }
    Material::from_code((u & 0xFF) as u8, ((u >> 8) & 0xFF) as u8)
}

/// a collider's hull flags (HULL_WHOLE, HULL_PIECE), if it's tagged
pub fn hull_flags(u: u128) -> u128 { if u & TAG_MASK == TAG { u & (HULL_WHOLE | HULL_PIECE) } else { 0 } }

/// Setting a collider's material (its user data)
pub trait WithMaterial { fn material(self, m: Material) -> Self; }
impl WithMaterial for ColliderBuilder {
    fn material(mut self, m: Material) -> Self { let f = hull_flags(self.user_data); self.user_data = m.tag(f); self }
}

/// a compliant tread's friction on a piece, by its durometer: softer grips harder ([GAL], [AM]).
/// On the PVC from 1.3 at 35A down 0.01 a point (an estimate: compliant wheels on hard plastic are
/// commonly put at 1.0-1.4, the softest the most). On the ALGAE's rubber from 2.6 at 35A down 0.02 a
/// point: two soft, smooth elastomers, where adhesion friction runs 1-3 [G63] and [USER] found it
/// "super sticky" on compliant wheels; and a bound the real robots set: 2910's intake takes a REEF
/// ALGAE and holds it with only its two rollers (45A) touching the ball's front, 15 and 32 degrees
/// either side of the way they pull it, which friction can only do past about 2.35 (r2910.rs). Not a
/// measurement: the pair has none published.
fn tpe(d: u8, rubber: bool) -> f32 {
    let d = d.clamp(20, 90) as f32;
    if rubber { (2.6 - (d - 35.0) * 0.02).clamp(1.6, 2.8) } else { (1.3 - (d - 35.0) * 0.01).clamp(0.85, 1.4) }
}

/// The friction between an ALGAE's rubber and m
pub fn on_rubber(m: Material) -> f32 {
    match m {
        // ([ETB] 1.16)
        Material::Rubber => 1.16,
        // (estimate: soft rubber on smooth hard PVC, [G63])
        Material::Pvc => 1.0,
        // (estimate, [G63] and [USER]: soft rubber on smooth metal and glassy plastic, by adhesion;
        // [846]'s 0.42 for a basketball on bare aluminium is a pebbled, harder cover)
        Material::Aluminium => 1.0,
        Material::Polycarbonate => 1.1,
        // (estimates: low surface energy, less adhesion)
        Material::Hdpe => 0.7,
        Material::Acetal => 0.75,
        Material::Steel => 1.0,
        // (estimate: [ETB]'s rubber on dry concrete 0.6-0.85 for a textured surface, and the
        // sticky rubber [USER]; a HiGrip tread 0.95-1.0 on carpet [AM])
        Material::Carpet => 1.0,
        Material::Bumper => 1.0,
        Material::Net => 0.9,
        Material::Tpe(d) => tpe(d, true),
        // (estimates: silicone as tacky as the softest TPE; the squish wheels' foam tread the softest)
        Material::Silicone => 2.4,
        Material::Squish => 2.6,
        Material::Cup => 1.5,
        Material::GripTape => 1.5,
        Material::Idler => 0.05,
    }
}

/// The friction between a CORAL's PVC and m
pub fn on_pvc(m: Material) -> f32 {
    match m {
        Material::Rubber => 1.0,
        // (estimate: a hard glassy plastic on itself, as polystyrene's 0.5 [ETB], PVC on steel 0.30 [LT])
        Material::Pvc => 0.4,
        // (estimates from [LT]'s PVC on steel 0.30 and [ETB]'s Plexiglas on steel 0.4-0.5)
        Material::Aluminium => 0.35,
        Material::Polycarbonate => 0.35,
        // ([ETB] polyethylene 0.2, [LT] HDPE on steel 0.28, acetal 0.18-0.20)
        Material::Hdpe => 0.22,
        Material::Acetal => 0.2,
        // ([LT] 0.30)
        Material::Steel => 0.3,
        // (estimate: a hard tube on low-pile carpet)
        Material::Carpet => 0.5,
        // (estimate: nylon fabric; nylon on steel 0.4 [ETB])
        Material::Bumper => 0.4,
        Material::Net => 0.4,
        Material::Tpe(d) => tpe(d, false),
        // (estimates)
        Material::Silicone => 1.0,
        Material::Squish => 1.3,
        Material::Cup => 0.9,
        Material::GripTape => 0.9,
        Material::Idler => 0.05,
    }
}

/// The friction for a contact between a and b, if one of them is a game piece
pub fn pair(a: Option<Material>, b: Option<Material>) -> Option<f32> {
    match (a, b) {
        (Some(Material::Rubber), Some(o)) | (Some(o), Some(Material::Rubber)) => Some(on_rubber(o)),
        (Some(Material::Pvc), Some(o)) | (Some(o), Some(Material::Pvc)) => Some(on_pvc(o)),
        _ => None,
    }
}

/// The friction between two colliders where one is a piece: the table's, or (the other with no
/// material given) as Rapier would combine their own coefficients
pub fn friction(c1: &Collider, c2: &Collider) -> f32 {
    pair(material(c1), material(c2)).unwrap_or_else(|| CoefficientCombineRule::combine(c1.friction(), c2.friction(), c1.friction_combine_rule(), c2.friction_combine_rule()))
}
