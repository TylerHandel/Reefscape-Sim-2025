//! A mesh built up from boxes, tubes and quads, each with its own vertex color: the venue, the
//! field's dressing and the robots' details are drawn with few meshes (one per material), so with
//! few draw calls, whatever they're made of.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;

#[derive(Default)]
pub struct Builder { pos: Vec<[f32; 3]>, nrm: Vec<[f32; 3]>, col: Vec<[f32; 4]>, uv: Vec<[f32; 2]>, idx: Vec<u32> }

/// a color as the vertex colors take it (linear)
pub fn lin(c: Color) -> [f32; 4] { c.to_linear().to_f32_array() }

impl Builder {
    pub fn is_empty(&self) -> bool { self.idx.is_empty() }

    /// one flat quad: its corners counterclockwise seen from the side it faces, their uvs
    pub fn quad(&mut self, p: [Vec3; 4], uv: [[f32; 2]; 4], c: [f32; 4]) {
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or(Vec3::Y);
        let b = self.pos.len() as u32;
        for k in 0..4 { self.pos.push(p[k].to_array()); self.nrm.push(n.to_array()); self.col.push(c); self.uv.push(uv[k]); }
        self.idx.extend([b, b + 1, b + 2, b, b + 2, b + 3]);
    }

    /// a box: its center, half-extents, turn; only the faces `faces` lets through (by their outward
    /// normal, in the box's frame)
    pub fn cuboid_some(&mut self, c: Vec3, h: Vec3, rot: Quat, col: [f32; 4], faces: impl Fn(Vec3) -> bool) {
        for (n, u, v) in [(Vec3::X, Vec3::Z, Vec3::Y), (-Vec3::X, -Vec3::Z, Vec3::Y), (Vec3::Y, Vec3::X, Vec3::Z), (-Vec3::Y, Vec3::X, -Vec3::Z), (Vec3::Z, -Vec3::X, Vec3::Y), (-Vec3::Z, Vec3::X, Vec3::Y)] {
            if !faces(n) { continue }
            let ext = |a: Vec3| h.dot(a.abs());
            let at = |x: f32, y: f32| c + rot * (n * ext(n) + u * ext(u) * x + v * ext(v) * y);
            let mut p = [at(-1.0, -1.0), at(1.0, -1.0), at(1.0, 1.0), at(-1.0, 1.0)];
            if (p[1] - p[0]).cross(p[2] - p[0]).dot(rot * n) < 0.0 { p.reverse(); }
            let (su, sv) = (2.0 * ext(u), 2.0 * ext(v));
            self.quad(p, [[0.0, 0.0], [su, 0.0], [su, sv], [0.0, sv]], col);
        }
    }
    pub fn cuboid(&mut self, c: Vec3, h: Vec3, rot: Quat, col: [f32; 4]) { self.cuboid_some(c, h, rot, col, |_| true); }
    /// a box standing level (no turn)
    pub fn block(&mut self, c: Vec3, h: Vec3, col: [f32; 4]) { self.cuboid(c, h, Quat::IDENTITY, col); }

    /// a tube from a to b, radius r, `sides` round, open ended
    pub fn tube(&mut self, a: Vec3, b: Vec3, r: f32, sides: usize, col: [f32; 4]) {
        let d = (b - a).normalize_or(Vec3::Y);
        let n0 = d.any_orthonormal_vector();
        let n1 = d.cross(n0);
        let base = self.pos.len() as u32;
        let len = a.distance(b);
        for s in 0..=sides {
            let t = s as f32 / sides as f32 * std::f32::consts::TAU;
            let n = n0 * t.cos() + n1 * t.sin();
            for (k, p) in [a, b].into_iter().enumerate() {
                self.pos.push((p + n * r).to_array());
                self.nrm.push(n.to_array());
                self.col.push(col);
                self.uv.push([s as f32 / sides as f32, k as f32 * len]);
            }
        }
        for s in 0..sides as u32 {
            let (i, j) = (base + 2 * s, base + 2 * s + 2);
            self.idx.extend([i, j, i + 1, i + 1, j, j + 1]);
        }
    }

    pub fn build(self) -> Mesh {
        Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.pos)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.nrm)
            .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.col)
            .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, self.uv)
            .with_inserted_indices(Indices::U32(self.idx))
    }
}

/// A box truss along a (to b), its chords at the corners of a square `size` across, laced with
/// diagonals every `size` along on each of its four sides; `up` which way its sides face
pub fn truss(b: &mut Builder, a: Vec3, e: Vec3, size: f32, up: Vec3, chord: f32, lace: f32, col: [f32; 4]) {
    let d = (e - a).normalize_or(Vec3::X);
    let u = (up - d * up.dot(d)).normalize_or(d.any_orthonormal_vector());
    let s = d.cross(u);
    let h = size / 2.0;
    let corners = [u * h + s * h, u * h - s * h, -u * h - s * h, -u * h + s * h];
    for c in corners { b.tube(a + c, e + c, chord, 6, col); }
    let len = a.distance(e);
    let n = (len / size).round().max(1.0) as usize;
    for k in 0..n {
        let (p0, p1) = (a + d * (len * k as f32 / n as f32), a + d * (len * (k + 1) as f32 / n as f32));
        for i in 0..4 {
            let (c0, c1) = (corners[i], corners[(i + 1) % 4]);
            // (alternate ways round, as welded truss is)
            if k % 2 == 0 { b.tube(p0 + c0, p1 + c1, lace, 4, col); } else { b.tube(p0 + c1, p1 + c0, lace, 4, col); }
        }
    }
    // (and its ends' frames)
    for p in [a, e] { for i in 0..4 { b.tube(p + corners[i], p + corners[(i + 1) % 4], lace, 4, col); } }
}
