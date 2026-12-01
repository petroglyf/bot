//! Triangle meshes: tessellated URDF primitives, normals, and binary STL output.
//!
//! Functions here panic only if a mesh exceeds `u32::MAX` vertices (glTF's index limit).

// Short names (`m`, `h`, `a`, `b`, `c`) read as the vector math they are.
#![allow(clippy::many_single_char_names)]
// Index overflow past u32::MAX vertices is documented once above.
#![allow(clippy::missing_panics_doc)]

use std::f64::consts::TAU;

/// An indexed triangle mesh in f32 (glTF's vertex format).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriMesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

/// Segments around a tessellated cylinder, capsule or sphere.
const SEGMENTS: u32 = 32;
/// Rings from pole to pole on a sphere (and per capsule cap, halved).
const RINGS: u32 = 16;

#[allow(clippy::cast_possible_truncation)] // glTF vertices are f32
fn v(x: f64, y: f64, z: f64) -> [f32; 3] {
    [x as f32, y as f32, z as f32]
}

impl TriMesh {
    fn push(&mut self, p: [f32; 3], n: [f32; 3]) -> u32 {
        let i = u32::try_from(self.positions.len()).expect("mesh fits u32 indices");
        self.positions.push(p);
        self.normals.push(n);
        i
    }

    /// A box of `size` centred on the origin, with flat faces.
    #[must_use]
    pub fn cuboid(size: [f64; 3]) -> Self {
        let h = size.map(|s| s / 2.0);
        let mut m = Self::default();
        // Each face: normal axis, sign; corners wound counter-clockwise from outside.
        for axis in 0..3 {
            for sign in [-1.0, 1.0] {
                let (u, w) = ((axis + 1) % 3, (axis + 2) % 3);
                let mut normal = [0.0; 3];
                normal[axis] = sign;
                let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
                let base = u32::try_from(m.positions.len()).expect("small");
                for (a, b) in corners {
                    let mut p = [0.0; 3];
                    p[axis] = sign * h[axis];
                    p[u] = a * h[u] * sign; // flip winding on the negative face
                    p[w] = b * h[w];
                    m.push(v(p[0], p[1], p[2]), v(normal[0], normal[1], normal[2]));
                }
                m.indices
                    .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
            }
        }
        m
    }

    /// A sphere of `radius` centred on the origin.
    #[must_use]
    pub fn sphere(radius: f64) -> Self {
        let mut m = Self::default();
        m.lathe(RINGS, |ring| {
            let phi = std::f64::consts::PI * f64::from(ring) / f64::from(RINGS);
            (
                radius * phi.sin(),
                -radius * phi.cos(),
                phi.sin(),
                -phi.cos(),
            )
        });
        m
    }

    /// A cylinder along Z (URDF convention), centred on the origin, with caps.
    #[must_use]
    pub fn cylinder(radius: f64, length: f64) -> Self {
        let h = length / 2.0;
        let mut m = Self::default();
        // Side: two rings with outward normals.
        m.lathe(1, |ring| (radius, if ring == 0 { -h } else { h }, 1.0, 0.0));
        m.cap(radius, -h, -1.0);
        m.cap(radius, h, 1.0);
        m
    }

    /// A capsule along Z: a cylinder of `length` with hemispherical ends of `radius`.
    #[must_use]
    pub fn capsule(radius: f64, length: f64) -> Self {
        let h = length / 2.0;
        let mut m = Self::default();
        let half = RINGS / 2;
        m.lathe(RINGS + 1, |ring| {
            // Rings 0..=half: bottom hemisphere; half+1..=RINGS+1: top hemisphere.
            let (k, z0) = if ring <= half {
                (ring, -h)
            } else {
                (ring - 1, h)
            };
            let phi = std::f64::consts::PI * f64::from(k) / f64::from(RINGS);
            (
                radius * phi.sin(),
                z0 - radius * phi.cos(),
                phi.sin(),
                -phi.cos(),
            )
        });
        m
    }

    /// Revolve a profile around Z. `profile(ring)` gives `(r, z, normal_r, normal_z)` for
    /// rings `0..=rings`.
    fn lathe(&mut self, rings: u32, profile: impl Fn(u32) -> (f64, f64, f64, f64)) {
        let base = u32::try_from(self.positions.len()).expect("small");
        for ring in 0..=rings {
            let (r, z, nr, nz) = profile(ring);
            for s in 0..=SEGMENTS {
                let theta = TAU * f64::from(s) / f64::from(SEGMENTS);
                let (c, sn) = (theta.cos(), theta.sin());
                self.push(v(r * c, r * sn, z), v(nr * c, nr * sn, nz));
            }
        }
        let stride = SEGMENTS + 1;
        for ring in 0..rings {
            for s in 0..SEGMENTS {
                let a = base + ring * stride + s;
                let b = a + stride;
                self.indices.extend([a, a + 1, b + 1, a, b + 1, b]);
            }
        }
    }

    /// A flat disc closing a cylinder at height `z`, facing `sign` (±1) along Z.
    fn cap(&mut self, radius: f64, z: f64, sign: f64) {
        let centre = self.push(v(0.0, 0.0, z), v(0.0, 0.0, sign));
        let first = u32::try_from(self.positions.len()).expect("small");
        for s in 0..=SEGMENTS {
            let theta = TAU * f64::from(s) / f64::from(SEGMENTS);
            self.push(
                v(radius * theta.cos(), radius * theta.sin(), z),
                v(0.0, 0.0, sign),
            );
        }
        for s in 0..SEGMENTS {
            let (a, b) = (first + s, first + s + 1);
            if sign > 0.0 {
                self.indices.extend([centre, a, b]);
            } else {
                self.indices.extend([centre, b, a]);
            }
        }
    }

    /// Area-weighted vertex normals, for meshes loaded without normals.
    pub fn compute_normals(&mut self) {
        let mut acc = vec![[0.0_f32; 3]; self.positions.len()];
        for tri in self.indices.chunks_exact(3) {
            let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| self.positions[i as usize]);
            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let n = [
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
            ];
            for &i in tri {
                for k in 0..3 {
                    acc[i as usize][k] += n[k];
                }
            }
        }
        self.normals = acc
            .into_iter()
            .map(|n| {
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                if len > 0.0 {
                    [n[0] / len, n[1] / len, n[2] / len]
                } else {
                    [0.0, 0.0, 1.0]
                }
            })
            .collect();
    }

    /// Append another mesh (used to merge multi-part mesh files).
    pub fn append(&mut self, other: &Self) {
        let base = u32::try_from(self.positions.len()).expect("mesh fits u32 indices");
        self.positions.extend_from_slice(&other.positions);
        self.normals.extend_from_slice(&other.normals);
        self.indices.extend(other.indices.iter().map(|i| i + base));
    }

    /// The mesh as a binary STL (80-byte header, then one record per triangle).
    #[must_use]
    pub fn to_stl(&self) -> Vec<u8> {
        let triangles = self.indices.len() / 3;
        let mut out = Vec::with_capacity(84 + triangles * 50);
        let mut header = [0u8; 80];
        let tag = b"to_gltf binary STL";
        header[..tag.len()].copy_from_slice(tag);
        out.extend_from_slice(&header);
        out.extend_from_slice(&u32::try_from(triangles).expect("fits").to_le_bytes());
        for tri in self.indices.chunks_exact(3) {
            let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| self.positions[i as usize]);
            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let n = [
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
            ];
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
                .sqrt()
                .max(f32::MIN_POSITIVE);
            for value in [n[0] / len, n[1] / len, n[2] / len]
                .iter()
                .chain(a.iter())
                .chain(b.iter())
                .chain(c.iter())
            {
                out.extend_from_slice(&value.to_le_bytes());
            }
            out.extend_from_slice(&[0, 0]); // attribute byte count
        }
        out
    }
}
