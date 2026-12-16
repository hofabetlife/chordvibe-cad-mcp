//! Pure-Rust Surface Nets Voxel Remesher, Flat Triangle BVH, Surface Raycaster,
//! and Catmull-Rom Curve-to-Tube / Hair Strand Mesh Generator.

use serde::{Deserialize, Serialize};

use crate::error::CadError;
use crate::sculpt::recompute_welded_normals;
use crate::topology::{BoundingBox, FaceInfo, FaceKind, TriangleMesh, Vertex};

/// Result of a ray intersection or closest-point surface query on a [`TriangleMesh`].
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceHit {
    /// World/part-local hit coordinates `[x, y, z]` in SI meters.
    pub position: [f64; 3],
    /// Unit outward surface normal at the hit point.
    pub normal: [f64; 3],
    /// Distance from ray origin (for raycast) or from query point (for closest-point) in meters.
    pub distance: f64,
    /// Index of the hit triangle in `mesh.indices`.
    pub triangle_index: usize,
    /// Named topological face ID (`0` if untagged).
    pub face_id: u32,
}

#[derive(Debug, Clone, Copy)]
struct BvhNode {
    min: [f64; 3],
    max: [f64; 3],
    left_or_start: usize,
    count: usize,
}

/// Compact flat AABB-BVH over a [`TriangleMesh`] for fast raycasting and closest-point SDF queries.
#[derive(Debug, Clone)]
pub struct MeshBvh {
    positions: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    tris: Vec<[usize; 3]>,
    face_ids: Vec<u32>,
    tri_order: Vec<usize>,
    nodes: Vec<BvhNode>,
}

impl MeshBvh {
    /// Builds a flat AABB-BVH from `mesh`.
    pub fn build(mesh: &TriangleMesh) -> Self {
        let positions: Vec<[f64; 3]> = mesh.vertices.iter().map(|v| v.position).collect();
        let normals: Vec<[f64; 3]> = mesh.vertices.iter().map(|v| v.normal).collect();
        let mut tris = Vec::with_capacity(mesh.indices.len());
        let mut face_ids = Vec::with_capacity(mesh.indices.len());

        for (t_idx, &[a, b, c]) in mesh.indices.iter().enumerate() {
            let ua = a as usize;
            let ub = b as usize;
            let uc = c as usize;
            if ua < positions.len() && ub < positions.len() && uc < positions.len() {
                tris.push([ua, ub, uc]);
                face_ids.push(mesh.face_ids.get(t_idx).copied().unwrap_or(0));
            }
        }

        let n = tris.len();
        if n == 0 {
            return Self {
                positions,
                normals,
                tris,
                face_ids,
                tri_order: Vec::new(),
                nodes: Vec::new(),
            };
        }

        let mut centroids = Vec::with_capacity(n);
        let mut tri_mins = Vec::with_capacity(n);
        let mut tri_maxs = Vec::with_capacity(n);
        for &[a, b, c] in &tris {
            let pa = positions[a];
            let pb = positions[b];
            let pc = positions[c];
            centroids.push([
                (pa[0] + pb[0] + pc[0]) / 3.0,
                (pa[1] + pb[1] + pc[1]) / 3.0,
                (pa[2] + pb[2] + pc[2]) / 3.0,
            ]);
            tri_mins.push([
                pa[0].min(pb[0]).min(pc[0]),
                pa[1].min(pb[1]).min(pc[1]),
                pa[2].min(pb[2]).min(pc[2]),
            ]);
            tri_maxs.push([
                pa[0].max(pb[0]).max(pc[0]),
                pa[1].max(pb[1]).max(pc[1]),
                pa[2].max(pb[2]).max(pc[2]),
            ]);
        }

        let mut tri_order: Vec<usize> = (0..n).collect();
        let mut nodes = Vec::with_capacity(n * 2);
        Self::build_recursive(&mut tri_order, 0, n, &centroids, &tri_mins, &tri_maxs, &mut nodes);

        Self {
            positions,
            normals,
            tris,
            face_ids,
            tri_order,
            nodes,
        }
    }

    fn build_recursive(
        tri_order: &mut [usize],
        start: usize,
        end: usize,
        centroids: &[[f64; 3]],
        tri_mins: &[[f64; 3]],
        tri_maxs: &[[f64; 3]],
        nodes: &mut Vec<BvhNode>,
    ) -> usize {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for &t in &tri_order[start..end] {
            for k in 0..3 {
                bmin[k] = bmin[k].min(tri_mins[t][k]);
                bmax[k] = bmax[k].max(tri_maxs[t][k]);
            }
        }

        let count = end - start;
        let node_idx = nodes.len();
        if count <= 4 {
            nodes.push(BvhNode {
                min: bmin,
                max: bmax,
                left_or_start: start,
                count,
            });
            return node_idx;
        }

        let dx = bmax[0] - bmin[0];
        let dy = bmax[1] - bmin[1];
        let dz = bmax[2] - bmin[2];
        let axis = if dx >= dy && dx >= dz {
            0
        } else if dy >= dz {
            1
        } else {
            2
        };

        let mid = start + count / 2;
        tri_order[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
            centroids[a][axis].total_cmp(&centroids[b][axis])
        });

        nodes.push(BvhNode {
            min: bmin,
            max: bmax,
            left_or_start: 0,
            count: 0,
        });

        let left_idx =
            Self::build_recursive(tri_order, start, mid, centroids, tri_mins, tri_maxs, nodes);
        let right_idx =
            Self::build_recursive(tri_order, mid, end, centroids, tri_mins, tri_maxs, nodes);
        debug_assert_eq!(left_idx, node_idx + 1);
        nodes[node_idx].left_or_start = right_idx;
        node_idx
    }

    #[inline]
    fn aabb_dist_sq(p: [f64; 3], min: [f64; 3], max: [f64; 3]) -> f64 {
        let mut d2 = 0.0;
        for k in 0..3 {
            if p[k] < min[k] {
                let d = min[k] - p[k];
                d2 += d * d;
            } else if p[k] > max[k] {
                let d = p[k] - max[k];
                d2 += d * d;
            }
        }
        d2
    }

    #[inline]
    fn ray_aabb_hit(
        origin: [f64; 3],
        inv_dir: [f64; 3],
        min: [f64; 3],
        max: [f64; 3],
        max_t: f64,
    ) -> Option<f64> {
        let mut tmin = 0.0_f64;
        let mut tmax = max_t;
        for k in 0..3 {
            let t1 = (min[k] - origin[k]) * inv_dir[k];
            let t2 = (max[k] - origin[k]) * inv_dir[k];
            let (ta, tb) = if t1 <= t2 { (t1, t2) } else { (t2, t1) };
            tmin = tmin.max(ta);
            tmax = tmax.min(tb);
            if tmax < tmin {
                return None;
            }
        }
        Some(tmin)
    }

    fn tri_interpolated_normal(&self, t_idx: usize, u: f64, v: f64) -> [f64; 3] {
        let [ia, ib, ic] = self.tris[t_idx];
        let w = 1.0 - u - v;
        let pa = self.positions[ia];
        let pb = self.positions[ib];
        let pc = self.positions[ic];
        let e1 = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let e2 = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
        let gx = e1[1] * e2[2] - e1[2] * e2[1];
        let gy = e1[2] * e2[0] - e1[0] * e2[2];
        let gz = e1[0] * e2[1] - e1[1] * e2[0];
        let g_len = (gx * gx + gy * gy + gz * gz).sqrt();
        let geo = if g_len > 1e-14 {
            [gx / g_len, gy / g_len, gz / g_len]
        } else {
            [0.0, 0.0, 1.0]
        };

        let na = self.normals[ia];
        let nb = self.normals[ib];
        let nc = self.normals[ic];
        let sx = na[0] * w + nb[0] * u + nc[0] * v;
        let sy = na[1] * w + nb[1] * u + nc[1] * v;
        let sz = na[2] * w + nb[2] * u + nc[2] * v;
        let s_len = (sx * sx + sy * sy + sz * sz).sqrt();
        if s_len > 1e-12 {
            let sn = [sx / s_len, sy / s_len, sz / s_len];
            // Keep outward geometric orientation if stored vertex normal disagrees.
            if sn[0] * geo[0] + sn[1] * geo[1] + sn[2] * geo[2] >= 0.0 {
                sn
            } else {
                geo
            }
        } else {
            geo
        }
    }

    /// Casts a ray `(origin, direction)` and returns all triangle intersections sorted by distance.
    pub fn raycast_all(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
        max_distance: Option<f64>,
    ) -> Vec<SurfaceHit> {
        let mut hits = Vec::new();
        if self.nodes.is_empty() {
            return hits;
        }
        let d_len = (direction[0] * direction[0]
            + direction[1] * direction[1]
            + direction[2] * direction[2])
            .sqrt();
        if !d_len.is_finite() || d_len <= 1e-15 {
            return hits;
        }
        let dir = [direction[0] / d_len, direction[1] / d_len, direction[2] / d_len];
        let inv_dir = [
            if dir[0].abs() > 1e-15 { 1.0 / dir[0] } else { 1e15_f64.copysign(dir[0]) },
            if dir[1].abs() > 1e-15 { 1.0 / dir[1] } else { 1e15_f64.copysign(dir[1]) },
            if dir[2].abs() > 1e-15 { 1.0 / dir[2] } else { 1e15_f64.copysign(dir[2]) },
        ];
        let max_t = max_distance.filter(|m| m.is_finite() && *m > 0.0).unwrap_or(f64::INFINITY);

        let mut stack = Vec::with_capacity(64);
        stack.push(0usize);

        while let Some(node_idx) = stack.pop() {
            let node = self.nodes[node_idx];
            if Self::ray_aabb_hit(origin, inv_dir, node.min, node.max, max_t).is_none() {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_start;
                for &t_idx in &self.tri_order[start..start + node.count] {
                    let [ia, ib, ic] = self.tris[t_idx];
                    if let Some((t, u, v)) = ray_triangle_moller_trumbore(
                        origin,
                        dir,
                        self.positions[ia],
                        self.positions[ib],
                        self.positions[ic],
                    ) {
                        if t >= 0.0 && t <= max_t {
                            let pos = [
                                origin[0] + dir[0] * t,
                                origin[1] + dir[1] * t,
                                origin[2] + dir[2] * t,
                            ];
                            let normal = self.tri_interpolated_normal(t_idx, u, v);
                            hits.push(SurfaceHit {
                                position: pos,
                                normal,
                                distance: t,
                                triangle_index: t_idx,
                                face_id: self.face_ids[t_idx],
                            });
                        }
                    }
                }
            } else {
                stack.push(node_idx + 1);
                stack.push(node.left_or_start);
            }
        }

        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        hits
    }

    /// Casts a ray and returns the nearest intersection (`t >= 0`).
    pub fn raycast_nearest(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
        max_distance: Option<f64>,
    ) -> Option<SurfaceHit> {
        if self.nodes.is_empty() {
            return None;
        }
        let d_len = (direction[0] * direction[0]
            + direction[1] * direction[1]
            + direction[2] * direction[2])
            .sqrt();
        if !d_len.is_finite() || d_len <= 1e-15 {
            return None;
        }
        let dir = [direction[0] / d_len, direction[1] / d_len, direction[2] / d_len];
        let inv_dir = [
            if dir[0].abs() > 1e-15 { 1.0 / dir[0] } else { 1e15_f64.copysign(dir[0]) },
            if dir[1].abs() > 1e-15 { 1.0 / dir[1] } else { 1e15_f64.copysign(dir[1]) },
            if dir[2].abs() > 1e-15 { 1.0 / dir[2] } else { 1e15_f64.copysign(dir[2]) },
        ];
        let mut best_t = max_distance.filter(|m| m.is_finite() && *m > 0.0).unwrap_or(f64::INFINITY);
        let mut best: Option<(usize, f64, f64, f64)> = None;

        let mut stack = Vec::with_capacity(64);
        stack.push(0usize);

        while let Some(node_idx) = stack.pop() {
            let node = self.nodes[node_idx];
            if Self::ray_aabb_hit(origin, inv_dir, node.min, node.max, best_t).is_none() {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_start;
                for &t_idx in &self.tri_order[start..start + node.count] {
                    let [ia, ib, ic] = self.tris[t_idx];
                    if let Some((t, u, v)) = ray_triangle_moller_trumbore(
                        origin,
                        dir,
                        self.positions[ia],
                        self.positions[ib],
                        self.positions[ic],
                    ) {
                        if t >= 0.0 && t < best_t {
                            best_t = t;
                            best = Some((t_idx, t, u, v));
                        }
                    }
                }
            } else {
                let left = node_idx + 1;
                let right = node.left_or_start;
                let tl = Self::ray_aabb_hit(origin, inv_dir, self.nodes[left].min, self.nodes[left].max, best_t);
                let tr = Self::ray_aabb_hit(origin, inv_dir, self.nodes[right].min, self.nodes[right].max, best_t);
                match (tl, tr) {
                    (Some(dl), Some(dr)) => {
                        if dl < dr {
                            stack.push(right);
                            stack.push(left);
                        } else {
                            stack.push(left);
                            stack.push(right);
                        }
                    }
                    (Some(_), None) => stack.push(left),
                    (None, Some(_)) => stack.push(right),
                    (None, None) => {}
                }
            }
        }

        best.map(|(t_idx, t, u, v)| SurfaceHit {
            position: [
                origin[0] + dir[0] * t,
                origin[1] + dir[1] * t,
                origin[2] + dir[2] * t,
            ],
            normal: self.tri_interpolated_normal(t_idx, u, v),
            distance: t,
            triangle_index: t_idx,
            face_id: self.face_ids[t_idx],
        })
    }

    /// Finds the closest surface point on the mesh to `point`.
    pub fn closest_point(&self, point: [f64; 3]) -> Option<SurfaceHit> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best_dist_sq = f64::INFINITY;
        let mut best: Option<(usize, [f64; 3], f64, f64)> = None;

        let mut stack = Vec::with_capacity(64);
        stack.push(0usize);

        while let Some(node_idx) = stack.pop() {
            let node = self.nodes[node_idx];
            if Self::aabb_dist_sq(point, node.min, node.max) >= best_dist_sq {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_start;
                for &t_idx in &self.tri_order[start..start + node.count] {
                    let [ia, ib, ic] = self.tris[t_idx];
                    let (cp, d2, u, v) = closest_point_on_triangle(
                        point,
                        self.positions[ia],
                        self.positions[ib],
                        self.positions[ic],
                    );
                    if d2 < best_dist_sq {
                        best_dist_sq = d2;
                        best = Some((t_idx, cp, u, v));
                    }
                }
            } else {
                let left = node_idx + 1;
                let right = node.left_or_start;
                let dl = Self::aabb_dist_sq(point, self.nodes[left].min, self.nodes[left].max);
                let dr = Self::aabb_dist_sq(point, self.nodes[right].min, self.nodes[right].max);
                if dl < dr {
                    if dr < best_dist_sq {
                        stack.push(right);
                    }
                    if dl < best_dist_sq {
                        stack.push(left);
                    }
                } else {
                    if dl < best_dist_sq {
                        stack.push(left);
                    }
                    if dr < best_dist_sq {
                        stack.push(right);
                    }
                }
            }
        }

        best.map(|(t_idx, cp, u, v)| SurfaceHit {
            position: cp,
            normal: self.tri_interpolated_normal(t_idx, u, v),
            distance: best_dist_sq.sqrt(),
            triangle_index: t_idx,
            face_id: self.face_ids[t_idx],
        })
    }
}

/// Möller–Trumbore two-sided ray-triangle intersection returning `(t, u, v)` for `t >= 0`.
#[inline]
fn ray_triangle_moller_trumbore(
    origin: [f64; 3],
    dir: [f64; 3],
    v0: [f64; 3],
    v1: [f64; 3],
    v2: [f64; 3],
) -> Option<(f64, f64, f64)> {
    let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
    let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
    let h = [
        dir[1] * e2[2] - dir[2] * e2[1],
        dir[2] * e2[0] - dir[0] * e2[2],
        dir[0] * e2[1] - dir[1] * e2[0],
    ];
    let a = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if a.abs() < 1e-14 {
        return None;
    }
    let f = 1.0 / a;
    let s = [origin[0] - v0[0], origin[1] - v0[1], origin[2] - v0[2]];
    let u = f * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = [
        s[1] * e1[2] - s[2] * e1[1],
        s[2] * e1[0] - s[0] * e1[2],
        s[0] * e1[1] - s[1] * e1[0],
    ];
    let v = f * (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]);
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
    if t >= -1e-9 {
        Some((t.max(0.0), u.clamp(0.0, 1.0), v.clamp(0.0, 1.0)))
    } else {
        None
    }
}

/// Exact closest point on triangle `(a, b, c)` returning `(closest_point, dist_sq, u, v)`
/// where `closest = (1-u-v)*a + u*b + v*c`.
#[inline]
fn closest_point_on_triangle(
    p: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> ([f64; 3], f64, f64, f64) {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];

    let d1 = ab[0] * ap[0] + ab[1] * ap[1] + ab[2] * ap[2];
    let d2 = ac[0] * ap[0] + ac[1] * ap[1] + ac[2] * ap[2];
    if d1 <= 0.0 && d2 <= 0.0 {
        let d2sq = ap[0] * ap[0] + ap[1] * ap[1] + ap[2] * ap[2];
        return (a, d2sq, 0.0, 0.0);
    }

    let bp = [p[0] - b[0], p[1] - b[1], p[2] - b[2]];
    let d3 = ab[0] * bp[0] + ab[1] * bp[1] + ab[2] * bp[2];
    let d4 = ac[0] * bp[0] + ac[1] * bp[1] + ac[2] * bp[2];
    if d3 >= 0.0 && d4 <= d3 {
        let d2sq = bp[0] * bp[0] + bp[1] * bp[1] + bp[2] * bp[2];
        return (b, d2sq, 1.0, 0.0);
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let u = d1 / (d1 - d3);
        let cp = [a[0] + u * ab[0], a[1] + u * ab[1], a[2] + u * ab[2]];
        let d2sq = (p[0] - cp[0]).powi(2) + (p[1] - cp[1]).powi(2) + (p[2] - cp[2]).powi(2);
        return (cp, d2sq, u, 0.0);
    }

    let cpv = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
    let d5 = ab[0] * cpv[0] + ab[1] * cpv[1] + ab[2] * cpv[2];
    let d6 = ac[0] * cpv[0] + ac[1] * cpv[1] + ac[2] * cpv[2];
    if d6 >= 0.0 && d5 <= d6 {
        let d2sq = cpv[0] * cpv[0] + cpv[1] * cpv[1] + cpv[2] * cpv[2];
        return (c, d2sq, 0.0, 1.0);
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let v = d2 / (d2 - d6);
        let cp = [a[0] + v * ac[0], a[1] + v * ac[1], a[2] + v * ac[2]];
        let d2sq = (p[0] - cp[0]).powi(2) + (p[1] - cp[1]).powi(2) + (p[2] - cp[2]).powi(2);
        return (cp, d2sq, 0.0, v);
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let cp = [
            b[0] + w * (c[0] - b[0]),
            b[1] + w * (c[1] - b[1]),
            b[2] + w * (c[2] - b[2]),
        ];
        let d2sq = (p[0] - cp[0]).powi(2) + (p[1] - cp[1]).powi(2) + (p[2] - cp[2]).powi(2);
        return (cp, d2sq, 1.0 - w, w);
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let cp = [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ];
    let d2sq = (p[0] - cp[0]).powi(2) + (p[1] - cp[1]).powi(2) + (p[2] - cp[2]).powi(2);
    (cp, d2sq, v, w)
}

/// Convenience raycast on a [`TriangleMesh`] returning the nearest hit.
pub fn raycast_mesh(
    mesh: &TriangleMesh,
    origin: [f64; 3],
    direction: [f64; 3],
    max_distance: Option<f64>,
) -> Option<SurfaceHit> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return None;
    }
    MeshBvh::build(mesh).raycast_nearest(origin, direction, max_distance)
}

/// Convenience closest-point query on a [`TriangleMesh`].
pub fn closest_point_on_mesh(mesh: &TriangleMesh, point: [f64; 3]) -> Option<SurfaceHit> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return None;
    }
    MeshBvh::build(mesh).closest_point(point)
}

/// Extracts Surface Nets dual mesh from a signed distance field `sdf(p) < 0` inside `bounds`.
///
/// Guarantees a closed, consistently outward-wound manifold triangle mesh with Taubin smoothing.
pub fn surface_nets_from_sdf<F>(
    bounds: BoundingBox,
    voxel_size_m: f64,
    smooth_iterations: usize,
    sdf: F,
) -> Result<TriangleMesh, CadError>
where
    F: Fn([f64; 3]) -> f64,
{
    if bounds.is_empty() {
        return Err(CadError::EvaluationError("Surface Nets bounds are empty".into()));
    }
    if !voxel_size_m.is_finite() || voxel_size_m <= 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "voxel_size must be positive, got: {voxel_size_m}"
        )));
    }

    let dims = bounds.dimensions();
    let max_dim = dims[0].max(dims[1]).max(dims[2]).max(1e-6);
    let min_safe_voxel = max_dim / 180.0;
    let h = voxel_size_m.max(min_safe_voxel);
    let pad = h * 2.5;
    let origin = [bounds.min[0] - pad, bounds.min[1] - pad, bounds.min[2] - pad];
    let nx = (((dims[0] + 2.0 * pad) / h).ceil() as usize).clamp(4, 200);
    let ny = (((dims[1] + 2.0 * pad) / h).ceil() as usize).clamp(4, 200);
    let nz = (((dims[2] + 2.0 * pad) / h).ceil() as usize).clamp(4, 200);

    let sx = nx + 1;
    let sy = ny + 1;
    let sz = nz + 1;
    let mut values = vec![0.0_f64; sx * sy * sz];

    let idx = |ix: usize, iy: usize, iz: usize| -> usize { (ix * sy + iy) * sz + iz };

    for ix in 0..=nx {
        let x = origin[0] + (ix as f64) * h;
        for iy in 0..=ny {
            let y = origin[1] + (iy as f64) * h;
            for iz in 0..=nz {
                let z = origin[2] + (iz as f64) * h;
                let force_outside =
                    ix == 0 || iy == 0 || iz == 0 || ix == nx || iy == ny || iz == nz;
                values[idx(ix, iy, iz)] = if force_outside {
                    sdf([x, y, z]).abs().max(h)
                } else {
                    sdf([x, y, z])
                };
            }
        }
    }

    extract_surface_nets_from_grid(origin, h, nx, ny, nz, &values, smooth_iterations, None)
}

#[allow(clippy::too_many_arguments)]
fn extract_surface_nets_from_grid(
    origin: [f64; 3],
    h: f64,
    nx: usize,
    ny: usize,
    nz: usize,
    values: &[f64],
    smooth_iterations: usize,
    project_bvh: Option<(&MeshBvh, f64)>,
) -> Result<TriangleMesh, CadError> {
    let sy = ny + 1;
    let sz = nz + 1;
    let c_idx = |ix: usize, iy: usize, iz: usize| -> usize { (ix * sy + iy) * sz + iz };
    let cell_idx = |cx: usize, cy: usize, cz: usize| -> usize { (cx * ny + cy) * nz + cz };

    // Repair checkerboard faces in XY, XZ, YZ so every grid face has <= 2 crossing edges,
    // which mathematically prevents degree-4 non-manifold edges in Surface Nets.
    let mut values_owned = values.to_vec();
    for _pass in 0..6 {
        let mut changed = false;
        let fix_quad = |vals: &mut [f64], k00: usize, k10: usize, k01: usize, k11: usize, flip_ok: [bool; 4]| -> bool {
            let b00 = vals[k00] < 0.0;
            let b10 = vals[k10] < 0.0;
            let b01 = vals[k01] < 0.0;
            let b11 = vals[k11] < 0.0;
            if b00 == b11 && b10 == b01 && b00 != b10 {
                // Flip one outside corner to inside (or inside to outside if boundary locked)
                let candidates = [(k00, b00, flip_ok[0]), (k10, b10, flip_ok[1]), (k01, b01, flip_ok[2]), (k11, b11, flip_ok[3])];
                for &(k, is_in, ok) in &candidates {
                    if !is_in && ok {
                        vals[k] = -0.15 * h;
                        return true;
                    }
                }
                for &(k, is_in, ok) in &candidates {
                    if is_in && ok {
                        vals[k] = 0.15 * h;
                        return true;
                    }
                }
            }
            false
        };

        // Z-constant faces (XY)
        for iz in 1..nz {
            for ix in 0..nx {
                for iy in 0..ny {
                    let ok = [ix > 0 && iy > 0, ix + 1 < nx && iy > 0, ix > 0 && iy + 1 < ny, ix + 1 < nx && iy + 1 < ny];
                    if fix_quad(
                        &mut values_owned,
                        c_idx(ix, iy, iz),
                        c_idx(ix + 1, iy, iz),
                        c_idx(ix, iy + 1, iz),
                        c_idx(ix + 1, iy + 1, iz),
                        ok,
                    ) {
                        changed = true;
                    }
                }
            }
        }
        // Y-constant faces (XZ)
        for iy in 1..ny {
            for ix in 0..nx {
                for iz in 0..nz {
                    let ok = [ix > 0 && iz > 0, ix + 1 < nx && iz > 0, ix > 0 && iz + 1 < nz, ix + 1 < nx && iz + 1 < nz];
                    if fix_quad(
                        &mut values_owned,
                        c_idx(ix, iy, iz),
                        c_idx(ix + 1, iy, iz),
                        c_idx(ix, iy, iz + 1),
                        c_idx(ix + 1, iy, iz + 1),
                        ok,
                    ) {
                        changed = true;
                    }
                }
            }
        }
        // X-constant faces (YZ)
        for ix in 1..nx {
            for iy in 0..ny {
                for iz in 0..nz {
                    let ok = [iy > 0 && iz > 0, iy + 1 < ny && iz > 0, iy > 0 && iz + 1 < nz, iy + 1 < ny && iz + 1 < nz];
                    if fix_quad(
                        &mut values_owned,
                        c_idx(ix, iy, iz),
                        c_idx(ix, iy + 1, iz),
                        c_idx(ix, iy, iz + 1),
                        c_idx(ix, iy + 1, iz + 1),
                        ok,
                    ) {
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }
    let values = &values_owned;

    const EDGE_CORNERS: [(usize, usize); 12] = [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7),
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];

    let mut cell_to_vert = vec![u32::MAX; nx * ny * nz];
    let mut positions: Vec<[f64; 3]> = Vec::new();

    for cx in 0..nx {
        let x0 = origin[0] + (cx as f64) * h;
        for cy in 0..ny {
            let y0 = origin[1] + (cy as f64) * h;
            for cz in 0..nz {
                let z0 = origin[2] + (cz as f64) * h;
                let mut corner_vals = [0.0_f64; 8];
                let mut corner_pos = [[0.0_f64; 3]; 8];
                let mut mask = 0u8;
                for c in 0..8 {
                    let dx = c & 1;
                    let dy = (c >> 1) & 1;
                    let dz = (c >> 2) & 1;
                    let val = values[c_idx(cx + dx, cy + dy, cz + dz)];
                    corner_vals[c] = val;
                    corner_pos[c] = [
                        x0 + (dx as f64) * h,
                        y0 + (dy as f64) * h,
                        z0 + (dz as f64) * h,
                    ];
                    if val < 0.0 {
                        mask |= 1 << c;
                    }
                }
                if mask == 0 || mask == 255 {
                    continue;
                }

                let mut sum = [0.0_f64; 3];
                let mut crossings = 0usize;
                for &(a, b) in &EDGE_CORNERS {
                    let va = corner_vals[a];
                    let vb = corner_vals[b];
                    if (va < 0.0) != (vb < 0.0) {
                        let denom = va - vb;
                        let t = if denom.abs() > 1e-15 {
                            (va / denom).clamp(0.08, 0.92)
                        } else {
                            0.5
                        };
                        sum[0] += corner_pos[a][0] + t * (corner_pos[b][0] - corner_pos[a][0]);
                        sum[1] += corner_pos[a][1] + t * (corner_pos[b][1] - corner_pos[a][1]);
                        sum[2] += corner_pos[a][2] + t * (corner_pos[b][2] - corner_pos[a][2]);
                        crossings += 1;
                    }
                }
                if crossings == 0 {
                    continue;
                }
                let inv = 1.0 / (crossings as f64);
                let v_id = positions.len() as u32;
                positions.push([sum[0] * inv, sum[1] * inv, sum[2] * inv]);
                cell_to_vert[cell_idx(cx, cy, cz)] = v_id;
            }
        }
    }

    if positions.is_empty() {
        return Err(CadError::EvaluationError(
            "Voxel remeshing produced an empty surface".into(),
        ));
    }

    let mut tris: Vec<[usize; 3]> = Vec::with_capacity(positions.len() * 2);
    let push_quad = |tris: &mut Vec<[usize; 3]>, pos: &[[f64; 3]], q: [u32; 4]| {
        if q.contains(&u32::MAX) {
            return;
        }
        let [a, b, c, d] = [q[0] as usize, q[1] as usize, q[2] as usize, q[3] as usize];
        if a == b || b == c || c == d || d == a || a == c || b == d {
            return;
        }
        let ac_sq = (pos[a][0] - pos[c][0]).powi(2)
            + (pos[a][1] - pos[c][1]).powi(2)
            + (pos[a][2] - pos[c][2]).powi(2);
        let bd_sq = (pos[b][0] - pos[d][0]).powi(2)
            + (pos[b][1] - pos[d][1]).powi(2)
            + (pos[b][2] - pos[d][2]).powi(2);
        if ac_sq <= bd_sq {
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        } else {
            tris.push([a, b, d]);
            tris.push([b, c, d]);
        }
    };

    // X-axis grid edges: between (ix, iy, iz) and (ix+1, iy, iz)
    for ix in 0..nx {
        for iy in 1..ny {
            for iz in 1..nz {
                let in0 = values[c_idx(ix, iy, iz)] < 0.0;
                let in1 = values[c_idx(ix + 1, iy, iz)] < 0.0;
                if in0 == in1 {
                    continue;
                }
                let c00 = cell_to_vert[cell_idx(ix, iy - 1, iz - 1)];
                let c10 = cell_to_vert[cell_idx(ix, iy, iz - 1)];
                let c11 = cell_to_vert[cell_idx(ix, iy, iz)];
                let c01 = cell_to_vert[cell_idx(ix, iy - 1, iz)];
                let quad = if in0 && !in1 {
                    [c00, c10, c11, c01]
                } else {
                    [c00, c01, c11, c10]
                };
                push_quad(&mut tris, &positions, quad);
            }
        }
    }

    // Y-axis grid edges: between (ix, iy, iz) and (ix, iy+1, iz)
    for ix in 1..nx {
        for iy in 0..ny {
            for iz in 1..nz {
                let in0 = values[c_idx(ix, iy, iz)] < 0.0;
                let in1 = values[c_idx(ix, iy + 1, iz)] < 0.0;
                if in0 == in1 {
                    continue;
                }
                let c00 = cell_to_vert[cell_idx(ix - 1, iy, iz - 1)];
                let c01 = cell_to_vert[cell_idx(ix - 1, iy, iz)];
                let c11 = cell_to_vert[cell_idx(ix, iy, iz)];
                let c10 = cell_to_vert[cell_idx(ix, iy, iz - 1)];
                let quad = if in0 && !in1 {
                    [c00, c01, c11, c10]
                } else {
                    [c00, c10, c11, c01]
                };
                push_quad(&mut tris, &positions, quad);
            }
        }
    }

    // Z-axis grid edges: between (ix, iy, iz) and (ix, iy, iz+1)
    for ix in 1..nx {
        for iy in 1..ny {
            for iz in 0..nz {
                let in0 = values[c_idx(ix, iy, iz)] < 0.0;
                let in1 = values[c_idx(ix, iy, iz + 1)] < 0.0;
                if in0 == in1 {
                    continue;
                }
                let c00 = cell_to_vert[cell_idx(ix - 1, iy - 1, iz)];
                let c10 = cell_to_vert[cell_idx(ix, iy - 1, iz)];
                let c11 = cell_to_vert[cell_idx(ix, iy, iz)];
                let c01 = cell_to_vert[cell_idx(ix - 1, iy, iz)];
                let quad = if in0 && !in1 {
                    [c00, c10, c11, c01]
                } else {
                    [c00, c01, c11, c10]
                };
                push_quad(&mut tris, &positions, quad);
            }
        }
    }

    // Build 1-ring neighbor list for Taubin smoothing
    let v_count = positions.len();
    let mut nbrs: Vec<Vec<usize>> = vec![Vec::new(); v_count];
    for &[a, b, c] in &tris {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if !nbrs[u].contains(&v) {
                nbrs[u].push(v);
            }
            if !nbrs[v].contains(&u) {
                nbrs[v].push(u);
            }
        }
    }

    let safe_smooth = smooth_iterations.min(20);
    if safe_smooth > 0 {
        let mut temp = vec![[0.0; 3]; v_count];
        for _ in 0..safe_smooth {
            for factor in [0.5_f64, -0.52_f64] {
                for v in 0..v_count {
                    if nbrs[v].is_empty() {
                        temp[v] = positions[v];
                        continue;
                    }
                    let mut sum = [0.0; 3];
                    for &nb in &nbrs[v] {
                        sum[0] += positions[nb][0];
                        sum[1] += positions[nb][1];
                        sum[2] += positions[nb][2];
                    }
                    let inv = 1.0 / (nbrs[v].len() as f64);
                    temp[v] = [
                        positions[v][0] + (sum[0] * inv - positions[v][0]) * factor,
                        positions[v][1] + (sum[1] * inv - positions[v][1]) * factor,
                        positions[v][2] + (sum[2] * inv - positions[v][2]) * factor,
                    ];
                }
                positions.copy_from_slice(&temp);
            }
        }
    }

    if let Some((bvh, reproject_alpha)) = project_bvh {
        let alpha = reproject_alpha.clamp(0.0, 1.0);
        if alpha > 1e-4 {
            for p in &mut positions {
                if let Some(hit) = bvh.closest_point(*p) {
                    p[0] = p[0] + (hit.position[0] - p[0]) * alpha;
                    p[1] = p[1] + (hit.position[1] - p[1]) * alpha;
                    p[2] = p[2] + (hit.position[2] - p[2]) * alpha;
                }
            }
        }
    }

    let mut normals = Vec::with_capacity(v_count);
    recompute_welded_normals(&positions, &tris, &mut normals);

    let vertices: Vec<Vertex> = positions
        .into_iter()
        .zip(normals)
        .map(|(p, n)| Vertex::new(p, n))
        .collect();
    let indices: Vec<[u32; 3]> = tris
        .into_iter()
        .map(|[a, b, c]| [a as u32, b as u32, c as u32])
        .collect();
    let face_ids = vec![1u32; indices.len()];
    let faces = vec![FaceInfo::new_descriptor(
        1,
        "sculpt_surface",
        vec!["surface".to_string(), "sculpt_surface".to_string()],
        FaceKind::Other,
        [0.0, 0.0, 1.0],
        None,
    )];

    Ok(TriangleMesh::with_faces(vertices, indices, face_ids, faces))
}

/// Watertight Surface-Nets Voxel Remesher over an arbitrary [`TriangleMesh`].
///
/// Uses non-zero `+Z` winding parity (`winding > 0`) so overlapping shells/CSG unions merge
/// cleanly without internal cavities or sliver triangles, and only queries exact BVH distance
/// at surface-adjacent grid corners.
pub fn voxel_remesh_mesh(
    mesh: &TriangleMesh,
    voxel_size_m: f64,
    smooth_iterations: usize,
    reproject_strength: f64,
) -> Result<TriangleMesh, CadError> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(CadError::EvaluationError("Cannot voxel-remesh an empty mesh".into()));
    }
    if !voxel_size_m.is_finite() || voxel_size_m <= 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "voxel_size must be finite and > 0, got: {voxel_size_m}"
        )));
    }

    let bounds = mesh.bounding_box();
    let dims = bounds.dimensions();
    let max_dim = dims[0].max(dims[1]).max(dims[2]).max(1e-6);
    let h = voxel_size_m.max(max_dim / 180.0);
    let pad = h * 2.5;
    let origin = [bounds.min[0] - pad, bounds.min[1] - pad, bounds.min[2] - pad];
    let nx = (((dims[0] + 2.0 * pad) / h).ceil() as usize).clamp(4, 200);
    let ny = (((dims[1] + 2.0 * pad) / h).ceil() as usize).clamp(4, 200);
    let nz = (((dims[2] + 2.0 * pad) / h).ceil() as usize).clamp(4, 200);

    // 1. Build 2D XY triangle bin grid for O(1) Z-column ray-winding sweep
    let mut xy_bins: Vec<Vec<usize>> = vec![Vec::new(); (nx + 1) * (ny + 1)];
    let mut tri_z_sign = Vec::with_capacity(mesh.indices.len());
    for (t_idx, &[ia, ib, ic]) in mesh.indices.iter().enumerate() {
        let pa = mesh.vertices[ia as usize].position;
        let pb = mesh.vertices[ib as usize].position;
        let pc = mesh.vertices[ic as usize].position;
        let e1 = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let e2 = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
        let nz_cross = e1[0] * e2[1] - e1[1] * e2[0];
        tri_z_sign.push(nz_cross);

        let min_x = pa[0].min(pb[0]).min(pc[0]);
        let max_x = pa[0].max(pb[0]).max(pc[0]);
        let min_y = pa[1].min(pb[1]).min(pc[1]);
        let max_y = pa[1].max(pb[1]).max(pc[1]);

        let ix0 = (((min_x - origin[0]) / h).floor() as isize).clamp(0, nx as isize) as usize;
        let ix1 = (((max_x - origin[0]) / h).ceil() as isize).clamp(0, nx as isize) as usize;
        let iy0 = (((min_y - origin[1]) / h).floor() as isize).clamp(0, ny as isize) as usize;
        let iy1 = (((max_y - origin[1]) / h).ceil() as isize).clamp(0, ny as isize) as usize;

        for ix in ix0..=ix1 {
            for iy in iy0..=iy1 {
                xy_bins[ix * (ny + 1) + iy].push(t_idx);
            }
        }
    }

    let sy = ny + 1;
    let sz = nz + 1;
    let c_idx = |ix: usize, iy: usize, iz: usize| -> usize { (ix * sy + iy) * sz + iz };
    let mut inside = vec![false; (nx + 1) * sy * sz];

    let eps_x = 1.37e-7 * h;
    let eps_y = 2.71e-7 * h;
    let mut hits: Vec<(f64, i32)> = Vec::new();

    for ix in 1..nx {
        let rx = origin[0] + (ix as f64) * h + eps_x;
        for iy in 1..ny {
            let ry = origin[1] + (iy as f64) * h + eps_y;
            let bin = &xy_bins[ix * sy + iy];
            if bin.is_empty() {
                continue;
            }
            hits.clear();
            for &t_idx in bin {
                let [ia, ib, ic] = mesh.indices[t_idx];
                let pa = mesh.vertices[ia as usize].position;
                let pb = mesh.vertices[ib as usize].position;
                let pc = mesh.vertices[ic as usize].position;
                if let Some((z_hit, sign_dir)) = ray_z_triangle_xy(rx, ry, pa, pb, pc, tri_z_sign[t_idx]) {
                    hits.push((z_hit, sign_dir));
                }
            }
            if hits.is_empty() {
                continue;
            }
            hits.sort_by(|a, b| a.0.total_cmp(&b.0));

            let mut winding: i32 = 0;
            let mut hit_cursor = 0usize;
            for iz in 1..nz {
                let z = origin[2] + (iz as f64) * h;
                while hit_cursor < hits.len() && hits[hit_cursor].0 <= z {
                    winding += hits[hit_cursor].1;
                    hit_cursor += 1;
                }
                if winding > 0 {
                    inside[c_idx(ix, iy, iz)] = true;
                }
            }
        }
    }

    // 2. Mark surface-adjacent grid corners (only these need BVH distance evaluation!)
    let mut need_dist = vec![false; (nx + 1) * sy * sz];
    for cx in 0..nx {
        for cy in 0..ny {
            for cz in 0..nz {
                let first = inside[c_idx(cx, cy, cz)];
                let mut mixed = false;
                for c in 1..8 {
                    let dx = c & 1;
                    let dy = (c >> 1) & 1;
                    let dz = (c >> 2) & 1;
                    if inside[c_idx(cx + dx, cy + dy, cz + dz)] != first {
                        mixed = true;
                        break;
                    }
                }
                if mixed {
                    for c in 0..8 {
                        let dx = c & 1;
                        let dy = (c >> 1) & 1;
                        let dz = (c >> 2) & 1;
                        need_dist[c_idx(cx + dx, cy + dy, cz + dz)] = true;
                    }
                }
            }
        }
    }

    let bvh = MeshBvh::build(mesh);
    let mut values = vec![h; (nx + 1) * sy * sz];
    for ix in 0..=nx {
        let x = origin[0] + (ix as f64) * h;
        for iy in 0..=ny {
            let y = origin[1] + (iy as f64) * h;
            for iz in 0..=nz {
                let k = c_idx(ix, iy, iz);
                let is_in = inside[k];
                if need_dist[k] {
                    let d = bvh
                        .closest_point([x, y, z_at(origin[2], h, iz)])
                        .map(|hit| hit.distance)
                        .unwrap_or(h);
                    values[k] = if is_in { -d.max(1e-9) } else { d.max(1e-9) };
                } else {
                    values[k] = if is_in { -h } else { h };
                }
            }
        }
    }

    extract_surface_nets_from_grid(
        origin,
        h,
        nx,
        ny,
        nz,
        &values,
        smooth_iterations,
        Some((&bvh, reproject_strength)),
    )
}

#[inline]
fn z_at(origin_z: f64, h: f64, iz: usize) -> f64 {
    origin_z + (iz as f64) * h
}

/// Intersects a vertical `+Z` ray at `(rx, ry)` with triangle `(a, b, c)`.
/// Returns `(z_hit, +1 for entering (-Z normal) / -1 for exiting (+Z normal))`.
#[inline]
fn ray_z_triangle_xy(
    rx: f64,
    ry: f64,
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
    nz_cross: f64,
) -> Option<(f64, i32)> {
    if nz_cross.abs() < 1e-16 {
        return None;
    }
    let e0 = (b[0] - a[0]) * (ry - a[1]) - (b[1] - a[1]) * (rx - a[0]);
    let e1 = (c[0] - b[0]) * (ry - b[1]) - (c[1] - b[1]) * (rx - b[0]);
    let e2 = (a[0] - c[0]) * (ry - c[1]) - (a[1] - c[1]) * (rx - c[0]);

    let same_sign = (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0) || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0);
    if !same_sign {
        return None;
    }

    let inv_area = 1.0 / nz_cross;
    let w0 = e1 * inv_area;
    let w1 = e2 * inv_area;
    let w2 = 1.0 - w0 - w1;
    let z = w0 * a[2] + w1 * b[2] + w2 * c[2];
    // Entering solid when outward normal points downward (nz_cross < 0), exiting when nz_cross > 0.
    let sign_dir = if nz_cross < 0.0 { 1 } else { -1 };
    Some((z, sign_dir))
}

/// End-cap geometry style for [`create_curve_tube_with_cap_style`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurveTubeCapStyle {
    /// Rounded dome cap protruding `0.45 * radius` past the start/end spine points (default).
    #[default]
    Hemisphere,
    /// Planar flush cap exactly at the start/end spine points with outward axial normals.
    Flat,
}

/// Generates a watertight swept tube / hair-strand mesh along a 3D Catmull-Rom spline
/// using Bishop parallel-transport frames, per-point or tapered radii, optional ribbon
/// flattening (`profile_flatten` in `[0.15, 2.0]`), and watertight end caps.
#[allow(clippy::too_many_arguments)]
pub fn create_curve_tube(
    control_points: &[[f64; 3]],
    radii: &[f64],
    default_radius_m: f64,
    radius_end_m: Option<f64>,
    profile_flatten: f64,
    cross_segments: usize,
    steps_per_segment: usize,
) -> Result<TriangleMesh, CadError> {
    create_curve_tube_with_cap_style(
        control_points,
        radii,
        default_radius_m,
        radius_end_m,
        profile_flatten,
        cross_segments,
        steps_per_segment,
        CurveTubeCapStyle::Hemisphere,
    )
}

/// Generates a watertight swept tube / hair-strand mesh along a 3D Catmull-Rom spline
/// with a configurable [`CurveTubeCapStyle`].
#[allow(clippy::too_many_arguments)]
pub fn create_curve_tube_with_cap_style(
    control_points: &[[f64; 3]],
    radii: &[f64],
    default_radius_m: f64,
    radius_end_m: Option<f64>,
    profile_flatten: f64,
    cross_segments: usize,
    steps_per_segment: usize,
    cap_style: CurveTubeCapStyle,
) -> Result<TriangleMesh, CadError> {
    if control_points.len() < 2 {
        return Err(CadError::InvalidParameter(
            "curve_tube requires at least 2 control points".into(),
        ));
    }
    if !default_radius_m.is_finite() || default_radius_m <= 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "curve_tube radius must be positive, got: {default_radius_m}"
        )));
    }
    for (i, p) in control_points.iter().enumerate() {
        if p.iter().any(|x| !x.is_finite()) {
            return Err(CadError::InvalidParameter(format!(
                "curve_tube control point {i} has non-finite coordinate"
            )));
        }
    }

    let n_ctrl = control_points.len();
    let mut ctrl_radii = Vec::with_capacity(n_ctrl);
    if radii.len() == n_ctrl {
        for (i, &r) in radii.iter().enumerate() {
            if !r.is_finite() || r <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "curve_tube radii[{i}] must be positive, got: {r}"
                )));
            }
            ctrl_radii.push(r);
        }
    } else if let Some(r_end) = radius_end_m {
        if !r_end.is_finite() || r_end <= 0.0 {
            return Err(CadError::InvalidParameter(format!(
                "curve_tube radius_end must be positive, got: {r_end}"
            )));
        }
        for i in 0..n_ctrl {
            let t = (i as f64) / ((n_ctrl - 1) as f64);
            ctrl_radii.push(default_radius_m + (r_end - default_radius_m) * t);
        }
    } else {
        ctrl_radii.resize(n_ctrl, default_radius_m);
    }

    let m = cross_segments.clamp(6, 48);
    let sub_steps = steps_per_segment.clamp(2, 24);
    let flatten = profile_flatten.clamp(0.15, 2.0);

    // Sample Catmull-Rom spline with phantom reflected endpoints
    let mut spine_pts: Vec<[f64; 3]> = Vec::new();
    let mut spine_rad: Vec<f64> = Vec::new();

    let get_pt = |idx: isize| -> [f64; 3] {
        if idx < 0 {
            let p0 = control_points[0];
            let p1 = control_points[1];
            [2.0 * p0[0] - p1[0], 2.0 * p0[1] - p1[1], 2.0 * p0[2] - p1[2]]
        } else if (idx as usize) >= n_ctrl {
            let pn = control_points[n_ctrl - 1];
            let pm = control_points[n_ctrl - 2];
            [2.0 * pn[0] - pm[0], 2.0 * pn[1] - pm[1], 2.0 * pn[2] - pm[2]]
        } else {
            control_points[idx as usize]
        }
    };
    let get_rad = |idx: isize| -> f64 {
        ctrl_radii[idx.clamp(0, (n_ctrl - 1) as isize) as usize]
    };

    for seg in 0..(n_ctrl - 1) {
        let p0 = get_pt(seg as isize - 1);
        let p1 = get_pt(seg as isize);
        let p2 = get_pt(seg as isize + 1);
        let p3 = get_pt(seg as isize + 2);

        let r0 = get_rad(seg as isize - 1);
        let r1 = get_rad(seg as isize);
        let r2 = get_rad(seg as isize + 1);
        let r3 = get_rad(seg as isize + 2);

        let steps = if seg == n_ctrl - 2 { sub_steps + 1 } else { sub_steps };
        for s in 0..steps {
            let t = (s as f64) / (sub_steps as f64);
            let t2 = t * t;
            let t3 = t2 * t;
            let mut pos = [0.0; 3];
            for k in 0..3 {
                pos[k] = 0.5
                    * ((2.0 * p1[k])
                        + (-p0[k] + p2[k]) * t
                        + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
                        + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3);
            }
            let r = 0.5
                * ((2.0 * r1)
                    + (-r0 + r2) * t
                    + (2.0 * r0 - 5.0 * r1 + 4.0 * r2 - r3) * t2
                    + (-r0 + 3.0 * r1 - 3.0 * r2 + r3) * t3);
            let r_safe = r.max(1e-5);
            if spine_pts.last().is_none_or(|prev| {
                let d2 = (prev[0] - pos[0]).powi(2)
                    + (prev[1] - pos[1]).powi(2)
                    + (prev[2] - pos[2]).powi(2);
                d2 > 1e-14
            }) {
                spine_pts.push(pos);
                spine_rad.push(r_safe);
            }
        }
    }

    if spine_pts.len() < 2 {
        return Err(CadError::InvalidParameter(
            "curve_tube control points are degenerate / coincident".into(),
        ));
    }

    // Check for tight bends that would cause inner-ring self-intersection
    let k_len = spine_pts.len();
    for i in 1..(k_len - 1) {
        let d0 = [
            spine_pts[i][0] - spine_pts[i - 1][0],
            spine_pts[i][1] - spine_pts[i - 1][1],
            spine_pts[i][2] - spine_pts[i - 1][2],
        ];
        let d1 = [
            spine_pts[i + 1][0] - spine_pts[i][0],
            spine_pts[i + 1][1] - spine_pts[i][1],
            spine_pts[i + 1][2] - spine_pts[i][2],
        ];
        let l0 = len3(d0);
        let l1 = len3(d1);
        if l0 > 1e-12 && l1 > 1e-12 {
            let cos_a = (dot3(d0, d1) / (l0 * l1)).clamp(-1.0, 1.0);
            let bend_ang = cos_a.acos();
            if bend_ang > 1e-3 {
                let approx_r = 0.5 * l0.min(l1) / (0.5 * bend_ang).tan().max(1e-6);
                let r_eff = spine_rad[i] * flatten.max(1.0);
                if r_eff > approx_r * 1.05 {
                    return Err(CadError::InvalidParameter(format!(
                        "curve_tube bend radius ({:.3} mm) is tighter than cross-section radius ({:.3} mm) near spine station {i}, which would cause self-intersection; reduce radius or space control points further apart",
                        approx_r * 1000.0,
                        r_eff * 1000.0
                    )));
                }
            }
        }
    }

    // Compute tangents and Bishop parallel-transport frames
    let mut tangents = Vec::with_capacity(k_len);
    for i in 0..k_len {
        let a = if i == 0 { spine_pts[0] } else { spine_pts[i - 1] };
        let b = if i + 1 == k_len {
            spine_pts[k_len - 1]
        } else {
            spine_pts[i + 1]
        };
        tangents.push(norm3([b[0] - a[0], b[1] - a[1], b[2] - a[2]]));
    }

    let mut normals = Vec::with_capacity(k_len);
    let mut binormals = Vec::with_capacity(k_len);
    let t0 = tangents[0];
    let up = if t0[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let n0 = norm3(cross3(up, t0));
    let b0 = norm3(cross3(t0, n0));
    normals.push(n0);
    binormals.push(b0);

    for i in 1..k_len {
        let prev_t = tangents[i - 1];
        let curr_t = tangents[i];
        let axis = cross3(prev_t, curr_t);
        let axis_len = len3(axis);
        let n_curr = if axis_len > 1e-10 {
            let ax = [axis[0] / axis_len, axis[1] / axis_len, axis[2] / axis_len];
            let angle = (dot3(prev_t, curr_t).clamp(-1.0, 1.0)).acos();
            let rotated = rodrigues(normals[i - 1], ax, angle);
            // Re-orthogonalize against curr_t
            let proj = dot3(rotated, curr_t);
            norm3([
                rotated[0] - proj * curr_t[0],
                rotated[1] - proj * curr_t[1],
                rotated[2] - proj * curr_t[2],
            ])
        } else {
            normals[i - 1]
        };
        let b_curr = norm3(cross3(curr_t, n_curr));
        normals.push(n_curr);
        binormals.push(b_curr);
    }

    let mut raw_positions: Vec<[f64; 3]> = Vec::with_capacity(k_len * m + 2);
    for j in 0..k_len {
        let c = spine_pts[j];
        let r = spine_rad[j];
        let n = normals[j];
        let b = binormals[j];
        for i in 0..m {
            let ang = (2.0 * std::f64::consts::PI * (i as f64)) / (m as f64);
            let ca = ang.cos() * r;
            let sa = ang.sin() * r * flatten;
            raw_positions.push([
                c[0] + n[0] * ca + b[0] * sa,
                c[1] + n[1] * ca + b[1] * sa,
                c[2] + n[2] * ca + b[2] * sa,
            ]);
        }
    }

    let mut tris: Vec<[usize; 3]> = Vec::with_capacity((k_len - 1) * m * 2 + 2 * m);
    for j in 0..(k_len - 1) {
        let row0 = j * m;
        let row1 = (j + 1) * m;
        for i in 0..m {
            let next_i = (i + 1) % m;
            let v00 = row0 + i;
            let v01 = row0 + next_i;
            let v10 = row1 + i;
            let v11 = row1 + next_i;
            tris.push([v00, v01, v11]);
            tris.push([v00, v11, v10]);
        }
    }

    // Start cap (outward along -t0)
    let start_tip_idx = raw_positions.len();
    let r_start = spine_rad[0];
    let t_start = tangents[0];
    let c_start = spine_pts[0];
    let start_tip_pos = match cap_style {
        CurveTubeCapStyle::Hemisphere => [
            c_start[0] - t_start[0] * r_start * 0.45,
            c_start[1] - t_start[1] * r_start * 0.45,
            c_start[2] - t_start[2] * r_start * 0.45,
        ],
        CurveTubeCapStyle::Flat => c_start,
    };
    raw_positions.push(start_tip_pos);
    for i in 0..m {
        let next_i = (i + 1) % m;
        tris.push([start_tip_idx, next_i, i]);
    }

    // End cap (outward along +t_end)
    let end_tip_idx = raw_positions.len();
    let r_end = spine_rad[k_len - 1];
    let t_end = tangents[k_len - 1];
    let c_end = spine_pts[k_len - 1];
    let end_tip_pos = match cap_style {
        CurveTubeCapStyle::Hemisphere => [
            c_end[0] + t_end[0] * r_end * 0.45,
            c_end[1] + t_end[1] * r_end * 0.45,
            c_end[2] + t_end[2] * r_end * 0.45,
        ],
        CurveTubeCapStyle::Flat => c_end,
    };
    raw_positions.push(end_tip_pos);
    let last_row = (k_len - 1) * m;
    for i in 0..m {
        let next_i = (i + 1) % m;
        tris.push([end_tip_idx, last_row + i, last_row + next_i]);
    }

    let mut vert_normals = Vec::with_capacity(raw_positions.len());
    recompute_welded_normals(&raw_positions, &tris, &mut vert_normals);

    let vertices: Vec<Vertex> = raw_positions
        .into_iter()
        .zip(vert_normals)
        .map(|(p, n)| Vertex::new(p, n))
        .collect();
    let indices: Vec<[u32; 3]> = tris
        .into_iter()
        .map(|[a, b, c]| [a as u32, b as u32, c as u32])
        .collect();
    let face_ids = vec![1u32; indices.len()];
    let faces = vec![FaceInfo::new_descriptor(
        1,
        "sculpt_surface",
        vec!["surface".to_string(), "sculpt_surface".to_string(), "strand".to_string()],
        FaceKind::Other,
        [0.0, 0.0, 1.0],
        None,
    )];

    Ok(TriangleMesh::with_faces(vertices, indices, face_ids, faces))
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn len3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

#[inline]
fn norm3(v: [f64; 3]) -> [f64; 3] {
    let l = len3(v);
    if l > 1e-14 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

#[inline]
fn rodrigues(v: [f64; 3], k: [f64; 3], theta: f64) -> [f64; 3] {
    let c = theta.cos();
    let s = theta.sin();
    let kxv = cross3(k, v);
    let kdv = dot3(k, v);
    [
        v[0] * c + kxv[0] * s + k[0] * kdv * (1.0 - c),
        v[1] * c + kxv[1] * s + k[1] * kdv * (1.0 - c),
        v[2] * c + kxv[2] * s + k[2] * kdv * (1.0 - c),
    ]
}

/// Evaluates an anatomical Z-up bust SDF (`+Z` crown, `-Y` face, `+X` right) including
/// head, jaw/chin, tapered neck, trapezius, and shoulder/chest plinth.
pub(crate) fn eval_bust_with_shoulders_sdf(p: [f64; 3], s: f64) -> f64 {
    let x = p[0] / s;
    let y = p[1] / s;
    let z = p[2] / s;

    // 1. Cranium ellipsoid centered at [0, 0.05, 0.62]
    let d_cranium = sdf_ellipsoid([x, y - 0.05, z - 0.62], [0.82, 0.96, 0.94]);

    // 2. Jaw & chin ellipsoid centered at [0, -0.18, 0.14]
    let d_jaw = sdf_ellipsoid([x, y + 0.18, z - 0.14], [0.58, 0.66, 0.62]);

    // 3. Chin tip subtle prominence centered at [0, -0.68, -0.26]
    let d_chin = sdf_ellipsoid([x, y + 0.64, z + 0.24], [0.24, 0.24, 0.22]);

    let d_head = smin_poly(d_cranium, d_jaw, 0.28);
    let d_head = smin_poly(d_head, d_chin, 0.16);

    // 4. Tapered neck capsule from [0, 0.10, 0.10] to [0, 0.08, -0.82]
    let d_neck = sdf_capsule_tapered(
        [x, y, z],
        [0.0, 0.10, 0.10],
        [0.0, 0.08, -0.82],
        0.48,
        0.54,
    );

    // 5. Shoulders / upper chest ellipsoid + plinth cut cleanly at z >= -1.55
    let d_shoulders = sdf_ellipsoid([x, y - 0.04, z + 1.24], [1.92, 0.86, 0.72]);
    let d_chest = sdf_ellipsoid([x, y + 0.06, z + 1.38], [1.45, 0.72, 0.62]);
    let d_torso = smin_poly(d_shoulders, d_chest, 0.24);

    // Smoothly cut flat bust base at z = -1.55 (rounded bevel)
    let d_base_plane = -1.55 - z;
    let d_torso_cut = smax_poly(d_torso, d_base_plane, 0.12);

    let d_upper = smin_poly(d_head, d_neck, 0.20);
    let d_full = smin_poly(d_upper, d_torso_cut, 0.28);
    d_full * s
}

#[inline]
fn smin_poly(a: f64, b: f64, k: f64) -> f64 {
    let h = (0.5 + 0.5 * (b - a) / k).clamp(0.0, 1.0);
    b * (1.0 - h) + a * h - k * h * (1.0 - h)
}

#[inline]
fn smax_poly(a: f64, b: f64, k: f64) -> f64 {
    -smin_poly(-a, -b, k)
}

#[inline]
fn sdf_ellipsoid(p: [f64; 3], r: [f64; 3]) -> f64 {
    let px = p[0] / r[0];
    let py = p[1] / r[1];
    let pz = p[2] / r[2];
    let k0 = (px * px + py * py + pz * pz).sqrt();
    if k0 < 1e-12 {
        return -r[0].min(r[1]).min(r[2]);
    }
    let qx = px / r[0];
    let qy = py / r[1];
    let qz = pz / r[2];
    let k1 = (qx * qx + qy * qy + qz * qz).sqrt().max(1e-12);
    k0 * (k0 - 1.0) / k1
}

#[inline]
fn sdf_capsule_tapered(p: [f64; 3], a: [f64; 3], b: [f64; 3], ra: f64, rb: f64) -> f64 {
    let ba = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let pa = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let baba = dot3(ba, ba).max(1e-12);
    let h = (dot3(pa, ba) / baba).clamp(0.0, 1.0);
    let dx = pa[0] - ba[0] * h;
    let dy = pa[1] - ba[1] * h;
    let dz = pa[2] - ba[2] * h;
    let r = ra + (rb - ra) * h;
    (dx * dx + dy * dy + dz * dz).sqrt() - r
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;
    use crate::primitives::{create_cylinder, create_sphere};

    #[test]
    fn test_raycast_and_closest_point_on_sphere() {
        let sphere = create_sphere(0.05, 24, 16);
        let bvh = MeshBvh::build(&sphere);
        let hit = bvh
            .raycast_nearest([0.0, -0.2, 0.0], [0.0, 1.0, 0.0], None)
            .expect("front ray must hit sphere");
        assert!((hit.position[1] + 0.05).abs() < 2e-3, "got {:?}", hit.position);
        assert!(hit.normal[1] < -0.9, "front normal must face -Y, got {:?}", hit.normal);

        let cp = bvh
            .closest_point([0.0, -0.09, 0.0])
            .expect("closest point must succeed");
        assert!((cp.position[1] + 0.05).abs() < 2e-3);
    }

    #[test]
    fn test_voxel_remesh_merges_overlapping_head_and_cylinder_neck_cleanly() {
        let head = create_sphere(0.05, 24, 16);
        let mut neck = create_cylinder(0.025, 0.07, 24);
        neck.translate([0.0, 0.0, -0.055]);

        // Combine disjoint/overlapping meshes without CSG
        let mut verts = head.vertices.clone();
        let offset = verts.len() as u32;
        verts.extend_from_slice(&neck.vertices);
        let mut tris = head.indices.clone();
        for &[a, b, c] in &neck.indices {
            tris.push([a + offset, b + offset, c + offset]);
        }
        let combined = TriangleMesh::new(verts, tris);

        let remeshed = voxel_remesh_mesh(&combined, 0.004, 3, 0.25)
            .expect("voxel remesh must succeed");
        let report = validate_mesh(&remeshed, Some(0));
        assert!(report.topology.is_watertight, "remeshed mesh must be watertight");
        assert_eq!(report.topology.non_manifold_edges_count, 0);
        assert!(report.topology.orientation_consistent);
        assert_eq!(report.geometry.lt_1_deg_count, 0, "no needle triangles after voxel remesh");
        assert_eq!(report.geometry.normals_vs_winding_mismatches, 0);
    }

    #[test]
    fn test_create_curve_tube_watertight_and_ribbon_hair_strand() {
        let pts = vec![
            [0.0, 0.0, 0.05],
            [0.02, -0.03, 0.03],
            [0.03, -0.04, -0.01],
            [0.025, -0.035, -0.05],
        ];
        let strand = create_curve_tube(&pts, &[], 0.008, Some(0.002), 0.4, 12, 6)
            .expect("curve_tube must build cleanly");
        let rep = validate_mesh(&strand, Some(0));
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(rep.topology.orientation_consistent);
    }

    #[test]
    fn test_create_curve_tube_flat_cap_exact_bounds_and_valid() {
        // Straight Z-aligned tube from z=0.0 to z=0.10, radius=0.01
        let pts = vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.05], [0.0, 0.0, 0.10]];
        let r = 0.01;
        let flat_tube = create_curve_tube_with_cap_style(
            &pts,
            &[],
            r,
            None,
            1.0,
            16,
            4,
            CurveTubeCapStyle::Flat,
        )
        .expect("flat curve_tube must succeed");

        let bbox = flat_tube.bounding_box();
        assert!(
            (bbox.min[2] - 0.0).abs() < 1e-12,
            "Flat cap min Z must have zero overshoot, got {}",
            bbox.min[2]
        );
        assert!(
            (bbox.max[2] - 0.10).abs() < 1e-12,
            "Flat cap max Z must have zero overshoot, got {}",
            bbox.max[2]
        );

        let rep = validate_mesh(&flat_tube, Some(0));
        assert_eq!(rep.status, "PASS", "Flat cap tube must pass validate_mesh: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert!(rep.topology.orientation_consistent);
        assert_eq!(rep.geometry.normals_vs_winding_mismatches, 0);

        // Compare with default Hemisphere cap which protrudes 0.45 * r on each end
        let hemi_tube = create_curve_tube(&pts, &[], r, None, 1.0, 16, 4)
            .expect("hemisphere curve_tube must succeed");
        let hemi_bbox = hemi_tube.bounding_box();
        assert!((hemi_bbox.min[2] - (-0.45 * r)).abs() < 1e-12);
        assert!((hemi_bbox.max[2] - (0.10 + 0.45 * r)).abs() < 1e-12);
    }

    #[test]
    fn test_create_curve_tube_tight_bend_rejected() {
        // Sharp U-turn with bend radius much smaller than tube radius (r=0.02 m)
        let pts = vec![
            [0.0, 0.0, 0.0],
            [0.01, 0.0, 0.0],
            [0.01, 0.005, 0.0],
            [0.0, 0.005, 0.0],
        ];
        let err = create_curve_tube_with_cap_style(
            &pts,
            &[],
            0.02,
            None,
            1.0,
            12,
            6,
            CurveTubeCapStyle::Hemisphere,
        )
        .expect_err("tight bend must return InvalidParameter error");
        let msg = format!("{err}");
        assert!(
            msg.contains("self-intersection") && msg.contains("bend radius"),
            "Unexpected error message: {msg}"
        );
    }
}
