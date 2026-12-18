//! Double-precision (`f64`) broad-phase and narrow-phase collision detection pipeline (`P4-T4` / `ADR-004`).
//!
//! Pure-Rust `f64` collision detection and contact manifold generation pipeline:
//! - **Broad-Phase**: Sweep-and-Prune on world-space AABBs with filtering of same-body colliders,
//!   static–static pairs, and joint-connected pairs with `contacts_enabled == false`.
//! - **TriMesh BVH**: Cached local-space binary AABB bounding volume hierarchy (`TriMeshBvh`)
//!   accelerating triangle queries to $O(\log T)$.
//! - **Narrow-Phase**:
//!   - Analytical primitive tests (`Sphere`–`Sphere`, `Sphere`–`Cube`, `Sphere`–`Cylinder`,
//!     `Cube`–`Cube` via 15-axis SAT + Sutherland–Hodgman face clipping);
//!   - Universal `f64` GJK + EPA for all convex shape pairs (`ConvexHull`, `Cylinder`, `Cube`,
//!     `Sphere`, and `Compound` convex sub-parts) with planar contact manifold extraction;
//!   - BVH-accelerated `TriMesh` narrow-phase (exact `Sphere`–triangle and GJK/EPA
//!     triangle–convex with outward-normal validation and coplanar manifold reduction).

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

use mcp_cad_core::topology::{BoundingBox, TriangleMesh};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};

use crate::rigid_body::{BodyHandle, BodyRegistry, Collider, ColliderHandle, ColliderShape};
use crate::solver::SolvedJointRecord;

/// A single `f64` contact point produced by the collision pipeline.
#[derive(Debug, Clone, PartialEq)]
pub struct ContactPoint {
    /// Dense solver index of Body A.
    pub body_a: usize,
    /// Dense solver index of Body B.
    pub body_b: usize,
    /// Part identifier of Body A.
    pub part_a: String,
    /// Part identifier of Body B.
    pub part_b: String,
    /// World-space contact point on the interface ($\text{m}$).
    pub point: Vector3<f64>,
    /// Unit contact normal pointing **from Body A toward Body B**.
    pub normal: Vector3<f64>,
    /// Penetration depth $\delta > 0$ ($\text{m}$).
    pub depth: f64,
    /// Combined coefficient of restitution $e \in [0, 1]$.
    pub restitution: f64,
    /// Combined Coulomb friction coefficient $\mu \ge 0$.
    pub friction: f64,
}

/// Internal narrow-phase contact result prior to body/material attachment.
#[derive(Debug, Clone, Copy)]
struct RawContact {
    point: Vector3<f64>,
    /// Unit normal pointing from shape A toward shape B.
    normal: Vector3<f64>,
    depth: f64,
}

// ============================================================================
// Cached TriMesh BVH (AABB Tree) in f64
// ============================================================================

const BVH_LEAF_MAX_TRIS: usize = 4;

#[derive(Debug, Clone, PartialEq)]
enum BvhNode {
    Internal {
        aabb: BoundingBox,
        left: usize,
        right: usize,
    },
    Leaf {
        aabb: BoundingBox,
        tri_indices: Vec<usize>,
    },
}

impl BvhNode {
    fn aabb(&self) -> &BoundingBox {
        match self {
            Self::Internal { aabb, .. } | Self::Leaf { aabb, .. } => aabb,
        }
    }
}

/// Cached local-space Bounding Volume Hierarchy (AABB-tree) for a [`ColliderShape::TriMesh`].
#[derive(Debug, Clone, PartialEq)]
pub struct TriMeshBvh {
    nodes: Vec<BvhNode>,
    tri_aabbs: Vec<BoundingBox>,
}

impl TriMeshBvh {
    /// Builds a balanced top-down AABB BVH from `vertices` and `indices` in `f64`.
    #[must_use]
    pub fn build(vertices: &[[f64; 3]], indices: &[[u32; 3]]) -> Self {
        let mut tri_aabbs = Vec::with_capacity(indices.len());
        let mut valid_tris: Vec<(usize, [f64; 3])> = Vec::with_capacity(indices.len());

        for (t_idx, tri) in indices.iter().enumerate() {
            let (Some(&v0), Some(&v1), Some(&v2)) = (
                vertices.get(tri[0] as usize),
                vertices.get(tri[1] as usize),
                vertices.get(tri[2] as usize),
            ) else {
                tri_aabbs.push(BoundingBox::new([0.0; 3], [0.0; 3]));
                continue;
            };
            let min = [
                v0[0].min(v1[0]).min(v2[0]),
                v0[1].min(v1[1]).min(v2[1]),
                v0[2].min(v1[2]).min(v2[2]),
            ];
            let max = [
                v0[0].max(v1[0]).max(v2[0]),
                v0[1].max(v1[1]).max(v2[1]),
                v0[2].max(v1[2]).max(v2[2]),
            ];
            tri_aabbs.push(BoundingBox::new(min, max));
            let centroid = [
                (v0[0] + v1[0] + v2[0]) / 3.0,
                (v0[1] + v1[1] + v2[1]) / 3.0,
                (v0[2] + v1[2] + v2[2]) / 3.0,
            ];
            valid_tris.push((t_idx, centroid));
        }

        let mut nodes = Vec::new();
        if !valid_tris.is_empty() {
            Self::build_recursive(&mut valid_tris, &tri_aabbs, &mut nodes);
        }

        Self { nodes, tri_aabbs }
    }

    fn build_recursive(
        items: &mut [(usize, [f64; 3])],
        tri_aabbs: &[BoundingBox],
        nodes: &mut Vec<BvhNode>,
    ) -> usize {
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut c_min = [f64::INFINITY; 3];
        let mut c_max = [f64::NEG_INFINITY; 3];

        for &(t_idx, c) in items.iter() {
            let b = &tri_aabbs[t_idx];
            for k in 0..3 {
                min[k] = min[k].min(b.min[k]);
                max[k] = max[k].max(b.max[k]);
                c_min[k] = c_min[k].min(c[k]);
                c_max[k] = c_max[k].max(c[k]);
            }
        }
        let aabb = BoundingBox::new(min, max);

        if items.len() <= BVH_LEAF_MAX_TRIS {
            let idx = nodes.len();
            nodes.push(BvhNode::Leaf {
                aabb,
                tri_indices: items.iter().map(|&(t, _)| t).collect(),
            });
            return idx;
        }

        let span = [
            c_max[0] - c_min[0],
            c_max[1] - c_min[1],
            c_max[2] - c_min[2],
        ];
        let axis = if span[0] >= span[1] && span[0] >= span[2] {
            0
        } else if span[1] >= span[2] {
            1
        } else {
            2
        };

        let mid = items.len() / 2;
        items.select_nth_unstable_by(mid, |a, b| {
            a.1[axis]
                .partial_cmp(&b.1[axis])
                .unwrap_or(std::cmp::Ordering::Equal)
        });

        let node_idx = nodes.len();
        nodes.push(BvhNode::Internal {
            aabb,
            left: 0,
            right: 0,
        });

        let (left_slice, right_slice) = items.split_at_mut(mid);
        let left = Self::build_recursive(left_slice, tri_aabbs, nodes);
        let right = Self::build_recursive(right_slice, tri_aabbs, nodes);
        nodes[node_idx] = BvhNode::Internal { aabb, left, right };
        node_idx
    }

    /// Returns `true` if the BVH contains no triangles.
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Returns the number of BVH nodes.
    #[inline]
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Queries all triangle indices whose local AABB overlaps `query`.
    pub fn query_local_aabb(&self, query: &BoundingBox, out: &mut Vec<usize>) {
        out.clear();
        if self.nodes.is_empty() || !aabbs_overlap(query, self.nodes[0].aabb()) {
            return;
        }
        let mut stack = Vec::with_capacity(64);
        stack.push(0usize);

        while let Some(node_idx) = stack.pop() {
            match &self.nodes[node_idx] {
                BvhNode::Leaf {
                    aabb, tri_indices, ..
                } => {
                    if aabbs_overlap(query, aabb) {
                        for &t in tri_indices {
                            if aabbs_overlap(query, &self.tri_aabbs[t]) {
                                out.push(t);
                            }
                        }
                    }
                }
                BvhNode::Internal { aabb, left, right } => {
                    if aabbs_overlap(query, aabb) {
                        stack.push(*right);
                        stack.push(*left);
                    }
                }
            }
        }
    }
    /// Builds a balanced top-down AABB BVH directly from a [`TriangleMesh`] in `f64`.
    #[must_use]
    pub fn build_from_mesh(mesh: &TriangleMesh) -> Self {
        let vertices: Vec<[f64; 3]> = mesh.vertices.iter().map(|v| v.position).collect();
        Self::build(&vertices, &mesh.indices)
    }

    /// Returns the root AABB of the BVH, if non-empty.
    #[inline]
    #[must_use]
    pub fn root_aabb(&self) -> Option<&BoundingBox> {
        self.nodes.first().map(BvhNode::aabb)
    }

    /// Dual-BVH traversal returning all candidate triangle index pairs `(ta, tb)` whose local
    /// AABBs overlap when mesh A is at `(pos_a, rot_a)` and mesh B is at `(pos_b, rot_b)`.
    pub fn query_bvh_pair_overlaps(
        &self,
        pos_a: Vector3<f64>,
        rot_a: UnitQuaternion<f64>,
        other: &Self,
        pos_b: Vector3<f64>,
        rot_b: UnitQuaternion<f64>,
        out: &mut Vec<(usize, usize)>,
    ) {
        out.clear();
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return;
        }
        let inv_rot_a = rot_a.inverse();
        let rel_rot = *(inv_rot_a * rot_b).to_rotation_matrix().matrix();
        let abs_rel_rot = rel_rot.map(f64::abs);
        let rel_pos = inv_rot_a * (pos_b - pos_a);

        let xform_b = |b: &BoundingBox| -> BoundingBox {
            let c = Vector3::new(
                0.5 * (b.min[0] + b.max[0]),
                0.5 * (b.min[1] + b.max[1]),
                0.5 * (b.min[2] + b.max[2]),
            );
            let he = Vector3::new(
                0.5 * (b.max[0] - b.min[0]),
                0.5 * (b.max[1] - b.min[1]),
                0.5 * (b.max[2] - b.min[2]),
            );
            let tc = rel_pos + rel_rot * c;
            let te = abs_rel_rot * he;
            BoundingBox::new(
                [tc.x - te.x - 1e-9, tc.y - te.y - 1e-9, tc.z - te.z - 1e-9],
                [tc.x + te.x + 1e-9, tc.y + te.y + 1e-9, tc.z + te.z + 1e-9],
            )
        };

        let mut stack: Vec<(usize, usize)> = Vec::with_capacity(128);
        stack.push((0, 0));

        while let Some((ia, ib)) = stack.pop() {
            let na = &self.nodes[ia];
            let nb = &other.nodes[ib];
            let b_in_a = xform_b(nb.aabb());
            if !aabbs_overlap(na.aabb(), &b_in_a) {
                continue;
            }
            match (na, nb) {
                (
                    BvhNode::Leaf {
                        tri_indices: tris_a,
                        ..
                    },
                    BvhNode::Leaf {
                        tri_indices: tris_b,
                        ..
                    },
                ) => {
                    for &tb in tris_b {
                        let tb_in_a = xform_b(&other.tri_aabbs[tb]);
                        for &ta in tris_a {
                            if aabbs_overlap(&self.tri_aabbs[ta], &tb_in_a) {
                                out.push((ta, tb));
                            }
                        }
                    }
                }
                (BvhNode::Internal { left, right, .. }, BvhNode::Leaf { .. }) => {
                    stack.push((*right, ib));
                    stack.push((*left, ib));
                }
                (BvhNode::Leaf { .. }, BvhNode::Internal { left, right, .. }) => {
                    stack.push((ia, *right));
                    stack.push((ia, *left));
                }
                (
                    BvhNode::Internal {
                        aabb: aabb_a,
                        left: la,
                        right: ra,
                    },
                    BvhNode::Internal {
                        aabb: aabb_b,
                        left: lb,
                        right: rb,
                    },
                ) => {
                    if aabb_max_span(aabb_a) >= aabb_max_span(aabb_b) {
                        stack.push((*ra, ib));
                        stack.push((*la, ib));
                    } else {
                        stack.push((ia, *rb));
                        stack.push((ia, *lb));
                    }
                }
            }
        }
    }

    /// Zero-transform dual-BVH traversal for two BVHs already built in world space.
    pub fn query_bvh_pair_overlaps_world(&self, other: &Self, out: &mut Vec<(usize, usize)>) {
        out.clear();
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return;
        }
        let mut stack: Vec<(usize, usize)> = Vec::with_capacity(128);
        stack.push((0, 0));

        while let Some((ia, ib)) = stack.pop() {
            let na = &self.nodes[ia];
            let nb = &other.nodes[ib];
            if !aabbs_overlap_eps(na.aabb(), nb.aabb(), 1e-9) {
                continue;
            }
            match (na, nb) {
                (
                    BvhNode::Leaf {
                        tri_indices: tris_a,
                        ..
                    },
                    BvhNode::Leaf {
                        tri_indices: tris_b,
                        ..
                    },
                ) => {
                    for &ta in tris_a {
                        let box_a = &self.tri_aabbs[ta];
                        for &tb in tris_b {
                            if aabbs_overlap_eps(box_a, &other.tri_aabbs[tb], 1e-9) {
                                out.push((ta, tb));
                            }
                        }
                    }
                }
                (BvhNode::Internal { left, right, .. }, BvhNode::Leaf { .. }) => {
                    stack.push((*right, ib));
                    stack.push((*left, ib));
                }
                (BvhNode::Leaf { .. }, BvhNode::Internal { left, right, .. }) => {
                    stack.push((ia, *right));
                    stack.push((ia, *left));
                }
                (
                    BvhNode::Internal {
                        aabb: aabb_a,
                        left: la,
                        right: ra,
                    },
                    BvhNode::Internal {
                        aabb: aabb_b,
                        left: lb,
                        right: rb,
                    },
                ) => {
                    if aabb_max_span(aabb_a) >= aabb_max_span(aabb_b) {
                        stack.push((*ra, ib));
                        stack.push((*la, ib));
                    } else {
                        stack.push((ia, *rb));
                        stack.push((ia, *lb));
                    }
                }
            }
        }
    }

    /// Tests whether a world-space point `p` lies strictly inside this closed world-space mesh
    /// via BVH-accelerated $+X$ ray parity (with deterministic irrational ray direction perturbation
    /// to avoid hitting shared triangle edges/vertices).
    #[must_use]
    pub fn contains_point_world(&self, mesh: &TriangleMesh, p: [f64; 3]) -> bool {
        let Some(root) = self.root_aabb() else {
            return false;
        };
        if p[0] < root.min[0] - 1e-9
            || p[0] > root.max[0] + 1e-9
            || p[1] < root.min[1] - 1e-9
            || p[1] > root.max[1] + 1e-9
            || p[2] < root.min[2] - 1e-9
            || p[2] > root.max[2] + 1e-9
        {
            return false;
        }
        // Slight deterministic tilt avoids edge/vertex degeneracies on axis-aligned CAD meshes
        let ray_orig = Vector3::new(p[0], p[1], p[2]);
        let ray_dir = Vector3::new(1.0, 1.37e-5, 2.71e-5).normalize();
        let inv_dir = Vector3::new(1.0 / ray_dir.x, 1.0 / ray_dir.y, 1.0 / ray_dir.z);

        let ray_hits_aabb = |b: &BoundingBox| -> bool {
            let mut tmin = 0.0_f64;
            let mut tmax = f64::INFINITY;
            for k in 0..3 {
                let t1 = (b.min[k] - ray_orig[k]) * inv_dir[k];
                let t2 = (b.max[k] - ray_orig[k]) * inv_dir[k];
                tmin = tmin.max(t1.min(t2));
                tmax = tmax.min(t1.max(t2));
                if tmax < tmin {
                    return false;
                }
            }
            tmax >= 0.0
        };

        let mut hits = 0usize;
        let mut stack = Vec::with_capacity(64);
        stack.push(0usize);
        while let Some(node_idx) = stack.pop() {
            match &self.nodes[node_idx] {
                BvhNode::Leaf {
                    aabb, tri_indices, ..
                } => {
                    if !ray_hits_aabb(aabb) {
                        continue;
                    }
                    for &t in tri_indices {
                        if !ray_hits_aabb(&self.tri_aabbs[t]) {
                            continue;
                        }
                        let tri = mesh.indices[t];
                        let v0 = mesh.vertices[tri[0] as usize].pos_vec();
                        let v1 = mesh.vertices[tri[1] as usize].pos_vec();
                        let v2 = mesh.vertices[tri[2] as usize].pos_vec();
                        // Möller–Trumbore ray-triangle intersection
                        let e1 = v1 - v0;
                        let e2 = v2 - v0;
                        let h = ray_dir.cross(&e2);
                        let det = e1.dot(&h);
                        if det.abs() < 1e-14 {
                            continue;
                        }
                        let inv_det = 1.0 / det;
                        let s = ray_orig - v0;
                        let u = inv_det * s.dot(&h);
                        if !(0.0..=1.0).contains(&u) {
                            continue;
                        }
                        let q = s.cross(&e1);
                        let v = inv_det * ray_dir.dot(&q);
                        if v < 0.0 || u + v > 1.0 {
                            continue;
                        }
                        let dist = inv_det * e2.dot(&q);
                        if dist > 1e-9 {
                            hits += 1;
                        }
                    }
                }
                BvhNode::Internal { aabb, left, right } => {
                    if ray_hits_aabb(aabb) {
                        stack.push(*right);
                        stack.push(*left);
                    }
                }
            }
        }
        hits % 2 == 1
    }

    /// Computes the exact minimum Euclidean distance between two non-intersecting world-space
    /// meshes using best-first dual-BVH branch-and-bound ($O(\log N)$ typical complexity).
    #[must_use]
    pub fn min_distance_to_bvh_world(
        &self,
        mesh_a: &TriangleMesh,
        other: &Self,
        mesh_b: &TriangleMesh,
    ) -> f64 {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return match (self.root_aabb(), other.root_aabb()) {
                (Some(a), Some(b)) => aabb_min_dist_sq_bvh(a, b).sqrt(),
                _ => 0.0,
            };
        }

        let mut heap: BinaryHeap<Reverse<(OrderedDist, usize, usize)>> = BinaryHeap::with_capacity(128);
        let root_lb = aabb_min_dist_sq_bvh(self.nodes[0].aabb(), other.nodes[0].aabb());
        heap.push(Reverse((OrderedDist(root_lb), 0, 0)));

        let mut best_dist_sq = f64::INFINITY;

        while let Some(Reverse((OrderedDist(lb_sq), ia, ib))) = heap.pop() {
            if lb_sq >= best_dist_sq {
                break;
            }
            let na = &self.nodes[ia];
            let nb = &other.nodes[ib];
            match (na, nb) {
                (
                    BvhNode::Leaf {
                        tri_indices: tris_a,
                        ..
                    },
                    BvhNode::Leaf {
                        tri_indices: tris_b,
                        ..
                    },
                ) => {
                    for &ta in tris_a {
                        let box_a = &self.tri_aabbs[ta];
                        if aabb_min_dist_sq_bvh(box_a, nb.aabb()) >= best_dist_sq {
                            continue;
                        }
                        let idx_a = mesh_a.indices[ta];
                        let a0 = mesh_a.vertices[idx_a[0] as usize].pos_vec();
                        let a1 = mesh_a.vertices[idx_a[1] as usize].pos_vec();
                        let a2 = mesh_a.vertices[idx_a[2] as usize].pos_vec();
                        for &tb in tris_b {
                            if aabb_min_dist_sq_bvh(box_a, &other.tri_aabbs[tb]) >= best_dist_sq {
                                continue;
                            }
                            let idx_b = mesh_b.indices[tb];
                            let b0 = mesh_b.vertices[idx_b[0] as usize].pos_vec();
                            let b1 = mesh_b.vertices[idx_b[1] as usize].pos_vec();
                            let b2 = mesh_b.vertices[idx_b[2] as usize].pos_vec();
                            let d_sq = tri_tri_dist_sq_bvh(a0, a1, a2, b0, b1, b2);
                            if d_sq < best_dist_sq {
                                best_dist_sq = d_sq;
                                if best_dist_sq <= 1e-24 {
                                    return 0.0;
                                }
                            }
                        }
                    }
                }
                (BvhNode::Internal { left, right, .. }, BvhNode::Leaf { .. }) => {
                    let dl = aabb_min_dist_sq_bvh(self.nodes[*left].aabb(), nb.aabb());
                    if dl < best_dist_sq {
                        heap.push(Reverse((OrderedDist(dl), *left, ib)));
                    }
                    let dr = aabb_min_dist_sq_bvh(self.nodes[*right].aabb(), nb.aabb());
                    if dr < best_dist_sq {
                        heap.push(Reverse((OrderedDist(dr), *right, ib)));
                    }
                }
                (BvhNode::Leaf { .. }, BvhNode::Internal { left, right, .. }) => {
                    let dl = aabb_min_dist_sq_bvh(na.aabb(), other.nodes[*left].aabb());
                    if dl < best_dist_sq {
                        heap.push(Reverse((OrderedDist(dl), ia, *left)));
                    }
                    let dr = aabb_min_dist_sq_bvh(na.aabb(), other.nodes[*right].aabb());
                    if dr < best_dist_sq {
                        heap.push(Reverse((OrderedDist(dr), ia, *right)));
                    }
                }
                (
                    BvhNode::Internal {
                        aabb: aabb_a,
                        left: la,
                        right: ra,
                    },
                    BvhNode::Internal {
                        aabb: aabb_b,
                        left: lb,
                        right: rb,
                    },
                ) => {
                    if aabb_max_span(aabb_a) >= aabb_max_span(aabb_b) {
                        let dl = aabb_min_dist_sq_bvh(self.nodes[*la].aabb(), aabb_b);
                        if dl < best_dist_sq {
                            heap.push(Reverse((OrderedDist(dl), *la, ib)));
                        }
                        let dr = aabb_min_dist_sq_bvh(self.nodes[*ra].aabb(), aabb_b);
                        if dr < best_dist_sq {
                            heap.push(Reverse((OrderedDist(dr), *ra, ib)));
                        }
                    } else {
                        let dl = aabb_min_dist_sq_bvh(aabb_a, other.nodes[*lb].aabb());
                        if dl < best_dist_sq {
                            heap.push(Reverse((OrderedDist(dl), ia, *lb)));
                        }
                        let dr = aabb_min_dist_sq_bvh(aabb_a, other.nodes[*rb].aabb());
                        if dr < best_dist_sq {
                            heap.push(Reverse((OrderedDist(dr), ia, *rb)));
                        }
                    }
                }
            }
        }

        best_dist_sq.max(0.0).sqrt()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct OrderedDist(f64);

impl Eq for OrderedDist {}

impl PartialOrd for OrderedDist {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrderedDist {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0
            .partial_cmp(&other.0)
            .unwrap_or(std::cmp::Ordering::Equal)
    }
}

#[inline]
fn aabb_max_span(b: &BoundingBox) -> f64 {
    (b.max[0] - b.min[0])
        .max(b.max[1] - b.min[1])
        .max(b.max[2] - b.min[2])
}

#[inline]
fn aabbs_overlap_eps(a: &BoundingBox, b: &BoundingBox, eps: f64) -> bool {
    !(a.max[0] + eps < b.min[0]
        || a.min[0] > b.max[0] + eps
        || a.max[1] + eps < b.min[1]
        || a.min[1] > b.max[1] + eps
        || a.max[2] + eps < b.min[2]
        || a.min[2] > b.max[2] + eps)
}

#[inline]
fn aabb_min_dist_sq_bvh(a: &BoundingBox, b: &BoundingBox) -> f64 {
    let mut dist_sq = 0.0_f64;
    for i in 0..3 {
        if a.max[i] < b.min[i] {
            let d = b.min[i] - a.max[i];
            dist_sq += d * d;
        } else if b.max[i] < a.min[i] {
            let d = a.min[i] - b.max[i];
            dist_sq += d * d;
        }
    }
    dist_sq
}

fn tri_tri_dist_sq_bvh(
    a0: Vector3<f64>,
    a1: Vector3<f64>,
    a2: Vector3<f64>,
    b0: Vector3<f64>,
    b1: Vector3<f64>,
    b2: Vector3<f64>,
) -> f64 {
    let mut best = (a0 - closest_point_on_triangle(a0, b0, b1, b2)).norm_squared()
        .min((a1 - closest_point_on_triangle(a1, b0, b1, b2)).norm_squared())
        .min((a2 - closest_point_on_triangle(a2, b0, b1, b2)).norm_squared())
        .min((b0 - closest_point_on_triangle(b0, a0, a1, a2)).norm_squared())
        .min((b1 - closest_point_on_triangle(b1, a0, a1, a2)).norm_squared())
        .min((b2 - closest_point_on_triangle(b2, a0, a1, a2)).norm_squared());

    let edges_a = [(a0, a1), (a1, a2), (a2, a0)];
    let edges_b = [(b0, b1), (b1, b2), (b2, b0)];
    for &(pa, qa) in &edges_a {
        for &(pb, qb) in &edges_b {
            let (ca, cb) = closest_points_segments(pa, qa, pb, qb);
            let d = (ca - cb).norm_squared();
            if d < best {
                best = d;
            }
        }
    }
    best
}

/// Exact zero-thickness 3D triangle–triangle intersection test in `f64`.
/// Returns `Some((p_lo, p_hi))` (the intersection segment endpoints in 3D) if the two closed
/// triangles intersect, or `None` if they are separated.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn triangles_intersect_segment_f64(
    a0: Vector3<f64>,
    a1: Vector3<f64>,
    a2: Vector3<f64>,
    an: Vector3<f64>,
    b0: Vector3<f64>,
    b1: Vector3<f64>,
    b2: Vector3<f64>,
    bn: Vector3<f64>,
) -> Option<(Vector3<f64>, Vector3<f64>)> {
    const EPS: f64 = 1e-11;

    let db = [
        (b0 - a0).dot(&an),
        (b1 - a0).dot(&an),
        (b2 - a0).dot(&an),
    ];
    if (db[0] > EPS && db[1] > EPS && db[2] > EPS)
        || (db[0] < -EPS && db[1] < -EPS && db[2] < -EPS)
    {
        return None;
    }

    let da = [
        (a0 - b0).dot(&bn),
        (a1 - b0).dot(&bn),
        (a2 - b0).dot(&bn),
    ];
    if (da[0] > EPS && da[1] > EPS && da[2] > EPS)
        || (da[0] < -EPS && da[1] < -EPS && da[2] < -EPS)
    {
        return None;
    }

    let line_dir = an.cross(&bn);
    let line_len_sq = line_dir.norm_squared();
    if line_len_sq <= 1e-20 {
        // Coplanar triangles: project onto dominant coordinate plane and test 2D overlap
        let ax = an.x.abs();
        let ay = an.y.abs();
        let az = an.z.abs();
        let proj = |p: Vector3<f64>| -> [f64; 2] {
            if ax >= ay && ax >= az {
                [p.y, p.z]
            } else if ay >= az {
                [p.x, p.z]
            } else {
                [p.x, p.y]
            }
        };
        let pa = [proj(a0), proj(a1), proj(a2)];
        let pb = [proj(b0), proj(b1), proj(b2)];
        if triangles_overlap_2d(&pa, &pb) {
            let c = (a0 + a1 + a2 + b0 + b1 + b2) / 6.0;
            return Some((c, c));
        }
        return None;
    }

    let u = line_dir / line_len_sq.sqrt();
    let collect_interval =
        |verts: [Vector3<f64>; 3], dists: [f64; 3]| -> Option<(f64, Vector3<f64>, f64, Vector3<f64>)> {
            let mut pts: [Vector3<f64>; 6] = [Vector3::zeros(); 6];
            let mut count = 0usize;
            for i in 0..3 {
                if dists[i].abs() <= EPS && count < 6 {
                    pts[count] = verts[i];
                    count += 1;
                }
            }
            for &(i, j) in &[(0usize, 1usize), (1, 2), (2, 0)] {
                if ((dists[i] > EPS && dists[j] < -EPS) || (dists[i] < -EPS && dists[j] > EPS))
                    && count < 6
                {
                    let t = dists[i] / (dists[i] - dists[j]);
                    pts[count] = verts[i] + (verts[j] - verts[i]) * t;
                    count += 1;
                }
            }
            if count == 0 {
                return None;
            }
            let mut lo_t = pts[0].dot(&u);
            let mut lo_p = pts[0];
            let mut hi_t = lo_t;
            let mut hi_p = pts[0];
            for &p in &pts[1..count] {
                let tp = p.dot(&u);
                if tp < lo_t {
                    lo_t = tp;
                    lo_p = p;
                }
                if tp > hi_t {
                    hi_t = tp;
                    hi_p = p;
                }
            }
            Some((lo_t, lo_p, hi_t, hi_p))
        };

    let (ta0, qa0, ta1, qa1) = collect_interval([a0, a1, a2], da)?;
    let (tb0, qb0, tb1, qb1) = collect_interval([b0, b1, b2], db)?;

    if ta1 < tb0 - EPS || tb1 < ta0 - EPS {
        return None;
    }

    let p_lo = if ta0 >= tb0 { qa0 } else { qb0 };
    let p_hi = if ta1 <= tb1 { qa1 } else { qb1 };
    Some((p_lo, p_hi))
}

fn triangles_overlap_2d(a: &[[f64; 2]; 3], b: &[[f64; 2]; 3]) -> bool {
    let cross2 = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| -> f64 {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    let point_in_tri = |p: [f64; 2], t: &[[f64; 2]; 3]| -> bool {
        let c0 = cross2(t[0], t[1], p);
        let c1 = cross2(t[1], t[2], p);
        let c2 = cross2(t[2], t[0], p);
        let has_neg = c0 < -1e-12 || c1 < -1e-12 || c2 < -1e-12;
        let has_pos = c0 > 1e-12 || c1 > 1e-12 || c2 > 1e-12;
        !(has_neg && has_pos)
    };
    let seg_intersect = |p0: [f64; 2], p1: [f64; 2], q0: [f64; 2], q1: [f64; 2]| -> bool {
        let d1 = cross2(q0, q1, p0);
        let d2 = cross2(q0, q1, p1);
        let d3 = cross2(p0, p1, q0);
        let d4 = cross2(p0, p1, q1);
        ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12))
            && ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12))
    };

    for &p in a {
        if point_in_tri(p, b) {
            return true;
        }
    }
    for &p in b {
        if point_in_tri(p, a) {
            return true;
        }
    }
    for i in 0..3 {
        let a0 = a[i];
        let a1 = a[(i + 1) % 3];
        for j in 0..3 {
            if seg_intersect(a0, a1, b[j], b[(j + 1) % 3]) {
                return true;
            }
        }
    }
    false
}

/// Tests whether two world-space meshes have any intersecting triangles or containment using
/// their pre-built [`TriMeshBvh`] structures (fast exact pre-filter for `check_interference`).
#[must_use]
pub fn meshes_intersect_bvh_world(
    mesh_a: &TriangleMesh,
    bvh_a: &TriMeshBvh,
    mesh_b: &TriangleMesh,
    bvh_b: &TriMeshBvh,
) -> bool {
    let mut pairs = Vec::new();
    bvh_a.query_bvh_pair_overlaps_world(bvh_b, &mut pairs);
    for (ta, tb) in pairs {
        let ia = mesh_a.indices[ta];
        let ib = mesh_b.indices[tb];
        let a0 = mesh_a.vertices[ia[0] as usize].pos_vec();
        let a1 = mesh_a.vertices[ia[1] as usize].pos_vec();
        let a2 = mesh_a.vertices[ia[2] as usize].pos_vec();
        let an_raw = (a1 - a0).cross(&(a2 - a0));
        let an_len = an_raw.norm();
        if an_len <= 1e-14 {
            continue;
        }
        let an = an_raw / an_len;

        let b0 = mesh_b.vertices[ib[0] as usize].pos_vec();
        let b1 = mesh_b.vertices[ib[1] as usize].pos_vec();
        let b2 = mesh_b.vertices[ib[2] as usize].pos_vec();
        let bn_raw = (b1 - b0).cross(&(b2 - b0));
        let bn_len = bn_raw.norm();
        if bn_len <= 1e-14 {
            continue;
        }
        let bn = bn_raw / bn_len;

        if triangles_intersect_segment_f64(a0, a1, a2, an, b0, b1, b2, bn).is_some() {
            return true;
        }
    }

    // No boundary triangle crosses: check full containment (one mesh completely inside the other)
    if let Some(v_a) = mesh_a.vertices.first() {
        if bvh_b.contains_point_world(mesh_b, v_a.position) {
            return true;
        }
    }
    if let Some(v_b) = mesh_b.vertices.first() {
        if bvh_a.contains_point_world(mesh_a, v_b.position) {
            return true;
        }
    }

    false
}

#[inline]
fn aabbs_overlap(a: &BoundingBox, b: &BoundingBox) -> bool {
    !(a.max[0] < b.min[0]
        || a.min[0] > b.max[0]
        || a.max[1] < b.min[1]
        || a.min[1] > b.max[1]
        || a.max[2] < b.min[2]
        || a.min[2] > b.max[2])
}

fn world_aabb_to_local(
    world_aabb: &BoundingBox,
    pos: Vector3<f64>,
    rot: UnitQuaternion<f64>,
    margin: f64,
) -> BoundingBox {
    let inv_rot = rot.inverse();
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for ix in [world_aabb.min[0], world_aabb.max[0]] {
        for iy in [world_aabb.min[1], world_aabb.max[1]] {
            for iz in [world_aabb.min[2], world_aabb.max[2]] {
                let lp = inv_rot * (Vector3::new(ix, iy, iz) - pos);
                min[0] = min[0].min(lp.x);
                min[1] = min[1].min(lp.y);
                min[2] = min[2].min(lp.z);
                max[0] = max[0].max(lp.x);
                max[1] = max[1].max(lp.y);
                max[2] = max[2].max(lp.z);
            }
        }
    }
    BoundingBox::new(
        [min[0] - margin, min[1] - margin, min[2] - margin],
        [max[0] + margin, max[1] + margin, max[2] + margin],
    )
}

// ============================================================================
// Broad-Phase + Top-Level Detection Entrypoint
// ============================================================================

/// Runs broad-phase AABB filtering and narrow-phase `f64` contact detection across all
/// active colliders, returning deterministic contact manifolds for the multi-body solver.
#[must_use]
pub fn detect_contacts(
    bodies: &BodyRegistry,
    colliders: &[(ColliderHandle, &Collider)],
    joints: &[SolvedJointRecord],
    handle_to_idx: &HashMap<BodyHandle, usize>,
) -> Vec<ContactPoint> {
    detect_contacts_with_options(bodies, colliders, joints, handle_to_idx, true, None)
}

/// Single-step diagnostic penetration sample detected between two joint-connected bodies
/// whose solver contact impulses were disabled (`contacts_enabled == false`).
#[derive(Debug, Clone, PartialEq)]
pub struct AdjacentPenetrationSample {
    pub part_a: String,
    pub part_b: String,
    pub joint_id: String,
    pub joint_type: String,
    pub max_depth: f64,
    pub peak_point: [f64; 3],
    pub distance_from_joint_anchor: f64,
}

/// Configurable contact detection entrypoint supporting global contact toggling, per-joint
/// `contacts_enabled` + `contact_exclusion_radius_m`, and explicit user-specified ignored body
/// pairs (`contact_ignore_pairs`).
#[must_use]
pub fn detect_contacts_with_options(
    bodies: &BodyRegistry,
    colliders: &[(ColliderHandle, &Collider)],
    joints: &[SolvedJointRecord],
    handle_to_idx: &HashMap<BodyHandle, usize>,
    contacts_enabled: bool,
    extra_disabled_pairs: Option<&HashSet<(BodyHandle, BodyHandle)>>,
) -> Vec<ContactPoint> {
    if !contacts_enabled || colliders.len() < 2 {
        return Vec::new();
    }

    type JointExclusionZoneMap = HashMap<(BodyHandle, BodyHandle), Vec<(Vector3<f64>, f64)>>;
    let mut explicitly_enabled_pairs: HashSet<(BodyHandle, BodyHandle)> = HashSet::new();
    let mut joint_disabled_pairs: HashSet<(BodyHandle, BodyHandle)> = HashSet::new();
    let mut joint_exclusion_zones: JointExclusionZoneMap = HashMap::new();

    for j in joints {
        if !j.enabled {
            continue;
        }
        let pair = if j.body_a <= j.body_b {
            (j.body_a, j.body_b)
        } else {
            (j.body_b, j.body_a)
        };
        if j.data.contacts_enabled {
            explicitly_enabled_pairs.insert(pair);
            if j.data.contact_exclusion_radius_m > 0.0
                && j.data.contact_exclusion_radius_m.is_finite()
            {
                if let Some(ba) = bodies.get(j.body_a) {
                    let anchor_w =
                        ba.position + ba.orientation * Vector3::from(j.data.anchor_a);
                    joint_exclusion_zones
                        .entry(pair)
                        .or_default()
                        .push((anchor_w, j.data.contact_exclusion_radius_m));
                }
            }
        } else {
            joint_disabled_pairs.insert(pair);
        }
    }

    let mut disabled_pairs: HashSet<(BodyHandle, BodyHandle)> = joint_disabled_pairs
        .into_iter()
        .filter(|pair| !explicitly_enabled_pairs.contains(pair))
        .collect();

    if let Some(extra) = extra_disabled_pairs {
        for &(ha, hb) in extra {
            let pair = if ha <= hb { (ha, hb) } else { (hb, ha) };
            disabled_pairs.insert(pair);
        }
    }

    // Broad-phase: Sweep-and-Prune sorted along X axis
    let mut sorted: Vec<usize> = (0..colliders.len()).collect();
    sorted.sort_by(|&a, &b| {
        colliders[a]
            .1
            .world_aabb
            .min[0]
            .partial_cmp(&colliders[b].1.world_aabb.min[0])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.cmp(&b))
    });

    let mut candidate_pairs: Vec<(usize, usize)> = Vec::new();
    for s_i in 0..sorted.len() {
        let idx_i = sorted[s_i];
        let ca = colliders[idx_i].1;
        let aabb_a = ca.world_aabb;

        for &idx_j in &sorted[(s_i + 1)..] {
            let cb = colliders[idx_j].1;
            let aabb_b = cb.world_aabb;
            if aabb_b.min[0] > aabb_a.max[0] {
                break;
            }
            if aabb_a.max[1] < aabb_b.min[1]
                || aabb_a.min[1] > aabb_b.max[1]
                || aabb_a.max[2] < aabb_b.min[2]
                || aabb_a.min[2] > aabb_b.max[2]
            {
                continue;
            }

            let (Some(ha), Some(hb)) = (ca.parent, cb.parent) else {
                continue;
            };
            if ha == hb {
                continue;
            }
            let pair_key = if ha <= hb { (ha, hb) } else { (hb, ha) };
            if disabled_pairs.contains(&pair_key) {
                continue;
            }
            let (Some(ba), Some(bb)) = (bodies.get(ha), bodies.get(hb)) else {
                continue;
            };
            if !ba.is_dynamic && !bb.is_dynamic {
                continue;
            }
            let pair = if idx_i < idx_j {
                (idx_i, idx_j)
            } else {
                (idx_j, idx_i)
            };
            candidate_pairs.push(pair);
        }
    }
    candidate_pairs.sort_unstable();

    // Narrow-phase dispatch
    let mut contacts = Vec::new();
    for (idx_a, idx_b) in candidate_pairs {
        let ca = colliders[idx_a].1;
        let cb = colliders[idx_b].1;
        let (Some(ha), Some(hb)) = (ca.parent, cb.parent) else {
            continue;
        };
        let (Some(ba), Some(bb)) = (bodies.get(ha), bodies.get(hb)) else {
            continue;
        };
        let (Some(&ia), Some(&ib)) = (handle_to_idx.get(&ha), handle_to_idx.get(&hb)) else {
            continue;
        };

        let raw_contacts = collide_colliders(ca, ba.orientation, cb, bb.orientation);
        if raw_contacts.is_empty() {
            continue;
        }

        let pair_key = if ha <= hb { (ha, hb) } else { (hb, ha) };
        let exclusions = joint_exclusion_zones.get(&pair_key);

        let restitution = 0.5 * (ca.restitution + cb.restitution);
        let friction = (ca.friction * cb.friction).sqrt();

        for rc in raw_contacts {
            if rc.depth <= 1e-12 || rc.normal.norm_squared() <= 0.5 {
                continue;
            }
            if let Some(zones) = exclusions {
                if zones
                    .iter()
                    .any(|(anchor_w, rad)| (rc.point - *anchor_w).norm_squared() <= (*rad) * (*rad))
                {
                    continue;
                }
            }
            contacts.push(ContactPoint {
                body_a: ia,
                body_b: ib,
                part_a: ba.part_id.clone(),
                part_b: bb.part_id.clone(),
                point: rc.point,
                normal: rc.normal.normalize(),
                depth: rc.depth,
                restitution,
                friction,
            });
        }
    }

    contacts
}

/// Read-only diagnostic sweep over joint-connected non-gear pairs whose solver contacts are
/// disabled (`contacts_enabled == false`). Detects structural interpenetration exceeding
/// `penetration_tolerance_m` without feeding contact impulses into the KKT solver.
#[must_use]
pub fn detect_disabled_adjacent_penetrations(
    bodies: &BodyRegistry,
    colliders: &[(ColliderHandle, &Collider)],
    joints: &[SolvedJointRecord],
    extra_disabled_pairs: Option<&HashSet<(BodyHandle, BodyHandle)>>,
    penetration_tolerance_m: f64,
) -> Vec<AdjacentPenetrationSample> {
    if colliders.len() < 2 || joints.is_empty() {
        return Vec::new();
    }

    let tol = if penetration_tolerance_m.is_finite() && penetration_tolerance_m > 0.0 {
        penetration_tolerance_m
    } else {
        0.0
    };

    // Map BodyHandle -> slice of colliders
    let mut body_colliders: HashMap<BodyHandle, Vec<&Collider>> = HashMap::new();
    for &(_, col) in colliders {
        if let Some(parent) = col.parent {
            body_colliders.entry(parent).or_default().push(col);
        }
    }

    let mut explicitly_enabled_pairs: HashSet<(BodyHandle, BodyHandle)> = HashSet::new();
    for j in joints {
        if j.enabled && j.data.contacts_enabled {
            let pair = if j.body_a <= j.body_b {
                (j.body_a, j.body_b)
            } else {
                (j.body_b, j.body_a)
            };
            explicitly_enabled_pairs.insert(pair);
        }
    }

    let mut out = Vec::new();
    for j in joints {
        if !j.enabled || j.data.contacts_enabled {
            continue;
        }
        // Meshing gear teeth nominally contact along flanks; skip Gear joints in default audit
        if matches!(j.joint_type, crate::joint::CadJointType::Gear { .. }) {
            continue;
        }
        if j.part_a.eq_ignore_ascii_case("ground")
            || j.part_a.eq_ignore_ascii_case("world")
            || j.part_b.eq_ignore_ascii_case("ground")
            || j.part_b.eq_ignore_ascii_case("world")
        {
            continue;
        }
        let pair_key = if j.body_a <= j.body_b {
            (j.body_a, j.body_b)
        } else {
            (j.body_b, j.body_a)
        };
        if explicitly_enabled_pairs.contains(&pair_key) {
            continue;
        }
        if let Some(extra) = extra_disabled_pairs {
            if extra.contains(&pair_key) {
                continue;
            }
        }

        let (Some(ba), Some(bb)) = (bodies.get(j.body_a), bodies.get(j.body_b)) else {
            continue;
        };
        let (Some(cols_a), Some(cols_b)) = (body_colliders.get(&j.body_a), body_colliders.get(&j.body_b))
        else {
            continue;
        };

        let anchor_w = ba.position + ba.orientation * Vector3::from(j.data.anchor_a);
        let excl_r = if j.data.contact_exclusion_radius_m.is_finite()
            && j.data.contact_exclusion_radius_m > 0.0
        {
            j.data.contact_exclusion_radius_m
        } else {
            0.0
        };
        let excl_r_sq = excl_r * excl_r;

        let mut best_depth = 0.0_f64;
        let mut best_point = Vector3::zeros();

        for &ca in cols_a {
            for &cb in cols_b {
                if !aabbs_overlap(&ca.world_aabb, &cb.world_aabb) {
                    continue;
                }
                let raw = collide_colliders(ca, ba.orientation, cb, bb.orientation);
                for rc in raw {
                    if rc.depth <= tol.max(1e-12) || rc.normal.norm_squared() <= 0.5 {
                        continue;
                    }
                    if excl_r > 0.0 && (rc.point - anchor_w).norm_squared() <= excl_r_sq {
                        continue;
                    }
                    if rc.depth > best_depth {
                        best_depth = rc.depth;
                        best_point = rc.point;
                    }
                }
            }
        }

        if best_depth > tol.max(1e-12) {
            let (part_a, part_b) = if j.part_a <= j.part_b {
                (j.part_a.clone(), j.part_b.clone())
            } else {
                (j.part_b.clone(), j.part_a.clone())
            };
            out.push(AdjacentPenetrationSample {
                part_a,
                part_b,
                joint_id: j.id.clone(),
                joint_type: j.joint_type.type_name().to_string(),
                max_depth: best_depth,
                peak_point: [best_point.x, best_point.y, best_point.z],
                distance_from_joint_anchor: (best_point - anchor_w).norm(),
            });
        }
    }

    out
}

// ============================================================================
// Narrow-Phase Shape Dispatch & Support Functions
// ============================================================================

#[derive(Clone, Copy)]
enum ConvexView<'a> {
    Sphere {
        center: Vector3<f64>,
        radius: f64,
    },
    Cube {
        center: Vector3<f64>,
        rot: Matrix3<f64>,
        half_extents: Vector3<f64>,
    },
    Cylinder {
        center: Vector3<f64>,
        axis: Vector3<f64>,
        half_height: f64,
        radius: f64,
    },
    ConvexHull {
        pos: Vector3<f64>,
        rot: Matrix3<f64>,
        points: &'a [[f64; 3]],
    },
    TriPrism {
        verts: [Vector3<f64>; 6],
    },
}

impl<'a> ConvexView<'a> {
    fn from_simple_collider(col: &'a Collider, body_rot: UnitQuaternion<f64>) -> Option<Self> {
        let pos = col.world_translation;
        let rot = *col.world_rotation.to_rotation_matrix().matrix();
        match &col.shape {
            ColliderShape::Sphere { radius } => Some(Self::Sphere {
                center: pos,
                radius: *radius,
            }),
            ColliderShape::Cube { half_extents } => Some(Self::Cube {
                center: pos,
                rot,
                half_extents: Vector3::from(*half_extents),
            }),
            ColliderShape::Cylinder {
                half_height,
                radius,
                axis,
            } => {
                let local_ax = Vector3::from(*axis);
                let ax = if local_ax.norm() > 1e-12 {
                    (body_rot * local_ax).normalize()
                } else {
                    (body_rot * Vector3::y()).normalize()
                };
                Some(Self::Cylinder {
                    center: pos,
                    axis: ax,
                    half_height: *half_height,
                    radius: *radius,
                })
            }
            ColliderShape::ConvexHull { points, .. } => {
                if points.is_empty() {
                    None
                } else {
                    Some(Self::ConvexHull { pos, rot, points })
                }
            }
            ColliderShape::TriMesh { .. } | ColliderShape::Compound { .. } => None,
        }
    }

    fn center(&self) -> Vector3<f64> {
        match self {
            Self::Sphere { center, .. }
            | Self::Cube { center, .. }
            | Self::Cylinder { center, .. } => *center,
            Self::ConvexHull { pos, rot, points } => {
                let mut sum = Vector3::zeros();
                for p in *points {
                    sum += Vector3::from(*p);
                }
                let avg = if points.is_empty() {
                    Vector3::zeros()
                } else {
                    sum / (points.len() as f64)
                };
                *pos + *rot * avg
            }
            Self::TriPrism { verts } => {
                (verts[0] + verts[1] + verts[2] + verts[3] + verts[4] + verts[5]) / 6.0
            }
        }
    }

    fn support(&self, dir: Vector3<f64>) -> Vector3<f64> {
        let d = if dir.norm_squared() > 1e-24 {
            dir.normalize()
        } else {
            Vector3::x()
        };
        match self {
            Self::Sphere { center, radius } => *center + d * (*radius),
            Self::Cube {
                center,
                rot,
                half_extents,
            } => {
                let local_d = rot.transpose() * d;
                let local_p = Vector3::new(
                    if local_d.x >= 0.0 {
                        half_extents.x
                    } else {
                        -half_extents.x
                    },
                    if local_d.y >= 0.0 {
                        half_extents.y
                    } else {
                        -half_extents.y
                    },
                    if local_d.z >= 0.0 {
                        half_extents.z
                    } else {
                        -half_extents.z
                    },
                );
                *center + *rot * local_p
            }
            Self::Cylinder {
                center,
                axis,
                half_height,
                radius,
            } => {
                let d_ax = d.dot(axis);
                let axial = (*axis) * if d_ax >= 0.0 { *half_height } else { -(*half_height) };
                let d_perp = d - (*axis) * d_ax;
                let perp_norm = d_perp.norm();
                let radial = if perp_norm > 1e-12 {
                    (d_perp / perp_norm) * (*radius)
                } else {
                    Vector3::zeros()
                };
                *center + axial + radial
            }
            Self::ConvexHull { pos, rot, points } => {
                let local_d = rot.transpose() * d;
                let mut best = Vector3::from(points[0]);
                let mut best_dot = best.dot(&local_d);
                for &pt in &points[1..] {
                    let v = Vector3::from(pt);
                    let dot = v.dot(&local_d);
                    if dot > best_dot {
                        best_dot = dot;
                        best = v;
                    }
                }
                *pos + *rot * best
            }
            Self::TriPrism { verts } => {
                let mut best = verts[0];
                let mut best_dot = best.dot(&d);
                for &v in &verts[1..] {
                    let dot = v.dot(&d);
                    if dot > best_dot {
                        best_dot = dot;
                        best = v;
                    }
                }
                best
            }
        }
    }

    /// Collects coplanar extreme face vertices along `dir` (for polyhedral manifold clipping).
    fn planar_face_polygon(&self, dir: Vector3<f64>) -> Option<(f64, Vec<Vector3<f64>>)> {
        let d = dir.normalize();
        match self {
            Self::Cube {
                center,
                rot,
                half_extents,
            } => {
                let local_d = rot.transpose() * d;
                let mut best_ax = 0usize;
                let mut best_abs = local_d[0].abs();
                for k in 1..3 {
                    if local_d[k].abs() > best_abs {
                        best_abs = local_d[k].abs();
                        best_ax = k;
                    }
                }
                if best_abs < 0.99 {
                    return None;
                }
                let s = if local_d[best_ax] >= 0.0 { 1.0 } else { -1.0 };
                let face_u = (best_ax + 1) % 3;
                let face_v = (best_ax + 2) % 3;
                let mut corners = Vec::with_capacity(4);
                for (su, sv) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                    let mut lp = Vector3::zeros();
                    lp[best_ax] = s * half_extents[best_ax];
                    lp[face_u] = su * half_extents[face_u];
                    lp[face_v] = sv * half_extents[face_v];
                    corners.push(*center + *rot * lp);
                }
                let h = corners[0].dot(&d);
                Some((h, corners))
            }
            Self::Cylinder {
                center,
                axis,
                half_height,
                radius,
            } => {
                let ax_dot = d.dot(axis);
                if ax_dot.abs() < 0.995 {
                    return None;
                }
                let s = if ax_dot >= 0.0 { 1.0 } else { -1.0 };
                let cap_center = *center + (*axis) * (s * (*half_height));
                let (t1, t2) = orthonormal_pair(axis);
                let mut poly = Vec::with_capacity(8);
                for k in 0..8 {
                    let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                    poly.push(cap_center + t1 * (radius * ang.cos()) + t2 * (radius * ang.sin()));
                }
                Some((cap_center.dot(&d), poly))
            }
            Self::ConvexHull { pos, rot, points } => {
                let local_d = rot.transpose() * d;
                let mut max_proj = f64::NEG_INFINITY;
                for &pt in *points {
                    max_proj = max_proj.max(Vector3::from(pt).dot(&local_d));
                }
                let mut min_p = [f64::INFINITY; 3];
                let mut max_p = [f64::NEG_INFINITY; 3];
                for &pt in *points {
                    for k in 0..3 {
                        min_p[k] = min_p[k].min(pt[k]);
                        max_p[k] = max_p[k].max(pt[k]);
                    }
                }
                let diag = ((max_p[0] - min_p[0]).powi(2)
                    + (max_p[1] - min_p[1]).powi(2)
                    + (max_p[2] - min_p[2]).powi(2))
                .sqrt()
                .max(1e-4);
                let tol = (diag * 1e-4).clamp(1e-6, 5e-4);

                let mut world_pts = Vec::new();
                for &pt in *points {
                    let lv = Vector3::from(pt);
                    if max_proj - lv.dot(&local_d) <= tol {
                        world_pts.push(*pos + *rot * lv);
                    }
                }
                if world_pts.len() < 3 {
                    return None;
                }
                let h = world_pts[0].dot(&d);
                Some((h, world_pts))
            }
            Self::Sphere { .. } | Self::TriPrism { .. } => None,
        }
    }
}

fn collide_colliders(
    ca: &Collider,
    body_rot_a: UnitQuaternion<f64>,
    cb: &Collider,
    body_rot_b: UnitQuaternion<f64>,
) -> Vec<RawContact> {
    // Handle Compound on either side
    if let ColliderShape::Compound { parts: parts_a } = &ca.shape {
        let mut out = Vec::new();
        for part_a in parts_a {
            let sub_aabb = transform_local_aabb(&part_a.local_aabb, ca.world_translation, ca.world_rotation);
            if !aabbs_overlap(&sub_aabb, &cb.world_aabb) {
                continue;
            }
            let view_a = ConvexView::ConvexHull {
                pos: ca.world_translation,
                rot: *ca.world_rotation.to_rotation_matrix().matrix(),
                points: &part_a.points,
            };
            out.extend(collide_convex_with_collider(view_a, &sub_aabb, cb, body_rot_b));
        }
        return reduce_contact_manifold(out, 4);
    }

    if let ColliderShape::Compound { parts: parts_b } = &cb.shape {
        let mut out = Vec::new();
        for part_b in parts_b {
            let sub_aabb = transform_local_aabb(&part_b.local_aabb, cb.world_translation, cb.world_rotation);
            if !aabbs_overlap(&ca.world_aabb, &sub_aabb) {
                continue;
            }
            let view_b = ConvexView::ConvexHull {
                pos: cb.world_translation,
                rot: *cb.world_rotation.to_rotation_matrix().matrix(),
                points: &part_b.points,
            };
            let flipped = collide_convex_with_collider(view_b, &sub_aabb, ca, body_rot_a);
            for mut c in flipped {
                c.normal = -c.normal;
                out.push(c);
            }
        }
        return reduce_contact_manifold(out, 4);
    }

    // Handle TriMesh on either side
    if let ColliderShape::TriMesh { vertices, indices } = &ca.shape {
        return collide_trimesh_with_collider(
            vertices,
            indices,
            ca.tri_bvh.as_ref(),
            ca.world_translation,
            ca.world_rotation,
            cb,
            body_rot_b,
        );
    }
    if let ColliderShape::TriMesh { vertices, indices } = &cb.shape {
        let mut flipped = collide_trimesh_with_collider(
            vertices,
            indices,
            cb.tri_bvh.as_ref(),
            cb.world_translation,
            cb.world_rotation,
            ca,
            body_rot_a,
        );
        for c in &mut flipped {
            c.normal = -c.normal;
        }
        return flipped;
    }

    // Simple convex vs simple convex
    let (Some(va), Some(vb)) = (
        ConvexView::from_simple_collider(ca, body_rot_a),
        ConvexView::from_simple_collider(cb, body_rot_b),
    ) else {
        return Vec::new();
    };
    collide_convex_vs_convex(va, vb)
}

fn collide_convex_with_collider(
    va: ConvexView<'_>,
    aabb_a: &BoundingBox,
    cb: &Collider,
    body_rot_b: UnitQuaternion<f64>,
) -> Vec<RawContact> {
    match &cb.shape {
        ColliderShape::Compound { parts } => {
            let mut out = Vec::new();
            for part_b in parts {
                let sub_aabb =
                    transform_local_aabb(&part_b.local_aabb, cb.world_translation, cb.world_rotation);
                if !aabbs_overlap(aabb_a, &sub_aabb) {
                    continue;
                }
                let vb = ConvexView::ConvexHull {
                    pos: cb.world_translation,
                    rot: *cb.world_rotation.to_rotation_matrix().matrix(),
                    points: &part_b.points,
                };
                out.extend(collide_convex_vs_convex(va, vb));
            }
            out
        }
        ColliderShape::TriMesh { vertices, indices } => collide_trimesh_with_convex(
            vertices,
            indices,
            cb.tri_bvh.as_ref(),
            cb.world_translation,
            cb.world_rotation,
            va,
            aabb_a,
        )
        .into_iter()
        .map(|mut c| {
            c.normal = -c.normal;
            c
        })
        .collect(),
        _ => {
            if let Some(vb) = ConvexView::from_simple_collider(cb, body_rot_b) {
                collide_convex_vs_convex(va, vb)
            } else {
                Vec::new()
            }
        }
    }
}

fn collide_convex_vs_convex(va: ConvexView<'_>, vb: ConvexView<'_>) -> Vec<RawContact> {
    match (va, vb) {
        (
            ConvexView::Sphere {
                center: ca,
                radius: ra,
            },
            ConvexView::Sphere {
                center: cb,
                radius: rb,
            },
        ) => collide_sphere_sphere(ca, ra, cb, rb).into_iter().collect(),

        (
            ConvexView::Sphere {
                center: cs,
                radius: rs,
            },
            ConvexView::Cube {
                center: cb,
                rot: rb,
                half_extents: heb,
            },
        ) => collide_sphere_cube(cs, rs, cb, rb, heb)
            .into_iter()
            .collect(),

        (
            ConvexView::Cube {
                center: ca,
                rot: ra,
                half_extents: hea,
            },
            ConvexView::Sphere {
                center: cs,
                radius: rs,
            },
        ) => collide_sphere_cube(cs, rs, ca, ra, hea)
            .map(|mut c| {
                c.normal = -c.normal;
                c
            })
            .into_iter()
            .collect(),

        (
            ConvexView::Sphere {
                center: cs,
                radius: rs,
            },
            ConvexView::Cylinder {
                center: cc,
                axis,
                half_height,
                radius: rc,
            },
        ) => collide_sphere_cylinder(cs, rs, cc, axis, half_height, rc)
            .into_iter()
            .collect(),

        (
            ConvexView::Cylinder {
                center: cc,
                axis,
                half_height,
                radius: rc,
            },
            ConvexView::Sphere {
                center: cs,
                radius: rs,
            },
        ) => collide_sphere_cylinder(cs, rs, cc, axis, half_height, rc)
            .map(|mut c| {
                c.normal = -c.normal;
                c
            })
            .into_iter()
            .collect(),

        (
            ConvexView::Cube {
                center: ca,
                rot: ra,
                half_extents: hea,
            },
            ConvexView::Cube {
                center: cb,
                rot: rb,
                half_extents: heb,
            },
        ) => collide_cube_cube(ca, ra, hea, cb, rb, heb),

        _ => {
            let Some(epa) = gjk_epa_convex(va, vb) else {
                return Vec::new();
            };
            // Enhance planar polyhedral face-on-face contact with a multi-point clipped manifold
            if let (Some((_, poly_a)), Some((_, poly_b))) = (
                va.planar_face_polygon(epa.normal),
                vb.planar_face_polygon(-epa.normal),
            ) {
                let manifold = build_planar_manifold(&poly_a, &poly_b, epa.normal, epa.depth);
                if !manifold.is_empty() {
                    return manifold;
                }
            }
            vec![epa]
        }
    }
}

// ============================================================================
// Analytical Primitive-Primitive Tests
// ============================================================================

fn collide_sphere_sphere(
    ca: Vector3<f64>,
    ra: f64,
    cb: Vector3<f64>,
    rb: f64,
) -> Option<RawContact> {
    let d = cb - ca;
    let dist_sq = d.norm_squared();
    let r_sum = ra + rb;
    if dist_sq >= r_sum * r_sum {
        return None;
    }
    let dist = dist_sq.sqrt();
    let normal = if dist > 1e-12 { d / dist } else { Vector3::y() };
    let depth = r_sum - dist;
    let point = ca + normal * (ra - 0.5 * depth);
    Some(RawContact {
        point,
        normal,
        depth,
    })
}

fn collide_sphere_cube(
    c_sph: Vector3<f64>,
    r_sph: f64,
    c_box: Vector3<f64>,
    r_box: Matrix3<f64>,
    he_box: Vector3<f64>,
) -> Option<RawContact> {
    let local_c = r_box.transpose() * (c_sph - c_box);
    let closest_local = Vector3::new(
        local_c.x.clamp(-he_box.x, he_box.x),
        local_c.y.clamp(-he_box.y, he_box.y),
        local_c.z.clamp(-he_box.z, he_box.z),
    );
    let diff = local_c - closest_local;
    let dist_sq = diff.norm_squared();

    if dist_sq > 1e-24 {
        if dist_sq >= r_sph * r_sph {
            return None;
        }
        let dist = dist_sq.sqrt();
        let n_box_to_sph_local = diff / dist;
        let normal = -(r_box * n_box_to_sph_local);
        let depth = r_sph - dist;
        let closest_world = c_box + r_box * closest_local;
        let point = closest_world - normal * (0.5 * depth);
        Some(RawContact {
            point,
            normal,
            depth,
        })
    } else {
        // Sphere center inside OBB
        let mut best_ax = 0usize;
        let mut min_pen = f64::INFINITY;
        for k in 0..3 {
            let p = he_box[k] - local_c[k].abs();
            if p < min_pen {
                min_pen = p;
                best_ax = k;
            }
        }
        let mut n_box_to_sph_local = Vector3::zeros();
        n_box_to_sph_local[best_ax] = if local_c[best_ax] >= 0.0 { 1.0 } else { -1.0 };
        let normal = -(r_box * n_box_to_sph_local);
        let depth = r_sph + min_pen;
        let point = c_sph + normal * (0.5 * (r_sph - min_pen));
        Some(RawContact {
            point,
            normal,
            depth,
        })
    }
}

fn collide_sphere_cylinder(
    c_sph: Vector3<f64>,
    r_sph: f64,
    c_cyl: Vector3<f64>,
    cyl_axis: Vector3<f64>,
    hh_cyl: f64,
    r_cyl: f64,
) -> Option<RawContact> {
    let d = c_sph - c_cyl;
    let ax_s = d.dot(&cyl_axis);
    let rad_vec = d - cyl_axis * ax_s;
    let rad_len = rad_vec.norm();

    if rad_len > r_cyl || ax_s.abs() > hh_cyl {
        let ax_clamped = ax_s.clamp(-hh_cyl, hh_cyl);
        let rad_clamped = if rad_len > r_cyl {
            rad_vec * (r_cyl / rad_len)
        } else {
            rad_vec
        };
        let closest = c_cyl + cyl_axis * ax_clamped + rad_clamped;
        let out = c_sph - closest;
        let dist_sq = out.norm_squared();
        if dist_sq >= r_sph * r_sph {
            return None;
        }
        let dist = dist_sq.sqrt();
        let n_cyl_to_sph = if dist > 1e-12 {
            out / dist
        } else if ax_s.abs() >= hh_cyl - 1e-9 {
            cyl_axis * if ax_s >= 0.0 { 1.0 } else { -1.0 }
        } else if rad_len > 1e-12 {
            rad_vec / rad_len
        } else {
            cyl_axis
        };
        let normal = -n_cyl_to_sph;
        let depth = r_sph - dist;
        let point = closest - normal * (0.5 * depth);
        Some(RawContact {
            point,
            normal,
            depth,
        })
    } else {
        // Sphere center inside cylinder
        let d_cap = hh_cyl - ax_s.abs();
        let d_rad = r_cyl - rad_len;
        if d_cap <= d_rad {
            let s = if ax_s >= 0.0 { 1.0 } else { -1.0 };
            let normal = -(cyl_axis * s);
            let depth = r_sph + d_cap;
            let point = c_sph + normal * (0.5 * (r_sph - d_cap));
            Some(RawContact {
                point,
                normal,
                depth,
            })
        } else {
            let rad_dir = if rad_len > 1e-12 {
                rad_vec / rad_len
            } else {
                orthonormal_pair(&cyl_axis).0
            };
            let normal = -rad_dir;
            let depth = r_sph + d_rad;
            let point = c_sph + normal * (0.5 * (r_sph - d_rad));
            Some(RawContact {
                point,
                normal,
                depth,
            })
        }
    }
}

/// 15-axis SAT + Sutherland–Hodgman face clipping for OBB vs OBB (`Cube` vs `Cube`).
fn collide_cube_cube(
    ca: Vector3<f64>,
    ra: Matrix3<f64>,
    hea: Vector3<f64>,
    cb: Vector3<f64>,
    rb: Matrix3<f64>,
    heb: Vector3<f64>,
) -> Vec<RawContact> {
    let axes_a = [
        Vector3::new(ra[(0, 0)], ra[(1, 0)], ra[(2, 0)]),
        Vector3::new(ra[(0, 1)], ra[(1, 1)], ra[(2, 1)]),
        Vector3::new(ra[(0, 2)], ra[(1, 2)], ra[(2, 2)]),
    ];
    let axes_b = [
        Vector3::new(rb[(0, 0)], rb[(1, 0)], rb[(2, 0)]),
        Vector3::new(rb[(0, 1)], rb[(1, 1)], rb[(2, 1)]),
        Vector3::new(rb[(0, 2)], rb[(1, 2)], rb[(2, 2)]),
    ];
    let d_centers = cb - ca;

    let project_box = |axes: &[Vector3<f64>; 3], he: Vector3<f64>, axis: &Vector3<f64>| -> f64 {
        he.x * axes[0].dot(axis).abs()
            + he.y * axes[1].dot(axis).abs()
            + he.z * axes[2].dot(axis).abs()
    };

    let mut best_face_depth = f64::INFINITY;
    let mut best_face_axis = Vector3::y();
    let mut best_face_code = 0usize; // 0..3 => A's face, 3..6 => B's face

    for (i, ax) in axes_a.iter().enumerate() {
        let proj = project_box(&axes_b, heb, ax) + hea[i];
        let dist = d_centers.dot(ax).abs();
        let pen = proj - dist;
        if pen <= 0.0 {
            return Vec::new();
        }
        if pen < best_face_depth {
            best_face_depth = pen;
            best_face_axis = if d_centers.dot(ax) >= 0.0 { *ax } else { -*ax };
            best_face_code = i;
        }
    }

    for (j, ax) in axes_b.iter().enumerate() {
        let proj = project_box(&axes_a, hea, ax) + heb[j];
        let dist = d_centers.dot(ax).abs();
        let pen = proj - dist;
        if pen <= 0.0 {
            return Vec::new();
        }
        if pen < best_face_depth {
            best_face_depth = pen;
            best_face_axis = if d_centers.dot(ax) >= 0.0 { *ax } else { -*ax };
            best_face_code = 3 + j;
        }
    }

    let mut best_edge_depth = f64::INFINITY;
    let mut best_edge_axis = Vector3::y();
    let mut best_edge_pair = (0usize, 0usize);

    for (i, ax_a) in axes_a.iter().enumerate() {
        for (j, ax_b) in axes_b.iter().enumerate() {
            let cross = ax_a.cross(ax_b);
            let len_sq = cross.norm_squared();
            if len_sq < 1e-12 {
                continue;
            }
            let axis = cross / len_sq.sqrt();
            let proj = project_box(&axes_a, hea, &axis) + project_box(&axes_b, heb, &axis);
            let dist = d_centers.dot(&axis).abs();
            let pen = proj - dist;
            if pen <= 0.0 {
                return Vec::new();
            }
            if pen < best_edge_depth {
                best_edge_depth = pen;
                best_edge_axis = if d_centers.dot(&axis) >= 0.0 {
                    axis
                } else {
                    -axis
                };
                best_edge_pair = (i, j);
            }
        }
    }

    // Prefer face contact unless an edge-edge axis has strictly smaller penetration beyond tolerance
    if best_edge_depth * 1.0001 + 1e-7 < best_face_depth {
        let (ia, ib) = best_edge_pair;
        let p_a = obb_edge_midpoint(ca, &axes_a, hea, ia, best_edge_axis);
        let p_b = obb_edge_midpoint(cb, &axes_b, heb, ib, -best_edge_axis);
        let a_dir = axes_a[ia] * hea[ia];
        let b_dir = axes_b[ib] * heb[ib];
        let (qa, qb) = closest_points_segments(p_a - a_dir, p_a + a_dir, p_b - b_dir, p_b + b_dir);
        return vec![RawContact {
            point: 0.5 * (qa + qb),
            normal: best_edge_axis,
            depth: best_edge_depth,
        }];
    }

    // Face-on-face Sutherland–Hodgman clipping
    let (ref_is_a, ref_idx) = if best_face_code < 3 {
        (true, best_face_code)
    } else {
        (false, best_face_code - 3)
    };

    let (ref_c, ref_axes, ref_he, ref_out_n, inc_c, inc_axes, inc_he) = if ref_is_a {
        (ca, &axes_a, hea, best_face_axis, cb, &axes_b, heb)
    } else {
        (cb, &axes_b, heb, -best_face_axis, ca, &axes_a, hea)
    };

    let ref_face_center = ref_c + ref_out_n * ref_he[ref_idx];
    let ref_u_idx = (ref_idx + 1) % 3;
    let ref_v_idx = (ref_idx + 2) % 3;
    let u_axis = ref_axes[ref_u_idx];
    let v_axis = ref_axes[ref_v_idx];
    let u_ext = ref_he[ref_u_idx];
    let v_ext = ref_he[ref_v_idx];

    // Incident face: the one on `inc` whose outward normal is most anti-parallel to `ref_out_n`
    let mut inc_idx = 0usize;
    let mut min_dot = f64::INFINITY;
    let mut inc_sign = 1.0_f64;
    for (k, ax) in inc_axes.iter().enumerate() {
        let dot = ax.dot(&ref_out_n);
        if dot < min_dot {
            min_dot = dot;
            inc_idx = k;
            inc_sign = 1.0;
        }
        if -dot < min_dot {
            min_dot = -dot;
            inc_idx = k;
            inc_sign = -1.0;
        }
    }

    let iu = (inc_idx + 1) % 3;
    let iv = (inc_idx + 2) % 3;
    let inc_face_center = inc_c + inc_axes[inc_idx] * (inc_sign * inc_he[inc_idx]);
    let mut poly = vec![
        inc_face_center - inc_axes[iu] * inc_he[iu] - inc_axes[iv] * inc_he[iv],
        inc_face_center + inc_axes[iu] * inc_he[iu] - inc_axes[iv] * inc_he[iv],
        inc_face_center + inc_axes[iu] * inc_he[iu] + inc_axes[iv] * inc_he[iv],
        inc_face_center - inc_axes[iu] * inc_he[iu] + inc_axes[iv] * inc_he[iv],
    ];

    // Clip incident face against the 4 side planes of reference face
    let side_planes = [
        (u_axis, ref_face_center.dot(&u_axis) + u_ext),
        (-u_axis, (-ref_face_center).dot(&u_axis) + u_ext),
        (v_axis, ref_face_center.dot(&v_axis) + v_ext),
        (-v_axis, (-ref_face_center).dot(&v_axis) + v_ext),
    ];
    for (p_n, p_d) in side_planes {
        poly = clip_polygon_halfspace(&poly, p_n, p_d);
        if poly.is_empty() {
            break;
        }
    }

    let ref_plane_d = ref_face_center.dot(&ref_out_n);
    let mut contacts = Vec::new();
    for v in poly {
        let depth = ref_plane_d - v.dot(&ref_out_n);
        if depth > -1e-6 {
            let eff_depth = depth.max(1e-7);
            contacts.push(RawContact {
                point: v + ref_out_n * (0.5 * eff_depth),
                normal: best_face_axis,
                depth: eff_depth,
            });
        }
    }

    if contacts.is_empty() {
        vec![RawContact {
            point: 0.5 * (ca + cb),
            normal: best_face_axis,
            depth: best_face_depth,
        }]
    } else {
        reduce_contact_manifold(contacts, 4)
    }
}

fn obb_edge_midpoint(
    center: Vector3<f64>,
    axes: &[Vector3<f64>; 3],
    he: Vector3<f64>,
    edge_axis: usize,
    dir: Vector3<f64>,
) -> Vector3<f64> {
    let mut p = center;
    for k in 0..3 {
        if k != edge_axis {
            let s = if axes[k].dot(&dir) >= 0.0 { 1.0 } else { -1.0 };
            p += axes[k] * (s * he[k]);
        }
    }
    p
}

fn closest_points_segments(
    p1: Vector3<f64>,
    q1: Vector3<f64>,
    p2: Vector3<f64>,
    q2: Vector3<f64>,
) -> (Vector3<f64>, Vector3<f64>) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(&d1);
    let e = d2.dot(&d2);
    let f = d2.dot(&r);

    let (s, t) = if a <= 1e-18 && e <= 1e-18 {
        (0.0, 0.0)
    } else if a <= 1e-18 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(&r);
        if e <= 1e-18 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(&d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-18 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p1 + d1 * s, p2 + d2 * t)
}

fn clip_polygon_halfspace(poly: &[Vector3<f64>], plane_n: Vector3<f64>, plane_d: f64) -> Vec<Vector3<f64>> {
    if poly.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(poly.len() + 1);
    let mut prev = *poly.last().unwrap();
    let mut prev_dist = prev.dot(&plane_n) - plane_d;

    for &curr in poly {
        let curr_dist = curr.dot(&plane_n) - plane_d;
        let prev_in = prev_dist <= 1e-9;
        let curr_in = curr_dist <= 1e-9;

        if curr_in != prev_in {
            let denom = prev_dist - curr_dist;
            let t = if denom.abs() > 1e-18 {
                (prev_dist / denom).clamp(0.0, 1.0)
            } else {
                0.5
            };
            out.push(prev + (curr - prev) * t);
        }
        if curr_in {
            out.push(curr);
        }
        prev = curr;
        prev_dist = curr_dist;
    }
    out
}

// ============================================================================
// Universal f64 GJK + EPA for Convex Shapes
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct SupportPt {
    p: Vector3<f64>,
    a: Vector3<f64>,
    b: Vector3<f64>,
}

#[inline]
fn minkowski_support(va: ConvexView<'_>, vb: ConvexView<'_>, dir: Vector3<f64>) -> SupportPt {
    let a = va.support(dir);
    let b = vb.support(-dir);
    SupportPt { p: a - b, a, b }
}

fn gjk_intersects(va: ConvexView<'_>, vb: ConvexView<'_>) -> Option<Vec<SupportPt>> {
    let mut dir = va.center() - vb.center();
    if dir.norm_squared() < 1e-24 {
        dir = Vector3::x();
    }

    let first = minkowski_support(va, vb, dir);
    let mut simplex = vec![first];
    if first.p.norm_squared() < 1e-24 {
        return Some(simplex);
    }
    dir = -first.p;

    for _ in 0..64 {
        let dir_norm = dir.norm();
        if !dir_norm.is_finite() || dir_norm < 1e-14 {
            return None;
        }
        let dir_unit = dir / dir_norm;
        let next = minkowski_support(va, vb, dir_unit);
        if next.p.dot(&dir_unit) < -1e-12 {
            return None;
        }
        // Check duplicate support point (stagnation on boundary)
        if simplex.iter().any(|s| (s.p - next.p).norm_squared() < 1e-24) {
            return None;
        }
        simplex.push(next);
        if update_simplex(&mut simplex, &mut dir) {
            return Some(simplex);
        }
    }
    None
}

fn update_simplex(simplex: &mut Vec<SupportPt>, dir: &mut Vector3<f64>) -> bool {
    match simplex.len() {
        2 => {
            let b = simplex[0];
            let a = simplex[1];
            let ab = b.p - a.p;
            let ao = -a.p;
            let ab_len2 = ab.norm_squared();
            if ab_len2 <= 1e-24 {
                *simplex = vec![a];
                *dir = ao;
                return false;
            }
            if ab.dot(&ao) > 0.0 {
                let d = ab.cross(&ao).cross(&ab);
                let tol2 = 1e-24 * ab_len2 * ao.norm_squared().max(1e-24);
                if d.norm_squared() <= tol2 {
                    // Collinear with segment [a, b]: origin is contained only if it does not lie past b
                    let ab_len = ab_len2.sqrt();
                    if b.p.dot(&ab) >= -1e-12 * ab_len {
                        return true;
                    }
                    *simplex = vec![b];
                    *dir = -b.p;
                    return false;
                }
                *dir = d;
            } else {
                *simplex = vec![a];
                *dir = ao;
            }
            false
        }
        3 => {
            let c = simplex[0];
            let b = simplex[1];
            let a = simplex[2];
            let ab = b.p - a.p;
            let ac = c.p - a.p;
            let ao = -a.p;
            let abc = ab.cross(&ac);
            let abc_len2 = abc.norm_squared();
            let area_scale2 = ab.norm_squared() * ac.norm_squared();

            // Collinear triangle simplex: reduce to the longer edge and run 2-simplex logic
            if area_scale2 <= 1e-28 || abc_len2 <= 1e-24 * area_scale2 {
                if ac.norm_squared() >= ab.norm_squared() {
                    *simplex = vec![c, a];
                } else {
                    *simplex = vec![b, a];
                }
                return update_simplex(simplex, dir);
            }

            if abc.cross(&ac).dot(&ao) > 0.0 {
                if ac.dot(&ao) > 0.0 {
                    *simplex = vec![c, a];
                    return update_simplex(simplex, dir);
                } else {
                    *simplex = vec![b, a];
                    return update_simplex(simplex, dir);
                }
            } else if ab.cross(&abc).dot(&ao) > 0.0 {
                *simplex = vec![b, a];
                return update_simplex(simplex, dir);
            } else {
                // Verify edge bc as well (can be violated after a 4->3 reduction)
                let bc = c.p - b.p;
                if bc.cross(&abc).dot(&(-b.p)) > 0.0 {
                    *simplex = vec![c, b];
                    return update_simplex(simplex, dir);
                }
                let plane_dot = abc.dot(&ao);
                let plane_tol = 1e-14 * abc_len2.sqrt() * ao.norm().max(1e-14);
                if plane_dot > plane_tol {
                    *dir = abc;
                } else if plane_dot < -plane_tol {
                    *simplex = vec![b, c, a];
                    *dir = -abc;
                } else {
                    return true;
                }
            }
            false
        }
        4 => {
            let d_pt = simplex[0];
            let c = simplex[1];
            let b = simplex[2];
            let a = simplex[3];

            let ab = b.p - a.p;
            let ac = c.p - a.p;
            let ad = d_pt.p - a.p;
            let ao = -a.p;

            let abc = ab.cross(&ac);
            let acd = ac.cross(&ad);
            let adb = ad.cross(&ab);

            let abc_n = abc.norm();
            let acd_n = acd.norm();
            let adb_n = adb.norm();
            let vol6 = abc.dot(&ad).abs();
            let vol_scale = abc_n * ad.norm().max(1e-14);

            // Coplanar / degenerate 4-simplex: cannot enclose 3D origin; reduce to best face
            if vol_scale <= 1e-28 || vol6 <= 1e-13 * vol_scale {
                if acd_n >= abc_n && acd_n >= adb_n {
                    *simplex = vec![d_pt, c, a];
                } else if adb_n >= abc_n {
                    *simplex = vec![b, d_pt, a];
                } else {
                    *simplex = vec![c, b, a];
                }
                return update_simplex(simplex, dir);
            }

            // Ensure normals point outward relative to the 4th vertex
            let abc_out = if abc.dot(&ad) > 0.0 { -abc } else { abc };
            let acd_out = if acd.dot(&ab) > 0.0 { -acd } else { acd };
            let adb_out = if adb.dot(&ac) > 0.0 { -adb } else { adb };

            if abc_out.dot(&ao) > 0.0 {
                *simplex = vec![c, b, a];
                return update_simplex(simplex, dir);
            }
            if acd_out.dot(&ao) > 0.0 {
                *simplex = vec![d_pt, c, a];
                return update_simplex(simplex, dir);
            }
            if adb_out.dot(&ao) > 0.0 {
                *simplex = vec![b, d_pt, a];
                return update_simplex(simplex, dir);
            }
            true
        }
        _ => false,
    }
}

#[derive(Clone, Copy)]
struct EpaFace {
    idx: [usize; 3],
    normal: Vector3<f64>,
    dist: f64,
}

fn make_epa_face(verts: &[SupportPt], i0: usize, i1: usize, i2: usize, interior: Vector3<f64>) -> Option<EpaFace> {
    let a = verts[i0].p;
    let b = verts[i1].p;
    let c = verts[i2].p;
    let raw_n = (b - a).cross(&(c - a));
    let n_len = raw_n.norm();
    if n_len <= 1e-16 {
        return None;
    }
    let mut n = raw_n / n_len;
    let mut idx = [i0, i1, i2];
    if n.dot(&(a - interior)) < 0.0 {
        n = -n;
        idx = [i0, i2, i1];
    }
    let dist = a.dot(&n);
    Some(EpaFace { idx, normal: n, dist })
}

fn gjk_epa_convex(va: ConvexView<'_>, vb: ConvexView<'_>) -> Option<RawContact> {
    let mut verts = gjk_intersects(va, vb)?;

    // Expand degenerate 1/2/3-point simplex into a valid 4-vertex tetrahedron
    let basis_dirs = [
        Vector3::x(),
        -Vector3::x(),
        Vector3::y(),
        -Vector3::y(),
        Vector3::z(),
        -Vector3::z(),
    ];

    if verts.len() == 1 {
        for &d in &basis_dirs {
            let s = minkowski_support(va, vb, d);
            if (s.p - verts[0].p).norm_squared() > 1e-16 {
                verts.push(s);
                break;
            }
        }
    }
    if verts.len() == 2 {
        let edge = verts[1].p - verts[0].p;
        let (u, v) = orthonormal_pair(&edge);
        for d in [u, -u, v, -v] {
            let s = minkowski_support(va, vb, d);
            if (s.p - verts[0].p).cross(&edge).norm_squared() > 1e-16 {
                verts.push(s);
                break;
            }
        }
    }
    if verts.len() == 3 {
        let n = (verts[1].p - verts[0].p).cross(&(verts[2].p - verts[0].p));
        let n_unit = if n.norm_squared() > 1e-24 {
            n.normalize()
        } else {
            Vector3::z()
        };
        for d in [n_unit, -n_unit, Vector3::x(), Vector3::y(), Vector3::z()] {
            let s = minkowski_support(va, vb, d);
            if (s.p - verts[0].p).dot(&n_unit).abs() > 1e-9 {
                verts.push(s);
                break;
            }
        }
    }

    if verts.len() < 4 {
        return None;
    }

    let interior = (verts[0].p + verts[1].p + verts[2].p + verts[3].p) * 0.25;
    let mut faces = Vec::with_capacity(32);
    for [i0, i1, i2] in [[0, 1, 2], [0, 2, 3], [0, 3, 1], [1, 3, 2]] {
        if let Some(f) = make_epa_face(&verts, i0, i1, i2, interior) {
            faces.push(f);
        }
    }
    if faces.len() < 4 {
        return None;
    }

    let mut best_face = faces[0];
    for _ in 0..64 {
        let (b_idx, &bf) = faces
            .iter()
            .enumerate()
            .min_by(|(_, f1), (_, f2)| {
                f1.dist
                    .partial_cmp(&f2.dist)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })?;
        best_face = bf;

        let s = minkowski_support(va, vb, best_face.normal);
        let s_dist = s.p.dot(&best_face.normal);
        if s_dist - best_face.dist <= 1e-7 {
            break;
        }
        if verts.iter().any(|v| (v.p - s.p).norm_squared() < 1e-20) {
            break;
        }

        let mut visible = vec![false; faces.len()];
        let mut any_vis = false;
        for (fi, f) in faces.iter().enumerate() {
            if (s.p - verts[f.idx[0]].p).dot(&f.normal) > 1e-10 {
                visible[fi] = true;
                any_vis = true;
            }
        }
        if !any_vis {
            visible[b_idx] = true;
        }

        let mut vis_edges = HashSet::new();
        for (fi, f) in faces.iter().enumerate() {
            if visible[fi] {
                vis_edges.insert((f.idx[0], f.idx[1]));
                vis_edges.insert((f.idx[1], f.idx[2]));
                vis_edges.insert((f.idx[2], f.idx[0]));
            }
        }

        let mut horizon = Vec::new();
        for &(u, v) in &vis_edges {
            if !vis_edges.contains(&(v, u)) {
                horizon.push((u, v));
            }
        }
        if horizon.len() < 3 {
            break;
        }

        let new_idx = verts.len();
        verts.push(s);

        let mut next_faces: Vec<EpaFace> = faces
            .into_iter()
            .enumerate()
            .filter_map(|(fi, f)| if visible[fi] { None } else { Some(f) })
            .collect();

        for (u, v) in horizon {
            if let Some(nf) = make_epa_face(&verts, u, v, new_idx, interior) {
                next_faces.push(nf);
            }
        }
        if next_faces.is_empty() {
            break;
        }
        faces = next_faces;
    }

    let proj = best_face.normal * best_face.dist;
    let va_pt = verts[best_face.idx[0]];
    let vb_pt = verts[best_face.idx[1]];
    let vc_pt = verts[best_face.idx[2]];
    let (u, v, w) = barycentric_3d(proj, va_pt.p, vb_pt.p, vc_pt.p);

    let pa = va_pt.a * u + vb_pt.a * v + vc_pt.a * w;
    let pb = va_pt.b * u + vb_pt.b * v + vc_pt.b * w;
    let depth = best_face.dist.max(0.0);

    Some(RawContact {
        point: 0.5 * (pa + pb),
        normal: best_face.normal,
        depth,
    })
}

fn barycentric_3d(
    p: Vector3<f64>,
    a: Vector3<f64>,
    b: Vector3<f64>,
    c: Vector3<f64>,
) -> (f64, f64, f64) {
    let v0 = b - a;
    let v1 = c - a;
    let v2 = p - a;
    let d00 = v0.dot(&v0);
    let d01 = v0.dot(&v1);
    let d11 = v1.dot(&v1);
    let d20 = v2.dot(&v0);
    let d21 = v2.dot(&v1);
    let denom = d00 * d11 - d01 * d01;
    if denom.abs() <= 1e-24 {
        return (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0);
    }
    let v = (d11 * d20 - d01 * d21) / denom;
    let w = (d00 * d21 - d01 * d20) / denom;
    let u = 1.0 - v - w;
    let uc = u.clamp(0.0, 1.0);
    let vc = v.clamp(0.0, 1.0);
    let wc = w.clamp(0.0, 1.0);
    let sum = uc + vc + wc;
    if sum > 1e-12 {
        (uc / sum, vc / sum, wc / sum)
    } else {
        (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0)
    }
}

// ============================================================================
// Planar Face Clipping Manifold & TriMesh Narrow-Phase
// ============================================================================

fn build_planar_manifold(
    poly_a_3d: &[Vector3<f64>],
    poly_b_3d: &[Vector3<f64>],
    normal: Vector3<f64>,
    fallback_depth: f64,
) -> Vec<RawContact> {
    if poly_a_3d.is_empty() || poly_b_3d.is_empty() {
        return Vec::new();
    }
    let h_a = poly_a_3d
        .iter()
        .map(|p| p.dot(&normal))
        .fold(f64::NEG_INFINITY, f64::max);
    let h_b = poly_b_3d
        .iter()
        .map(|p| p.dot(&normal))
        .fold(f64::INFINITY, f64::min);
    let depth = (h_a - h_b).max(fallback_depth);
    if depth <= 0.0 {
        return Vec::new();
    }
    let (t1, t2) = orthonormal_pair(&normal);
    let hull_a = convex_hull_2d(poly_a_3d, t1, t2);
    let hull_b = convex_hull_2d(poly_b_3d, t1, t2);
    if hull_a.len() < 3 || hull_b.len() < 3 {
        return Vec::new();
    }

    let clipped = clip_convex_2d(&hull_b, &hull_a);
    if clipped.is_empty() {
        return Vec::new();
    }

    let mid_h = 0.5 * (h_a + h_b);
    let contacts: Vec<RawContact> = clipped
        .into_iter()
        .map(|[x, y]| RawContact {
            point: normal * mid_h + t1 * x + t2 * y,
            normal,
            depth,
        })
        .collect();
    reduce_contact_manifold(contacts, 4)
}

fn convex_hull_2d(pts_3d: &[Vector3<f64>], t1: Vector3<f64>, t2: Vector3<f64>) -> Vec<[f64; 2]> {
    let mut pts: Vec<[f64; 2]> = pts_3d.iter().map(|p| [p.dot(&t1), p.dot(&t2)]).collect();
    pts.sort_by(|a, b| {
        a[0].partial_cmp(&b[0])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a[1].partial_cmp(&b[1]).unwrap_or(std::cmp::Ordering::Equal))
    });
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-8 && (a[1] - b[1]).abs() < 1e-8);
    if pts.len() <= 2 {
        return pts;
    }

    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| -> f64 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };

    let mut lower = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-12 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-12 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Clips subject CCW 2D polygon against clip CCW 2D polygon.
fn clip_convex_2d(subject: &[[f64; 2]], clip: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut output = subject.to_vec();
    for i in 0..clip.len() {
        if output.is_empty() {
            break;
        }
        let a = clip[i];
        let b = clip[(i + 1) % clip.len()];
        let edge = [b[0] - a[0], b[1] - a[1]];
        let inside = |p: [f64; 2]| -> f64 { edge[0] * (p[1] - a[1]) - edge[1] * (p[0] - a[0]) };

        let input = output;
        output = Vec::with_capacity(input.len() + 1);
        let mut prev = *input.last().unwrap();
        let mut prev_d = inside(prev);

        for &curr in &input {
            let curr_d = inside(curr);
            if curr_d >= -1e-9 {
                if prev_d < -1e-9 {
                    let denom = prev_d - curr_d;
                    let t = if denom.abs() > 1e-18 {
                        (prev_d / denom).clamp(0.0, 1.0)
                    } else {
                        0.5
                    };
                    output.push([
                        prev[0] + (curr[0] - prev[0]) * t,
                        prev[1] + (curr[1] - prev[1]) * t,
                    ]);
                }
                output.push(curr);
            } else if prev_d >= -1e-9 {
                let denom = prev_d - curr_d;
                let t = if denom.abs() > 1e-18 {
                    (prev_d / denom).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                output.push([
                    prev[0] + (curr[0] - prev[0]) * t,
                    prev[1] + (curr[1] - prev[1]) * t,
                ]);
            }
            prev = curr;
            prev_d = curr_d;
        }
    }
    output
}

fn reduce_contact_manifold(mut contacts: Vec<RawContact>, max_points: usize) -> Vec<RawContact> {
    if contacts.len() <= 1 {
        return contacts;
    }

    // Deduplicate nearly identical points
    let mut deduped: Vec<RawContact> = Vec::with_capacity(contacts.len());
    for c in contacts.drain(..) {
        if let Some(existing) = deduped
            .iter_mut()
            .find(|e| (e.point - c.point).norm_squared() < 1e-10 && e.normal.dot(&c.normal) > 0.99)
        {
            if c.depth > existing.depth {
                *existing = c;
            }
        } else {
            deduped.push(c);
        }
    }

    if deduped.len() <= max_points {
        return deduped;
    }

    // Furthest-point selection starting from deepest contact
    let mut selected = Vec::with_capacity(max_points);
    let first_idx = deduped
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| {
            a.depth
                .partial_cmp(&b.depth)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0);
    selected.push(deduped.swap_remove(first_idx));

    while selected.len() < max_points && !deduped.is_empty() {
        let mut best_i = 0usize;
        let mut best_min_d2 = -1.0_f64;
        for (i, c) in deduped.iter().enumerate() {
            let min_d2 = selected
                .iter()
                .map(|s| (s.point - c.point).norm_squared())
                .fold(f64::INFINITY, f64::min);
            if min_d2 > best_min_d2 {
                best_min_d2 = min_d2;
                best_i = i;
            }
        }
        selected.push(deduped.swap_remove(best_i));
    }

    selected
}

fn collide_trimesh_with_collider(
    vertices: &[[f64; 3]],
    indices: &[[u32; 3]],
    bvh: Option<&TriMeshBvh>,
    mesh_pos: Vector3<f64>,
    mesh_rot: UnitQuaternion<f64>,
    other: &Collider,
    other_body_rot: UnitQuaternion<f64>,
) -> Vec<RawContact> {
    match &other.shape {
        ColliderShape::Compound { parts } => {
            let mut all = Vec::new();
            for p in parts {
                let sub_aabb = transform_local_aabb(&p.local_aabb, other.world_translation, other.world_rotation);
                let view = ConvexView::ConvexHull {
                    pos: other.world_translation,
                    rot: *other.world_rotation.to_rotation_matrix().matrix(),
                    points: &p.points,
                };
                all.extend(collide_trimesh_with_convex(
                    vertices,
                    indices,
                    bvh,
                    mesh_pos,
                    mesh_rot,
                    view,
                    &sub_aabb,
                ));
            }
            reduce_contact_manifold(all, 4)
        }
        ColliderShape::TriMesh {
            vertices: verts_b,
            indices: inds_b,
        } => {
            // Dual-BVH broad-phase between the two TriMeshes: O(log N) for non-touching hollow/stepped parts!
            let mut candidate_pairs: Vec<(usize, usize)> = Vec::new();
            match (bvh, other.tri_bvh.as_ref()) {
                (Some(tree_a), Some(tree_b)) => {
                    tree_a.query_bvh_pair_overlaps(
                        mesh_pos,
                        mesh_rot,
                        tree_b,
                        other.world_translation,
                        other.world_rotation,
                        &mut candidate_pairs,
                    );
                }
                _ => {
                    let local_query =
                        world_aabb_to_local(&other.world_aabb, mesh_pos, mesh_rot, 1e-6);
                    let mut cand_a = Vec::new();
                    if let Some(tree) = bvh {
                        tree.query_local_aabb(&local_query, &mut cand_a);
                    } else {
                        cand_a.extend(0..indices.len());
                    }
                    let mesh_world_aabb =
                        transform_local_aabb(&aabb_from_slice(vertices), mesh_pos, mesh_rot);
                    let local_query_b = world_aabb_to_local(
                        &mesh_world_aabb,
                        other.world_translation,
                        other.world_rotation,
                        1e-6,
                    );
                    let mut cand_b = Vec::new();
                    if let Some(tree_b) = &other.tri_bvh {
                        tree_b.query_local_aabb(&local_query_b, &mut cand_b);
                    } else {
                        cand_b.extend(0..inds_b.len());
                    }
                    for &ta in &cand_a {
                        for &tb in &cand_b {
                            candidate_pairs.push((ta, tb));
                        }
                    }
                }
            }

            if candidate_pairs.is_empty() {
                return Vec::new();
            }

            // Narrow-phase: exact zero-thickness triangle–triangle intersection test eliminates
            // false contacts across clearance gaps (e.g. hollow rings & stepped carriers).
            let mut raw_hits: Vec<RawContact> = Vec::new();
            for (ta, tb) in candidate_pairs {
                let Some((av0, av1, av2, an)) =
                    triangle_world(vertices, indices[ta], mesh_pos, mesh_rot)
                else {
                    continue;
                };
                let Some((bv0, bv1, bv2, bn)) = triangle_world(
                    verts_b,
                    inds_b[tb],
                    other.world_translation,
                    other.world_rotation,
                ) else {
                    continue;
                };
                if !aabbs_overlap(&triangle_aabb(av0, av1, av2), &triangle_aabb(bv0, bv1, bv2)) {
                    continue;
                }
                let Some((p0, p1)) =
                    triangles_intersect_segment_f64(av0, av1, av2, an, bv0, bv1, bv2, bn)
                else {
                    continue;
                };

                // Compute penetration of B's vertices behind plane A (normal A->B = +an)
                // and A's vertices behind plane B (normal A->B = -bn).
                let pen_b_into_a = [
                    -(bv0 - av0).dot(&an),
                    -(bv1 - av0).dot(&an),
                    -(bv2 - av0).dot(&an),
                ]
                .into_iter()
                .fold(0.0_f64, f64::max);

                let pen_a_into_b = [
                    -(av0 - bv0).dot(&bn),
                    -(av1 - bv0).dot(&bn),
                    -(av2 - bv0).dot(&bn),
                ]
                .into_iter()
                .fold(0.0_f64, f64::max);

                let (normal, depth) = match (pen_b_into_a > 1e-9, pen_a_into_b > 1e-9) {
                    (true, true) => {
                        if pen_a_into_b <= pen_b_into_a {
                            (-bn, pen_a_into_b)
                        } else {
                            (an, pen_b_into_a)
                        }
                    }
                    (true, false) => (an, pen_b_into_a),
                    (false, true) => (-bn, pen_a_into_b),
                    (false, false) => continue,
                };

                if depth.is_finite() && depth > 1e-9 {
                    raw_hits.push(RawContact {
                        point: 0.5 * (p0 + p1),
                        normal,
                        depth,
                    });
                }
            }

            if raw_hits.is_empty() {
                return Vec::new();
            }

            // Filter outliers against the minimum-penetration dominant normal (consistent with
            // `collide_trimesh_with_convex`) and reduce to a stable 4-point manifold.
            let min_depth = raw_hits
                .iter()
                .map(|c| c.depth)
                .fold(f64::INFINITY, f64::min);
            let dominant_n = raw_hits
                .iter()
                .min_by(|a, b| {
                    a.depth
                        .partial_cmp(&b.depth)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .map(|c| c.normal)
                .unwrap_or_else(Vector3::z);

            let filtered: Vec<RawContact> = raw_hits
                .into_iter()
                .filter(|c| c.normal.dot(&dominant_n) > 0.5 || c.depth <= min_depth * 2.0 + 1e-6)
                .collect();

            reduce_contact_manifold(filtered, 4)
        }
        _ => {
            if let Some(view) = ConvexView::from_simple_collider(other, other_body_rot) {
                collide_trimesh_with_convex(
                    vertices,
                    indices,
                    bvh,
                    mesh_pos,
                    mesh_rot,
                    view,
                    &other.world_aabb,
                )
            } else {
                Vec::new()
            }
        }
    }
}

fn collide_trimesh_with_convex(
    vertices: &[[f64; 3]],
    indices: &[[u32; 3]],
    bvh: Option<&TriMeshBvh>,
    mesh_pos: Vector3<f64>,
    mesh_rot: UnitQuaternion<f64>,
    other: ConvexView<'_>,
    other_world_aabb: &BoundingBox,
) -> Vec<RawContact> {
    let local_query = world_aabb_to_local(other_world_aabb, mesh_pos, mesh_rot, 1e-6);
    let mut candidates = Vec::new();
    if let Some(tree) = bvh {
        tree.query_local_aabb(&local_query, &mut candidates);
    } else {
        candidates.extend(0..indices.len());
    }
    if candidates.is_empty() {
        return Vec::new();
    }

    let mut contacts: Vec<(RawContact, f64)> = Vec::new();
    for &t_idx in &candidates {
        let Some((tv0, tv1, tv2, n_tri)) = triangle_world(vertices, indices[t_idx], mesh_pos, mesh_rot)
        else {
            continue;
        };
        let tri_box = triangle_aabb(tv0, tv1, tv2);
        if !aabbs_overlap(&tri_box, other_world_aabb) {
            continue;
        }

        match other {
            ConvexView::Sphere { center, radius } => {
                if let Some(c) = collide_sphere_triangle(center, radius, tv0, tv1, tv2, n_tri) {
                    let plane_h = tv0.dot(&c.normal);
                    contacts.push((c, plane_h));
                }
            }
            _ => {
                // First, test exact zero-thickness triangle against `other` with GJK to prevent backface hits
                let flat_tri = ConvexView::TriPrism {
                    verts: [tv0, tv1, tv2, tv0, tv1, tv2],
                };
                if gjk_intersects(flat_tri, other).is_none() {
                    continue;
                }

                // Compute outward face penetration along `n_tri`
                let p_min_b = other.support(-n_tri);
                let p_max_b = other.support(n_tri);
                let pen_face = (tv0 - p_min_b).dot(&n_tri);
                let front_ext = (p_max_b - tv0).dot(&n_tri);
                if front_ext < -1e-7 {
                    continue;
                }
                let b_thickness = (p_max_b - p_min_b).dot(&n_tri).max(1e-6);

                let tri_perim = (tv1 - tv0).norm() + (tv2 - tv1).norm() + (tv0 - tv2).norm();
                let h = (tri_perim * 0.05).clamp(1e-3, 0.05);
                let prism = ConvexView::TriPrism {
                    verts: [
                        tv0,
                        tv1,
                        tv2,
                        tv0 - n_tri * h,
                        tv1 - n_tri * h,
                        tv2 - n_tri * h,
                    ],
                };

                if let Some(mut epa) = gjk_epa_convex(prism, other) {
                    if !epa.depth.is_finite() || !epa.normal.iter().all(|v| v.is_finite()) {
                        continue;
                    }
                    if front_ext >= -1e-6
                        && pen_face > 0.0
                        && pen_face <= b_thickness * 0.65
                        && (epa.normal.dot(&n_tri) > 0.85 || pen_face <= epa.depth * 1.05)
                    {
                        epa.normal = n_tri;
                        epa.depth = pen_face;
                        epa.point = p_min_b + n_tri * (0.5 * pen_face);
                    }
                    if epa.normal.dot(&n_tri) >= -1e-4 {
                        let plane_h = tv0.dot(&epa.normal);
                        contacts.push((epa, plane_h));
                    }
                }
            }
        }
    }

    if contacts.is_empty() {
        return Vec::new();
    }

    // Group by dominant normal to filter out opposite-side thin-wall hits, then check planar manifold
    let best_idx = contacts
        .iter()
        .enumerate()
        .min_by(|(_, (a, _)), (_, (b, _))| {
            a.depth
                .partial_cmp(&b.depth)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0);
    let dominant_n = contacts[best_idx].0.normal;
    let dominant_depth = contacts[best_idx].0.depth;
    let dominant_plane_h = contacts[best_idx].1;

    // For planar contacts on a tessellated TriMesh floor, enhance with coplanar face-polygon clipping
    let mut mesh_face_pts = Vec::new();
    for &t_idx in &candidates {
        if let Some((tv0, tv1, tv2, n_tri)) = triangle_world(vertices, indices[t_idx], mesh_pos, mesh_rot) {
            if n_tri.dot(&dominant_n) > 0.995
                && (tv0.dot(&dominant_n) - dominant_plane_h).abs() <= 1e-4
            {
                mesh_face_pts.push(tv0);
                mesh_face_pts.push(tv1);
                mesh_face_pts.push(tv2);
            }
        }
    }
    if mesh_face_pts.len() >= 3 {
        if let Some((_, poly_b)) = other.planar_face_polygon(-dominant_n) {
            let manifold = build_planar_manifold(&mesh_face_pts, &poly_b, dominant_n, dominant_depth);
            if !manifold.is_empty()
                && manifold.iter().all(|c| c.depth <= dominant_depth * 2.0 + 1e-4)
            {
                return manifold;
            }
        }
    }

    let mut raw_contacts: Vec<RawContact> = contacts
        .into_iter()
        .map(|(c, _)| c)
        .filter(|c| c.normal.dot(&dominant_n) > 0.5 || c.depth <= dominant_depth * 2.0)
        .collect();
    reduce_contact_manifold(std::mem::take(&mut raw_contacts), 4)
}

fn collide_sphere_triangle(
    c_sph: Vector3<f64>,
    r_sph: f64,
    a: Vector3<f64>,
    b: Vector3<f64>,
    c: Vector3<f64>,
    n_tri: Vector3<f64>,
) -> Option<RawContact> {
    let signed_plane = (c_sph - a).dot(&n_tri);
    if signed_plane < -r_sph * 0.5 {
        return None;
    }

    let closest = closest_point_on_triangle(c_sph, a, b, c);
    let diff = c_sph - closest;
    let dist_sq = diff.norm_squared();
    if dist_sq >= r_sph * r_sph {
        return None;
    }

    if signed_plane < 0.0 {
        let depth = r_sph - signed_plane;
        return Some(RawContact {
            point: closest,
            normal: n_tri,
            depth,
        });
    }

    let dist = dist_sq.sqrt();
    let normal = if dist > 1e-12 { diff / dist } else { n_tri };
    let depth = r_sph - dist;
    Some(RawContact {
        point: closest + normal * (0.5 * depth),
        normal,
        depth,
    })
}

fn closest_point_on_triangle(
    p: Vector3<f64>,
    a: Vector3<f64>,
    b: Vector3<f64>,
    c: Vector3<f64>,
) -> Vector3<f64> {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(&ap);
    let d2 = ac.dot(&ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = p - b;
    let d3 = ab.dot(&bp);
    let d4 = ac.dot(&bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }

    let cp = p - c;
    let d5 = ab.dot(&cp);
    let d6 = ac.dot(&cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

type WorldTriangle = (Vector3<f64>, Vector3<f64>, Vector3<f64>, Vector3<f64>);

#[inline]
fn triangle_world(
    vertices: &[[f64; 3]],
    tri: [u32; 3],
    pos: Vector3<f64>,
    rot: UnitQuaternion<f64>,
) -> Option<WorldTriangle> {
    let v0 = pos + rot * Vector3::from(*vertices.get(tri[0] as usize)?);
    let v1 = pos + rot * Vector3::from(*vertices.get(tri[1] as usize)?);
    let v2 = pos + rot * Vector3::from(*vertices.get(tri[2] as usize)?);
    let cross = (v1 - v0).cross(&(v2 - v0));
    let len = cross.norm();
    if len <= 1e-14 {
        return None;
    }
    Some((v0, v1, v2, cross / len))
}

#[inline]
fn triangle_aabb(v0: Vector3<f64>, v1: Vector3<f64>, v2: Vector3<f64>) -> BoundingBox {
    BoundingBox::new(
        [
            v0.x.min(v1.x).min(v2.x),
            v0.y.min(v1.y).min(v2.y),
            v0.z.min(v1.z).min(v2.z),
        ],
        [
            v0.x.max(v1.x).max(v2.x),
            v0.y.max(v1.y).max(v2.y),
            v0.z.max(v1.z).max(v2.z),
        ],
    )
}

fn aabb_from_slice(vertices: &[[f64; 3]]) -> BoundingBox {
    if vertices.is_empty() {
        return BoundingBox::new([0.0; 3], [0.0; 3]);
    }
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for v in vertices {
        for k in 0..3 {
            min[k] = min[k].min(v[k]);
            max[k] = max[k].max(v[k]);
        }
    }
    BoundingBox::new(min, max)
}

fn transform_local_aabb(
    local: &BoundingBox,
    pos: Vector3<f64>,
    rot: UnitQuaternion<f64>,
) -> BoundingBox {
    let r = *rot.to_rotation_matrix().matrix();
    let abs_r = r.map(f64::abs);
    let c = Vector3::new(
        0.5 * (local.min[0] + local.max[0]),
        0.5 * (local.min[1] + local.max[1]),
        0.5 * (local.min[2] + local.max[2]),
    );
    let he = Vector3::new(
        0.5 * (local.max[0] - local.min[0]),
        0.5 * (local.max[1] - local.min[1]),
        0.5 * (local.max[2] - local.min[2]),
    );
    let wc = pos + r * c;
    let we = abs_r * he;
    BoundingBox::new(
        [wc.x - we.x, wc.y - we.y, wc.z - we.z],
        [wc.x + we.x, wc.y + we.y, wc.z + we.z],
    )
}

/// Computes an orthonormal tangent pair `(t1, t2)` perpendicular to unit vector `n`.
#[must_use]
pub(crate) fn orthonormal_pair(n: &Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let ref_vec = if n.x.abs() < 0.8 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let t1 = n.cross(&ref_vec).normalize();
    let t2 = n.cross(&t1).normalize();
    (t1, t2)
}

// ============================================================================
// Analytical Hertz Contact Mechanics & Dynamic Deformable Surface Index (P5-T4)
// ============================================================================

/// Exact analytical Hertz line-contact solution for two parallel elastic cylinders (`f64`).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HertzCylinderSolution {
    /// Effective radius $R^* = (1/R_1 + 1/R_2)^{-1}$ ($\text{m}$).
    pub effective_radius_m: f64,
    /// Effective plane-strain modulus $E^* = \left(\frac{1-\nu_1^2}{E_1} + \frac{1-\nu_2^2}{E_2}\right)^{-1}$ ($\text{Pa}$).
    pub effective_modulus_pa: f64,
    /// Half-width of the elliptical contact strip $a = \sqrt{\frac{4 F' R^*}{\pi E^*}}$ ($\text{m}$).
    pub half_width_m: f64,
    /// Peak Hertzian normal contact pressure $p_0 = \sqrt{\frac{F' E^*}{\pi R^*}} = \frac{2 F'}{\pi a}$ ($\text{Pa}$).
    pub max_pressure_pa: f64,
    /// Applied normal load per unit cylinder length $F' = F / L$ ($\text{N/m}$).
    pub force_per_length_n_m: f64,
}

impl HertzCylinderSolution {
    /// Evaluates the exact analytical Hertzian pressure profile $p(x) = p_0 \sqrt{1 - (x/a)^2}$ ($\text{Pa}$)
    /// at transverse offset `x_m` ($\text{m}$) from the contact centerline.
    #[must_use]
    pub fn pressure_at(&self, x_m: f64) -> f64 {
        if self.half_width_m <= 1e-18 {
            return 0.0;
        }
        let ratio = x_m.abs() / self.half_width_m;
        if ratio >= 1.0 {
            0.0
        } else {
            self.max_pressure_pa * (1.0 - ratio * ratio).sqrt()
        }
    }
}

/// Computes the exact analytical Hertz contact parameters for two parallel elastic cylinders
/// of radii `r1_m`, `r2_m` (use `f64::INFINITY` for a flat half-space), moduli `e1_pa`, `e2_pa`,
/// Poisson's ratios `nu1`, `nu2`, and normal force per unit axial length `force_per_length_n_m`.
#[must_use]
pub fn hertz_cylinder_contact(
    r1_m: f64,
    r2_m: f64,
    e1_pa: f64,
    nu1: f64,
    e2_pa: f64,
    nu2: f64,
    force_per_length_n_m: f64,
) -> Option<HertzCylinderSolution> {
    if r1_m <= 0.0
        || r2_m <= 0.0
        || e1_pa <= 0.0
        || e2_pa <= 0.0
        || !(0.0..0.5).contains(&nu1)
        || !(0.0..0.5).contains(&nu2)
        || force_per_length_n_m < 0.0
        || !force_per_length_n_m.is_finite()
    {
        return None;
    }
    let inv_r = (if r1_m.is_infinite() { 0.0 } else { 1.0 / r1_m })
        + (if r2_m.is_infinite() { 0.0 } else { 1.0 / r2_m });
    if inv_r <= 0.0 || !inv_r.is_finite() {
        return None;
    }
    let r_star = 1.0 / inv_r;
    let inv_e = (1.0 - nu1 * nu1) / e1_pa + (1.0 - nu2 * nu2) / e2_pa;
    if inv_e <= 0.0 || !inv_e.is_finite() {
        return None;
    }
    let e_star = 1.0 / inv_e;
    let pi = std::f64::consts::PI;
    let half_width_m = ((4.0 * force_per_length_n_m * r_star) / (pi * e_star)).sqrt();
    let max_pressure_pa = ((force_per_length_n_m * e_star) / (pi * r_star)).sqrt();
    Some(HertzCylinderSolution {
        effective_radius_m: r_star,
        effective_modulus_pa: e_star,
        half_width_m,
        max_pressure_pa,
        force_per_length_n_m,
    })
}

/// Exact analytical Hertz circular point-contact solution for two elastic spheres (`f64`).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HertzSphereSolution {
    /// Effective radius $R^* = (1/R_1 + 1/R_2)^{-1}$ ($\text{m}$).
    pub effective_radius_m: f64,
    /// Effective modulus $E^* = \left(\frac{1-\nu_1^2}{E_1} + \frac{1-\nu_2^2}{E_2}\right)^{-1}$ ($\text{Pa}$).
    pub effective_modulus_pa: f64,
    /// Circular contact patch radius $a = \left(\frac{3 F R^*}{4 E^*}\right)^{1/3}$ ($\text{m}$).
    pub contact_radius_m: f64,
    /// Peak Hertzian normal contact pressure $p_0 = \frac{3 F}{2 \pi a^2}$ ($\text{Pa}$).
    pub max_pressure_pa: f64,
    /// Mutual elastic approach $\delta = a^2 / R^*$ ($\text{m}$).
    pub approach_m: f64,
}

/// Computes the exact analytical Hertz contact parameters for two elastic spheres.
#[must_use]
pub fn hertz_sphere_contact(
    r1_m: f64,
    r2_m: f64,
    e1_pa: f64,
    nu1: f64,
    e2_pa: f64,
    nu2: f64,
    normal_force_n: f64,
) -> Option<HertzSphereSolution> {
    if r1_m <= 0.0
        || r2_m <= 0.0
        || e1_pa <= 0.0
        || e2_pa <= 0.0
        || !(0.0..0.5).contains(&nu1)
        || !(0.0..0.5).contains(&nu2)
        || normal_force_n < 0.0
        || !normal_force_n.is_finite()
    {
        return None;
    }
    let inv_r = (if r1_m.is_infinite() { 0.0 } else { 1.0 / r1_m })
        + (if r2_m.is_infinite() { 0.0 } else { 1.0 / r2_m });
    if inv_r <= 0.0 || !inv_r.is_finite() {
        return None;
    }
    let r_star = 1.0 / inv_r;
    let inv_e = (1.0 - nu1 * nu1) / e1_pa + (1.0 - nu2 * nu2) / e2_pa;
    if inv_e <= 0.0 || !inv_e.is_finite() {
        return None;
    }
    let e_star = 1.0 / inv_e;
    let contact_radius_m = ((3.0 * normal_force_n * r_star) / (4.0 * e_star)).cbrt();
    let max_pressure_pa = if contact_radius_m > 1e-18 {
        (3.0 * normal_force_n) / (2.0 * std::f64::consts::PI * contact_radius_m * contact_radius_m)
    } else {
        0.0
    };
    let approach_m = (contact_radius_m * contact_radius_m) / r_star;
    Some(HertzSphereSolution {
        effective_radius_m: r_star,
        effective_modulus_pa: e_star,
        contact_radius_m,
        max_pressure_pa,
        approach_m,
    })
}

/// Closest-point signed projection onto a dynamically deformed triangle surface mesh (`P5-T4`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceProjection {
    /// Index of the closest surface triangle.
    pub triangle_index: usize,
    /// Closest point on the deformed master triangle ($\text{m}$).
    pub closest_point: Vector3<f64>,
    /// Barycentric weights `[w0, w1, w2]` ($\sum w_k = 1$, $w_k \ge 0$).
    pub barycentric: [f64; 3],
    /// Outward unit contact normal at the projected point.
    pub normal: Vector3<f64>,
    /// Signed normal gap $g_n = (\mathbf{p} - \mathbf{q}) \cdot \mathbf{n}_{\text{pseudo}}$ ($\text{m}$);
    /// negative values indicate penetration ($\delta = -g_n > 0$).
    pub signed_gap_m: f64,
}

/// Dynamic deformable surface mesh with cached `f64` [`TriMeshBvh`] and Bærentzen–Aanæs
/// angle-weighted outward pseudonormals for exact signed-gap Node-to-Surface queries (`P5-T4`).
#[derive(Debug, Clone)]
pub struct DeformableSurfaceIndex {
    /// Current deformed vertex positions ($\text{m}$).
    pub vertices: Vec<[f64; 3]>,
    /// Outwardly oriented surface triangle vertex indices.
    pub indices: Vec<[u32; 3]>,
    /// Per-triangle outward unit normals.
    face_normals: Vec<Vector3<f64>>,
    /// Per-vertex angle-weighted outward unit pseudonormals.
    vertex_normals: Vec<Vector3<f64>>,
    /// Per-undirected-edge outward unit pseudonormals `(min_v, max_v) -> unit normal`.
    edge_normals: HashMap<(u32, u32), Vector3<f64>>,
    /// Spatial AABB BVH rebuilt whenever vertex coordinates are updated.
    bvh: TriMeshBvh,
}

impl DeformableSurfaceIndex {
    /// Builds a new [`DeformableSurfaceIndex`] from outwardly oriented triangles and vertex positions.
    #[must_use]
    pub fn build(vertices: Vec<[f64; 3]>, indices: Vec<[u32; 3]>) -> Self {
        let mut idx = Self {
            vertices,
            indices,
            face_normals: Vec::new(),
            vertex_normals: Vec::new(),
            edge_normals: HashMap::new(),
            bvh: TriMeshBvh::build(&[], &[]),
        };
        idx.rebuild_geometry();
        idx
    }

    /// Updates deformed vertex positions in-place and rebuilds outward pseudonormals and BVH.
    pub fn update_vertices(&mut self, new_vertices: &[[f64; 3]]) {
        if new_vertices.len() == self.vertices.len() {
            self.vertices.copy_from_slice(new_vertices);
        } else {
            self.vertices = new_vertices.to_vec();
        }
        self.rebuild_geometry();
    }

    fn rebuild_geometry(&mut self) {
        let nv = self.vertices.len();
        let nt = self.indices.len();
        self.face_normals.clear();
        self.face_normals.reserve(nt);
        let mut v_accum = vec![Vector3::<f64>::zeros(); nv];
        let mut e_accum: HashMap<(u32, u32), Vector3<f64>> = HashMap::with_capacity(nt * 2);

        for &[i0, i1, i2] in &self.indices {
            let p0 = Vector3::from(self.vertices[i0 as usize]);
            let p1 = Vector3::from(self.vertices[i1 as usize]);
            let p2 = Vector3::from(self.vertices[i2 as usize]);
            let e01 = p1 - p0;
            let e12 = p2 - p1;
            let e20 = p0 - p2;
            let cross = e01.cross(&(p2 - p0));
            let norm = cross.norm();
            let fn_vec = if norm > 1e-18 {
                cross / norm
            } else {
                Vector3::z()
            };
            self.face_normals.push(fn_vec);

            if norm > 1e-18 {
                let ang0 = angle_between_vectors(e01, -e20);
                let ang1 = angle_between_vectors(-e01, e12);
                let ang2 = angle_between_vectors(-e12, e20);
                v_accum[i0 as usize] += fn_vec * ang0;
                v_accum[i1 as usize] += fn_vec * ang1;
                v_accum[i2 as usize] += fn_vec * ang2;

                for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                    let key = if a < b { (a, b) } else { (b, a) };
                    *e_accum.entry(key).or_insert_with(Vector3::zeros) += fn_vec;
                }
            }
        }

        self.vertex_normals = v_accum
            .into_iter()
            .map(|n| {
                let len = n.norm();
                if len > 1e-15 { n / len } else { Vector3::z() }
            })
            .collect();

        self.edge_normals = e_accum
            .into_iter()
            .map(|(k, n)| {
                let len = n.norm();
                let unit = if len > 1e-15 { n / len } else { Vector3::z() };
                (k, unit)
            })
            .collect();

        self.bvh = TriMeshBvh::build(&self.vertices, &self.indices);
    }

    /// Queries the closest surface point within `max_search_dist` ($\text{m}$) and returns the
    /// exact signed normal gap using Bærentzen–Aanæs angle-weighted outward pseudonormals.
    #[must_use]
    pub fn closest_point_signed(
        &self,
        point: Vector3<f64>,
        max_search_dist: f64,
    ) -> Option<SurfaceProjection> {
        if self.bvh.is_empty() || max_search_dist <= 0.0 {
            return None;
        }
        let query = BoundingBox::new(
            [
                point.x - max_search_dist,
                point.y - max_search_dist,
                point.z - max_search_dist,
            ],
            [
                point.x + max_search_dist,
                point.y + max_search_dist,
                point.z + max_search_dist,
            ],
        );
        let mut candidates = Vec::new();
        self.bvh.query_local_aabb(&query, &mut candidates);
        if candidates.is_empty() {
            return None;
        }

        let mut best_dist_sq = max_search_dist * max_search_dist;
        let mut best: Option<SurfaceProjection> = None;

        for &t_idx in &candidates {
            let [i0, i1, i2] = self.indices[t_idx];
            let a = Vector3::from(self.vertices[i0 as usize]);
            let b = Vector3::from(self.vertices[i1 as usize]);
            let c = Vector3::from(self.vertices[i2 as usize]);
            let (q, bary, feature) = closest_point_barycentric_feature(point, a, b, c);
            let diff = point - q;
            let dist_sq = diff.norm_squared();
            if dist_sq <= best_dist_sq {
                let pseudo_n = match feature {
                    TriFeature::Face => self.face_normals[t_idx],
                    TriFeature::Vertex(0) => self.vertex_normals[i0 as usize],
                    TriFeature::Vertex(1) => self.vertex_normals[i1 as usize],
                    TriFeature::Vertex(_) => self.vertex_normals[i2 as usize],
                    TriFeature::Edge(e) => {
                        let (u, v) = match e {
                            0 => (i0, i1),
                            1 => (i1, i2),
                            _ => (i2, i0),
                        };
                        let key = if u < v { (u, v) } else { (v, u) };
                        self.edge_normals
                            .get(&key)
                            .copied()
                            .unwrap_or(self.face_normals[t_idx])
                    }
                };
                let smooth_raw = self.vertex_normals[i0 as usize] * bary[0]
                    + self.vertex_normals[i1 as usize] * bary[1]
                    + self.vertex_normals[i2 as usize] * bary[2];
                let normal = if smooth_raw.norm() > 1e-12 {
                    let s = smooth_raw.normalize();
                    if s.dot(&pseudo_n) > 0.85 {
                        s
                    } else {
                        pseudo_n
                    }
                } else {
                    pseudo_n
                };
                let signed_gap_m = diff.dot(&pseudo_n);
                best_dist_sq = dist_sq;
                best = Some(SurfaceProjection {
                    triangle_index: t_idx,
                    closest_point: q,
                    barycentric: bary,
                    normal,
                    signed_gap_m,
                });
            }
        }

        best
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TriFeature {
    Face,
    Edge(u8),
    Vertex(u8),
}

#[inline]
fn angle_between_vectors(u: Vector3<f64>, v: Vector3<f64>) -> f64 {
    let nu = u.norm();
    let nv = v.norm();
    if nu <= 1e-18 || nv <= 1e-18 {
        return 0.0;
    }
    let cos_a = (u.dot(&v) / (nu * nv)).clamp(-1.0, 1.0);
    cos_a.acos()
}

fn closest_point_barycentric_feature(
    p: Vector3<f64>,
    a: Vector3<f64>,
    b: Vector3<f64>,
    c: Vector3<f64>,
) -> (Vector3<f64>, [f64; 3], TriFeature) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(&ap);
    let d2 = ac.dot(&ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, [1.0, 0.0, 0.0], TriFeature::Vertex(0));
    }

    let bp = p - b;
    let d3 = ab.dot(&bp);
    let d4 = ac.dot(&bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, [0.0, 1.0, 0.0], TriFeature::Vertex(1));
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, [1.0 - v, v, 0.0], TriFeature::Edge(0));
    }

    let cp = p - c;
    let d5 = ab.dot(&cp);
    let d6 = ac.dot(&cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, [0.0, 0.0, 1.0], TriFeature::Vertex(2));
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, [1.0 - w, 0.0, w], TriFeature::Edge(2));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, [0.0, 1.0 - w, w], TriFeature::Edge(1));
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let u = 1.0 - v - w;
    (a + ab * v + ac * w, [u, v, w], TriFeature::Face)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_p4_t4_trimesh_bvh_query_and_analytical_primitives() {
        // 1. Analytical sphere-sphere
        let c_ss = collide_sphere_sphere(
            Vector3::new(0.0, 0.0, 0.0),
            0.5,
            Vector3::new(0.8, 0.0, 0.0),
            0.5,
        )
        .expect("spheres should overlap");
        assert!((c_ss.depth - 0.2).abs() < 1e-12);
        assert!((c_ss.normal - Vector3::x()).norm() < 1e-12);

        // 2. Analytical sphere-cube (rotated OBB)
        let rot = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::FRAC_PI_4);
        let c_sc = collide_sphere_cube(
            Vector3::new(0.0, 1.0, 0.0),
            0.3,
            Vector3::new(0.0, 0.0, 0.0),
            *rot.to_rotation_matrix().matrix(),
            Vector3::new(0.5, 0.5, 0.5),
        )
        .expect("rotated cube should touch sphere");
        let expected_top = std::f64::consts::SQRT_2 * 0.5;
        let expected_depth = 0.3 - (1.0 - expected_top);
        assert!((c_sc.depth - expected_depth).abs() < 1e-12);
        assert!((c_sc.normal - (-Vector3::y())).norm() < 1e-12);

        // 3. Analytical sphere-cylinder
        let c_scyl = collide_sphere_cylinder(
            Vector3::new(0.0, 0.7, 0.0),
            0.25,
            Vector3::new(0.0, 0.0, 0.0),
            Vector3::y(),
            0.5,
            0.3,
        )
        .expect("sphere should hit cylinder top cap");
        assert!((c_scyl.depth - 0.05).abs() < 1e-12);
        assert!((c_scyl.normal - (-Vector3::y())).norm() < 1e-12);

        // 4. OBB-OBB SAT + face clipping yields 4 corner contacts
        let cube_contacts = collide_cube_cube(
            Vector3::new(0.0, 0.0, 0.0),
            Matrix3::identity(),
            Vector3::new(2.0, 0.1, 2.0),
            Vector3::new(0.0, 0.29, 0.0),
            Matrix3::identity(),
            Vector3::new(0.2, 0.2, 0.2),
        );
        assert_eq!(cube_contacts.len(), 4);
        for c in &cube_contacts {
            assert!((c.depth - 0.01).abs() < 1e-12);
            assert!((c.normal - Vector3::y()).norm() < 1e-12);
        }

        // 5. GJK/EPA general convex separation & overlap (Cylinder vs Cube)
        let cyl = ConvexView::Cylinder {
            center: Vector3::new(0.0, 0.295, 0.0),
            axis: Vector3::y(),
            half_height: 0.2,
            radius: 0.1,
        };
        let cube = ConvexView::Cube {
            center: Vector3::new(0.0, 0.0, 0.0),
            rot: Matrix3::identity(),
            half_extents: Vector3::new(1.0, 0.1, 1.0),
        };
        let cyl_cube = collide_convex_vs_convex(cube, cyl);
        assert!(!cyl_cube.is_empty());
        assert!((cyl_cube[0].depth - 0.005).abs() < 1e-6);
        assert!((cyl_cube[0].normal - Vector3::y()).norm() < 1e-5);

        // Disjoint cylinder vs cube
        let cyl_far = ConvexView::Cylinder {
            center: Vector3::new(0.0, 0.35, 0.0),
            axis: Vector3::y(),
            half_height: 0.2,
            radius: 0.1,
        };
        assert!(collide_convex_vs_convex(cube, cyl_far).is_empty());

        // 6. TriMesh BVH query
        let verts = vec![
            [-1.0, 0.0, -1.0],
            [1.0, 0.0, -1.0],
            [1.0, 0.0, 1.0],
            [-1.0, 0.0, 1.0],
            [10.0, 0.0, 10.0],
            [11.0, 0.0, 10.0],
            [11.0, 0.0, 11.0],
        ];
        let inds = vec![[0, 1, 2], [0, 2, 3], [4, 5, 6]];
        let bvh = TriMeshBvh::build(&verts, &inds);
        assert!(!bvh.is_empty());
        let mut hits = Vec::new();
        bvh.query_local_aabb(&BoundingBox::new([-0.2, -0.1, -0.2], [0.2, 0.1, 0.2]), &mut hits);
        assert!(hits.contains(&0) && hits.contains(&1));
        assert!(!hits.contains(&2));
    }

    #[test]
    fn test_p5_t4_hertz_analytical_and_deformable_surface_signed_gap() {
        // 1. Two identical steel cylinders (R = 50mm, E = 205 GPa, nu = 0.29)
        let hertz = hertz_cylinder_contact(0.050, 0.050, 205e9, 0.29, 205e9, 0.29, 212_280.0)
            .expect("valid Hertz parameters");
        assert!((hertz.effective_radius_m - 0.025).abs() < 1e-12);
        // Integral check: int_{-a}^{a} p(x) dx = (pi/2) * p0 * a == F'
        let integral_f = 0.5 * std::f64::consts::PI * hertz.max_pressure_pa * hertz.half_width_m;
        assert!((integral_f - 212_280.0).abs() / 212_280.0 < 1e-12);
        assert!((hertz.pressure_at(0.0) - hertz.max_pressure_pa).abs() < 1e-6);
        assert_eq!(hertz.pressure_at(hertz.half_width_m * 1.01), 0.0);

        // 2. Dynamic DeformableSurfaceIndex signed-gap query on an updated box surface
        let box_mesh = mcp_cad_core::primitives::create_box(0.04, 0.04, 0.04);
        let verts: Vec<[f64; 3]> = box_mesh.vertices.iter().map(|v| v.position).collect();
        let mut surf = DeformableSurfaceIndex::build(verts.clone(), box_mesh.indices.clone());

        let outside = surf
            .closest_point_signed(Vector3::new(0.0, 0.0, 0.023), 0.01)
            .expect("point above +Z face");
        assert!((outside.signed_gap_m - 0.003).abs() < 1e-12);
        assert!((outside.normal - Vector3::z()).norm() < 1e-12);

        let inside = surf
            .closest_point_signed(Vector3::new(0.0, 0.0, 0.018), 0.01)
            .expect("point inside +Z face");
        assert!((inside.signed_gap_m - (-0.002)).abs() < 1e-12);

        // Deform the surface upward by +0.004 m and re-query the previously outside point
        let shifted: Vec<[f64; 3]> = verts.iter().map(|p| [p[0], p[1], p[2] + 0.004]).collect();
        surf.update_vertices(&shifted);
        let now_inside = surf
            .closest_point_signed(Vector3::new(0.0, 0.0, 0.023), 0.01)
            .expect("point now inside shifted +Z face");
        assert!((now_inside.signed_gap_m - (-0.001)).abs() < 1e-12);
    }

    #[test]
    fn test_gjk_degenerate_simplex_no_false_positives() {
        let sp = |x: f64, y: f64, z: f64| SupportPt {
            p: Vector3::new(x, y, z),
            a: Vector3::new(x, y, z),
            b: Vector3::zeros(),
        };

        // Coplanar 4-simplex separated from origin at x = +0.001 must NOT report intersection
        let mut s4 = vec![
            sp(0.001, -1.0, -1.0),
            sp(0.001, 0.0, 1.0),
            sp(0.001, 1.0, 0.0),
            sp(0.001, 0.0, 0.0),
        ];
        let mut dir = Vector3::x();
        assert!(
            !update_simplex(&mut s4, &mut dir),
            "Coplanar 4-simplex at x=0.001 must not falsely enclose origin"
        );

        // Collinear 3-simplex separated from origin at x = +0.001 must NOT report intersection
        let mut s3 = vec![
            sp(0.001, -1.0, 0.0),
            sp(0.001, 0.5, 0.0),
            sp(0.001, 1.0, 0.0),
        ];
        assert!(
            !update_simplex(&mut s3, &mut dir),
            "Collinear 3-simplex at x=0.001 must not falsely enclose origin"
        );

        // Collinear 2-simplex with origin past `b` must NOT report intersection
        let mut s2 = vec![sp(0.001, 0.0, 0.0), sp(0.005, 0.0, 0.0)];
        assert!(
            !update_simplex(&mut s2, &mut dir),
            "Collinear 2-simplex strictly positive in X must not enclose origin"
        );

        // Small-scale separated triangle vs box (0.5mm gap)
        let small_tri = ConvexView::TriPrism {
            verts: [
                Vector3::new(0.001, 0.0, 0.0),
                Vector3::new(0.001, 0.002, 0.0),
                Vector3::new(0.001, 0.0, 0.002),
                Vector3::new(0.001, 0.0, 0.0),
                Vector3::new(0.001, 0.002, 0.0),
                Vector3::new(0.001, 0.0, 0.002),
            ],
        };
        let sep_box = ConvexView::Cube {
            center: Vector3::new(-0.005, 0.0, 0.0),
            rot: Matrix3::identity(),
            half_extents: Vector3::new(0.0055, 0.01, 0.01),
        };
        assert!(gjk_intersects(small_tri, sep_box).is_none());
    }

    #[test]
    fn test_trimesh_coplanar_manifold_and_bore_clearance() {
        use crate::joint::{CadJointType, MotorConfig};
        use crate::rigid_body::{Collider, ColliderType};
        use mcp_cad_core::dag::FeatureOp;
        use mcp_cad_core::material::MaterialRegistry;
        use mcp_cad_core::Part;

        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").unwrap().clone();

        // 1. Shaft (r=15mm) rotating inside bored housing cap (r=17mm) -> 0 false hits
        let mut cap = Part::new("cap", "Cap", steel.clone());
        cap.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.16,
                height: 0.16,
                depth: 0.02,
                position: Some([0.0, 0.0, 0.06]),
                rotation_deg: None,
            },
            None,
        );
        cap.dag.add_feature(
            FeatureOp::CutHole {
                center: [0.0, 0.0, 0.06],
                normal: [0.0, 0.0, 1.0],
                radius: 0.017,
                depth: 0.03,
                keyway_width: None,
                keyway_depth: None,
            },
            None,
        );
        cap.rebuild().unwrap();

        let mut shaft = Part::new("shaft", "Shaft", steel.clone());
        shaft.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.015,
                height: 0.20,
                segments: 24,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        shaft.rebuild().unwrap();

        let cap_col = Collider::from_part(&cap, ColliderType::TriMesh).unwrap();
        let mut shaft_col = Collider::from_part(&shaft, ColliderType::ConvexHull).unwrap();
        for step in 0..360 {
            let rot = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), (step as f64).to_radians());
            shaft_col.update_world_pose(Vector3::zeros(), rot);
            if aabbs_overlap(&cap_col.world_aabb, &shaft_col.world_aabb) {
                let contacts = collide_colliders(&cap_col, UnitQuaternion::identity(), &shaft_col, rot);
                assert!(contacts.is_empty(), "False contact at {step} deg");
            }
        }

        // 2. Stepped parallel TriMesh walls inside AABB must not merge non-coplanar planes
        let step_verts = vec![
            [0.040, -0.05, -0.05], [0.040, 0.05, -0.05], [0.040, 0.05, 0.05], [0.040, -0.05, 0.05],
            [0.048, -0.05, -0.05], [0.048, 0.05, -0.05], [0.048, 0.05, 0.05], [0.048, -0.05, 0.05],
        ];
        let step_inds = vec![[0, 2, 1], [0, 3, 2], [4, 6, 5], [4, 7, 6]];
        let step_bvh = TriMeshBvh::build(&step_verts, &step_inds);
        let box_view = ConvexView::Cube {
            center: Vector3::new(0.030, 0.0, 0.0),
            rot: Matrix3::identity(),
            half_extents: Vector3::new(0.0102, 0.02, 0.02),
        };
        let box_aabb = BoundingBox::new([0.0198, -0.02, -0.02], [0.049, 0.02, 0.02]);
        let step_contacts = collide_trimesh_with_convex(
            &step_verts,
            &step_inds,
            Some(&step_bvh),
            Vector3::zeros(),
            UnitQuaternion::identity(),
            box_view,
            &box_aabb,
        );
        assert!(!step_contacts.is_empty());
        assert!(
            step_contacts.iter().all(|c| (c.depth - 0.0002).abs() < 1e-6),
            "Non-coplanar parallel wall polluted contact depth: {:?}",
            step_contacts
        );

        // 3. 3-shaft gearbox inside concave hollow TriMesh housing simulates cleanly without NaN or false hits
        let mut outer = Part::new("outer", "Outer", steel.clone());
        outer.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.22,
                height: 0.20,
                depth: 0.16,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        outer.rebuild().unwrap();
        let mut pocket = Part::new("pocket", "Pocket", steel.clone());
        pocket.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.18,
                height: 0.16,
                depth: 0.12,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        pocket.rebuild().unwrap();
        let mut h_conc = Part::new("housing", "Housing", steel.clone());
        h_conc.is_fixed = true;
        h_conc.mesh = mcp_cad_core::csg::csg_difference(&outer.mesh, &pocket.mesh);
        for (px, pz) in [(-0.06, 0.0), (-0.01, -0.04), (0.04, 0.0)] {
            let mut bore = Part::new("bore", "Bore", steel.clone());
            bore.dag.add_feature(
                FeatureOp::AddCylinder {
                    radius: 0.015,
                    height: 0.22,
                    segments: 24,
                    position: Some([px, 0.0, pz]),
                    rotation_deg: Some([90.0, 0.0, 0.0]),
                },
                None,
            );
            bore.rebuild().unwrap();
            h_conc.mesh = mcp_cad_core::csg::csg_difference(&h_conc.mesh, &bore.mesh);
        }

        let make_part = |name: &str, pos: [f64; 3], r: f64, l: f64| -> Part {
            let mut p = Part::new(name, name, steel.clone());
            p.dag.add_feature(
                FeatureOp::AddCylinder {
                    radius: r,
                    height: l,
                    segments: 24,
                    position: Some(pos),
                    rotation_deg: Some([90.0, 0.0, 0.0]),
                },
                None,
            );
            p.rebuild().unwrap();
            p
        };

        let mut gw = crate::simulator::PhysicsWorld::with_gravity([0.0, 0.0, -9.81]);
        gw.add_part(&h_conc, false).unwrap();
        gw.add_part(&make_part("input_shaft", [-0.06, 0.0, 0.0], 0.012, 0.22), true).unwrap();
        gw.add_part(&make_part("countershaft", [-0.01, 0.0, -0.04], 0.012, 0.22), true).unwrap();
        gw.add_part(&make_part("output_shaft", [0.04, 0.0, 0.0], 0.012, 0.22), true).unwrap();
        gw.add_part(&make_part("selector_12", [0.04, 0.03, 0.0], 0.025, 0.025), true).unwrap();
        gw.add_part(&make_part("selector_rev", [0.04, -0.03, 0.0], 0.025, 0.025), true).unwrap();

        gw.add_joint("j_in", "ground", "input_shaft", CadJointType::Revolute {
            anchor_a: [-0.06, 0.0, 0.0], anchor_b: [-0.06, 0.0, 0.0], axis: [0.0, 1.0, 0.0], limits: None
        }, Some(MotorConfig::new(10.0, 50.0))).unwrap();
        gw.add_joint("j_cnt", "ground", "countershaft", CadJointType::Revolute {
            anchor_a: [-0.01, 0.0, -0.04], anchor_b: [-0.01, 0.0, -0.04], axis: [0.0, 1.0, 0.0], limits: None
        }, None).unwrap();
        gw.add_joint("j_out", "ground", "output_shaft", CadJointType::Revolute {
            anchor_a: [0.04, 0.0, 0.0], anchor_b: [0.04, 0.0, 0.0], axis: [0.0, 1.0, 0.0], limits: None
        }, None).unwrap();
        gw.add_joint("j_g1", "input_shaft", "countershaft", CadJointType::Gear {
            ratio: 20.0 / 28.0, axis_a: [0.0, 1.0, 0.0], axis_b: [0.0, 1.0, 0.0]
        }, None).unwrap();
        gw.add_joint("j_g2", "countershaft", "output_shaft", CadJointType::Gear {
            ratio: 20.0 / 40.0, axis_a: [0.0, 1.0, 0.0], axis_b: [0.0, 1.0, 0.0]
        }, None).unwrap();
        gw.add_joint("j_s12", "output_shaft", "selector_12", CadJointType::Prismatic {
            anchor_a: [0.04, 0.03, 0.0], anchor_b: [0.04, 0.03, 0.0], axis: [0.0, 1.0, 0.0], limits: Some([0.0, 0.0])
        }, None).unwrap();
        gw.add_joint("j_srev", "output_shaft", "selector_rev", CadJointType::Prismatic {
            anchor_a: [0.04, -0.03, 0.0], anchor_b: [0.04, -0.03, 0.0], axis: [0.0, 1.0, 0.0], limits: Some([0.0, 0.0])
        }, None).unwrap();

        let sim = gw.simulate(0.5, 0.01);
        assert!(sim.success);
        assert!(sim.collisions.is_empty(), "Unexpected collisions: {:?}", sim.collisions);
        let w_out = gw.part_angular_velocity("output_shaft").unwrap()[1];
        assert!((w_out - 3.57142857).abs() < 1e-4, "Unexpected output_shaft speed: {w_out}");
    }
}
