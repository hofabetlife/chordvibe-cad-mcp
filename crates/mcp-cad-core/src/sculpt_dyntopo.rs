//! Dynamic Topology (Dyntopo) adaptive triangular mesh and local remeshing kernel.
//!
//! Implements local sculpting remeshing with hysteresis:
//!   1. Longest-edge-first curved (Phong/PN) edge splitting when edge length > L_max
//!   2. Link-condition-verified manifold edge collapsing when edge length < L_min
//!   3. Delaunay / minimum-angle edge flipping to eliminate sliver triangles
//!   4. Normal-orthogonal tangential relaxation to keep triangles isotropic
//!   5. Incremental 1-ring normal updates & compact `TriangleMesh` conversion
//!
//! Hysteresis ratio L_max / L_min >= 2.15 prevents split/collapse oscillation.

use std::collections::{HashMap, HashSet};

use crate::topology::{FaceInfo, FaceKind, TriangleMesh, Vertex};

const SYM_PLANE_EPS: f64 = 1e-6;
const CELL_OFFSET: i64 = 512;
const CELL_STRIDE: u64 = 1024;
const CELL_STRIDE2: u64 = 1024 * 1024;

#[inline]
pub fn pack_edge_key(a: usize, b: usize) -> u64 {
    let (u, v) = if a < b { (a as u64, b as u64) } else { (b as u64, a as u64) };
    (u << 32) | v
}

#[inline]
fn pack_cell_key(ix: i64, iy: i64, iz: i64) -> u64 {
    let ox = (ix + CELL_OFFSET).clamp(0, 1023) as u64;
    let oy = (iy + CELL_OFFSET).clamp(0, 1023) as u64;
    let oz = (iz + CELL_OFFSET).clamp(0, 1023) as u64;
    ox * CELL_STRIDE2 + oy * CELL_STRIDE + oz
}

/// Remeshing parameters passed to [`DynamicSculptMesh::remesh_local_region`].
#[derive(Debug, Clone, PartialEq)]
pub struct DyntopoRemeshParams {
    /// Target edge length in meters.
    pub target_edge_m: f64,
    /// Split edges longer than `target_edge_m * split_factor` (default 1.48).
    pub split_factor: f64,
    /// Collapse edges shorter than `target_edge_m * collapse_factor` (default 0.48).
    pub collapse_factor: f64,
    /// Symmetry plane locks so vertices on x=0 / y=0 / z=0 never drift off the mirror plane.
    pub symmetry_x: bool,
    pub symmetry_y: bool,
    pub symmetry_z: bool,
    /// Global safety triangle cap.
    pub max_triangles: usize,
    /// Max splits per remesh pass.
    pub max_splits_per_pass: usize,
    /// Max collapses per remesh pass.
    pub max_collapses_per_pass: usize,
    /// Tangential relaxation strength in [0.0 .. 0.45].
    pub relax_strength: f64,
}

impl Default for DyntopoRemeshParams {
    fn default() -> Self {
        Self {
            target_edge_m: 0.0022,
            split_factor: 1.48,
            collapse_factor: 0.48,
            symmetry_x: false,
            symmetry_y: false,
            symmetry_z: false,
            max_triangles: 100_000,
            max_splits_per_pass: 2500,
            max_collapses_per_pass: 1500,
            relax_strength: 0.22,
        }
    }
}

/// Statistics returned after one Dyntopo local remesh pass.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DyntopoPassStats {
    pub splits: usize,
    pub collapses: usize,
    pub flips: usize,
    pub active_triangles: usize,
    pub active_vertices: usize,
}

#[derive(Debug, Clone, Copy)]
pub struct EdgeTriInfo {
    pub tri_id: usize,
    pub is_forward: bool,
    pub opp: usize,
}

struct TriQuality {
    min_angle_rad: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    area2: f64,
}

/// Half-edge-free slot-allocated adaptive triangle mesh for sculpting and local remeshing.
#[derive(Debug, Clone)]
pub struct DynamicSculptMesh {
    /// Vertex positions [x, y, z] in meters (inactive slots retain stale values until reused).
    pub pos: Vec<[f64; 3]>,
    /// Smooth unit vertex normals [nx, ny, nz].
    pub norm: Vec<[f64; 3]>,
    /// True if vertex slot is active.
    pub vert_active: Vec<bool>,
    /// Incident active triangle IDs per vertex.
    pub vert_tris: Vec<Vec<usize>>,
    /// Triangle vertex indices [a, b, c].
    pub tris: Vec<[usize; 3]>,
    /// True if triangle slot is active.
    pub tri_active: Vec<bool>,

    free_vert_ids: Vec<usize>,
    free_tri_ids: Vec<usize>,
    active_vert_count: usize,
    active_tri_count: usize,
    pub topology_modified: bool,

    grid_cell_size: f64,
    grid_inv_cell_size: f64,
    grid_cells: Option<HashMap<u64, Vec<usize>>>,
    vert_cell_key: Vec<Option<u64>>,
}

impl DynamicSculptMesh {
    /// Builds a [`DynamicSculptMesh`] from welded positions, smooth normals, and triangle indices.
    pub fn new(
        welded_positions: Vec<[f64; 3]>,
        welded_normals: Vec<[f64; 3]>,
        welded_triangles: Vec<[usize; 3]>,
    ) -> Self {
        let v_count = welded_positions.len();
        let mut norm = welded_normals;
        if norm.len() != v_count {
            norm.resize(v_count, [0.0, 1.0, 0.0]);
        }

        let mut vert_tris = vec![Vec::new(); v_count];
        let mut valid_tris = Vec::with_capacity(welded_triangles.len());
        let mut tri_active = Vec::with_capacity(welded_triangles.len());

        for tri in welded_triangles {
            let [a, b, c] = tri;
            if a < v_count && b < v_count && c < v_count && a != b && b != c && c != a {
                let t_id = valid_tris.len();
                valid_tris.push([a, b, c]);
                tri_active.push(true);
                vert_tris[a].push(t_id);
                vert_tris[b].push(t_id);
                vert_tris[c].push(t_id);
            }
        }

        let t_count = valid_tris.len();
        Self {
            pos: welded_positions,
            norm,
            vert_active: vec![true; v_count],
            vert_tris,
            tris: valid_tris,
            tri_active,
            free_vert_ids: Vec::new(),
            free_tri_ids: Vec::new(),
            active_vert_count: v_count,
            active_tri_count: t_count,
            topology_modified: false,
            grid_cell_size: 0.0,
            grid_inv_cell_size: 0.0,
            grid_cells: None,
            vert_cell_key: Vec::new(),
        }
    }

    #[inline]
    pub fn active_vertex_count(&self) -> usize {
        self.active_vert_count
    }

    #[inline]
    pub fn active_triangle_count(&self) -> usize {
        self.active_tri_count
    }

    #[inline]
    pub fn vertex_slot_limit(&self) -> usize {
        self.vert_active.len()
    }

    #[inline]
    pub fn tri_slot_limit(&self) -> usize {
        self.tri_active.len()
    }

    fn alloc_vert(&mut self, p: [f64; 3], n: [f64; 3]) -> usize {
        let v_id = if let Some(reused) = self.free_vert_ids.pop() {
            self.pos[reused] = p;
            self.norm[reused] = n;
            self.vert_active[reused] = true;
            self.vert_tris[reused].clear();
            reused
        } else {
            let id = self.vert_active.len();
            self.pos.push(p);
            self.norm.push(n);
            self.vert_active.push(true);
            self.vert_tris.push(Vec::new());
            id
        };
        self.active_vert_count += 1;
        if self.grid_cells.is_some() {
            self.insert_vert_into_grid(v_id, p);
        }
        v_id
    }

    fn free_vert(&mut self, v_id: usize) {
        if v_id >= self.vert_active.len() || !self.vert_active[v_id] {
            return;
        }
        if self.grid_cells.is_some() {
            self.remove_vert_from_grid(v_id);
        }
        self.vert_active[v_id] = false;
        self.vert_tris[v_id].clear();
        self.free_vert_ids.push(v_id);
        self.active_vert_count = self.active_vert_count.saturating_sub(1);
    }

    fn insert_vert_into_grid(&mut self, v_id: usize, p: [f64; 3]) {
        let inv = self.grid_inv_cell_size;
        let key = pack_cell_key(
            (p[0] * inv).floor() as i64,
            (p[1] * inv).floor() as i64,
            (p[2] * inv).floor() as i64,
        );
        if self.vert_cell_key.len() <= v_id {
            self.vert_cell_key.resize(v_id + 1, None);
        }
        self.vert_cell_key[v_id] = Some(key);
        if let Some(cells) = self.grid_cells.as_mut() {
            cells.entry(key).or_default().push(v_id);
        }
    }

    fn remove_vert_from_grid(&mut self, v_id: usize) {
        if v_id >= self.vert_cell_key.len() {
            return;
        }
        let Some(old_key) = self.vert_cell_key[v_id] else {
            return;
        };
        if let Some(cells) = self.grid_cells.as_mut() {
            let mut remove_bucket = false;
            if let Some(bucket) = cells.get_mut(&old_key) {
                if let Some(idx) = bucket.iter().position(|&id| id == v_id) {
                    bucket.swap_remove(idx);
                }
                remove_bucket = bucket.is_empty();
            }
            if remove_bucket {
                cells.remove(&old_key);
            }
        }
        self.vert_cell_key[v_id] = None;
    }

    /// Initializes or reuses an incremental 3D spatial hash grid for O(brush) queries.
    pub fn ensure_spatial_grid(&mut self, cell_size_m: f64) {
        let target = cell_size_m.max(0.001);
        if self.grid_cells.is_some()
            && self.grid_cell_size >= target * 0.45
            && self.grid_cell_size <= target * 2.2
        {
            return;
        }
        self.grid_cell_size = target;
        self.grid_inv_cell_size = 1.0 / target;
        let limit = self.vert_active.len();
        self.vert_cell_key = vec![None; limit];
        self.grid_cells = Some(HashMap::new());
        for v in 0..limit {
            if self.vert_active[v] {
                let p = self.pos[v];
                self.insert_vert_into_grid(v, p);
            }
        }
    }

    /// Updates spatial hash grid membership for vertices whose positions changed.
    pub fn update_vertices_in_grid(&mut self, vertices: &[usize]) {
        if self.grid_cells.is_none() {
            return;
        }
        let inv = self.grid_inv_cell_size;
        for &v in vertices {
            if v >= self.vert_active.len() || !self.vert_active[v] {
                continue;
            }
            let p = self.pos[v];
            let new_key = pack_cell_key(
                (p[0] * inv).floor() as i64,
                (p[1] * inv).floor() as i64,
                (p[2] * inv).floor() as i64,
            );
            let old_key = self.vert_cell_key.get(v).copied().flatten();
            if old_key != Some(new_key) {
                if old_key.is_some() {
                    self.remove_vert_from_grid(v);
                }
                if self.vert_cell_key.len() <= v {
                    self.vert_cell_key.resize(v + 1, None);
                }
                self.vert_cell_key[v] = Some(new_key);
                if let Some(cells) = self.grid_cells.as_mut() {
                    cells.entry(new_key).or_default().push(v);
                }
            }
        }
    }

    /// Collects candidate active vertex IDs whose spatial hash cells overlap `[min .. max]`.
    pub fn query_vertices_in_box(
        &self,
        min: [f64; 3],
        max: [f64; 3],
        out_verts: &mut Vec<usize>,
    ) {
        out_verts.clear();
        let Some(cells) = self.grid_cells.as_ref() else {
            for (v, &active) in self.vert_active.iter().enumerate() {
                if active {
                    out_verts.push(v);
                }
            }
            return;
        };
        let inv = self.grid_inv_cell_size;
        let x0 = (min[0] * inv).floor() as i64;
        let y0 = (min[1] * inv).floor() as i64;
        let z0 = (min[2] * inv).floor() as i64;
        let x1 = (max[0] * inv).floor() as i64;
        let y1 = (max[1] * inv).floor() as i64;
        let z1 = (max[2] * inv).floor() as i64;
        for ix in x0..=x1 {
            for iy in y0..=y1 {
                for iz in z0..=z1 {
                    if let Some(bucket) = cells.get(&pack_cell_key(ix, iy, iz)) {
                        out_verts.extend_from_slice(bucket);
                    }
                }
            }
        }
    }

    fn add_tri(&mut self, a: usize, b: usize, c: usize) -> usize {
        let t_id = if let Some(reused) = self.free_tri_ids.pop() {
            self.tris[reused] = [a, b, c];
            self.tri_active[reused] = true;
            reused
        } else {
            let id = self.tri_active.len();
            self.tris.push([a, b, c]);
            self.tri_active.push(true);
            id
        };
        self.vert_tris[a].push(t_id);
        self.vert_tris[b].push(t_id);
        self.vert_tris[c].push(t_id);
        self.active_tri_count += 1;
        t_id
    }

    fn remove_tri(&mut self, t_id: usize) {
        if t_id >= self.tri_active.len() || !self.tri_active[t_id] {
            return;
        }
        self.tri_active[t_id] = false;
        let [a, b, c] = self.tris[t_id];
        self.detach_tri_from_vert(a, t_id);
        self.detach_tri_from_vert(b, t_id);
        self.detach_tri_from_vert(c, t_id);
        self.free_tri_ids.push(t_id);
        self.active_tri_count = self.active_tri_count.saturating_sub(1);
    }

    fn detach_tri_from_vert(&mut self, v_id: usize, t_id: usize) {
        let arr = &mut self.vert_tris[v_id];
        if let Some(pos) = arr.iter().position(|&id| id == t_id) {
            arr.swap_remove(pos);
        }
    }

    /// Returns all active 1-ring neighbor vertex IDs of `v_id`.
    pub fn get_neighbors(&self, v_id: usize) -> Vec<usize> {
        let mut out = Vec::new();
        if v_id >= self.vert_tris.len() {
            return out;
        }
        for &t_id in &self.vert_tris[v_id] {
            if !self.tri_active[t_id] {
                continue;
            }
            let [a, b, c] = self.tris[t_id];
            if a != v_id && !out.contains(&a) {
                out.push(a);
            }
            if b != v_id && !out.contains(&b) {
                out.push(b);
            }
            if c != v_id && !out.contains(&c) {
                out.push(c);
            }
        }
        out
    }

    /// Finds all active triangles sharing edge `(u, v)`.
    pub fn find_edge_tris(&self, u: usize, v: usize) -> Vec<EdgeTriInfo> {
        let mut result = Vec::new();
        if u >= self.vert_tris.len() {
            return result;
        }
        for &t_id in &self.vert_tris[u] {
            if !self.tri_active[t_id] {
                continue;
            }
            let [a, b, c] = self.tris[t_id];
            if a == u && b == v {
                result.push(EdgeTriInfo { tri_id: t_id, is_forward: true, opp: c });
            } else if b == u && c == v {
                result.push(EdgeTriInfo { tri_id: t_id, is_forward: true, opp: a });
            } else if c == u && a == v {
                result.push(EdgeTriInfo { tri_id: t_id, is_forward: true, opp: b });
            } else if b == u && a == v {
                result.push(EdgeTriInfo { tri_id: t_id, is_forward: false, opp: c });
            } else if c == u && b == v {
                result.push(EdgeTriInfo { tri_id: t_id, is_forward: false, opp: a });
            } else if a == u && c == v {
                result.push(EdgeTriInfo { tri_id: t_id, is_forward: false, opp: b });
            }
        }
        result
    }

    #[inline]
    pub fn edge_dist_sq(&self, u: usize, v: usize) -> f64 {
        let pu = self.pos[u];
        let pv = self.pos[v];
        let dx = pu[0] - pv[0];
        let dy = pu[1] - pv[1];
        let dz = pu[2] - pv[2];
        dx * dx + dy * dy + dz * dz
    }

    /// Recomputes area-weighted smooth normals for a specific set of vertices
    /// (or all active vertices when `vertex_set` is `None`).
    pub fn recompute_normals(&mut self, vertex_set: Option<&[usize]>) {
        let Some(subset) = vertex_set else {
            for (v, active) in self.vert_active.iter().enumerate() {
                if *active {
                    self.norm[v] = [0.0, 0.0, 0.0];
                }
            }
            for (t, active) in self.tri_active.iter().enumerate() {
                if !*active {
                    continue;
                }
                let [i0, i1, i2] = self.tris[t];
                let a = self.pos[i0];
                let b = [
                    self.pos[i1][0] - a[0],
                    self.pos[i1][1] - a[1],
                    self.pos[i1][2] - a[2],
                ];
                let c = [
                    self.pos[i2][0] - a[0],
                    self.pos[i2][1] - a[1],
                    self.pos[i2][2] - a[2],
                ];
                let nx = b[1] * c[2] - b[2] * c[1];
                let ny = b[2] * c[0] - b[0] * c[2];
                let nz = b[0] * c[1] - b[1] * c[0];
                for idx in [i0, i1, i2] {
                    self.norm[idx][0] += nx;
                    self.norm[idx][1] += ny;
                    self.norm[idx][2] += nz;
                }
            }
            for (v, active) in self.vert_active.iter().enumerate() {
                if !*active {
                    continue;
                }
                let [nx, ny, nz] = self.norm[v];
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-12 {
                    self.norm[v] = [nx / len, ny / len, nz / len];
                } else {
                    self.norm[v] = [0.0, 1.0, 0.0];
                }
            }
            return;
        };

        for &v in subset {
            if v >= self.vert_active.len() || !self.vert_active[v] {
                continue;
            }
            let mut snx = 0.0;
            let mut sny = 0.0;
            let mut snz = 0.0;
            for &t in &self.vert_tris[v] {
                if !self.tri_active[t] {
                    continue;
                }
                let [i0, i1, i2] = self.tris[t];
                let a = self.pos[i0];
                let b = [
                    self.pos[i1][0] - a[0],
                    self.pos[i1][1] - a[1],
                    self.pos[i1][2] - a[2],
                ];
                let c = [
                    self.pos[i2][0] - a[0],
                    self.pos[i2][1] - a[1],
                    self.pos[i2][2] - a[2],
                ];
                snx += b[1] * c[2] - b[2] * c[1];
                sny += b[2] * c[0] - b[0] * c[2];
                snz += b[0] * c[1] - b[1] * c[0];
            }
            let len = (snx * snx + sny * sny + snz * snz).sqrt();
            if len > 1e-12 {
                self.norm[v] = [snx / len, sny / len, snz / len];
            }
        }
    }

    /// Splits edge `(u, v)` at its curvature-aware Phong midpoint, preserving CCW winding and manifoldness.
    /// Returns the newly created vertex ID, or `None` if the edge cannot be safely split.
    #[allow(clippy::too_many_arguments)]
    pub fn split_edge(
        &mut self,
        u: usize,
        v: usize,
        params: &DyntopoRemeshParams,
        vertex_weights: &mut Option<&mut HashMap<usize, f64>>,
        vertex_branches: &mut Option<&mut HashMap<usize, usize>>,
    ) -> Option<usize> {
        if u >= self.vert_active.len()
            || v >= self.vert_active.len()
            || !self.vert_active[u]
            || !self.vert_active[v]
            || u == v
        {
            return None;
        }
        let adj = self.find_edge_tris(u, v);
        if adj.is_empty() || adj.len() > 2 {
            return None;
        }
        if adj.len() == 2 && adj[0].opp == adj[1].opp {
            return None;
        }

        let [ux, uy, uz] = self.pos[u];
        let [vx, vy, vz] = self.pos[v];
        let [nux, nuy, nuz] = self.norm[u];
        let [nvx, nvy, nvz] = self.norm[v];

        let mx_lin = 0.5 * (ux + vx);
        let my_lin = 0.5 * (uy + vy);
        let mz_lin = 0.5 * (uz + vz);

        let n_dot = nux * nvx + nuy * nvy + nuz * nvz;
        let alpha = if n_dot > 0.35 { 0.28 } else { 0.0 };

        let mut mx = mx_lin;
        let mut my = my_lin;
        let mut mz = mz_lin;

        if alpha > 0.0 {
            let du = (mx_lin - ux) * nux + (my_lin - uy) * nuy + (mz_lin - uz) * nuz;
            let dv = (mx_lin - vx) * nvx + (my_lin - vy) * nvy + (mz_lin - vz) * nvz;
            let mux = mx_lin - du * nux;
            let muy = my_lin - du * nuy;
            let muz = mz_lin - du * nuz;
            let mvx = mx_lin - dv * nvx;
            let mvy = my_lin - dv * nvy;
            let mvz = mz_lin - dv * nvz;
            let px = 0.5 * (mux + mvx);
            let py = 0.5 * (muy + mvy);
            let pz = 0.5 * (muz + mvz);
            mx = (1.0 - alpha) * mx_lin + alpha * px;
            my = (1.0 - alpha) * my_lin + alpha * py;
            mz = (1.0 - alpha) * mz_lin + alpha * pz;
        }

        if params.symmetry_x && ux.abs() < SYM_PLANE_EPS && vx.abs() < SYM_PLANE_EPS {
            mx = 0.0;
        }
        if params.symmetry_y && uy.abs() < SYM_PLANE_EPS && vy.abs() < SYM_PLANE_EPS {
            my = 0.0;
        }
        if params.symmetry_z && uz.abs() < SYM_PLANE_EPS && vz.abs() < SYM_PLANE_EPS {
            mz = 0.0;
        }

        let mut mnx = nux + nvx;
        let mut mny = nuy + nvy;
        let mut mnz = nuz + nvz;
        let mn_len = (mnx * mnx + mny * mny + mnz * mnz).sqrt();
        if mn_len > 1e-10 {
            mnx /= mn_len;
            mny /= mn_len;
            mnz /= mn_len;
        } else {
            mnx = 0.0;
            mny = 1.0;
            mnz = 0.0;
        }

        let m = self.alloc_vert([mx, my, mz], [mnx, mny, mnz]);

        for info in adj {
            self.remove_tri(info.tri_id);
            if info.is_forward {
                self.add_tri(u, m, info.opp);
                self.add_tri(m, v, info.opp);
            } else {
                self.add_tri(v, m, info.opp);
                self.add_tri(m, u, info.opp);
            }
        }

        if let Some(weights) = vertex_weights.as_deref_mut() {
            let wu = weights.get(&u).copied();
            let wv = weights.get(&v).copied();
            if wu.is_some() || wv.is_some() {
                let wm = 0.5 * (wu.unwrap_or(0.0) + wv.unwrap_or(0.0));
                if wm > 1e-6 {
                    weights.insert(m, wm);
                    if let Some(branches) = vertex_branches.as_deref_mut() {
                        let bu = branches.get(&u).copied();
                        let bv = branches.get(&v).copied();
                        match (bu, bv) {
                            (Some(b_u), Some(b_v)) => {
                                let chosen = if wu.unwrap_or(0.0) >= wv.unwrap_or(0.0) {
                                    b_u
                                } else {
                                    b_v
                                };
                                branches.insert(m, chosen);
                            }
                            (Some(b_u), None) => {
                                branches.insert(m, b_u);
                            }
                            (None, Some(b_v)) => {
                                branches.insert(m, b_v);
                            }
                            (None, None) => {}
                        }
                    }
                }
            }
        }

        self.topology_modified = true;
        Some(m)
    }

    /// Collapses short interior manifold edge `(u, v)` into `u`, verifying the topological
    /// Link Condition and preventing triangle foldovers or hysteresis violations.
    #[allow(clippy::too_many_arguments)]
    pub fn collapse_edge(
        &mut self,
        u: usize,
        v: usize,
        l_max_sq: f64,
        params: &DyntopoRemeshParams,
        vertex_weights: &mut Option<&mut HashMap<usize, f64>>,
        vertex_branches: &mut Option<&mut HashMap<usize, usize>>,
    ) -> Option<usize> {
        if u >= self.vert_active.len()
            || v >= self.vert_active.len()
            || !self.vert_active[u]
            || !self.vert_active[v]
            || u == v
        {
            return None;
        }
        let adj = self.find_edge_tris(u, v);
        if adj.len() != 2 || adj[0].is_forward == adj[1].is_forward {
            return None;
        }

        let a = adj[0].opp;
        let b = adj[1].opp;
        if a == b || !self.vert_active[a] || !self.vert_active[b] {
            return None;
        }

        if self.vert_tris[a].len() <= 3 || self.vert_tris[b].len() <= 3 {
            return None;
        }

        let nu = self.get_neighbors(u);
        let nv = self.get_neighbors(v);
        if nu.len() <= 3 || nv.len() <= 3 {
            return None;
        }

        let common_count = nv.iter().filter(|id| nu.contains(id)).count();
        if common_count != 2 {
            return None;
        }

        let pu = self.pos[u];
        let pv = self.pos[v];
        let mut tx = 0.5 * (pu[0] + pv[0]);
        let mut ty = 0.5 * (pu[1] + pv[1]);
        let mut tz = 0.5 * (pu[2] + pv[2]);

        if params.symmetry_x {
            let u_on = pu[0].abs() < SYM_PLANE_EPS;
            let v_on = pv[0].abs() < SYM_PLANE_EPS;
            if u_on && v_on {
                tx = 0.0;
            } else if u_on {
                tx = 0.0;
                ty = pu[1];
                tz = pu[2];
            } else if v_on {
                tx = 0.0;
                ty = pv[1];
                tz = pv[2];
            }
        }
        if params.symmetry_y {
            let u_on = pu[1].abs() < SYM_PLANE_EPS;
            let v_on = pv[1].abs() < SYM_PLANE_EPS;
            if u_on && v_on {
                ty = 0.0;
            } else if u_on {
                tx = pu[0];
                ty = 0.0;
                tz = pu[2];
            } else if v_on {
                tx = pv[0];
                ty = 0.0;
                tz = pv[2];
            }
        }
        if params.symmetry_z {
            let u_on = pu[2].abs() < SYM_PLANE_EPS;
            let v_on = pv[2].abs() < SYM_PLANE_EPS;
            if u_on && v_on {
                tz = 0.0;
            } else if u_on {
                tx = pu[0];
                ty = pu[1];
                tz = 0.0;
            } else if v_on {
                tx = pv[0];
                ty = pv[1];
                tz = 0.0;
            }
        }

        let del_t0 = adj[0].tri_id;
        let del_t1 = adj[1].tri_id;

        for &t_id in self.vert_tris[u].iter().chain(self.vert_tris[v].iter()) {
            if t_id == del_t0 || t_id == del_t1 || !self.tri_active[t_id] {
                continue;
            }
            let [p0, p1, p2] = self.tris[t_id];
            let o0 = self.pos[p0];
            let o1 = self.pos[p1];
            let o2 = self.pos[p2];

            let old_nx = (o1[1] - o0[1]) * (o2[2] - o0[2]) - (o1[2] - o0[2]) * (o2[1] - o0[1]);
            let old_ny = (o1[2] - o0[2]) * (o2[0] - o0[0]) - (o1[0] - o0[0]) * (o2[2] - o0[2]);
            let old_nz = (o1[0] - o0[0]) * (o2[1] - o0[1]) - (o1[1] - o0[1]) * (o2[0] - o0[0]);
            let old_len = (old_nx * old_nx + old_ny * old_ny + old_nz * old_nz).sqrt();

            let n0 = if p0 == u || p0 == v { [tx, ty, tz] } else { o0 };
            let n1 = if p1 == u || p1 == v { [tx, ty, tz] } else { o1 };
            let n2 = if p2 == u || p2 == v { [tx, ty, tz] } else { o2 };

            let e01_sq = (n1[0] - n0[0]).powi(2) + (n1[1] - n0[1]).powi(2) + (n1[2] - n0[2]).powi(2);
            let e12_sq = (n2[0] - n1[0]).powi(2) + (n2[1] - n1[1]).powi(2) + (n2[2] - n1[2]).powi(2);
            let e20_sq = (n0[0] - n2[0]).powi(2) + (n0[1] - n2[1]).powi(2) + (n0[2] - n2[2]).powi(2);

            if e01_sq > l_max_sq * 0.92 || e12_sq > l_max_sq * 0.92 || e20_sq > l_max_sq * 0.92 {
                return None;
            }

            let new_nx = (n1[1] - n0[1]) * (n2[2] - n0[2]) - (n1[2] - n0[2]) * (n2[1] - n0[1]);
            let new_ny = (n1[2] - n0[2]) * (n2[0] - n0[0]) - (n1[0] - n0[0]) * (n2[2] - n0[2]);
            let new_nz = (n1[0] - n0[0]) * (n2[1] - n0[1]) - (n1[1] - n0[1]) * (n2[0] - n0[0]);
            let new_len = (new_nx * new_nx + new_ny * new_ny + new_nz * new_nz).sqrt();

            if new_len < 1e-16 {
                return None;
            }
            if old_len > 1e-16 {
                let dot = (old_nx * new_nx + old_ny * new_ny + old_nz * new_nz) / (old_len * new_len);
                if dot < 0.45 {
                    return None;
                }
            }
        }

        self.remove_tri(del_t0);
        self.remove_tri(del_t1);
        self.pos[u] = [tx, ty, tz];

        let v_tris_snapshot = self.vert_tris[v].clone();
        for t_id in v_tris_snapshot {
            if !self.tri_active[t_id] {
                continue;
            }
            let tri = self.tris[t_id];
            let p0 = if tri[0] == v { u } else { tri[0] };
            let p1 = if tri[1] == v { u } else { tri[1] };
            let p2 = if tri[2] == v { u } else { tri[2] };
            self.remove_tri(t_id);
            if p0 != p1 && p1 != p2 && p2 != p0 {
                self.add_tri(p0, p1, p2);
            }
        }

        if let Some(weights) = vertex_weights.as_deref_mut() {
            let wu = weights.get(&u).copied();
            let wv = weights.get(&v).copied();
            if wu.is_some() || wv.is_some() {
                let w_merged = 0.5 * (wu.unwrap_or(0.0) + wv.unwrap_or(0.0));
                if w_merged > 1e-6 {
                    weights.insert(u, w_merged);
                } else {
                    weights.remove(&u);
                }
            }
            weights.remove(&v);
        }
        if let Some(branches) = vertex_branches.as_deref_mut() {
            let bu = branches.get(&u).copied();
            let bv = branches.get(&v).copied();
            if bu.is_none() {
                if let Some(b_v) = bv {
                    branches.insert(u, b_v);
                }
            }
            branches.remove(&v);
        }

        self.free_vert(v);
        if self.grid_cells.is_some() {
            self.update_vertices_in_grid(&[u]);
        }
        self.topology_modified = true;
        Some(u)
    }

    fn tri_quality(&self, i0: usize, i1: usize, i2: usize) -> TriQuality {
        let a = self.pos[i0];
        let b = self.pos[i1];
        let c = self.pos[i2];

        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let bc = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
        let ca = [a[0] - c[0], a[1] - c[1], a[2] - c[2]];

        let l0 = (ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]).sqrt();
        let l1 = (bc[0] * bc[0] + bc[1] * bc[1] + bc[2] * bc[2]).sqrt();
        let l2 = (ca[0] * ca[0] + ca[1] * ca[1] + ca[2] * ca[2]).sqrt();
        if l0 < 1e-12 || l1 < 1e-12 || l2 < 1e-12 {
            return TriQuality { min_angle_rad: 0.0, nx: 0.0, ny: 0.0, nz: 0.0, area2: 0.0 };
        }

        let ac = [-ca[0], -ca[1], -ca[2]];
        let crx = ab[1] * ac[2] - ab[2] * ac[1];
        let cry = ab[2] * ac[0] - ab[0] * ac[2];
        let crz = ab[0] * ac[1] - ab[1] * ac[0];
        let area2 = (crx * crx + cry * cry + crz * crz).sqrt();
        if area2 < 1e-16 {
            return TriQuality { min_angle_rad: 0.0, nx: 0.0, ny: 0.0, nz: 0.0, area2: 0.0 };
        }

        let cos0 = ((l0 * l0 + l2 * l2 - l1 * l1) / (2.0 * l0 * l2)).clamp(-1.0, 1.0);
        let cos1 = ((l0 * l0 + l1 * l1 - l2 * l2) / (2.0 * l0 * l1)).clamp(-1.0, 1.0);
        let cos2 = ((l1 * l1 + l2 * l2 - l0 * l0) / (2.0 * l1 * l2)).clamp(-1.0, 1.0);
        let min_angle_rad = cos0.acos().min(cos1.acos()).min(cos2.acos());

        TriQuality {
            min_angle_rad,
            nx: crx / area2,
            ny: cry / area2,
            nz: crz / area2,
            area2,
        }
    }

    /// Flips interior manifold edge `(u, v)` -> `(a, b)` if it strictly improves minimum triangle angle without folding.
    pub fn flip_edge(&mut self, u: usize, v: usize, max_diag_sq: f64) -> bool {
        if u >= self.vert_active.len()
            || v >= self.vert_active.len()
            || !self.vert_active[u]
            || !self.vert_active[v]
            || u == v
        {
            return false;
        }
        let adj = self.find_edge_tris(u, v);
        if adj.len() != 2 || adj[0].is_forward == adj[1].is_forward {
            return false;
        }

        let (fwd, rev) = if adj[0].is_forward {
            (adj[0], adj[1])
        } else {
            (adj[1], adj[0])
        };
        let a = fwd.opp;
        let b = rev.opp;
        if a == b || !self.vert_active[a] || !self.vert_active[b] {
            return false;
        }

        if !self.find_edge_tris(a, b).is_empty() {
            return false;
        }
        if self.edge_dist_sq(a, b) > max_diag_sq {
            return false;
        }
        if self.vert_tris[u].len() <= 3 || self.vert_tris[v].len() <= 3 {
            return false;
        }

        let q_old1 = self.tri_quality(u, v, a);
        let q_old2 = self.tri_quality(v, u, b);
        if q_old1.area2 < 1e-16 || q_old2.area2 < 1e-16 {
            return false;
        }

        let min_old = q_old1.min_angle_rad.min(q_old2.min_angle_rad);
        let old_dihedral = q_old1.nx * q_old2.nx + q_old1.ny * q_old2.ny + q_old1.nz * q_old2.nz;
        let dihedral_floor = if min_old < 0.087 { 0.15 } else { 0.35 };
        if old_dihedral < dihedral_floor {
            return false;
        }

        let q_new1 = self.tri_quality(a, b, v);
        let q_new2 = self.tri_quality(b, a, u);
        if q_new1.area2 < 1e-16 || q_new2.area2 < 1e-16 {
            return false;
        }

        let avg_old_nx = q_old1.nx + q_old2.nx;
        let avg_old_ny = q_old1.ny + q_old2.ny;
        let avg_old_nz = q_old1.nz + q_old2.nz;
        if q_new1.nx * avg_old_nx + q_new1.ny * avg_old_ny + q_new1.nz * avg_old_nz < dihedral_floor
            || q_new2.nx * avg_old_nx + q_new2.ny * avg_old_ny + q_new2.nz * avg_old_nz < dihedral_floor
        {
            return false;
        }

        let min_new = q_new1.min_angle_rad.min(q_new2.min_angle_rad);
        if min_new <= min_old + 0.025 {
            return false;
        }

        self.remove_tri(fwd.tri_id);
        self.remove_tri(rev.tri_id);
        self.add_tri(a, b, v);
        self.add_tri(b, a, u);
        self.topology_modified = true;
        true
    }

    fn collect_local_edges(&self, seed_vertices: &HashSet<usize>) -> Vec<(usize, usize)> {
        let mut seen = HashSet::new();
        let mut edges = Vec::new();
        for &v in seed_vertices {
            if v >= self.vert_active.len() || !self.vert_active[v] {
                continue;
            }
            for &t_id in &self.vert_tris[v] {
                if !self.tri_active[t_id] {
                    continue;
                }
                let [a, b, c] = self.tris[t_id];
                for (p, q) in [(a, b), (b, c), (c, a)] {
                    let (u, w) = if p < q { (p, q) } else { (q, p) };
                    if seen.insert(pack_edge_key(u, w)) {
                        edges.push((u, w));
                    }
                }
            }
        }
        edges
    }

    /// Runs one adaptive local Dyntopo remeshing pass over `region_vertices` (+ newly created midpoints).
    pub fn remesh_local_region(
        &mut self,
        region_vertices: &mut HashSet<usize>,
        params: &DyntopoRemeshParams,
        vertex_weights: &mut Option<&mut HashMap<usize, f64>>,
        vertex_branches: &mut Option<&mut HashMap<usize, usize>>,
    ) -> DyntopoPassStats {
        if region_vertices.is_empty() {
            return DyntopoPassStats {
                splits: 0,
                collapses: 0,
                flips: 0,
                active_triangles: self.active_tri_count,
                active_vertices: self.active_vert_count,
            };
        }

        let target_edge_m = params.target_edge_m.max(0.00025);
        let split_factor = params.split_factor.max(1.25);
        let collapse_factor = params.collapse_factor.clamp(0.2, 0.65);

        let l_max = target_edge_m * split_factor;
        let l_min = target_edge_m * collapse_factor;
        let l_max_sq = l_max * l_max;
        let l_min_sq = l_min * l_min;

        let mut active_region: HashSet<usize> = region_vertices.clone();
        for &v in region_vertices.iter() {
            if v < self.vert_active.len() && self.vert_active[v] {
                for nb in self.get_neighbors(v) {
                    active_region.insert(nb);
                }
            }
        }

        // 1. Longest-edge-first splitting (up to 5 rounds)
        let mut total_splits = 0usize;
        for _round in 0..5 {
            if self.active_tri_count >= params.max_triangles
                || total_splits >= params.max_splits_per_pass
            {
                break;
            }
            let edges = self.collect_local_edges(region_vertices);
            let mut long_edges: Vec<(usize, usize, f64)> = Vec::new();
            for (u, v) in edges {
                if !region_vertices.contains(&u) && !region_vertices.contains(&v) {
                    continue;
                }
                let len_sq = self.edge_dist_sq(u, v);
                if len_sq > l_max_sq {
                    long_edges.push((u, v, len_sq));
                }
            }
            if long_edges.is_empty() {
                break;
            }
            long_edges.sort_by(|a, b| b.2.total_cmp(&a.2));
            let mut round_splits = 0usize;
            for (u, v, _) in long_edges {
                if self.active_tri_count >= params.max_triangles
                    || total_splits >= params.max_splits_per_pass
                {
                    break;
                }
                if self.edge_dist_sq(u, v) <= l_max_sq {
                    continue;
                }
                if let Some(m) = self.split_edge(u, v, params, vertex_weights, vertex_branches) {
                    region_vertices.insert(m);
                    active_region.insert(m);
                    total_splits += 1;
                    round_splits += 1;
                }
            }
            if round_splits == 0 {
                break;
            }
        }

        // 2. Shortest-edge-first collapsing (< L_min)
        let mut total_collapses = 0usize;
        let edges_for_collapse = self.collect_local_edges(region_vertices);
        let mut short_edges: Vec<(usize, usize, f64)> = Vec::new();
        for (u, v) in edges_for_collapse {
            if !region_vertices.contains(&u) && !region_vertices.contains(&v) {
                continue;
            }
            let len_sq = self.edge_dist_sq(u, v);
            if len_sq < l_min_sq {
                short_edges.push((u, v, len_sq));
            }
        }
        short_edges.sort_by(|a, b| a.2.total_cmp(&b.2));

        for (u, v, _) in short_edges {
            if total_collapses >= params.max_collapses_per_pass || self.active_tri_count <= 32 {
                break;
            }
            if !self.vert_active[u] || !self.vert_active[v] {
                continue;
            }
            if self.edge_dist_sq(u, v) >= l_min_sq {
                continue;
            }
            if let Some(kept) =
                self.collapse_edge(u, v, l_max_sq, params, vertex_weights, vertex_branches)
            {
                active_region.insert(kept);
                total_collapses += 1;
            }
        }

        // 3. Delaunay / min-angle edge flipping
        let mut total_flips = 0usize;
        let max_diag_sq = l_max_sq * 1.25;
        for _pass in 0..4 {
            let edges = self.collect_local_edges(&active_region);
            let mut pass_flips = 0usize;
            for (u, v) in edges {
                if !self.vert_active[u] || !self.vert_active[v] {
                    continue;
                }
                if self.flip_edge(u, v, max_diag_sq) {
                    pass_flips += 1;
                    total_flips += 1;
                }
            }
            if pass_flips == 0 {
                break;
            }
        }

        // 4. Local tangential relaxation
        let relax_strength = params.relax_strength.clamp(0.0, 0.45);
        if relax_strength > 1e-4 {
            let active_list: Vec<usize> = active_region.iter().copied().collect();
            self.recompute_normals(Some(&active_list));
            let relax_candidates: Vec<usize> = region_vertices
                .iter()
                .copied()
                .filter(|&v| v < self.vert_active.len() && self.vert_active[v])
                .collect();
            let mut next_offsets: Vec<(usize, [f64; 3])> = Vec::with_capacity(relax_candidates.len());

            for v in relax_candidates {
                let nbrs = self.get_neighbors(v);
                if nbrs.len() < 3 {
                    continue;
                }
                let mut cx = 0.0;
                let mut cy = 0.0;
                let mut cz = 0.0;
                for &nb in &nbrs {
                    cx += self.pos[nb][0];
                    cy += self.pos[nb][1];
                    cz += self.pos[nb][2];
                }
                let inv = 1.0 / (nbrs.len() as f64);
                let dx = cx * inv - self.pos[v][0];
                let dy = cy * inv - self.pos[v][1];
                let dz = cz * inv - self.pos[v][2];

                let [nx, ny, nz] = self.norm[v];
                let dot_n = dx * nx + dy * ny + dz * nz;

                let mut tx = (dx - dot_n * nx) * relax_strength;
                let mut ty = (dy - dot_n * ny) * relax_strength;
                let mut tz = (dz - dot_n * nz) * relax_strength;

                if params.symmetry_x && self.pos[v][0].abs() < SYM_PLANE_EPS {
                    tx = 0.0;
                }
                if params.symmetry_y && self.pos[v][1].abs() < SYM_PLANE_EPS {
                    ty = 0.0;
                }
                if params.symmetry_z && self.pos[v][2].abs() < SYM_PLANE_EPS {
                    tz = 0.0;
                }

                next_offsets.push((v, [tx, ty, tz]));
            }

            for (v, [ox, oy, oz]) in next_offsets {
                self.pos[v][0] += ox;
                self.pos[v][1] += oy;
                self.pos[v][2] += oz;
            }
        }

        // 5. Refresh smooth normals on affected region + 1-ring & sync spatial grid
        let active_list: Vec<usize> = active_region.iter().copied().collect();
        self.recompute_normals(Some(&active_list));
        if self.grid_cells.is_some() {
            self.update_vertices_in_grid(&active_list);
        }

        DyntopoPassStats {
            splits: total_splits,
            collapses: total_collapses,
            flips: total_flips,
            active_triangles: self.active_tri_count,
            active_vertices: self.active_vert_count,
        }
    }

    /// Exports compacted active vertices and triangle indices.
    pub fn export_compact_buffers(&self) -> (Vec<Vertex>, Vec<[u32; 3]>) {
        let mut old_to_compact = vec![None; self.vert_active.len()];
        let mut vertices = Vec::with_capacity(self.active_vert_count);

        for (v, slot) in old_to_compact.iter_mut().enumerate() {
            if self.vert_active[v] {
                *slot = Some(vertices.len() as u32);
                vertices.push(Vertex::new(self.pos[v], self.norm[v]));
            }
        }

        let mut indices = Vec::with_capacity(self.active_tri_count);
        for t in 0..self.tri_active.len() {
            if !self.tri_active[t] {
                continue;
            }
            let [a, b, c] = self.tris[t];
            if let (Some(ca), Some(cb), Some(cc)) =
                (old_to_compact[a], old_to_compact[b], old_to_compact[c])
            {
                if ca != cb && cb != cc && cc != ca {
                    indices.push([ca, cb, cc]);
                }
            }
        }

        (vertices, indices)
    }

    /// Converts the dynamic mesh into a compacted, tagged [`TriangleMesh`].
    pub fn to_triangle_mesh(&self) -> TriangleMesh {
        let (vertices, indices) = self.export_compact_buffers();
        let face_ids = vec![1u32; indices.len()];
        let faces = vec![FaceInfo::new_descriptor(
            1,
            "sculpt_surface",
            vec!["surface".to_string(), "sculpt_surface".to_string()],
            FaceKind::Other,
            [0.0, 0.0, 1.0],
            None,
        )];
        TriangleMesh::with_faces(vertices, indices, face_ids, faces)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sculpt::create_sculpt_clay_sphere;

    #[test]
    fn test_dyntopo_split_collapse_flip_preserves_manifoldness() {
        let sphere = create_sculpt_clay_sphere(0.036, 2);
        let pos: Vec<[f64; 3]> = sphere.vertices.iter().map(|v| v.position).collect();
        let norm: Vec<[f64; 3]> = sphere.vertices.iter().map(|v| v.normal).collect();
        let tris: Vec<[usize; 3]> = sphere
            .indices
            .iter()
            .map(|t| [t[0] as usize, t[1] as usize, t[2] as usize])
            .collect();

        let mut dyn_mesh = DynamicSculptMesh::new(pos, norm, tris);
        dyn_mesh.ensure_spatial_grid(0.005);
        let init_tris = dyn_mesh.active_triangle_count();

        let mut region: HashSet<usize> = HashSet::new();
        for (idx, p) in dyn_mesh.pos.iter().enumerate() {
            if p[2] > 0.015 {
                region.insert(idx);
            }
        }

        let params = DyntopoRemeshParams {
            target_edge_m: 0.0022,
            split_factor: 1.48,
            collapse_factor: 0.48,
            symmetry_x: false,
            symmetry_y: false,
            symmetry_z: false,
            max_triangles: 80_000,
            max_splits_per_pass: 800,
            max_collapses_per_pass: 500,
            relax_strength: 0.22,
        };
        let mut no_w: Option<&mut HashMap<usize, f64>> = None;
        let mut no_b: Option<&mut HashMap<usize, usize>> = None;
        let stats = dyn_mesh.remesh_local_region(&mut region, &params, &mut no_w, &mut no_b);

        assert!(stats.splits > 0, "Expected splits on coarse icosphere");
        assert!(dyn_mesh.active_triangle_count() > init_tris);

        let out = dyn_mesh.to_triangle_mesh();
        let report = crate::diagnostics::validate_mesh(&out, Some(0));
        assert!(report.topology.is_watertight, "Expected watertight after dyntopo");
        assert_eq!(report.topology.non_manifold_edges_count, 0, "Expected manifold after dyntopo");
        assert!(report.topology.orientation_consistent, "Expected outward consistent orientation");
    }
}
