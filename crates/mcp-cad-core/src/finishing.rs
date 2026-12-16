//! Solid finishing operations in Pure Rust:
//! - `fillet_mesh_edges`: constant-radius circular edge rounding (convex & concave)
//! - `chamfer_mesh_edges`: symmetric planar edge beveling (convex & concave)
//! - `shell_mesh_part`: uniform-thickness hollow shelling with open face selection

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

use nalgebra::{Matrix3, Vector3};
use serde::{Deserialize, Serialize};

use crate::csg::{csg_difference, csg_intersection, csg_union};
use crate::diagnostics::validate_mesh;
use crate::error::CadError;
use crate::primitives::push_quad_shortest_diag;
use crate::sketch::{
    create_extrude_sketch_resolved, signed_area_2d, DatumPlane, ExtrudeSketchParams, SketchPlane,
};
use crate::tessellation::TessellationSettings;
use crate::topology::{FaceInfo, FaceKind, TriangleMesh, Vertex};

const SHARP_DIHEDRAL_COS_THRESHOLD: f64 = 0.906_307_787_036_649_9; // cos(25 deg)
const EXPLICIT_FACE_PAIR_COS_THRESHOLD: f64 = 0.996_194_698_091_745_5; // cos(5 deg)
const CHAIN_ANGLE_TOL_DEG: f64 = 25.0;
const EXPLICIT_CHAIN_ANGLE_TOL_DEG: f64 = 45.0;
const CURVE_CHAIN_MIN_NORMAL_DOT: f64 = 0.65; // ~49.5 deg per facet for curvilinear chains

/// Constant or variable fillet radius profile parameterized over normalized chain arc length `s in [0.0, 1.0]` (`CAD-08`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FilletRadiusProfile {
    Constant {
        radius: f64,
    },
    Variable {
        radius_start: f64,
        radius_end: f64,
        #[serde(default)]
        points: Vec<[f64; 2]>,
    },
}

impl FilletRadiusProfile {
    pub fn from_params(
        radius: f64,
        radius_end: Option<f64>,
        points: &[[f64; 2]],
    ) -> Self {
        if !points.is_empty() {
            Self::Variable {
                radius_start: radius,
                radius_end: radius_end.unwrap_or(radius),
                points: points.to_vec(),
            }
        } else if let Some(end_r) = radius_end {
            if (end_r - radius).abs() > 1e-12 {
                Self::Variable {
                    radius_start: radius,
                    radius_end: end_r,
                    points: Vec::new(),
                }
            } else {
                Self::Constant { radius }
            }
        } else {
            Self::Constant { radius }
        }
    }

    pub fn is_constant(&self) -> bool {
        match self {
            Self::Constant { .. } => true,
            Self::Variable {
                radius_start,
                radius_end,
                points,
            } => points.is_empty() && (radius_end - radius_start).abs() <= 1e-12,
        }
    }

    pub fn nominal_radius(&self) -> f64 {
        match self {
            Self::Constant { radius } => *radius,
            Self::Variable {
                radius_start,
                radius_end,
                points,
            } => {
                if points.is_empty() {
                    0.5 * (radius_start + radius_end)
                } else {
                    points.iter().map(|p| p[1]).sum::<f64>() / (points.len() as f64)
                }
            }
        }
    }

    pub fn max_radius(&self) -> f64 {
        match self {
            Self::Constant { radius } => *radius,
            Self::Variable {
                radius_start,
                radius_end,
                points,
            } => {
                let mut m = radius_start.max(*radius_end);
                for p in points {
                    m = m.max(p[1]);
                }
                m
            }
        }
    }

    pub fn sample(&self, s: f64) -> f64 {
        let t = s.clamp(0.0, 1.0);
        match self {
            Self::Constant { radius } => *radius,
            Self::Variable {
                radius_start,
                radius_end,
                points,
            } => {
                if points.is_empty() {
                    radius_start + (radius_end - radius_start) * t
                } else {
                    let mut sorted = points.clone();
                    sorted.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal));
                    if t <= sorted[0][0] {
                        return sorted[0][1];
                    }
                    let last = sorted.len() - 1;
                    if t >= sorted[last][0] {
                        return sorted[last][1];
                    }
                    for w in sorted.windows(2) {
                        if t >= w[0][0] && t <= w[1][0] {
                            let span = (w[1][0] - w[0][0]).max(1e-12);
                            let u = (t - w[0][0]) / span;
                            return w[0][1] + (w[1][1] - w[0][1]) * u;
                        }
                    }
                    *radius_end
                }
            }
        }
    }

    pub fn validate(&self, max_allowed_m: f64, op_name: &str) -> Result<(), CadError> {
        let check_r = |r: f64, label: &str| -> Result<(), CadError> {
            if !r.is_finite() || r <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "{op_name} {label} must be finite and > 0, got {r}"
                )));
            }
            if r >= max_allowed_m {
                return Err(CadError::InvalidParameter(format!(
                    "{op_name} {label} ({r:.6} m) exceeds max_safe_radius (~{:.3} mm)",
                    max_allowed_m * 1000.0
                )));
            }
            Ok(())
        };
        match self {
            Self::Constant { radius } => check_r(*radius, "size")?,
            Self::Variable {
                radius_start,
                radius_end,
                points,
            } => {
                check_r(*radius_start, "radius_start")?;
                check_r(*radius_end, "radius_end")?;
                for (i, &[s, r]) in points.iter().enumerate() {
                    if !s.is_finite() || !(0.0..=1.0).contains(&s) {
                        return Err(CadError::InvalidParameter(format!(
                            "{op_name} radius_points[{i}] position s={s} must be in [0.0, 1.0]"
                        )));
                    }
                    check_r(r, &format!("radius_points[{i}]"))?;
                }
            }
        }
        Ok(())
    }
}

const ROLE_FINISHING_ACTIVE: &str = "__finishing_active__";
const ROLE_FINISHING_BACK: &str = "__finishing_back__";
const ROLE_FINISHING_CAP: &str = "__finishing_cap__";
const ROLE_SHELL_INNER: &str = "__shell_inner__";
const ROLE_SHELL_OPEN: &str = "__shell_open__";

#[inline]
fn clean_zero_vec3(v: [f64; 3]) -> [f64; 3] {
    [
        if v[0].abs() < 1e-15 { 0.0 } else { v[0] },
        if v[1].abs() < 1e-15 { 0.0 } else { v[1] },
        if v[2].abs() < 1e-15 { 0.0 } else { v[2] },
    ]
}

#[cfg(feature = "kernel_manifold")]
fn min_tri_angle_rad(p0: Vector3<f64>, p1: Vector3<f64>, p2: Vector3<f64>) -> f64 {
    let a = (p1 - p0).norm();
    let b = (p2 - p1).norm();
    let c = (p0 - p2).norm();
    if a <= 1e-15 || b <= 1e-15 || c <= 1e-15 {
        return 0.0;
    }
    let ca = ((a * a + c * c - b * b) / (2.0 * a * c)).clamp(-1.0, 1.0);
    let cb = ((a * a + b * b - c * c) / (2.0 * a * b)).clamp(-1.0, 1.0);
    let cc = ((b * b + c * c - a * a) / (2.0 * b * c)).clamp(-1.0, 1.0);
    ca.acos().min(cb.acos()).min(cc.acos())
}

#[cfg(feature = "kernel_manifold")]
fn refine_coplanar_slivers_preserving_arcs(
    positions: &mut Vec<Vector3<f64>>,
    tris: &mut Vec<[u32; 3]>,
    tri_fids: &mut Vec<u32>,
) {
    let min_allowed_rad = 5.0_f64.to_radians();
    let flip_coplanar_pass = |positions: &[Vector3<f64>],
                              tris: &mut Vec<[u32; 3]>,
                              tri_fids: &[u32]| {
        for _ in 0..4 {
            let mut edge_map: HashMap<(u32, u32), Vec<(usize, u32)>> =
                HashMap::with_capacity(tris.len() * 2);
            for (t_idx, tri) in tris.iter().enumerate() {
                for e in 0..3 {
                    let u = tri[e];
                    let v = tri[(e + 1) % 3];
                    let opp = tri[(e + 2) % 3];
                    let key = if u < v { (u, v) } else { (v, u) };
                    edge_map.entry(key).or_default().push((t_idx, opp));
                }
            }
            let mut flipped_any = false;
            let mut touched = vec![false; tris.len()];
            for ((u, v), inc) in edge_map {
                if inc.len() != 2 {
                    continue;
                }
                let (t0, w0) = inc[0];
                let (t1, w1) = inc[1];
                if touched[t0] || touched[t1] || w0 == w1 {
                    continue;
                }
                if tri_fids[t0] != tri_fids[t1] {
                    continue;
                }
                let a_tri = tris[t0];
                let b_tri = tris[t1];
                let n0 = (positions[a_tri[1] as usize] - positions[a_tri[0] as usize])
                    .cross(&(positions[a_tri[2] as usize] - positions[a_tri[0] as usize]));
                let n1 = (positions[b_tri[1] as usize] - positions[b_tri[0] as usize])
                    .cross(&(positions[b_tri[2] as usize] - positions[b_tri[0] as usize]));
                let len0 = n0.norm();
                let len1 = n1.norm();
                if len0 <= 1e-18 || len1 <= 1e-18 {
                    continue;
                }
                let un0 = n0 / len0;
                if un0.dot(&(n1 / len1)) < 0.9999 {
                    continue;
                }
                // Determine orientation of (u, v) in t0 so t0's directed edge is either u->v or v->u
                let (dir_u, dir_v) = if (a_tri[0] == u && a_tri[1] == v)
                    || (a_tri[1] == u && a_tri[2] == v)
                    || (a_tri[2] == u && a_tri[0] == v)
                {
                    (u, v)
                } else {
                    (v, u)
                };
                // New triangles after flipping shared edge (dir_u, dir_v) -> (w1, w0):
                let new_t0 = [dir_u, w1, w0];
                let new_t1 = [dir_v, w0, w1];
                let nn0 = (positions[new_t0[1] as usize] - positions[new_t0[0] as usize])
                    .cross(&(positions[new_t0[2] as usize] - positions[new_t0[0] as usize]));
                let nn1 = (positions[new_t1[1] as usize] - positions[new_t1[0] as usize])
                    .cross(&(positions[new_t1[2] as usize] - positions[new_t1[0] as usize]));
                if nn0.norm() <= 1e-18 || nn1.norm() <= 1e-18 {
                    continue;
                }
                if (nn0 / nn0.norm()).dot(&un0) < 0.9999 || (nn1 / nn1.norm()).dot(&un0) < 0.9999 {
                    continue;
                }
                let before_min = min_tri_angle_rad(
                    positions[a_tri[0] as usize],
                    positions[a_tri[1] as usize],
                    positions[a_tri[2] as usize],
                )
                .min(min_tri_angle_rad(
                    positions[b_tri[0] as usize],
                    positions[b_tri[1] as usize],
                    positions[b_tri[2] as usize],
                ));
                let after_min = min_tri_angle_rad(
                    positions[new_t0[0] as usize],
                    positions[new_t0[1] as usize],
                    positions[new_t0[2] as usize],
                )
                .min(min_tri_angle_rad(
                    positions[new_t1[0] as usize],
                    positions[new_t1[1] as usize],
                    positions[new_t1[2] as usize],
                ));
                if after_min > before_min + 1e-4 {
                    tris[t0] = new_t0;
                    tris[t1] = new_t1;
                    touched[t0] = true;
                    touched[t1] = true;
                    flipped_any = true;
                }
            }
            if !flipped_any {
                break;
            }
        }
    };

    flip_coplanar_pass(positions, tris, tri_fids);

    // Split longest edges of <5 deg triangles when shared across coplanar or straight planar boundaries
    for _pass in 0..5 {
        if tris.len() > 20_000 {
            break;
        }
        let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> =
            HashMap::with_capacity(tris.len() * 2);
        for (t_idx, tri) in tris.iter().enumerate() {
            for e in 0..3 {
                let u = tri[e];
                let v = tri[(e + 1) % 3];
                let key = if u < v { (u, v) } else { (v, u) };
                edge_to_tris.entry(key).or_default().push(t_idx);
            }
        }

        let mut split_edges: HashMap<(u32, u32), u32> = HashMap::new();
        for (t_idx, tri) in tris.iter().enumerate() {
            let p = [
                positions[tri[0] as usize],
                positions[tri[1] as usize],
                positions[tri[2] as usize],
            ];
            let min_ang = min_tri_angle_rad(p[0], p[1], p[2]);
            if min_ang >= min_allowed_rad {
                continue;
            }
            let lens = [
                (p[1] - p[0]).norm(),
                (p[2] - p[1]).norm(),
                (p[0] - p[2]).norm(),
            ];
            let min_len = lens[0].min(lens[1]).min(lens[2]);
            let mut best_e = 0usize;
            if lens[1] > lens[best_e] {
                best_e = 1;
            }
            if lens[2] > lens[best_e] {
                best_e = 2;
            }
            if lens[best_e] <= min_len * 2.5 {
                continue;
            }
            let u = tri[best_e];
            let v = tri[(best_e + 1) % 3];
            let key = if u < v { (u, v) } else { (v, u) };
            if split_edges.contains_key(&key) {
                continue;
            }
            let Some(inc) = edge_to_tris.get(&key) else {
                continue;
            };
            if inc.len() != 2 {
                continue;
            }
            let t_other = if inc[0] == t_idx { inc[1] } else { inc[0] };
            let other = tris[t_other];
            let n_this = (p[1] - p[0]).cross(&(p[2] - p[0]));
            let po = [
                positions[other[0] as usize],
                positions[other[1] as usize],
                positions[other[2] as usize],
            ];
            let n_other = (po[1] - po[0]).cross(&(po[2] - po[0]));
            if n_this.norm() <= 1e-18 || n_other.norm() <= 1e-18 {
                continue;
            }
            let coplanar = (n_this / n_this.norm()).dot(&(n_other / n_other.norm())) > 0.9999;
            // Only split coplanar diagonals or long straight crease edges (never short curved chords)
            if coplanar || lens[best_e] > min_len * 4.0 {
                let mid = (positions[key.0 as usize] + positions[key.1 as usize]) * 0.5;
                let mid_idx = positions.len() as u32;
                positions.push(mid);
                split_edges.insert(key, mid_idx);
            }
        }

        if split_edges.is_empty() {
            break;
        }

        let mut new_tris = Vec::with_capacity(tris.len() + split_edges.len() * 2);
        let mut new_fids = Vec::with_capacity(tris.len() + split_edges.len() * 2);
        for (tri, &fid) in tris.iter().zip(tri_fids.iter()) {
            let e_keys = [
                if tri[0] < tri[1] { (tri[0], tri[1]) } else { (tri[1], tri[0]) },
                if tri[1] < tri[2] { (tri[1], tri[2]) } else { (tri[2], tri[1]) },
                if tri[2] < tri[0] { (tri[2], tri[0]) } else { (tri[0], tri[2]) },
            ];
            let mids = [
                split_edges.get(&e_keys[0]).copied(),
                split_edges.get(&e_keys[1]).copied(),
                split_edges.get(&e_keys[2]).copied(),
            ];
            match mids {
                [None, None, None] => {
                    new_tris.push(*tri);
                    new_fids.push(fid);
                }
                [Some(m0), None, None] => {
                    new_tris.push([tri[0], m0, tri[2]]);
                    new_tris.push([m0, tri[1], tri[2]]);
                    new_fids.push(fid);
                    new_fids.push(fid);
                }
                [None, Some(m1), None] => {
                    new_tris.push([tri[0], tri[1], m1]);
                    new_tris.push([tri[0], m1, tri[2]]);
                    new_fids.push(fid);
                    new_fids.push(fid);
                }
                [None, None, Some(m2)] => {
                    new_tris.push([tri[0], tri[1], m2]);
                    new_tris.push([m2, tri[1], tri[2]]);
                    new_fids.push(fid);
                    new_fids.push(fid);
                }
                [Some(m0), Some(m1), None] => {
                    new_tris.push([m0, tri[1], m1]);
                    new_tris.push([tri[0], m0, m1]);
                    new_tris.push([tri[0], m1, tri[2]]);
                    new_fids.extend_from_slice(&[fid, fid, fid]);
                }
                [None, Some(m1), Some(m2)] => {
                    new_tris.push([m1, tri[2], m2]);
                    new_tris.push([tri[0], tri[1], m1]);
                    new_tris.push([tri[0], m1, m2]);
                    new_fids.extend_from_slice(&[fid, fid, fid]);
                }
                [Some(m0), None, Some(m2)] => {
                    new_tris.push([tri[0], m0, m2]);
                    new_tris.push([m0, tri[1], tri[2]]);
                    new_tris.push([m0, tri[2], m2]);
                    new_fids.extend_from_slice(&[fid, fid, fid]);
                }
                [Some(m0), Some(m1), Some(m2)] => {
                    new_tris.push([tri[0], m0, m2]);
                    new_tris.push([m0, tri[1], m1]);
                    new_tris.push([m2, m1, tri[2]]);
                    new_tris.push([m0, m1, m2]);
                    new_fids.extend_from_slice(&[fid, fid, fid, fid]);
                }
            }
        }
        *tris = new_tris;
        *tri_fids = new_fids;
        flip_coplanar_pass(positions, tris, tri_fids);
    }
}

#[cfg(feature = "kernel_manifold")]
fn emit_crease_split_mesh(
    positions: &[Vector3<f64>],
    tris: &[[u32; 3]],
    tri_fids: &[u32],
    faces: Vec<FaceInfo>,
    flat_crease_deg: f64,
) -> TriangleMesh {
    let cos_thresh = flat_crease_deg.clamp(0.1, 179.9).to_radians().cos();
    let mut vert_clusters: Vec<Vec<(Vector3<f64>, Vector3<f64>)>> =
        vec![Vec::new(); positions.len()];
    let mut tri_corner_clusters: Vec<(usize, [usize; 3])> = Vec::with_capacity(tris.len());

    for (t_idx, &tri) in tris.iter().enumerate() {
        let p0 = positions[tri[0] as usize];
        let p1 = positions[tri[1] as usize];
        let p2 = positions[tri[2] as usize];
        let e01 = p1 - p0;
        let e12 = p2 - p1;
        let e20 = p0 - p2;
        let cross = e01.cross(&(-e20));
        let cross_norm = cross.norm();
        if cross_norm <= 1e-18 {
            continue;
        }
        let unit_n = cross / cross_norm;
        let l01 = e01.norm();
        let l12 = e12.norm();
        let l20 = e20.norm();
        let a0 = ((-e20).dot(&e01) / (l20 * l01).max(1e-30)).clamp(-1.0, 1.0).acos().max(1e-6);
        let a1 = ((-e01).dot(&e12) / (l01 * l12).max(1e-30)).clamp(-1.0, 1.0).acos().max(1e-6);
        let a2 = ((-e12).dot(&e20) / (l12 * l20).max(1e-30)).clamp(-1.0, 1.0).acos().max(1e-6);

        let mut c_ids = [0usize; 3];
        for (slot, &(vi, angle)) in [(tri[0] as usize, a0), (tri[1] as usize, a1), (tri[2] as usize, a2)]
            .iter()
            .enumerate()
        {
            let clusters = &mut vert_clusters[vi];
            let mut matched = None;
            for (c_idx, (rep_dir, accum)) in clusters.iter_mut().enumerate() {
                if rep_dir.dot(&unit_n) >= cos_thresh {
                    *accum += unit_n * angle;
                    let n_len = accum.norm();
                    if n_len > 1e-12 {
                        *rep_dir = *accum / n_len;
                    }
                    matched = Some(c_idx);
                    break;
                }
            }
            c_ids[slot] = match matched {
                Some(idx) => idx,
                None => {
                    let idx = clusters.len();
                    clusters.push((unit_n, unit_n * angle));
                    idx
                }
            };
        }
        tri_corner_clusters.push((t_idx, c_ids));
    }

    let mut vert_cluster_to_out: Vec<Vec<u32>> = Vec::with_capacity(positions.len());
    let mut vertices: Vec<Vertex> = Vec::with_capacity(positions.len());
    for (vi, clusters) in vert_clusters.iter().enumerate() {
        let p = positions[vi];
        let mut mapped = Vec::with_capacity(clusters.len());
        for &(rep_dir, accum) in clusters {
            let n_len = accum.norm();
            let n = if n_len > 1e-12 { accum / n_len } else { rep_dir };
            let out_idx = vertices.len() as u32;
            vertices.push(Vertex::new([p.x, p.y, p.z], clean_zero_vec3([n.x, n.y, n.z])));
            mapped.push(out_idx);
        }
        vert_cluster_to_out.push(mapped);
    }

    let mut indices = Vec::with_capacity(tri_corner_clusters.len());
    let mut face_ids = Vec::with_capacity(tri_corner_clusters.len());
    for (t_idx, c_ids) in tri_corner_clusters {
        let tri = tris[t_idx];
        indices.push([
            vert_cluster_to_out[tri[0] as usize][c_ids[0]],
            vert_cluster_to_out[tri[1] as usize][c_ids[1]],
            vert_cluster_to_out[tri[2] as usize][c_ids[2]],
        ]);
        face_ids.push(tri_fids[t_idx]);
    }

    TriangleMesh::with_faces(vertices, indices, face_ids, faces)
}

#[cfg(feature = "kernel_manifold")]
fn boolean_preserving_arcs(
    a: &TriangleMesh,
    b: &TriangleMesh,
    is_difference: bool,
) -> Result<TriangleMesh, CadError> {
    use crate::manifold_adapter::{triangle_mesh_to_manifold, DEFAULT_FLAT_CREASE_DEG};
    use manifold_rust::types::{Error as ManifoldError, MeshGLP, OpType};

    let mut face_registry: Vec<FaceInfo> = Vec::with_capacity(a.faces.len() + b.faces.len());
    let (m_a, _orig_a) = triangle_mesh_to_manifold(a, &mut face_registry)?;
    let max_a_id = face_registry.iter().map(|f| f.id).max().unwrap_or(0);
    let (m_b, _orig_b) = triangle_mesh_to_manifold(b, &mut face_registry)?;

    let op = if is_difference {
        OpType::Subtract
    } else {
        OpType::Add
    };
    let m_res = m_a.boolean(&m_b, op);
    if m_res.status() != ManifoldError::NoError || m_res.is_empty() {
        return Err(CadError::CsgError(format!(
            "Manifold boolean failed during edge finishing: status={}",
            m_res.status()
        )));
    }

    let mgl: MeshGLP<f64, u32> = m_res.get_mesh_glp(-1);
    let num_vert = mgl.num_vert();
    let num_tri = mgl.num_tri();
    if num_vert < 4 || num_tri < 4 {
        return Err(CadError::CsgError(
            "Manifold boolean produced empty mesh".to_string(),
        ));
    }

    let mut positions = Vec::with_capacity(num_vert);
    for i in 0..num_vert {
        let p = mgl.get_vert_pos(i);
        positions.push(Vector3::new(p[0], p[1], p[2]));
    }
    let mut tris = Vec::with_capacity(num_tri);
    let mut tri_fids = Vec::with_capacity(num_tri);
    for t in 0..num_tri {
        tris.push(mgl.get_tri_verts(t));
        tri_fids.push(mgl.face_id.get(t).copied().unwrap_or(0));
    }

    if is_difference {
        for f in &mut face_registry {
            if f.id > max_a_id && f.kind == FaceKind::Plane {
                f.normal_or_axis = [
                    -f.normal_or_axis[0],
                    -f.normal_or_axis[1],
                    -f.normal_or_axis[2],
                ];
            }
        }
    }

    refine_coplanar_slivers_preserving_arcs(&mut positions, &mut tris, &mut tri_fids);
    Ok(emit_crease_split_mesh(
        &positions,
        &tris,
        &tri_fids,
        face_registry,
        DEFAULT_FLAT_CREASE_DEG,
    ))
}

struct WeldedSolid {
    positions: Vec<Vector3<f64>>,
    tris: Vec<[u32; 3]>,
    tri_normals: Vec<Vector3<f64>>,
    tri_face_ids: Vec<u32>,
    diag: f64,
    weld_eps: f64,
}

fn weld_solid_mesh(mesh: &TriangleMesh) -> Result<WeldedSolid, CadError> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(CadError::EvaluationError(
            "Cannot apply finishing operation to an empty mesh".to_string(),
        ));
    }

    let dims = mesh.bounding_box().dimensions();
    let diag = (dims[0] * dims[0] + dims[1] * dims[1] + dims[2] * dims[2])
        .sqrt()
        .max(1e-6);
    let weld_eps = (diag * 1e-7).max(1e-12);
    let weld_scale = 1.0 / weld_eps;
    let weld_eps_sq = weld_eps * weld_eps;

    let mut cell_to_welded: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(mesh.vertices.len());
    let mut positions: Vec<Vector3<f64>> = Vec::with_capacity(mesh.vertices.len());
    let mut vertex_to_welded: Vec<u32> = Vec::with_capacity(mesh.vertices.len());

    for v in &mesh.vertices {
        let p = v.pos_vec();
        let base = [
            (p.x * weld_scale).round() as i64,
            (p.y * weld_scale).round() as i64,
            (p.z * weld_scale).round() as i64,
        ];
        let mut found = None;
        'search: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let key = [base[0] + dx, base[1] + dy, base[2] + dz];
                    if let Some(cands) = cell_to_welded.get(&key) {
                        for &c in cands {
                            if (positions[c as usize] - p).norm_squared() <= weld_eps_sq {
                                found = Some(c);
                                break 'search;
                            }
                        }
                    }
                }
            }
        }
        let wid = match found {
            Some(c) => c,
            None => {
                let idx = positions.len() as u32;
                positions.push(p);
                cell_to_welded.entry(base).or_default().push(idx);
                idx
            }
        };
        vertex_to_welded.push(wid);
    }

    let has_face_ids = mesh.face_ids.len() == mesh.indices.len();
    let mut tris = Vec::with_capacity(mesh.indices.len());
    let mut tri_normals = Vec::with_capacity(mesh.indices.len());
    let mut tri_face_ids = Vec::with_capacity(mesh.indices.len());

    for (t_idx, tri) in mesh.indices.iter().enumerate() {
        let a = vertex_to_welded[tri[0] as usize];
        let b = vertex_to_welded[tri[1] as usize];
        let c = vertex_to_welded[tri[2] as usize];
        if a == b || b == c || c == a {
            continue;
        }
        let pa = positions[a as usize];
        let pb = positions[b as usize];
        let pc = positions[c as usize];
        let cross = (pb - pa).cross(&(pc - pa));
        let norm = cross.norm();
        if norm <= 1e-18 {
            continue;
        }
        tris.push([a, b, c]);
        tri_normals.push(cross / norm);
        tri_face_ids.push(if has_face_ids { mesh.face_ids[t_idx] } else { 0 });
    }

    if tris.len() < 4 || positions.len() < 4 {
        return Err(CadError::EvaluationError(
            "Mesh has fewer than 4 valid triangles/vertices".to_string(),
        ));
    }

    Ok(WeldedSolid {
        positions,
        tris,
        tri_normals,
        tri_face_ids,
        diag,
        weld_eps,
    })
}

fn face_matches_selector(face: &FaceInfo, selector: &str) -> bool {
    let target = selector.trim();
    if target.is_empty() {
        return false;
    }
    if let Some(prefix) = target.strip_suffix('*') {
        return face.name.starts_with(prefix)
            || face.role.starts_with(prefix)
            || face.aliases.iter().any(|a| a.starts_with(prefix));
    }
    if face.name == target || face.role == target || face.aliases.iter().any(|a| a == target) {
        return true;
    }
    face.name.eq_ignore_ascii_case(target)
        || face.role.eq_ignore_ascii_case(target)
        || face
            .aliases
            .iter()
            .any(|a| a.eq_ignore_ascii_case(target))
}

fn resolve_matching_face_ids(mesh: &TriangleMesh, selector: &str) -> Result<HashSet<u32>, CadError> {
    let trimmed = selector.trim();
    if trimmed.is_empty() {
        return Err(CadError::InvalidParameter(
            "Face selector cannot be empty".to_string(),
        ));
    }
    let matched: HashSet<u32> = mesh
        .faces
        .iter()
        .filter(|f| face_matches_selector(f, trimmed))
        .map(|f| f.id)
        .collect();
    if matched.is_empty() {
        let available: Vec<&str> = mesh.faces.iter().map(|f| f.name.as_str()).collect();
        return Err(CadError::InvalidParameter(format!(
            "Face '{trimmed}' not found in mesh. Available faces: [{}]",
            available.join(", ")
        )));
    }
    Ok(matched)
}

#[derive(Clone, Copy)]
struct EdgeHalfData {
    n0: Vector3<f64>,
    d0: Vector3<f64>,
    n1: Vector3<f64>,
    d1: Vector3<f64>,
    theta: f64,
    is_convex: bool,
}

#[derive(Clone)]
struct SelectedEdge {
    u: u32,
    v: u32,
    data: EdgeHalfData,
}

impl SelectedEdge {
    fn flipped(&self) -> Self {
        Self {
            u: self.v,
            v: self.u,
            data: self.data,
        }
    }
}

fn opp_vertex_of_tri(tri: [u32; 3], u: u32, v: u32) -> Option<u32> {
    tri.iter().copied().find(|&x| x != u && x != v)
}

fn inward_face_perp(
    edge_origin: Vector3<f64>,
    edge_dir: Vector3<f64>,
    opp_pos: Vector3<f64>,
) -> Option<Vector3<f64>> {
    let rel = opp_pos - edge_origin;
    let perp = rel - edge_dir * rel.dot(&edge_dir);
    let len = perp.norm();
    if len <= 1e-15 {
        None
    } else {
        Some(perp / len)
    }
}

fn classify_shared_edge(
    solid: &WeldedSolid,
    u: u32,
    v: u32,
    t0: usize,
    t1: usize,
) -> Option<EdgeHalfData> {
    let p_u = solid.positions[u as usize];
    let p_v = solid.positions[v as usize];
    let edge_vec = p_v - p_u;
    let edge_len = edge_vec.norm();
    if edge_len <= 1e-15 {
        return None;
    }
    let edge_dir = edge_vec / edge_len;

    let opp0 = opp_vertex_of_tri(solid.tris[t0], u, v)?;
    let opp1 = opp_vertex_of_tri(solid.tris[t1], u, v)?;

    let n0 = solid.tri_normals[t0];
    let n1 = solid.tri_normals[t1];
    let d0 = inward_face_perp(p_u, edge_dir, solid.positions[opp0 as usize])?;
    let d1 = inward_face_perp(p_u, edge_dir, solid.positions[opp1 as usize])?;

    let convexity_score = n0.dot(&d1) + n1.dot(&d0);
    if convexity_score.abs() <= 1e-6 {
        return None;
    }
    let is_convex = convexity_score < 0.0;
    let theta = d0
        .dot(&d1)
        .clamp(-1.0, 1.0)
        .acos()
        .clamp(0.05, PI - 0.05);

    Some(EdgeHalfData {
        n0,
        d0,
        n1,
        d1,
        theta,
        is_convex,
    })
}

fn collect_selected_edges(
    mesh: &TriangleMesh,
    solid: &WeldedSolid,
    face_a: Option<&str>,
    face_b: Option<&str>,
) -> Result<(Vec<SelectedEdge>, Vec<Vec<usize>>), CadError> {
    let set_a = match face_a.map(str::trim).filter(|s| !s.is_empty()) {
        Some(sel) => Some(resolve_matching_face_ids(mesh, sel)?),
        None => None,
    };
    let set_b = match face_b.map(str::trim).filter(|s| !s.is_empty()) {
        Some(sel) => Some(resolve_matching_face_ids(mesh, sel)?),
        None => None,
    };

    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> =
        HashMap::with_capacity(solid.tris.len() * 2);
    let mut vert_to_tris: Vec<Vec<usize>> = vec![Vec::new(); solid.positions.len()];

    for (t_idx, tri) in solid.tris.iter().enumerate() {
        for &vid in tri {
            vert_to_tris[vid as usize].push(t_idx);
        }
        for e in 0..3 {
            let a = tri[e];
            let b = tri[(e + 1) % 3];
            let key = if a < b { (a, b) } else { (b, a) };
            edge_to_tris.entry(key).or_default().push(t_idx);
        }
    }

    let mut boundary_count = 0usize;
    let mut non_manifold_count = 0usize;
    for tris_on_edge in edge_to_tris.values() {
        if tris_on_edge.len() == 1 {
            boundary_count += 1;
        } else if tris_on_edge.len() > 2 {
            non_manifold_count += 1;
        }
    }
    if boundary_count > 0 || non_manifold_count > 0 {
        return Err(CadError::CsgError(format!(
            "Mesh must be a closed watertight manifold for edge finishing (boundary_edges={boundary_count}, non_manifold_edges={non_manifold_count})"
        )));
    }

    let mut selected = Vec::new();
    let mut keys: Vec<(u32, u32)> = edge_to_tris.keys().copied().collect();
    keys.sort_unstable();

    for (u, v) in keys {
        let tris_on_edge = &edge_to_tris[&(u, v)];
        let t0 = tris_on_edge[0];
        let t1 = tris_on_edge[1];
        let f0 = solid.tri_face_ids[t0];
        let f1 = solid.tri_face_ids[t1];

        let dot_n = solid.tri_normals[t0].dot(&solid.tri_normals[t1]);
        let matches = match (&set_a, &set_b) {
            (Some(sa), Some(sb)) => {
                let face_pair_ok = (sa.contains(&f0) && sb.contains(&f1))
                    || (sa.contains(&f1) && sb.contains(&f0));
                let diff_faces = f0 != f1 || (f0 == 0 && f1 == 0);
                face_pair_ok && diff_faces && dot_n < EXPLICIT_FACE_PAIR_COS_THRESHOLD
            }
            (Some(s), None) | (None, Some(s)) => {
                let has_face = s.contains(&f0) || s.contains(&f1);
                let crosses_face = f0 != f1 || dot_n < SHARP_DIHEDRAL_COS_THRESHOLD;
                has_face && crosses_face && dot_n < SHARP_DIHEDRAL_COS_THRESHOLD
            }
            (None, None) => dot_n < SHARP_DIHEDRAL_COS_THRESHOLD,
        };

        if !matches {
            continue;
        }

        if let Some(mut data) = classify_shared_edge(solid, u, v, t0, t1) {
            // If set_a was specified (and set_b omitted or distinct), prefer keeping set_a on side 0
            if let Some(ref sa) = set_a {
                if !sa.contains(&f0) && sa.contains(&f1) {
                    std::mem::swap(&mut data.n0, &mut data.n1);
                    std::mem::swap(&mut data.d0, &mut data.d1);
                }
            }
            selected.push(SelectedEdge { u, v, data });
        }
    }

    if selected.is_empty() {
        return Err(CadError::InvalidParameter(
            "No matching sharp edges found for fillet/chamfer operation".to_string(),
        ));
    }

    Ok((selected, vert_to_tris))
}

struct EdgeChain {
    edges: Vec<SelectedEdge>,
    closed: bool,
}

fn align_edge_sides(
    prev: &EdgeHalfData,
    next: &EdgeHalfData,
    explicit_pair: bool,
) -> Option<EdgeHalfData> {
    if prev.is_convex != next.is_convex {
        return None;
    }
    let ang_tol = if explicit_pair {
        EXPLICIT_CHAIN_ANGLE_TOL_DEG
    } else {
        CHAIN_ANGLE_TOL_DEG
    };
    if (prev.theta - next.theta).to_degrees().abs() > ang_tol {
        return None;
    }

    let score_keep = prev.n0.dot(&next.n0) + prev.n1.dot(&next.n1);
    let score_swap = prev.n0.dot(&next.n1) + prev.n1.dot(&next.n0);

    let candidate = if score_swap > score_keep {
        EdgeHalfData {
            n0: next.n1,
            d0: next.d1,
            n1: next.n0,
            d1: next.d0,
            theta: next.theta,
            is_convex: next.is_convex,
        }
    } else {
        *next
    };

    // Allow smooth curvilinear normal rotation (cylinders, cones, NACA airfoils)
    // while preventing sharp hairpin reversals.
    let min_dot = if explicit_pair { 0.50 } else { CURVE_CHAIN_MIN_NORMAL_DOT };
    if prev.n0.dot(&candidate.n0) < min_dot || prev.n1.dot(&candidate.n1) < min_dot {
        return None;
    }
    if prev.d0.dot(&candidate.d0) < -0.55 {
        return None;
    }

    Some(candidate)
}

fn group_edges_into_chains(edges: &[SelectedEdge], explicit_pair: bool) -> Vec<EdgeChain> {
    let mut vert_degree: HashMap<u32, usize> = HashMap::new();
    let mut vert_edges: HashMap<u32, Vec<usize>> = HashMap::new();
    for (idx, e) in edges.iter().enumerate() {
        *vert_degree.entry(e.u).or_insert(0) += 1;
        *vert_degree.entry(e.v).or_insert(0) += 1;
        vert_edges.entry(e.u).or_default().push(idx);
        vert_edges.entry(e.v).or_default().push(idx);
    }

    let mut used = vec![false; edges.len()];
    let mut chains = Vec::new();

    // Helper to extend a chain forward from `(curr_vert, prev_data)`
    let extend_forward = |start_edge_idx: usize,
                          start_oriented: SelectedEdge,
                          used: &mut [bool]|
     -> Vec<SelectedEdge> {
        let mut chain = vec![start_oriented];
        used[start_edge_idx] = true;

        loop {
            let tail = chain.last().unwrap();
            let curr_v = tail.v;
            if vert_degree.get(&curr_v).copied().unwrap_or(0) != 2 {
                break;
            }
            let mut next_found: Option<(usize, SelectedEdge)> = None;
            if let Some(cands) = vert_edges.get(&curr_v) {
                for &e_idx in cands {
                    if used[e_idx] {
                        continue;
                    }
                    let cand = &edges[e_idx];
                    let oriented = if cand.u == curr_v {
                        cand.clone()
                    } else {
                        cand.flipped()
                    };
                    if let Some(aligned_data) =
                        align_edge_sides(&tail.data, &oriented.data, explicit_pair)
                    {
                        next_found = Some((
                            e_idx,
                            SelectedEdge {
                                u: oriented.u,
                                v: oriented.v,
                                data: aligned_data,
                            },
                        ));
                        break;
                    }
                }
            }
            if let Some((e_idx, next_e)) = next_found {
                used[e_idx] = true;
                chain.push(next_e);
            } else {
                break;
            }
        }
        chain
    };

    // First pass: trace open chains starting from vertices with degree != 2
    for start_idx in 0..edges.len() {
        if used[start_idx] {
            continue;
        }
        let e = &edges[start_idx];
        let du = vert_degree[&e.u];
        let dv = vert_degree[&e.v];
        if du != 2 || dv != 2 {
            let oriented = if du != 2 { e.clone() } else { e.flipped() };
            let chain_edges = extend_forward(start_idx, oriented, &mut used);
            let closed = chain_edges.len() >= 3
                && chain_edges.first().unwrap().u == chain_edges.last().unwrap().v;
            chains.push(EdgeChain {
                edges: chain_edges,
                closed,
            });
        }
    }

    // Second pass: remaining edges belong to degree-2 cycles (or split cycles where n0 broke)
    for start_idx in 0..edges.len() {
        if used[start_idx] {
            continue;
        }
        let mut forward = extend_forward(start_idx, edges[start_idx].clone(), &mut used);
        let closed = forward.len() >= 3
            && forward.first().unwrap().u == forward.last().unwrap().v
            && align_edge_sides(
                &forward.last().unwrap().data,
                &forward.first().unwrap().data,
                explicit_pair,
            )
            .is_some();

        if !closed {
            // Try extending backwards from `forward[0].u` in case the cycle broke at `start_idx`
            let mut backward_rev = Vec::new();
            loop {
                let head = backward_rev.last().unwrap_or(&forward[0]);
                let curr_u = head.u;
                if vert_degree.get(&curr_u).copied().unwrap_or(0) != 2 {
                    break;
                }
                let mut prev_found: Option<(usize, SelectedEdge)> = None;
                if let Some(cands) = vert_edges.get(&curr_u) {
                    for &e_idx in cands {
                        if used[e_idx] {
                            continue;
                        }
                        let cand = &edges[e_idx];
                        let oriented = if cand.v == curr_u {
                            cand.clone()
                        } else {
                            cand.flipped()
                        };
                        if let Some(aligned_data) =
                            align_edge_sides(&head.data, &oriented.data, explicit_pair)
                        {
                            prev_found = Some((
                                e_idx,
                                SelectedEdge {
                                    u: oriented.u,
                                    v: oriented.v,
                                    data: aligned_data,
                                },
                            ));
                            break;
                        }
                    }
                }
                if let Some((e_idx, prev_e)) = prev_found {
                    used[e_idx] = true;
                    backward_rev.push(prev_e);
                } else {
                    break;
                }
            }
            if !backward_rev.is_empty() {
                backward_rev.reverse();
                backward_rev.extend(forward);
                forward = backward_rev;
            }
        }

        let is_closed = forward.len() >= 3
            && forward.first().unwrap().u == forward.last().unwrap().v
            && align_edge_sides(
                &forward.last().unwrap().data,
                &forward.first().unwrap().data,
                explicit_pair,
            )
            .is_some();
        chains.push(EdgeChain {
            edges: forward,
            closed: is_closed,
        });
    }

    chains
}

/// Simplifies interior collinear vertices in an open chain to keep cutters minimal.
fn simplify_collinear_chain(solid: &WeldedSolid, chain: &mut EdgeChain) {
    if chain.closed || chain.edges.len() <= 1 {
        return;
    }
    let mut simplified: Vec<SelectedEdge> = Vec::with_capacity(chain.edges.len());
    for edge in chain.edges.drain(..) {
        if let Some(last) = simplified.last_mut() {
            let p0 = solid.positions[last.u as usize];
            let p1 = solid.positions[last.v as usize];
            let p2 = solid.positions[edge.v as usize];
            let d1 = (p1 - p0).normalize();
            let d2 = (p2 - p1).normalize();
            let same_dir = d1.dot(&d2) > 0.999_999;
            let same_normals = last.data.n0.dot(&edge.data.n0) > 0.999_999
                && last.data.n1.dot(&edge.data.n1) > 0.999_999;
            if same_dir && same_normals {
                last.v = edge.v;
                continue;
            }
        }
        simplified.push(edge);
    }
    chain.edges = simplified;
}

/// Returns true if moving outward from `vertex_idx` along `out_dir` enters empty air
/// (no incident triangle extends positively along `out_dir` past a tiny tolerance).
fn endpoint_is_free_air(
    solid: &WeldedSolid,
    vert_to_tris: &[Vec<usize>],
    vertex_idx: u32,
    out_dir: Vector3<f64>,
) -> bool {
    let p_v = solid.positions[vertex_idx as usize];
    let tol = (solid.diag * 1e-6).max(1e-9);
    for &t_idx in &vert_to_tris[vertex_idx as usize] {
        for &vid in &solid.tris[t_idx] {
            if vid == vertex_idx {
                continue;
            }
            let proj = (solid.positions[vid as usize] - p_v).dot(&out_dir);
            if proj > tol {
                return false;
            }
        }
    }
    true
}

/// Builds a 2D cross-section polygon in `(u_axis, v_axis)` coordinates.
/// Returns `(poly_2d, active_edge_start, active_edge_end)` where edges
/// `[active_edge_start .. active_edge_end]` are the active fillet/chamfer surface.
fn build_cross_section_2d(
    is_fillet: bool,
    radius_or_dist: f64,
    theta: f64,
    segments: usize,
    ext: f64,
) -> (Vec<[f64; 2]>, usize, usize) {
    let half_theta = 0.5 * theta;
    let half_tan = half_theta.tan().max(1e-6);

    let arc_pts: Vec<[f64; 2]> = if is_fillet {
        let r = radius_or_dist;
        let t = r / half_tan;
        let c_u = t;
        let c_v = r;
        let alpha_0 = -0.5 * PI;
        let sweep = -(PI - theta);
        let n_seg = segments.max(2);
        let mut pts = Vec::with_capacity(n_seg + 1);
        for i in 0..=n_seg {
            let alpha = alpha_0 + sweep * (i as f64) / (n_seg as f64);
            pts.push([c_u + r * alpha.cos(), c_v + r * alpha.sin()]);
        }
        pts
    } else {
        let t = radius_or_dist;
        vec![[t, 0.0], [t * theta.cos(), t * theta.sin()]]
    };

    let t = if is_fillet {
        radius_or_dist / half_tan
    } else {
        radius_or_dist
    };

    let q_corner = [-ext / half_tan, -ext];
    let q0 = [t, -ext];
    let q1 = [
        t * theta.cos() - ext * theta.sin(),
        t * theta.sin() + ext * theta.cos(),
    ];

    let mut poly = Vec::with_capacity(arc_pts.len() + 3);
    poly.push(q_corner); // 0
    poly.push(q0); // 1
    let active_start = poly.len(); // 2 (P0)
    poly.extend_from_slice(&arc_pts);
    let active_end = poly.len() - 1; // P1
    poly.push(q1);

    (poly, active_start, active_end)
}

#[inline]
fn orient_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_in_tri_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let o1 = orient_2d(a, b, p);
    let o2 = orient_2d(b, c, p);
    let o3 = orient_2d(c, a, p);
    o1 >= -1e-15 && o2 >= -1e-15 && o3 >= -1e-15
}

/// Ear-clips a simple CCW 2D polygon into local index triangles.
fn ear_clip_2d(poly: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let mut active: Vec<usize> = (0..n).collect();
    let area2: f64 = (0..n)
        .map(|i| {
            let a = poly[i];
            let b = poly[(i + 1) % n];
            a[0] * b[1] - b[0] * a[1]
        })
        .sum();
    if area2 < 0.0 {
        active.reverse();
    }

    let mut tris = Vec::with_capacity(n.saturating_sub(2));
    let mut guard = 0usize;
    while active.len() > 3 && guard < n * n + 8 {
        guard += 1;
        let m = active.len();
        let mut clipped = false;
        for i in 0..m {
            let prev = active[(i + m - 1) % m];
            let curr = active[i];
            let next = active[(i + 1) % m];
            if orient_2d(poly[prev], poly[curr], poly[next]) <= 1e-18 {
                continue;
            }
            let mut has_inside = false;
            for (j, &cand) in active.iter().enumerate() {
                if j == (i + m - 1) % m || j == i || j == (i + 1) % m {
                    continue;
                }
                if point_in_tri_2d(poly[cand], poly[prev], poly[curr], poly[next]) {
                    has_inside = true;
                    break;
                }
            }
            if !has_inside {
                tris.push([prev, curr, next]);
                active.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if active.len() == 3 {
        tris.push([active[0], active[1], active[2]]);
    }
    tris
}

fn build_chain_tool_mesh(
    solid: &WeldedSolid,
    vert_to_tris: &[Vec<usize>],
    chain: &EdgeChain,
    is_fillet: bool,
    profile: &FilletRadiusProfile,
    segments: usize,
) -> Result<(TriangleMesh, bool), CadError> {
    let mut edges = chain.edges.clone();
    if edges.is_empty() {
        return Err(CadError::EvaluationError("Empty edge chain".to_string()));
    }

    let is_convex = edges[0].data.is_convex;

    // Ensure right-handed frame `(u_axis, v_axis, t_dir)` so CCW 2D polygon produces outward normals.
    let e0 = &edges[0];
    let u0 = e0.data.d0;
    let v0 = if is_convex { -e0.data.n0 } else { e0.data.n0 };
    let t0_dir = (solid.positions[e0.v as usize] - solid.positions[e0.u as usize]).normalize();
    if u0.cross(&v0).dot(&t0_dir) < 0.0 {
        edges.reverse();
        for e in &mut edges {
            *e = e.flipped();
        }
    }

    let n_edges = edges.len();
    let n_sections = if chain.closed { n_edges } else { n_edges + 1 };

    // Normalized arc-length position `s in [0, 1]` and local dihedral angle per station.
    let mut edge_lens = Vec::with_capacity(n_edges);
    let mut total_chain_len = 0.0_f64;
    for e in &edges {
        let l = (solid.positions[e.v as usize] - solid.positions[e.u as usize]).norm();
        edge_lens.push(l);
        total_chain_len += l;
    }
    let total_chain_len = total_chain_len.max(1e-12);
    let mut station_s = Vec::with_capacity(n_sections);
    let mut accum_len = 0.0_f64;
    station_s.push(0.0_f64);
    for &len in &edge_lens {
        accum_len += len;
        if station_s.len() < n_sections {
            station_s.push((accum_len / total_chain_len).clamp(0.0, 1.0));
        }
    }

    let mut station_thetas = Vec::with_capacity(n_sections);
    if chain.closed {
        for k in 0..n_edges {
            let e_prev = &edges[(k + n_edges - 1) % n_edges];
            let e_curr = &edges[k];
            station_thetas.push(0.5 * (e_prev.data.theta + e_curr.data.theta));
        }
    } else {
        for k in 0..n_sections {
            let th = if k == 0 {
                edges[0].data.theta
            } else if k == n_edges {
                edges[n_edges - 1].data.theta
            } else {
                0.5 * (edges[k - 1].data.theta + edges[k].data.theta)
            };
            station_thetas.push(th);
        }
    }

    let mut frames: Vec<(Vector3<f64>, Vector3<f64>, Vector3<f64>)> = Vec::with_capacity(n_sections);
    let mut station_polys = Vec::with_capacity(n_sections);
    let mut active_bounds = (2usize, 4usize);

    if chain.closed {
        for k in 0..n_edges {
            let e_prev = &edges[(k + n_edges - 1) % n_edges];
            let e_curr = &edges[k];
            let pos = solid.positions[e_curr.u as usize];
            let n0_avg = (e_prev.data.n0 + e_curr.data.n0).normalize();
            let v_axis = if is_convex { -n0_avg } else { n0_avg };
            let denom = (1.0 + e_prev.data.d0.dot(&e_curr.data.d0)).max(0.2);
            let u_miter = (e_prev.data.d0 + e_curr.data.d0) / denom;
            frames.push((pos, u_miter, v_axis));
        }
    } else {
        for k in 0..n_sections {
            let r_k = profile.sample(station_s[k]);
            let ext_k = if is_convex {
                (r_k * 0.18).max(solid.weld_eps * 32.0)
            } else {
                (r_k * 0.12).max(solid.weld_eps * 32.0)
            };
            let (pos, u_axis, v_axis) = if k == 0 {
                let e = &edges[0];
                let mut p = solid.positions[e.u as usize];
                let out_dir = (p - solid.positions[e.v as usize]).normalize();
                if is_convex && endpoint_is_free_air(solid, vert_to_tris, e.u, out_dir) {
                    p += out_dir * ext_k;
                }
                let v_ax = if is_convex { -e.data.n0 } else { e.data.n0 };
                (p, e.data.d0, v_ax)
            } else if k == n_edges {
                let e = &edges[n_edges - 1];
                let mut p = solid.positions[e.v as usize];
                let out_dir = (p - solid.positions[e.u as usize]).normalize();
                if is_convex && endpoint_is_free_air(solid, vert_to_tris, e.v, out_dir) {
                    p += out_dir * ext_k;
                }
                let v_ax = if is_convex { -e.data.n0 } else { e.data.n0 };
                (p, e.data.d0, v_ax)
            } else {
                let e_prev = &edges[k - 1];
                let e_curr = &edges[k];
                let p = solid.positions[e_curr.u as usize];
                let n0_avg = (e_prev.data.n0 + e_curr.data.n0).normalize();
                let v_ax = if is_convex { -n0_avg } else { n0_avg };
                let denom = (1.0 + e_prev.data.d0.dot(&e_curr.data.d0)).max(0.2);
                let u_miter = (e_prev.data.d0 + e_curr.data.d0) / denom;
                (p, u_miter, v_ax)
            };
            frames.push((pos, u_axis, v_axis));
        }
    }

    for k in 0..n_sections {
        let r_k = profile.sample(station_s[k]);
        let ext_k = if is_convex {
            (r_k * 0.18).max(solid.weld_eps * 32.0)
        } else {
            (r_k * 0.12).max(solid.weld_eps * 32.0)
        };
        let (poly_2d, active_start, active_end) =
            build_cross_section_2d(is_fillet, r_k, station_thetas[k], segments, ext_k);
        active_bounds = (active_start, active_end);
        station_polys.push(poly_2d);
    }

    let (active_start, active_end) = active_bounds;
    let m_poly = station_polys[0].len();
    let nom_r = profile.nominal_radius();

    // Compute minimum polygon edge length so swept strips avoid high-aspect-ratio sliver triangles.
    let mut min_poly_step = f64::INFINITY;
    for j in 0..m_poly {
        let a = station_polys[0][j];
        let b = station_polys[0][(j + 1) % m_poly];
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        if len > 1e-12 && len < min_poly_step {
            min_poly_step = len;
        }
    }
    let ref_cross_len = min_poly_step.max(nom_r * 0.05).max(1e-6);

    let seg_count = if chain.closed { n_edges } else { n_sections - 1 };
    let mut vertices: Vec<Vertex> = Vec::with_capacity(n_sections * m_poly);
    let mut base_ring_verts: Vec<Vec<Vector3<f64>>> = Vec::with_capacity(n_sections);
    for (k, (origin, u_ax, v_ax)) in frames.iter().enumerate() {
        let mut ring = Vec::with_capacity(m_poly);
        for &[pu, pv] in &station_polys[k] {
            ring.push(origin + u_ax * pu + v_ax * pv);
        }
        base_ring_verts.push(ring);
    }

    let mut base_ring_idx: Vec<u32> = Vec::with_capacity(n_sections);
    for ring in &base_ring_verts {
        base_ring_idx.push(vertices.len() as u32);
        for pt in ring {
            vertices.push(Vertex::from_position([pt.x, pt.y, pt.z]));
        }
    }

    let mut indices: Vec<[u32; 3]> = Vec::new();
    let mut face_ids: Vec<u32> = Vec::new();
    let variable_r = !profile.is_constant();

    for s in 0..seg_count {
        let s_next = if chain.closed { (s + 1) % n_sections } else { s + 1 };
        let seg_len = (frames[s_next].0 - frames[s].0).norm();
        let mut sub_steps = ((seg_len / (ref_cross_len * 4.0)).ceil() as usize).clamp(1, 32);
        if variable_r && !chain.closed {
            sub_steps = sub_steps.max(8);
        }

        let mut step_bases: Vec<u32> = Vec::with_capacity(sub_steps + 1);
        step_bases.push(base_ring_idx[s]);
        if sub_steps > 1 {
            let s_a = station_s[s];
            let s_b = if chain.closed && s_next == 0 {
                1.0
            } else {
                station_s[s_next]
            };
            let th_a = station_thetas[s];
            let th_b = station_thetas[s_next];
            let (orig_a, ua, va) = frames[s];
            let (orig_b, ub, vb) = frames[s_next];
            let ring_a = &base_ring_verts[s];
            let ring_b = &base_ring_verts[s_next];
            for k in 1..sub_steps {
                let t = (k as f64) / (sub_steps as f64);
                step_bases.push(vertices.len() as u32);
                if variable_r {
                    let s_t = s_a + (s_b - s_a) * t;
                    let r_t = profile.sample(s_t);
                    let th_t = th_a + (th_b - th_a) * t;
                    let ext_t = if is_convex {
                        (r_t * 0.18).max(solid.weld_eps * 32.0)
                    } else {
                        (r_t * 0.12).max(solid.weld_eps * 32.0)
                    };
                    let (p2_t, _, _) =
                        build_cross_section_2d(is_fillet, r_t, th_t, segments, ext_t);
                    let orig_t = orig_a + (orig_b - orig_a) * t;
                    let u_t = ua + (ub - ua) * t;
                    let v_t = va + (vb - va) * t;
                    for &[pu, pv] in &p2_t {
                        let pt = orig_t + u_t * pu + v_t * pv;
                        vertices.push(Vertex::from_position([pt.x, pt.y, pt.z]));
                    }
                } else {
                    for j in 0..m_poly {
                        let pt = ring_a[j] + (ring_b[j] - ring_a[j]) * t;
                        vertices.push(Vertex::from_position([pt.x, pt.y, pt.z]));
                    }
                }
            }
        }
        step_bases.push(base_ring_idx[s_next]);

        for k in 0..sub_steps {
            let base_a = step_bases[k];
            let base_b = step_bases[k + 1];
            for j in 0..m_poly {
                let j_next = (j + 1) % m_poly;
                let a = base_a + (j as u32);
                let b = base_a + (j_next as u32);
                let c = base_b + (j_next as u32);
                let d = base_b + (j as u32);

                let is_active = j >= active_start && j < active_end;
                let fid = if is_active { 1 } else { 2 };

                indices.push([a, b, d]);
                indices.push([b, c, d]);
                face_ids.push(fid);
                face_ids.push(fid);
            }
        }
    }

    if !chain.closed {
        let cap_start_tris = ear_clip_2d(&station_polys[0]);
        let start_base = base_ring_idx[0];
        for &[i0, i1, i2] in &cap_start_tris {
            indices.push([
                start_base + i0 as u32,
                start_base + i2 as u32,
                start_base + i1 as u32,
            ]);
            face_ids.push(3);
        }
        let cap_end_tris = ear_clip_2d(&station_polys[n_sections - 1]);
        let end_base = base_ring_idx[n_sections - 1];
        for &[i0, i1, i2] in &cap_end_tris {
            indices.push([
                end_base + i0 as u32,
                end_base + i1 as u32,
                end_base + i2 as u32,
            ]);
            face_ids.push(3);
        }
    }

    let active_kind = if is_fillet {
        if n_edges > 1 {
            FaceKind::Torus
        } else {
            FaceKind::Cylinder
        }
    } else {
        FaceKind::Plane
    };

    let faces = vec![
        FaceInfo::new_descriptor(
            1,
            ROLE_FINISHING_ACTIVE,
            vec![],
            active_kind,
            [0.0, 0.0, 1.0],
            is_fillet.then_some(nom_r),
        ),
        FaceInfo::new_descriptor(2, ROLE_FINISHING_BACK, vec![], FaceKind::Other, [0.0, 0.0, 1.0], None),
        FaceInfo::new_descriptor(3, ROLE_FINISHING_CAP, vec![], FaceKind::Plane, [0.0, 0.0, 1.0], None),
    ];

    let mut tool = TriangleMesh::with_faces(vertices, indices, face_ids, faces);
    if tool.signed_volume() < 0.0 {
        for tri in &mut tool.indices {
            tri.swap(1, 2);
        }
    }
    tool.recompute_vertex_normals();
    tool.recompute_face_registry();

    Ok((tool, is_convex))
}

fn finalize_finishing_faces(
    out: &mut TriangleMesh,
    orig_faces: &[FaceInfo],
    prefix: &str,
    radius_or_dist: f64,
    is_fillet: bool,
) {
    let mut finishing_idx = 0usize;
    let used_names: HashSet<&str> = orig_faces.iter().map(|f| f.name.as_str()).collect();
    let mut remap: HashMap<u32, u32> = HashMap::new();
    let mut new_faces: Vec<FaceInfo> = Vec::new();

    for f in &out.faces {
        if f.role.contains(ROLE_FINISHING_ACTIVE) {
            let mut updated = f.clone();
            let canonical = loop {
                let cand = format!("{prefix}:{finishing_idx}");
                finishing_idx += 1;
                if !used_names.contains(cand.as_str()) {
                    break cand;
                }
            };
            updated.name = canonical;
            updated.role = prefix.to_string();
            updated.aliases.clear();
            updated.aliases.push(prefix.to_string());
            updated.aliases.push(updated.name.clone());
            updated.kind = if is_fillet {
                if f.kind == FaceKind::Other {
                    FaceKind::Cylinder
                } else {
                    f.kind
                }
            } else {
                FaceKind::Plane
            };
            if is_fillet {
                updated.radius = Some(radius_or_dist);
            }
            new_faces.push(updated);
        } else if f.role.contains(ROLE_FINISHING_CAP) || f.role.contains(ROLE_FINISHING_BACK) {
            // Try merging coplanar end-cap remnants (e.g., concave fillet corner web on cap_top/cap_bottom)
            // back into the matching original planar face.
            let mut merged_into = None;
            for orig in orig_faces {
                if orig.kind == FaceKind::Plane {
                    let n_orig = Vector3::new(
                        orig.normal_or_axis[0],
                        orig.normal_or_axis[1],
                        orig.normal_or_axis[2],
                    );
                    let n_f = Vector3::new(
                        f.normal_or_axis[0],
                        f.normal_or_axis[1],
                        f.normal_or_axis[2],
                    );
                    if n_orig.dot(&n_f) > 0.999 {
                        let p_orig =
                            Vector3::new(orig.sample_point[0], orig.sample_point[1], orig.sample_point[2]);
                        let p_f =
                            Vector3::new(f.sample_point[0], f.sample_point[1], f.sample_point[2]);
                        if (p_f - p_orig).dot(&n_orig).abs() < 1e-4
                            && out.faces.iter().any(|existing| existing.id == orig.id)
                        {
                            merged_into = Some(orig.id);
                            break;
                        }
                    }
                }
            }
            if let Some(target_id) = merged_into {
                remap.insert(f.id, target_id);
            } else {
                new_faces.push(f.clone());
            }
        } else {
            new_faces.push(f.clone());
        }
    }

    if !remap.is_empty() {
        for fid in &mut out.face_ids {
            if let Some(&target_id) = remap.get(fid) {
                *fid = target_id;
            }
        }
    }
    out.faces = new_faces;
    out.recompute_face_registry();
}

fn estimate_max_safe_radius(solid: &WeldedSolid, chains: &[EdgeChain]) -> f64 {
    let mut min_span = solid.diag * 0.45;
    for ch in chains {
        let chain_len: f64 = ch
            .edges
            .iter()
            .map(|e| (solid.positions[e.v as usize] - solid.positions[e.u as usize]).norm())
            .sum();
        if !ch.closed && chain_len > 1e-6 {
            min_span = min_span.min(chain_len * 0.45);
        }
    }
    min_span.max(1e-5)
}

fn apply_edge_finishing(
    mesh: &TriangleMesh,
    is_fillet: bool,
    profile: &FilletRadiusProfile,
    segments: usize,
    face_a: Option<&str>,
    face_b: Option<&str>,
) -> Result<TriangleMesh, CadError> {
    let op_name = if is_fillet { "fillet" } else { "chamfer" };
    if is_fillet && segments < 2 {
        return Err(CadError::InvalidParameter(format!(
            "Fillet segments must be >= 2, got {segments}"
        )));
    }

    let solid = weld_solid_mesh(mesh)?;
    let (selected_edges, vert_to_tris) =
        collect_selected_edges(mesh, &solid, face_a, face_b)?;
    let explicit_pair =
        face_a.map(str::trim).is_some_and(|s| !s.is_empty())
            && face_b.map(str::trim).is_some_and(|s| !s.is_empty());
    let mut chains = group_edges_into_chains(&selected_edges, explicit_pair);
    if profile.is_constant() {
        for ch in &mut chains {
            simplify_collinear_chain(&solid, ch);
        }
    }

    let safe_max = estimate_max_safe_radius(&solid, &chains).min(solid.diag * 0.49);
    profile.validate(solid.diag * 0.5, op_name)?;

    let mut tools: Vec<(TriangleMesh, bool)> = Vec::with_capacity(chains.len());
    for ch in &chains {
        let (tool, is_convex) = build_chain_tool_mesh(
            &solid,
            &vert_to_tris,
            ch,
            is_fillet,
            profile,
            segments,
        )?;
        tools.push((tool, is_convex));
    }

    let nom_r = profile.nominal_radius();
    let max_r = profile.max_radius();
    let mut current = mesh.clone();
    for (tool, is_convex) in &tools {
        #[cfg(feature = "kernel_manifold")]
        {
            current = boolean_preserving_arcs(&current, tool, *is_convex)?;
        }
        #[cfg(not(feature = "kernel_manifold"))]
        {
            current = if *is_convex {
                csg_difference(&current, tool)
            } else {
                csg_union(&current, tool)
            };
        }
        if current.is_empty() || current.signed_volume() <= 1e-18 {
            return Err(CadError::InvalidParameter(format!(
                "{op_name} size ({max_r:.6} m) consumed or inverted the solid; max_safe_radius ≈ {:.3} mm",
                safe_max * 1000.0
            )));
        }
    }

    let prefix = if is_fillet { "fillet" } else { "chamfer" };
    finalize_finishing_faces(&mut current, &mesh.faces, prefix, nom_r, is_fillet);

    let rep = validate_mesh(&current, None);
    if !rep.topology.is_watertight || !rep.geometry.is_positive_volume {
        return Err(CadError::CsgError(format!(
            "{op_name} produced invalid mesh topology (max_safe_radius ≈ {:.3} mm, watertight={}, issues={:?})",
            safe_max * 1000.0,
            rep.topology.is_watertight,
            rep.issues
        )));
    }

    Ok(current)
}

/// Fillets (rounds) sharp or face-pair-selected edges of a watertight `TriangleMesh` with
/// constant circular arc radius `radius_m` (SI meters), handling both convex and concave corners.
pub fn fillet_mesh_edges(
    mesh: &TriangleMesh,
    radius_m: f64,
    segments: usize,
    face_a: Option<&str>,
    face_b: Option<&str>,
) -> Result<TriangleMesh, CadError> {
    apply_edge_finishing(
        mesh,
        true,
        &FilletRadiusProfile::Constant { radius: radius_m },
        segments,
        face_a,
        face_b,
    )
}

/// Fillets (rounds) sharp, curvilinear, or variable-angle edge chains using a constant or variable [`FilletRadiusProfile`] (`CAD-08`).
pub fn fillet_mesh_edges_advanced(
    mesh: &TriangleMesh,
    profile: &FilletRadiusProfile,
    segments: usize,
    face_a: Option<&str>,
    face_b: Option<&str>,
) -> Result<TriangleMesh, CadError> {
    apply_edge_finishing(mesh, true, profile, segments, face_a, face_b)
}

/// Chamfers (bevels) sharp or face-pair-selected edges of a watertight `TriangleMesh` with
/// symmetric setback `distance_m` (SI meters), handling both convex and concave corners.
pub fn chamfer_mesh_edges(
    mesh: &TriangleMesh,
    distance_m: f64,
    face_a: Option<&str>,
    face_b: Option<&str>,
) -> Result<TriangleMesh, CadError> {
    apply_edge_finishing(
        mesh,
        false,
        &FilletRadiusProfile::Constant { radius: distance_m },
        2,
        face_a,
        face_b,
    )
}

/// Solves the minimum-norm / least-squares vertex offset `Δp` satisfying `n_k · Δp = off_k`
/// across unique incident face planes at a welded vertex.
fn solve_vertex_shell_offset(
    constraints: &[(Vector3<f64>, f64)],
    max_step: f64,
) -> Vector3<f64> {
    if constraints.is_empty() {
        return Vector3::zeros();
    }

    // Deduplicate near-identical normal + offset-sign planes
    let mut unique: Vec<(Vector3<f64>, f64)> = Vec::new();
    for &(n, off) in constraints {
        let already = unique
            .iter()
            .any(|&(un, uoff)| un.dot(&n) > 0.999 && (uoff - off).abs() < 1e-12);
        if !already {
            unique.push((n, off));
        }
    }

    let delta = if unique.len() == 1 {
        unique[0].0 * unique[0].1
    } else if unique.len() == 2 {
        let (n0, o0) = unique[0];
        let (n1, o1) = unique[1];
        let d = n0.dot(&n1);
        let det = 1.0 - d * d;
        if det > 1e-4 {
            let c0 = (o0 - d * o1) / det;
            let c1 = (o1 - d * o0) / det;
            n0 * c0 + n1 * c1
        } else {
            let avg_n = (n0 + n1).normalize();
            avg_n * (0.5 * (o0 + o1))
        }
    } else {
        let mut ata = Matrix3::<f64>::zeros();
        let mut atb = Vector3::<f64>::zeros();
        for &(n, off) in &unique {
            ata += n * n.transpose();
            atb += n * off;
        }
        let svd = ata.svd(true, true);
        let max_sv = svd.singular_values.iter().copied().fold(0.0_f64, f64::max);
        let tol = (max_sv * 1e-3).max(1e-12);
        let sol = svd
            .solve(&atb, tol)
            .unwrap_or_else(|_| Vector3::zeros());
        if sol.norm_squared().is_finite() {
            sol
        } else {
            Vector3::zeros()
        }
    };

    let len = delta.norm();
    if !len.is_finite() {
        Vector3::zeros()
    } else if len > max_step {
        delta * (max_step / len)
    } else {
        delta
    }
}

/// Hollows out a solid `TriangleMesh` leaving a uniform wall thickness `wall_thickness_m`
/// (SI meters) with `open_face_names` removed/opened cleanly.
///
/// Inner cavity walls are tagged with face role/name `"shell_inner"`.
pub fn shell_mesh_part(
    mesh: &TriangleMesh,
    open_face_names: &[String],
    wall_thickness_m: f64,
) -> Result<TriangleMesh, CadError> {
    if !wall_thickness_m.is_finite() || wall_thickness_m <= 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "wall_thickness must be finite and > 0, got {wall_thickness_m}"
        )));
    }

    let solid = weld_solid_mesh(mesh)?;
    let outer_report = validate_mesh(mesh, None);
    if !outer_report.topology.is_watertight || !outer_report.geometry.is_positive_volume {
        return Err(CadError::CsgError(format!(
            "Cannot shell non-watertight or zero-volume solid (issues={:?})",
            outer_report.issues
        )));
    }

    let mut open_face_ids: HashSet<u32> = HashSet::new();
    for sel in open_face_names {
        let matched = resolve_matching_face_ids(mesh, sel)?;
        open_face_ids.extend(matched);
    }

    let eps = (wall_thickness_m * 0.1)
        .max(solid.diag * 1e-5)
        .max(solid.weld_eps * 32.0);
    let max_step = wall_thickness_m.max(eps) * 4.0;

    let mut vert_constraints: Vec<Vec<(Vector3<f64>, f64)>> =
        vec![Vec::new(); solid.positions.len()];
    let mut inner_face_ids: Vec<u32> = Vec::with_capacity(solid.tris.len());

    for (t_idx, tri) in solid.tris.iter().enumerate() {
        let fid = solid.tri_face_ids[t_idx];
        let is_open = fid > 0 && open_face_ids.contains(&fid);
        let offset = if is_open { eps } else { -wall_thickness_m };
        let n = solid.tri_normals[t_idx];
        for &vid in tri {
            vert_constraints[vid as usize].push((n, offset));
        }
        inner_face_ids.push(if is_open { 2 } else { 1 });
    }

    let mut inner_verts: Vec<Vertex> = Vec::with_capacity(solid.positions.len());
    for (vid, p) in solid.positions.iter().enumerate() {
        let delta = solve_vertex_shell_offset(&vert_constraints[vid], max_step);
        let np = p + delta;
        inner_verts.push(Vertex::from_position([np.x, np.y, np.z]));
    }

    let inner_faces = vec![
        FaceInfo::new_descriptor(1, ROLE_SHELL_INNER, vec![], FaceKind::Other, [0.0, 0.0, 1.0], None),
        FaceInfo::new_descriptor(2, ROLE_SHELL_OPEN, vec![], FaceKind::Plane, [0.0, 0.0, 1.0], None),
    ];

    let mut inner_mesh =
        TriangleMesh::with_faces(inner_verts, solid.tris.clone(), inner_face_ids, inner_faces);
    inner_mesh.recompute_vertex_normals();

    // Detect any single-axis or multi-axis triangle inversion where `wall_thickness_m`
    // caused opposite walls to cross over each other.
    for (t_idx, tri) in inner_mesh.indices.iter().enumerate() {
        let p0 = inner_mesh.vertices[tri[0] as usize].pos_vec();
        let p1 = inner_mesh.vertices[tri[1] as usize].pos_vec();
        let p2 = inner_mesh.vertices[tri[2] as usize].pos_vec();
        let cross = (p1 - p0).cross(&(p2 - p0));
        if cross.norm() <= 1e-18 || cross.dot(&solid.tri_normals[t_idx]) <= 0.0 {
            return Err(CadError::InvalidParameter(format!(
                "wall_thickness ({wall_thickness_m} m) is too large and inverted inner cavity faces"
            )));
        }
    }

    let inner_vol = inner_mesh.signed_volume();
    if !inner_vol.is_finite() || inner_vol <= 1e-18 {
        return Err(CadError::InvalidParameter(format!(
            "wall_thickness ({wall_thickness_m} m) is too large for this solid geometry"
        )));
    }
    let inner_rep = validate_mesh(&inner_mesh, None);
    if !inner_rep.topology.is_watertight
        || !inner_rep.geometry.is_positive_volume
        || inner_rep.geometry.self_intersections_count > 0
    {
        return Err(CadError::InvalidParameter(format!(
            "wall_thickness ({wall_thickness_m} m) caused inner cavity self-intersection or inversion"
        )));
    }

    let orig_vol = mesh.volume();
    let mut out = csg_difference(mesh, &inner_mesh);
    if out.is_empty() {
        return Err(CadError::InvalidParameter(format!(
            "wall_thickness ({wall_thickness_m} m) consumed the entire solid"
        )));
    }

    let out_vol = out.signed_volume();
    if !out_vol.is_finite() || out_vol <= 1e-18 || out_vol >= orig_vol - 1e-18 {
        return Err(CadError::InvalidParameter(format!(
            "Shelling with wall_thickness={wall_thickness_m} m produced invalid residual volume ({out_vol:.3e} m^3 vs original {orig_vol:.3e} m^3)"
        )));
    }

    // Normalize inner cavity face name/role to `"shell_inner"`
    for f in &mut out.faces {
        if f.role.contains(ROLE_SHELL_INNER) || f.name.contains(ROLE_SHELL_INNER) {
            f.name = "shell_inner".to_string();
            f.role = "shell_inner".to_string();
            f.aliases = vec!["shell_inner".to_string()];
            f.kind = FaceKind::Other;
        }
    }
    out.recompute_face_registry();

    let out_rep = validate_mesh(&out, None);
    if !out_rep.topology.is_watertight || !out_rep.geometry.is_positive_volume {
        return Err(CadError::CsgError(format!(
            "Shelling produced invalid mesh topology (watertight={}, issues={:?})",
            out_rep.topology.is_watertight, out_rep.issues
        )));
    }

    Ok(out)
}

/// Which half-space side to retain when splitting a solid body by a plane (`CAD-06`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SplitKeepMode {
    /// Keep region `(p - plane_origin) · plane_normal >= 0`.
    Positive,
    /// Keep region `(p - plane_origin) · plane_normal <= 0`.
    #[default]
    Negative,
}

impl SplitKeepMode {
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "positive" | "above" | "+n" => Ok(Self::Positive),
            "negative" | "below" | "-n" => Ok(Self::Negative),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported split keep mode '{other}'. Expected 'positive' or 'negative'"
            ))),
        }
    }
}

/// Applies mold-release / conical draft to selected faces relative to a neutral plane and pull direction (`CAD-06`).
///
/// Positive `angle_deg` moves selected faces along their lateral outward normal proportionally to
/// `(p - neutral_origin) · pull_direction`; negative `angle_deg` tapers them inward.
pub fn draft_mesh_faces(
    mesh: &TriangleMesh,
    face_selectors: &[String],
    angle_deg: f64,
    neutral_origin: [f64; 3],
    pull_direction: [f64; 3],
) -> Result<TriangleMesh, CadError> {
    if mesh.is_empty() {
        return Err(CadError::InvalidParameter(
            "Cannot apply draft to an empty mesh".to_string(),
        ));
    }
    if face_selectors.is_empty() {
        return Err(CadError::InvalidParameter(
            "draft_mesh_faces requires at least one face selector".to_string(),
        ));
    }
    if !angle_deg.is_finite() || angle_deg.abs() <= 1e-6 || angle_deg.abs() >= 60.0 {
        return Err(CadError::InvalidParameter(format!(
            "draft angle_deg must be finite, non-zero, and within (-60, 60) deg (got {angle_deg})"
        )));
    }
    let d_raw = Vector3::new(pull_direction[0], pull_direction[1], pull_direction[2]);
    if !d_raw.x.is_finite() || !d_raw.y.is_finite() || !d_raw.z.is_finite() || d_raw.norm_squared() <= 1e-14 {
        return Err(CadError::InvalidParameter(
            "draft pull_direction must be a finite non-zero 3D vector".to_string(),
        ));
    }
    if !neutral_origin.iter().all(|v| v.is_finite()) {
        return Err(CadError::InvalidParameter(
            "draft neutral_origin must be finite".to_string(),
        ));
    }
    let pull_dir = d_raw.normalize();
    let neutral = Vector3::new(neutral_origin[0], neutral_origin[1], neutral_origin[2]);

    let mut target_face_ids = HashSet::new();
    for sel in face_selectors {
        let matched = resolve_matching_face_ids(mesh, sel)?;
        target_face_ids.extend(matched);
    }
    if target_face_ids.is_empty() {
        return Err(CadError::InvalidParameter(
            "No faces matched the provided draft selectors".to_string(),
        ));
    }

    let tmp_up = if pull_dir.z.abs() < 0.9 {
        Vector3::new(0.0, 0.0, 1.0)
    } else {
        Vector3::new(1.0, 0.0, 0.0)
    };
    let u_ax = pull_dir.cross(&tmp_up).normalize();
    let v_ax = pull_dir.cross(&u_ax).normalize();

    let mut welded = weld_solid_mesh(mesh)?;
    let n_welded = welded.positions.len();
    let mut vertex_dirs: Vec<Vec<Vector3<f64>>> = vec![Vec::new(); n_welded];
    let mut selected_tri_count = 0usize;

    for (t_idx, w_tri) in welded.tris.iter().enumerate() {
        let fid = mesh.face_ids.get(t_idx).copied().unwrap_or(0);
        if !target_face_ids.contains(&fid) {
            continue;
        }
        selected_tri_count += 1;
        let p0 = welded.positions[w_tri[0] as usize];
        let p1 = welded.positions[w_tri[1] as usize];
        let p2 = welded.positions[w_tri[2] as usize];
        let cr = (p1 - p0).cross(&(p2 - p0));
        if cr.norm_squared() <= 1e-24 {
            continue;
        }
        let fnrm = cr.normalize();
        let lat = fnrm - pull_dir * fnrm.dot(&pull_dir);
        let lat_len = lat.norm();
        if lat_len < 1e-4 {
            return Err(CadError::InvalidParameter(format!(
                "Selected face id {fid} is nearly perpendicular to pull_direction and cannot be drafted"
            )));
        }
        let lat_u = lat / lat_len;
        for &wi in w_tri {
            let list = &mut vertex_dirs[wi as usize];
            if !list.iter().any(|existing| existing.dot(&lat_u) > 0.999) {
                list.push(lat_u);
            }
        }
    }

    if selected_tri_count == 0 {
        return Err(CadError::InvalidParameter(
            "Selected face ids contain no triangles".to_string(),
        ));
    }

    let tan_a = angle_deg.to_radians().tan();
    for (wi, dirs) in vertex_dirs.iter().enumerate() {
        if dirs.is_empty() {
            continue;
        }
        let m_lat = if dirs.len() == 1 {
            dirs[0]
        } else {
            // Solve 2x2 least-squares normal offset (A^T A) x = A^T 1 in (u_ax, v_ax) plane orthogonal to pull_dir
            let mut a00 = 0.0_f64;
            let mut a01 = 0.0_f64;
            let mut a11 = 0.0_f64;
            let mut b0 = 0.0_f64;
            let mut b1 = 0.0_f64;
            for d in dirs {
                let x = d.dot(&u_ax);
                let y = d.dot(&v_ax);
                a00 += x * x;
                a01 += x * y;
                a11 += y * y;
                b0 += x;
                b1 += y;
            }
            let det = a00 * a11 - a01 * a01;
            let cand = if det.abs() > 1e-8 {
                let su = (a11 * b0 - a01 * b1) / det;
                let sv = (-a01 * b0 + a00 * b1) / det;
                u_ax * su + v_ax * sv
            } else {
                let sum: Vector3<f64> = dirs.iter().copied().sum();
                let sl = sum.norm();
                if sl > 1e-12 { sum / sl } else { dirs[0] }
            };
            let clen = cand.norm();
            if clen > 3.0 {
                cand * (3.0 / clen)
            } else {
                cand
            }
        };
        let h = (welded.positions[wi] - neutral).dot(&pull_dir);
        welded.positions[wi] += m_lat * (h * tan_a);
    }

    // Reconstruct watertight mesh preserving sharp face-group boundaries and smooth within curved faces.
    let n_tris = welded.tris.len();
    let mut face_vert_accum: HashMap<(u32, u32), Vector3<f64>> = HashMap::new();
    let mut raw_tri_normals = Vec::with_capacity(n_tris);
    for (t_idx, w_tri) in welded.tris.iter().enumerate() {
        let p0 = welded.positions[w_tri[0] as usize];
        let p1 = welded.positions[w_tri[1] as usize];
        let p2 = welded.positions[w_tri[2] as usize];
        let cr = (p1 - p0).cross(&(p2 - p0));
        let n = if cr.norm_squared() > 1e-24 {
            cr.normalize()
        } else {
            Vector3::new(0.0, 0.0, 1.0)
        };
        raw_tri_normals.push(n);
        let fid = welded.tri_face_ids[t_idx];
        for &wi in w_tri {
            *face_vert_accum
                .entry((wi, fid))
                .or_insert_with(Vector3::zeros) += cr;
        }
    }

    let mut vert_cache: HashMap<(u32, u32), u32> = HashMap::new();
    let mut out_verts = Vec::with_capacity(mesh.vertices.len());
    let mut out_tris = Vec::with_capacity(n_tris);
    let mut out_fids = Vec::with_capacity(n_tris);

    for (t_idx, w_tri) in welded.tris.iter().enumerate() {
        let fid = welded.tri_face_ids[t_idx];
        let mut tri_idx = [0u32; 3];
        for (slot, &wi) in w_tri.iter().enumerate() {
            let idx = *vert_cache.entry((wi, fid)).or_insert_with(|| {
                let p = welded.positions[wi as usize];
                let n = face_vert_accum
                    .get(&(wi, fid))
                    .filter(|v| v.norm_squared() > 1e-24)
                    .map(|v| v.normalize())
                    .unwrap_or(raw_tri_normals[t_idx]);
                let id = out_verts.len() as u32;
                out_verts.push(Vertex::new([p.x, p.y, p.z], [n.x, n.y, n.z]));
                id
            });
            tri_idx[slot] = idx;
        }
        out_tris.push(tri_idx);
        out_fids.push(fid);
    }

    let out = TriangleMesh::with_faces(out_verts, out_tris, out_fids, mesh.faces.clone());

    let rep = validate_mesh(&out, None);
    if !rep.topology.is_watertight
        || rep.topology.boundary_edges_count > 0
        || rep.topology.non_manifold_edges_count > 0
        || !rep.geometry.is_positive_volume
        || rep.geometry.self_intersections_count > 0
    {
        return Err(CadError::InvalidParameter(format!(
            "draft angle_deg={angle_deg} produced invalid/self-intersecting mesh: {:?}",
            rep.issues
        )));
    }
    Ok(out)
}

/// Generates a structural rib along an open 2D polyline spine (`path_2d`) on `plane` and unions it onto `mesh` (`CAD-06`).
#[allow(clippy::too_many_arguments)]
pub fn add_rib_to_mesh(
    mesh: &TriangleMesh,
    path_2d: &[[f64; 2]],
    plane: &SketchPlane,
    thickness: f64,
    depth: f64,
    draft_angle_deg: f64,
    centered: bool,
    datums: Option<&BTreeMap<String, DatumPlane>>,
    settings: &TessellationSettings,
) -> Result<TriangleMesh, CadError> {
    if mesh.is_empty() {
        return Err(CadError::InvalidParameter(
            "Cannot add rib to an empty mesh".to_string(),
        ));
    }
    if path_2d.len() < 2 {
        return Err(CadError::InvalidParameter(
            "Rib path_2d requires at least 2 points".to_string(),
        ));
    }
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(CadError::InvalidParameter(
            "Rib thickness must be finite and > 0".to_string(),
        ));
    }
    if !depth.is_finite() || depth <= 0.0 {
        return Err(CadError::InvalidParameter(
            "Rib depth must be finite and > 0".to_string(),
        ));
    }
    for (i, p) in path_2d.iter().enumerate() {
        if !p[0].is_finite() || !p[1].is_finite() {
            return Err(CadError::InvalidParameter(format!(
                "Rib path_2d[{i}] must be finite"
            )));
        }
    }

    let n = path_2d.len();
    let half_t = 0.5 * thickness;
    let mut seg_normals: Vec<[f64; 2]> = Vec::with_capacity(n - 1);
    for i in 0..(n - 1) {
        let dx = path_2d[i + 1][0] - path_2d[i][0];
        let dy = path_2d[i + 1][1] - path_2d[i][1];
        let len = (dx * dx + dy * dy).sqrt();
        if len <= 1e-9 {
            return Err(CadError::InvalidParameter(format!(
                "Duplicate consecutive rib path points at index {i}"
            )));
        }
        // Left-hand normal (-dy, dx) / len
        seg_normals.push([-dy / len, dx / len]);
    }

    let mut left_rail = Vec::with_capacity(n);
    let mut right_rail = Vec::with_capacity(n);
    for i in 0..n {
        let off = if i == 0 {
            [seg_normals[0][0] * half_t, seg_normals[0][1] * half_t]
        } else if i + 1 == n {
            [
                seg_normals[n - 2][0] * half_t,
                seg_normals[n - 2][1] * half_t,
            ]
        } else {
            let n0 = seg_normals[i - 1];
            let n1 = seg_normals[i];
            let sx = n0[0] + n1[0];
            let sy = n0[1] + n1[1];
            let denom = (1.0 + n0[0] * n1[0] + n0[1] * n1[1]).max(0.25);
            [sx * (half_t / denom), sy * (half_t / denom)]
        };
        left_rail.push([path_2d[i][0] + off[0], path_2d[i][1] + off[1]]);
        right_rail.push([path_2d[i][0] - off[0], path_2d[i][1] - off[1]]);
    }

    // Assemble closed loop: right_rail forward -> left_rail reversed => CCW loop.
    let mut loop_2d = Vec::with_capacity(2 * n);
    loop_2d.extend_from_slice(&right_rail);
    for &p in left_rail.iter().rev() {
        loop_2d.push(p);
    }
    if signed_area_2d(&loop_2d) < 0.0 {
        loop_2d.reverse();
    }

    let resolved = plane.resolve(datums, Some(mesh))?;
    let rib_mesh = create_extrude_sketch_resolved(
        &ExtrudeSketchParams {
            profile: &loop_2d,
            segments: &[],
            holes: &[],
            hole_segments: &[],
            depth,
            resolved_plane: resolved,
            corner_fillet_radius: 0.0,
            vertex_fillets: &[],
            centered,
            draft_angle_deg,
            twist_deg: 0.0,
        },
        settings,
    )?;

    Ok(csg_union(mesh, &rib_mesh))
}

/// Splits `mesh` by a plane (`plane_origin`, `plane_normal`) and returns the retained half-space solid (`CAD-06`).
pub fn split_mesh_by_plane(
    mesh: &TriangleMesh,
    plane_origin: [f64; 3],
    plane_normal: [f64; 3],
    keep: SplitKeepMode,
) -> Result<TriangleMesh, CadError> {
    if mesh.is_empty() {
        return Err(CadError::InvalidParameter(
            "Cannot split an empty mesh".to_string(),
        ));
    }
    if !plane_origin.iter().all(|v| v.is_finite()) {
        return Err(CadError::InvalidParameter(
            "split plane_origin must be finite".to_string(),
        ));
    }
    let n_raw = Vector3::new(plane_normal[0], plane_normal[1], plane_normal[2]);
    if !n_raw.x.is_finite() || !n_raw.y.is_finite() || !n_raw.z.is_finite() || n_raw.norm_squared() <= 1e-14 {
        return Err(CadError::InvalidParameter(
            "split plane_normal must be a finite non-zero vector".to_string(),
        ));
    }
    let n = match keep {
        SplitKeepMode::Positive => n_raw.normalize(),
        SplitKeepMode::Negative => -n_raw.normalize(),
    };
    let o = Vector3::new(plane_origin[0], plane_origin[1], plane_origin[2]);

    let bbox = mesh.bounding_box();
    let diag = Vector3::new(
        bbox.max[0] - bbox.min[0],
        bbox.max[1] - bbox.min[1],
        bbox.max[2] - bbox.min[2],
    )
    .norm();
    let max_dist_from_origin = mesh
        .vertices
        .iter()
        .map(|v| (v.pos_vec() - o).norm())
        .fold(diag, f64::max);
    let half_s = (max_dist_from_origin * 2.5).max(1.0);

    let tmp = if n.z.abs() < 0.9 {
        Vector3::new(0.0, 0.0, 1.0)
    } else {
        Vector3::new(1.0, 0.0, 0.0)
    };
    let u = n.cross(&tmp).normalize();
    let v = n.cross(&u).normalize();

    let pt = |su: f64, sv: f64, sw: f64| -> [f64; 3] {
        let p = o + u * su + v * sv + n * sw;
        [p.x, p.y, p.z]
    };

    // Oriented half-space box: u,v in [-half_s, +half_s], w in [0, half_s]
    let c000 = pt(-half_s, -half_s, 0.0);
    let c100 = pt(half_s, -half_s, 0.0);
    let c110 = pt(half_s, half_s, 0.0);
    let c010 = pt(-half_s, half_s, 0.0);
    let c001 = pt(-half_s, -half_s, half_s);
    let c101 = pt(half_s, -half_s, half_s);
    let c111 = pt(half_s, half_s, half_s);
    let c011 = pt(-half_s, half_s, half_s);

    let mut verts = Vec::with_capacity(24);
    let mut tris = Vec::with_capacity(12);
    let mut fids = Vec::with_capacity(12);
    let mut emit_face = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3], nrm: Vector3<f64>, fid: u32| {
        push_quad_shortest_diag(&mut verts, &mut tris, a, b, c, d, [nrm.x, nrm.y, nrm.z]);
        fids.push(fid);
        fids.push(fid);
    };
    // Bottom w = 0 is the actual split cut plane (-n outward)
    emit_face(c000, c010, c110, c100, -n, 1);
    emit_face(c001, c101, c111, c011, n, 2);
    emit_face(c000, c100, c101, c001, -v, 3);
    emit_face(c010, c011, c111, c110, v, 4);
    emit_face(c000, c001, c011, c010, -u, 5);
    emit_face(c100, c110, c111, c101, u, 6);

    let cut_faces = vec![FaceInfo::new_descriptor(
        1,
        "split_cap",
        vec!["split_cap".into()],
        FaceKind::Plane,
        [-n.x, -n.y, -n.z],
        None,
    )];
    let half_box = TriangleMesh::with_faces(verts, tris, fids, cut_faces);

    let out = csg_intersection(mesh, &half_box);
    if out.is_empty() || out.volume() <= 1e-18 {
        return Err(CadError::InvalidParameter(
            "split_body produced an empty half-space (plane does not intersect solid)".to_string(),
        ));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;
    use crate::primitives::{create_box, create_cylinder};
    use crate::sketch::{create_extrude_sketch, SketchPlane};

    #[test]
    fn test_chamfer_box_top_edges_watertight_and_exact_volume() {
        // 40 x 30 x 20 mm box (in m: 0.04 x 0.03 x 0.02)
        let w = 0.040;
        let h = 0.030;
        let d = 0.020;
        let box_mesh = create_box(w, h, d);
        let c = 0.002; // 2 mm chamfer

        let chamfered = chamfer_mesh_edges(&box_mesh, c, Some("top"), None)
            .expect("chamfer_mesh_edges on box top should succeed");

        let rep = validate_mesh(&chamfered, Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);

        // Exact analytical removed volume for 4 mitered top chamfer edges of a w x h box:
        // Cross-section at depth z in [0, c] is (w - 2z)(h - 2z) => removed = (w + h)*c^2 - (4/3)*c^3.
        let expected_removed = (w + h) * c * c - (4.0 / 3.0) * c * c * c;
        let expected_vol = w * h * d - expected_removed;
        let actual_vol = chamfered.volume();
        let err_pct = ((actual_vol - expected_vol) / expected_vol).abs() * 100.0;
        assert!(
            err_pct < 1e-6,
            "chamfer volume mismatch: actual={actual_vol:.9}, expected={expected_vol:.9} (err={err_pct:.6}%)"
        );

        assert!(
            chamfered.faces.iter().any(|f| f.role == "chamfer"),
            "chamfered mesh must tag chamfer face(s)"
        );
    }

    #[test]
    fn test_chamfer_box_all_12_edges_watertight() {
        let box_mesh = create_box(0.04, 0.04, 0.04);
        let chamfered = chamfer_mesh_edges(&box_mesh, 0.002, None, None)
            .expect("chamfer_mesh_edges on all 12 box edges should succeed");

        let rep = validate_mesh(&chamfered, Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert!(chamfered.volume() < box_mesh.volume());
    }

    #[test]
    fn test_fillet_box_single_edge_watertight_and_volume() {
        let w = 0.04;
        let h = 0.03;
        let d = 0.02;
        let box_mesh = create_box(w, h, d);
        let r = 0.004; // 4 mm fillet between top and right
        let segs = 16;

        let filleted = fillet_mesh_edges(&box_mesh, r, segs, Some("top"), Some("right"))
            .expect("fillet_mesh_edges on single box edge should succeed");

        let rep = validate_mesh(&filleted, Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.boundary_edges_count, 0);

        let expected_removed = (1.0 - 0.25 * PI) * r * r * h;
        let expected_vol = w * h * d - expected_removed;
        let actual_vol = filleted.volume();
        let rel_err = ((actual_vol - expected_vol) / expected_vol).abs();
        assert!(
            rel_err < 1e-4,
            "single-edge fillet volume mismatch: actual={actual_vol:.9}, expected={expected_vol:.9}"
        );
        assert!(
            filleted.faces.iter().any(|f| f.name == "fillet:0"),
            "filleted mesh must expose 'fillet:0'"
        );
    }

    #[test]
    fn test_fillet_cylinder_top_cap_watertight() {
        let cyl = create_cylinder(0.025, 0.040, 32);
        let filleted = fillet_mesh_edges(&cyl, 0.003, 8, Some("top"), None)
            .expect("fillet_mesh_edges on cylinder top rim should succeed");

        let rep = validate_mesh(&filleted, Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert!(filleted.volume() < cyl.volume());
    }

    #[test]
    fn test_fillet_l_bracket_concave_inner_corner_watertight_and_exact_volume() {
        // L-bracket in XY: 60x60 outer with 20mm leg thickness, extruded 25mm along Z.
        // Inner concave corner is at (20, 20) between side_2 ((60,20)->(20,20)) and side_3 ((20,20)->(20,60)).
        let profile = [
            [0.0, 0.0],
            [0.060, 0.0],
            [0.060, 0.020],
            [0.020, 0.020],
            [0.020, 0.060],
            [0.0, 0.060],
        ];
        let depth = 0.025;
        let bracket = create_extrude_sketch(&profile, &[], depth, SketchPlane::Xy, 0.0, false)
            .expect("L-bracket extrusion should succeed");

        let r = 0.005; // 5 mm inner root fillet
        let segs = 16;
        let filleted = fillet_mesh_edges(&bracket, r, segs, Some("side_2"), Some("side_3"))
            .expect("concave inner-corner fillet on L-bracket should succeed");

        let rep = validate_mesh(&filleted, Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);

        // Volume must INCREASE by exact polygonized quarter-fillet web area * L
        // (and within 1% of analytical smooth (1 - pi/4) * R^2 * L).
        let exact_poly_added =
            (1.0 - 0.5 * (segs as f64) * (PI / (2.0 * segs as f64)).sin()) * r * r * depth;
        let expected_smooth_added = (1.0 - 0.25 * PI) * r * r * depth;
        let actual_added = filleted.volume() - bracket.volume();
        let poly_rel_err = ((actual_added - exact_poly_added) / exact_poly_added).abs();
        let smooth_rel_err = ((actual_added - expected_smooth_added) / expected_smooth_added).abs();
        assert!(
            poly_rel_err < 1e-6,
            "concave fillet polygonized added volume mismatch: actual={actual_added:.9e}, exact_poly={exact_poly_added:.9e}, rel_err={poly_rel_err:.6}"
        );
        assert!(
            smooth_rel_err < 0.01,
            "concave fillet smooth added volume mismatch: actual={actual_added:.9e}, expected={expected_smooth_added:.9e}, rel_err={smooth_rel_err:.4}"
        );
        assert!(
            filleted.faces.iter().any(|f| f.role == "fillet"),
            "filleted L-bracket must tag fillet face"
        );
    }

    #[test]
    fn test_shell_box_open_top_watertight_and_exact_volume() {
        let w = 0.050;
        let h = 0.040;
        let d = 0.030;
        let t = 0.002; // 2 mm wall thickness
        let box_mesh = create_box(w, h, d);

        let shelled = shell_mesh_part(&box_mesh, &["top".to_string()], t)
            .expect("shell_mesh_part on box with open top should succeed");

        let rep = validate_mesh(&shelled, Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);

        let expected_vol = w * h * d - (w - 2.0 * t) * (h - 2.0 * t) * (d - t);
        let actual_vol = shelled.volume();
        let rel_err = ((actual_vol - expected_vol) / expected_vol).abs();
        assert!(
            rel_err < 1e-6,
            "shell volume mismatch: actual={actual_vol:.9}, expected={expected_vol:.9}"
        );
        assert!(
            shelled.faces.iter().any(|f| f.name == "shell_inner"),
            "shelled part must tag inner cavity walls as 'shell_inner'"
        );
    }

    #[test]
    fn test_finishing_rejects_invalid_inputs() {
        let box_mesh = create_box(0.02, 0.02, 0.02);
        assert!(fillet_mesh_edges(&box_mesh, 0.0, 8, None, None).is_err());
        assert!(fillet_mesh_edges(&box_mesh, 0.002, 1, None, None).is_err());
        assert!(fillet_mesh_edges(&box_mesh, 0.002, 8, Some("nonexistent"), None).is_err());
        assert!(chamfer_mesh_edges(&box_mesh, -0.001, None, None).is_err());
        assert!(shell_mesh_part(&box_mesh, &["top".to_string()], 0.015).is_err());
        assert!(shell_mesh_part(&box_mesh, &["missing".to_string()], 0.002).is_err());
    }

    #[test]
    fn test_cad06_draft_rib_and_split_body() {
        let mut box_mesh = create_box(0.04, 0.04, 0.02);
        // 1. Draft the 4 lateral box faces by +10 deg outward from z=-0.01 bottom plane
        let drafted = draft_mesh_faces(
            &box_mesh,
            &["left".into(), "right".into(), "front".into(), "back".into()],
            10.0,
            [0.0, 0.0, -0.01],
            [0.0, 0.0, 1.0],
        )
        .expect("Box draft should succeed");
        let rep_d = validate_mesh(&drafted, Some(0));
        assert_eq!(rep_d.status, "PASS", "draft issues: {:?}", rep_d.issues);
        assert!(drafted.volume() > box_mesh.volume());

        // 2. Add structural rib across top of base box
        let ribbed = add_rib_to_mesh(
            &box_mesh,
            &[[-0.015, 0.0], [0.015, 0.0]],
            &SketchPlane::OffsetPrincipal {
                base: crate::sketch::PrincipalPlane::Xy,
                offset: 0.010,
            },
            0.004,
            0.012,
            3.0,
            false,
            None,
            &crate::tessellation::TessellationSettings::default(),
        )
        .expect("Add rib should succeed");
        let rep_r = validate_mesh(&ribbed, Some(0));
        assert_eq!(rep_r.status, "PASS", "rib issues: {:?}", rep_r.issues);
        assert!(ribbed.volume() > box_mesh.volume());

        // 3. Split body in half by Z=0 plane
        box_mesh.recompute_face_registry();
        let half = split_mesh_by_plane(&box_mesh, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], SplitKeepMode::Negative)
            .expect("Split body should succeed");
        let rep_s = validate_mesh(&half, Some(0));
        assert_eq!(rep_s.status, "PASS", "split issues: {:?}", rep_s.issues);
        assert!((half.volume() - 0.5 * box_mesh.volume()).abs() < 1e-8);
    }

    #[test]
    fn test_cad08_curvilinear_blade_root_and_variable_radius_fillet() {
        use crate::primitives::create_cone;

        // 1. Variable-radius linear taper fillet along box top-front edge (1.5mm -> 4.5mm)
        let box_mesh = create_box(0.06, 0.04, 0.03);
        let var_filleted = fillet_mesh_edges_advanced(
            &box_mesh,
            &FilletRadiusProfile::Variable {
                radius_start: 0.0015,
                radius_end: 0.0045,
                points: vec![],
            },
            6,
            Some("top"),
            Some("front"),
        )
        .expect("Variable-radius box edge fillet should succeed");
        let rep_v = validate_mesh(&var_filleted, Some(0));
        assert_eq!(rep_v.status, "PASS", "variable fillet issues: {:?}", rep_v.issues);
        assert!(var_filleted.volume() < box_mesh.volume());

        // 2. Curvilinear concave root fillet where NACA/blade boss meets a conical hub (varying dihedral & normals!)
        let mut hub = create_cone(0.028, 0.018, 0.030, 32);
        for f in &mut hub.faces {
            f.name = format!("hub:{}", f.name);
        }
        let mut blade = create_box(0.050, 0.006, 0.022);
        blade.translate([0.025, 0.0, 0.0]);
        for f in &mut blade.faces {
            f.name = format!("blade:{}", f.name);
        }
        let mut combined = csg_union(&hub, &blade);
        combined.recompute_face_registry();
        let filleted_root = fillet_mesh_edges_advanced(
            &combined,
            &FilletRadiusProfile::Constant { radius: 0.0020 },
            4,
            Some("blade:front"),
            Some("hub:side"),
        )
        .expect("Curvilinear conical hub-to-blade root fillet should succeed");
        let rep_c = validate_mesh(&filleted_root, Some(0));
        assert_eq!(rep_c.status, "PASS", "curvilinear root fillet issues: {:?}", rep_c.issues);
        assert!(filleted_root.volume() > combined.volume());

        // 3. Oversized radius reports helpful max_safe_radius hint
        let err_msg = fillet_mesh_edges(&box_mesh, 0.25, 4, Some("top"), Some("front"))
            .expect_err("Oversized fillet must error")
            .to_string();
        assert!(
            err_msg.contains("max_safe_radius"),
            "expected max_safe_radius hint in '{err_msg}'"
        );
    }
}
