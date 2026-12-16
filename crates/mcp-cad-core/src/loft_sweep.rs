//! 3D Loft, 3D Sweep, and Surface Thicken generators (`CAD-04`, `CAD-05`, `CAD-06`).
//!
//! All dimensions and coordinates are strictly SI (`m`, `rad`).
//! Generates closed, watertight 2-manifold triangle meshes with semantic `FaceInfo` provenance.

use crate::error::CadError;
use crate::sketch::{
    evaluate_ccw_sketch_loop, evaluate_cw_hole_loop, offset_polygon_2d_miter,
    triangulate_polygon_with_holes, validate_holes_against_outer, DatumPlane, ResolvedSketchPlane,
    SketchPlane, SketchSegment, VertexFillet,
};
use crate::tessellation::TessellationSettings;
use crate::topology::{FaceInfo, FaceKind, TriangleMesh, Vertex};
use nalgebra::{Rotation3, Unit, Vector3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn default_one() -> f64 {
    1.0
}

fn default_true() -> bool {
    true
}

fn default_z_axis() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

fn default_sweep_segments() -> usize {
    48
}

/// Longitudinal interpolation strategy across sections of a loft.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum LoftInterpolation {
    #[default]
    Linear,
    SmoothSpline,
}

impl LoftInterpolation {
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "linear" => Ok(Self::Linear),
            "smooth_spline" | "spline" | "cubic" => Ok(Self::SmoothSpline),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported loft interpolation '{other}'. Expected 'linear' or 'smooth_spline'"
            ))),
        }
    }
}

/// Seam vertex correspondence strategy across closed loft sections.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SeamAlignment {
    #[default]
    AutoMinTwist,
    FixedIndex,
}

impl SeamAlignment {
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "auto_min_twist" | "auto" | "min_twist" => Ok(Self::AutoMinTwist),
            "fixed_index" | "fixed" => Ok(Self::FixedIndex),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported seam alignment '{other}'. Expected 'auto_min_twist' or 'fixed_index'"
            ))),
        }
    }
}

/// One planar closed 2D section placed on a 3D [`SketchPlane`] for [`create_loft_mesh`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LoftSection {
    #[serde(default)]
    pub profile: Vec<[f64; 2]>,
    #[serde(default)]
    pub segments: Vec<SketchSegment>,
    #[serde(default)]
    pub holes: Vec<Vec<[f64; 2]>>,
    #[serde(default)]
    pub hole_segments: Vec<Vec<SketchSegment>>,
    pub plane: SketchPlane,
    #[serde(default)]
    pub corner_fillet_radius: f64,
    #[serde(default)]
    pub vertex_fillets: Vec<VertexFillet>,
    /// Optional in-plane rotation (degrees) applied around `pivot` (or `[0, 0]`) before 3D mapping.
    #[serde(default)]
    pub twist_deg: f64,
    /// Optional in-plane uniform scale applied around `pivot` (or `[0, 0]`) before 3D mapping.
    #[serde(default = "default_one")]
    pub scale: f64,
    /// Optional 2D pivot `[u, v]` for `scale` and `twist_deg`. Defaults to `[0.0, 0.0]`.
    #[serde(default)]
    pub pivot: Option<[f64; 2]>,
}

/// Parameters controlling a multi-section 3D loft operation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LoftParams {
    pub sections: Vec<LoftSection>,
    #[serde(default)]
    pub guide_curves: Vec<Vec<[f64; 3]>>,
    #[serde(default)]
    pub interpolation: LoftInterpolation,
    #[serde(default)]
    pub seam_alignment: SeamAlignment,
    /// Optional hollow wall offset (meters). When `> 0`, creates an internal cavity through the loft.
    #[serde(default)]
    pub wall_thickness: f64,
    /// Optional explicit circumferential sample count per section ring.
    #[serde(default)]
    pub u_samples: Option<usize>,
    /// Optional longitudinal subdivisions per section span for smooth spline / guide curves.
    #[serde(default)]
    pub v_substeps: Option<usize>,
    /// Keep boundary caps sharp (true, default) or smooth longitudinal seam normals.
    #[serde(default = "default_true")]
    pub closed_caps: bool,
}

/// 3D trajectory path definition for [`create_sweep_mesh`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SweepPath {
    Polyline {
        points: Vec<[f64; 3]>,
    },
    Spline {
        points: Vec<[f64; 3]>,
    },
    Helix {
        radius: f64,
        pitch: f64,
        turns: f64,
        #[serde(default)]
        center: [f64; 3],
        #[serde(default = "default_z_axis")]
        axis: [f64; 3],
        #[serde(default = "default_true")]
        is_right_hand: bool,
    },
}

/// Cross-section frame transport strategy along a [`SweepPath`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SweepOrientation {
    #[default]
    Rmf,
    FixedUp {
        up: [f64; 3],
    },
    Frenet,
}

/// Parameters controlling a 3D profile sweep operation (`CAD-05`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SweepParams {
    #[serde(default)]
    pub profile: Vec<[f64; 2]>,
    #[serde(default)]
    pub segments: Vec<SketchSegment>,
    #[serde(default)]
    pub holes: Vec<Vec<[f64; 2]>>,
    #[serde(default)]
    pub hole_segments: Vec<Vec<SketchSegment>>,
    #[serde(default)]
    pub corner_fillet_radius: f64,
    #[serde(default)]
    pub vertex_fillets: Vec<VertexFillet>,
    pub path: SweepPath,
    #[serde(default)]
    pub orientation: SweepOrientation,
    #[serde(default)]
    pub twist_deg: f64,
    #[serde(default = "default_one")]
    pub scale_end: f64,
    /// Optional piecewise-linear scale profile `[s, scale]` along normalized path position `s` in `[0.0, 1.0]`.
    #[serde(default)]
    pub scale_points: Vec<[f64; 2]>,
    #[serde(default = "default_sweep_segments")]
    pub path_segments: usize,
}

#[derive(Default)]
struct MeshAccum {
    vertices: Vec<Vertex>,
    indices: Vec<[u32; 3]>,
    face_ids: Vec<u32>,
    faces: Vec<FaceInfo>,
}

impl MeshAccum {
    fn push_quad_indexed(&mut self, i0: u32, i1: u32, i2: u32, i3: u32, fid: u32) {
        let p0 = self.vertices[i0 as usize].pos_vec();
        let p1 = self.vertices[i1 as usize].pos_vec();
        let p2 = self.vertices[i2 as usize].pos_vec();
        let p3 = self.vertices[i3 as usize].pos_vec();
        let d02_sq = (p0 - p2).norm_squared();
        let d13_sq = (p1 - p3).norm_squared();
        if d02_sq <= d13_sq * 1.000001 {
            self.indices.push([i0, i1, i2]);
            self.indices.push([i0, i2, i3]);
        } else {
            self.indices.push([i0, i1, i3]);
            self.indices.push([i1, i2, i3]);
        }
        self.face_ids.push(fid);
        self.face_ids.push(fid);
    }

    fn into_mesh(self) -> TriangleMesh {
        TriangleMesh::with_faces(self.vertices, self.indices, self.face_ids, self.faces)
    }
}

#[derive(Clone)]
struct EvaluatedSection3d {
    outer_3d: Vec<Vector3<f64>>,
    holes_3d: Vec<Vec<Vector3<f64>>>,
    center: Vector3<f64>,
    plane_normal: Vector3<f64>,
}

fn vec3_of(p: [f64; 3]) -> Vector3<f64> {
    Vector3::new(p[0], p[1], p[2])
}

fn transform_2d_loop(pts: &[[f64; 2]], scale: f64, twist_deg: f64, pivot: [f64; 2]) -> Vec<[f64; 2]> {
    if (scale - 1.0).abs() <= 1e-12 && twist_deg.abs() <= 1e-12 {
        return pts.to_vec();
    }
    let rad = twist_deg.to_radians();
    let (s, c) = rad.sin_cos();
    pts.iter()
        .map(|&[u, v]| {
            let du = (u - pivot[0]) * scale;
            let dv = (v - pivot[1]) * scale;
            [pivot[0] + du * c - dv * s, pivot[1] + du * s + dv * c]
        })
        .collect()
}

fn polygon_signed_area_projected(ring: &[Vector3<f64>], axis: Vector3<f64>) -> f64 {
    if ring.len() < 3 {
        return 0.0;
    }
    let origin = ring[0];
    let mut sum = Vector3::zeros();
    for i in 1..(ring.len() - 1) {
        sum += (ring[i] - origin).cross(&(ring[i + 1] - origin));
    }
    0.5 * sum.dot(&axis)
}

fn mean_vec3(pts: &[Vector3<f64>]) -> Vector3<f64> {
    if pts.is_empty() {
        return Vector3::zeros();
    }
    let s: Vector3<f64> = pts.iter().copied().sum();
    s / (pts.len() as f64)
}

fn evaluate_loft_section(
    sec: &LoftSection,
    idx: usize,
    resolved: ResolvedSketchPlane,
    wall_thickness: f64,
    settings: &TessellationSettings,
) -> Result<EvaluatedSection3d, CadError> {
    if !sec.scale.is_finite() || sec.scale <= 1e-6 {
        return Err(CadError::InvalidParameter(format!(
            "Loft section {idx}: scale must be finite and > 0 (got {})",
            sec.scale
        )));
    }
    if !sec.twist_deg.is_finite() {
        return Err(CadError::InvalidParameter(format!(
            "Loft section {idx}: twist_deg must be finite"
        )));
    }
    let pivot = sec.pivot.unwrap_or([0.0, 0.0]);
    if !pivot[0].is_finite() || !pivot[1].is_finite() {
        return Err(CadError::InvalidParameter(format!(
            "Loft section {idx}: pivot must be finite"
        )));
    }

    let (outer_raw, _) = evaluate_ccw_sketch_loop(
        &sec.profile,
        &sec.segments,
        sec.corner_fillet_radius,
        &sec.vertex_fillets,
        settings,
        &format!("loft section {idx}"),
    )?;
    let mut outer_2d = transform_2d_loop(&outer_raw, sec.scale, sec.twist_deg, pivot);

    let mut holes_2d: Vec<Vec<[f64; 2]>> = Vec::new();
    let max_h = sec.holes.len().max(sec.hole_segments.len());
    for h_idx in 0..max_h {
        let poly = sec.holes.get(h_idx).map(Vec::as_slice).unwrap_or(&[]);
        let segs = sec
            .hole_segments
            .get(h_idx)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        if poly.is_empty() && segs.is_empty() {
            continue;
        }
        let (h_raw, _) = evaluate_cw_hole_loop(
            poly,
            segs,
            settings,
            &format!("loft section {idx} hole {h_idx}"),
        )?;
        holes_2d.push(transform_2d_loop(&h_raw, sec.scale, sec.twist_deg, pivot));
    }

    if wall_thickness > 0.0 {
        if !holes_2d.is_empty() {
            return Err(CadError::InvalidParameter(
                "Loft wall_thickness cannot be combined with explicit section holes".to_string(),
            ));
        }
        let raw_inner = offset_polygon_2d_miter(&outer_2d, -wall_thickness)?;
        // Trim any corner arc segments that collapsed or reversed past the medial axis (e.g. wall_thickness >= fillet_radius)
        let mut inner = raw_inner;
        let mut orig_seg_dirs: Vec<[f64; 2]> = (0..outer_2d.len())
            .map(|i| {
                let a = outer_2d[i];
                let b = outer_2d[(i + 1) % outer_2d.len()];
                [b[0] - a[0], b[1] - a[1]]
            })
            .collect();
        let _ = &mut orig_seg_dirs;
        for _ in 0..16 {
            if inner.len() <= 3 {
                break;
            }
            let mut next_loop: Vec<[f64; 2]> = Vec::with_capacity(inner.len());
            let mut changed = false;
            let k = inner.len();
            let mut i = 0;
            while i < k {
                let p = inner[i];
                let q = inner[(i + 1) % k];
                let seg_len = (q[0] - p[0]).hypot(q[1] - p[1]);
                if seg_len <= wall_thickness * 0.15 {
                    // Check if collapsing micro-corner points inside medial cusp
                    let p_prev = inner[(i + k - 1) % k];
                    let p_next = inner[(i + 2) % k];
                    let d_prev = [p[0] - p_prev[0], p[1] - p_prev[1]];
                    let d_edge = [q[0] - p[0], q[1] - p[1]];
                    let d_next = [p_next[0] - q[0], p_next[1] - q[1]];
                    if (d_edge[0] * d_prev[0] + d_edge[1] * d_prev[1]) < 0.0
                        || (d_edge[0] * d_next[0] + d_edge[1] * d_next[1]) < 0.0
                        || seg_len <= 1e-6
                    {
                        next_loop.push([0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])]);
                        i += 2;
                        changed = true;
                        continue;
                    }
                }
                next_loop.push(p);
                i += 1;
            }
            inner = next_loop;
            if !changed {
                break;
            }
        }
        if inner.len() < 3 {
            return Err(CadError::InvalidParameter(
                "Loft wall_thickness collapsed the inner cavity below 3 vertices".to_string(),
            ));
        }
        inner.reverse();
        holes_2d.push(inner);
    }

    if resolved.is_left_handed() {
        outer_2d.reverse();
        for h in &mut holes_2d {
            h.reverse();
        }
    }

    if !holes_2d.is_empty() {
        validate_holes_against_outer(&outer_2d, &holes_2d)?;
    }

    let outer_3d: Vec<Vector3<f64>> = outer_2d
        .iter()
        .map(|&p| vec3_of(resolved.map_point(p[0], p[1], 0.0)))
        .collect();
    let holes_3d: Vec<Vec<Vector3<f64>>> = holes_2d
        .iter()
        .map(|h| {
            h.iter()
                .map(|&p| vec3_of(resolved.map_point(p[0], p[1], 0.0)))
                .collect()
        })
        .collect();

    let center = mean_vec3(&outer_3d);
    Ok(EvaluatedSection3d {
        outer_3d,
        holes_3d,
        center,
        plane_normal: vec3_of(resolved.normal()).normalize(),
    })
}

fn resample_closed_loop_3d(pts_in: &[Vector3<f64>], n_out: usize) -> Result<Vec<Vector3<f64>>, CadError> {
    let mut pts: Vec<Vector3<f64>> = Vec::with_capacity(pts_in.len());
    for &p in pts_in {
        if pts
            .last()
            .map(|q| (p - q).norm() > 1e-8)
            .unwrap_or(true)
        {
            pts.push(p);
        }
    }
    if pts.len() >= 2 && (pts[0] - *pts.last().unwrap()).norm() <= 1e-8 {
        pts.pop();
    }
    let m = pts.len();
    if m < 3 || n_out < 3 {
        return Err(CadError::InvalidParameter(
            "Closed loop resampling requires at least 3 vertices".to_string(),
        ));
    }
    let mut edge_lens = Vec::with_capacity(m);
    let mut total_len = 0.0_f64;
    let mut min_e = f64::INFINITY;
    let mut max_e = 0.0_f64;
    for i in 0..m {
        let len = (pts[(i + 1) % m] - pts[i]).norm();
        edge_lens.push(len);
        total_len += len;
        if len > 1e-12 {
            min_e = min_e.min(len);
            max_e = max_e.max(len);
        }
    }
    if total_len <= 1e-12 {
        return Err(CadError::InvalidParameter(
            "Degenerate zero-perimeter closed sketch loop".to_string(),
        ));
    }
    if m == n_out && (m <= 16 || max_e <= min_e * 1.8) {
        return Ok(pts);
    }

    if m <= 16 && n_out >= 2 * m {
        let mut counts: Vec<usize> = edge_lens
            .iter()
            .map(|&l| ((l / total_len) * (n_out as f64)).round().max(1.0) as usize)
            .collect();
        let mut sum: usize = counts.iter().sum();
        while sum > n_out {
            if let Some((idx, _)) = counts
                .iter()
                .enumerate()
                .filter(|(_, &c)| c > 1)
                .max_by_key(|(_, &c)| c)
            {
                counts[idx] -= 1;
                sum -= 1;
            } else {
                break;
            }
        }
        while sum < n_out {
            if let Some((idx, _)) = edge_lens
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.partial_cmp(b.1).unwrap_or(std::cmp::Ordering::Equal))
            {
                counts[idx] += 1;
                sum += 1;
            } else {
                break;
            }
        }
        let mut out = Vec::with_capacity(n_out);
        for i in 0..m {
            let a = pts[i];
            let b = pts[(i + 1) % m];
            let c = counts[i];
            for k in 0..c {
                let t = (k as f64) / (c as f64);
                out.push(a * (1.0 - t) + b * t);
            }
        }
        return Ok(out);
    }

    let mut cum = Vec::with_capacity(m + 1);
    cum.push(0.0);
    for l in &edge_lens {
        cum.push(cum.last().copied().unwrap_or(0.0) + l);
    }

    let mut out = Vec::with_capacity(n_out);
    let mut seg_idx = 0usize;
    for k in 0..n_out {
        let s = total_len * (k as f64) / (n_out as f64);
        while seg_idx + 1 < m && cum[seg_idx + 1] < s {
            seg_idx += 1;
        }
        let seg_len = edge_lens[seg_idx].max(1e-12);
        let t = ((s - cum[seg_idx]) / seg_len).clamp(0.0, 1.0);
        let a = pts[seg_idx];
        let b = pts[(seg_idx + 1) % m];
        out.push(a * (1.0 - t) + b * t);
    }
    Ok(out)
}

fn align_ring_min_twist(prev: &[Vector3<f64>], next: &mut [Vector3<f64>]) {
    let n = prev.len();
    if n == 0 || next.len() != n {
        return;
    }
    let mut best_shift = 0usize;
    let mut best_cost = f64::INFINITY;
    for shift in 0..n {
        let mut cost = 0.0;
        for j in 0..n {
            cost += (prev[j] - next[(j + shift) % n]).norm_squared();
        }
        if cost < best_cost {
            best_cost = cost;
            best_shift = shift;
        }
    }
    if best_shift > 0 {
        next.rotate_left(best_shift);
    }
}

fn eval_catmull_rom_vec3(pts: &[Vector3<f64>], t: f64) -> Vector3<f64> {
    let n = pts.len();
    if n == 1 {
        return pts[0];
    }
    if n == 2 {
        return pts[0] * (1.0 - t) + pts[1] * t;
    }
    let scaled = t.clamp(0.0, 1.0) * ((n - 1) as f64);
    let seg = (scaled.floor() as usize).min(n - 2);
    let u = scaled - (seg as f64);

    let p1 = pts[seg];
    let p2 = pts[seg + 1];
    let p0 = if seg == 0 { p1 * 2.0 - p2 } else { pts[seg - 1] };
    let p3 = if seg + 2 >= n {
        p2 * 2.0 - p1
    } else {
        pts[seg + 2]
    };

    let u2 = u * u;
    let u3 = u2 * u;
    0.5 * ((p1 * 2.0)
        + (-p0 + p2) * u
        + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * u2
        + (-p0 + p1 * 3.0 - p2 * 3.0 + p3) * u3)
}

fn eval_polyline_arc_length(pts: &[Vector3<f64>], t: f64) -> Vector3<f64> {
    if pts.len() == 1 {
        return pts[0];
    }
    let mut cum = Vec::with_capacity(pts.len());
    cum.push(0.0_f64);
    for w in pts.windows(2) {
        let d = (w[1] - w[0]).norm();
        cum.push(cum.last().copied().unwrap_or(0.0) + d);
    }
    let total = *cum.last().unwrap_or(&0.0);
    if total <= 1e-12 {
        return pts[0];
    }
    let s = t.clamp(0.0, 1.0) * total;
    for i in 0..(pts.len() - 1) {
        if s <= cum[i + 1] + 1e-12 || i + 2 == pts.len() {
            let seg_len = (cum[i + 1] - cum[i]).max(1e-12);
            let u = ((s - cum[i]) / seg_len).clamp(0.0, 1.0);
            return pts[i] * (1.0 - u) + pts[i + 1] * u;
        }
    }
    *pts.last().unwrap_or(&pts[0])
}

/// Projects a 3D ring onto an orthonormal `(u_ax, v_ax)` frame aligned with `outward_normal`
/// and emits flat-shaded cap triangles matching `outward_normal`.
fn emit_planar_ring_cap(
    acc: &mut MeshAccum,
    outer_ring: &[Vector3<f64>],
    hole_rings: &[Vec<Vector3<f64>>],
    outward_normal: Vector3<f64>,
    face_id: u32,
    face_name: &str,
    aliases: Vec<String>,
) -> Result<(), CadError> {
    let origin = mean_vec3(outer_ring);
    let n = outward_normal.normalize();
    let mut ref_vec = outer_ring[0] - origin;
    ref_vec -= n * ref_vec.dot(&n);
    if ref_vec.norm_squared() <= 1e-14 {
        let tmp = if n.z.abs() < 0.9 {
            Vector3::new(0.0, 0.0, 1.0)
        } else {
            Vector3::new(1.0, 0.0, 0.0)
        };
        ref_vec = tmp - n * tmp.dot(&n);
    }
    let u_ax = ref_vec.normalize();
    let v_ax = n.cross(&u_ax).normalize();

    let mut pts_2d: Vec<[f64; 2]> = outer_ring
        .iter()
        .map(|p| {
            let d = p - origin;
            [d.dot(&u_ax), d.dot(&v_ax)]
        })
        .collect();
    let mut pts_3d: Vec<Vector3<f64>> = outer_ring.to_vec();

    let outer_area: f64 = (0..pts_2d.len())
        .map(|i| {
            let a = pts_2d[i];
            let b = pts_2d[(i + 1) % pts_2d.len()];
            a[0] * b[1] - b[0] * a[1]
        })
        .sum();
    if outer_area < 0.0 {
        pts_2d.reverse();
        pts_3d.reverse();
    }

    let outer_count = pts_2d.len();
    let mut hole_ranges = Vec::with_capacity(hole_rings.len());
    for h_ring in hole_rings {
        let start = pts_2d.len();
        let mut h2: Vec<[f64; 2]> = h_ring
            .iter()
            .map(|p| {
                let d = p - origin;
                [d.dot(&u_ax), d.dot(&v_ax)]
            })
            .collect();
        let mut h3 = h_ring.clone();
        let h_area: f64 = (0..h2.len())
            .map(|i| {
                let a = h2[i];
                let b = h2[(i + 1) % h2.len()];
                a[0] * b[1] - b[0] * a[1]
            })
            .sum();
        if h_area > 0.0 {
            h2.reverse();
            h3.reverse();
        }
        pts_2d.extend_from_slice(&h2);
        pts_3d.extend_from_slice(&h3);
        hole_ranges.push((start, h2.len()));
    }

    let tris = triangulate_polygon_with_holes(&pts_2d, outer_count, &hole_ranges)?;
    let n_arr = [n.x, n.y, n.z];
    let base_idx = acc.vertices.len() as u32;
    for p in &pts_3d {
        acc.vertices.push(Vertex::new([p.x, p.y, p.z], n_arr));
    }
    for [a, b, c] in tris {
        acc.indices
            .push([base_idx + a as u32, base_idx + b as u32, base_idx + c as u32]);
        acc.face_ids.push(face_id);
    }

    acc.faces.push(FaceInfo::new_descriptor(
        face_id,
        face_name,
        aliases,
        FaceKind::Plane,
        n_arr,
        None,
    ));
    Ok(())
}

/// Emits smooth-normal closed tube skin across aligned 3D rings.
fn emit_lofted_ring_skin(
    acc: &mut MeshAccum,
    rings: &[Vec<Vector3<f64>>],
    closed_along_v: bool,
    invert_side: bool,
    face_id: u32,
    face_name: &str,
    aliases: Vec<String>,
) -> Result<(), CadError> {
    if rings.len() < 2 {
        return Err(CadError::InvalidParameter(
            "Ring skin requires at least 2 stations".to_string(),
        ));
    }
    let m = rings.len();
    let n = rings[0].len();
    if n < 3 || rings.iter().any(|r| r.len() != n) {
        return Err(CadError::InvalidParameter(
            "All loft/sweep stations must have identical vertex count >= 3".to_string(),
        ));
    }

    let mut normals = vec![vec![Vector3::zeros(); n]; m];
    let v_spans = if closed_along_v { m } else { m - 1 };
    for i in 0..v_spans {
        let i_next = (i + 1) % m;
        for j in 0..n {
            let j_next = (j + 1) % n;
            let p00 = rings[i][j];
            let p10 = rings[i][j_next];
            let p01 = rings[i_next][j];
            let mut fnrm = (p10 - p00).cross(&(p01 - p00));
            if invert_side {
                fnrm = -fnrm;
            }
            if fnrm.norm_squared() > 1e-24 {
                normals[i][j] += fnrm;
                normals[i][j_next] += fnrm;
                normals[i_next][j_next] += fnrm;
                normals[i_next][j] += fnrm;
            }
        }
    }

    let mut grid_indices = vec![vec![0u32; n]; m];
    for i in 0..m {
        for j in 0..n {
            let p = rings[i][j];
            let nrm = if normals[i][j].norm_squared() > 1e-24 {
                normals[i][j].normalize()
            } else {
                Vector3::new(0.0, 0.0, 1.0)
            };
            grid_indices[i][j] = acc.vertices.len() as u32;
            acc.vertices
                .push(Vertex::new([p.x, p.y, p.z], [nrm.x, nrm.y, nrm.z]));
        }
    }

    for i in 0..v_spans {
        let i_next = (i + 1) % m;
        for j in 0..n {
            let j_next = (j + 1) % n;
            let i00 = grid_indices[i][j];
            let i10 = grid_indices[i][j_next];
            let i11 = grid_indices[i_next][j_next];
            let i01 = grid_indices[i_next][j];
            if invert_side {
                acc.push_quad_indexed(i10, i00, i01, i11, face_id);
            } else {
                acc.push_quad_indexed(i00, i10, i11, i01, face_id);
            }
        }
    }

    let n0 = normals[0][0];
    let n0_u = if n0.norm_squared() > 1e-24 {
        n0.normalize()
    } else {
        Vector3::new(0.0, 0.0, 1.0)
    };
    acc.faces.push(FaceInfo::new_descriptor(
        face_id,
        face_name,
        aliases,
        FaceKind::Other,
        [n0_u.x, n0_u.y, n0_u.z],
        None,
    ));
    Ok(())
}

/// Generates a watertight 3D lofted solid across 2+ sections with optional guide curves,
/// smooth cubic spline interpolation, seam alignment, and section holes (`CAD-04`).
pub fn create_loft_mesh(
    params: &LoftParams,
    datums: Option<&BTreeMap<String, DatumPlane>>,
    reference_mesh: Option<&TriangleMesh>,
    settings: &TessellationSettings,
) -> Result<TriangleMesh, CadError> {
    if params.sections.len() < 2 {
        return Err(CadError::InvalidParameter(
            "Loft requires at least 2 sections".to_string(),
        ));
    }
    if !params.wall_thickness.is_finite() || params.wall_thickness < 0.0 {
        return Err(CadError::InvalidParameter(
            "Loft wall_thickness must be finite and >= 0".to_string(),
        ));
    }

    let mut evaluated = Vec::with_capacity(params.sections.len());
    for (idx, sec) in params.sections.iter().enumerate() {
        let resolved = sec.plane.resolve(datums, reference_mesh)?;
        evaluated.push(evaluate_loft_section(
            sec,
            idx,
            resolved,
            params.wall_thickness,
            settings,
        )?);
    }

    let hole_count = evaluated[0].holes_3d.len();
    for (idx, ev) in evaluated.iter().enumerate().skip(1) {
        if ev.holes_3d.len() != hole_count {
            return Err(CadError::InvalidParameter(format!(
                "Loft section {idx} has {} hole(s), expected {} matching section 0",
                ev.holes_3d.len(),
                hole_count
            )));
        }
    }

    let k_sections = evaluated.len();
    let max_pts = evaluated
        .iter()
        .map(|s| s.outer_3d.len())
        .max()
        .unwrap_or(32);
    let all_equal_raw = evaluated.iter().all(|s| s.outer_3d.len() == max_pts);
    let needs_subdivision = !all_equal_raw
        || !params.guide_curves.is_empty()
        || params.u_samples.is_some();
    let n_outer = if let Some(u) = params.u_samples {
        u.max(8)
    } else if !needs_subdivision {
        max_pts
    } else {
        max_pts.max(32)
    };

    let mut base_outer_rings: Vec<Vec<Vector3<f64>>> = Vec::with_capacity(k_sections);
    let mut base_hole_rings: Vec<Vec<Vec<Vector3<f64>>>> = vec![Vec::with_capacity(k_sections); hole_count];

    for i in 0..k_sections {
        let tangent = if i + 1 < k_sections {
            evaluated[i + 1].center - evaluated[i].center
        } else {
            evaluated[i].center - evaluated[i - 1].center
        };
        let axis_dir = if tangent.norm_squared() > 1e-14 {
            tangent.normalize()
        } else {
            evaluated[i].plane_normal
        };

        let mut ring = resample_closed_loop_3d(&evaluated[i].outer_3d, n_outer)?;
        if polygon_signed_area_projected(&ring, axis_dir) < 0.0 {
            ring.reverse();
        }
        if i > 0 && params.seam_alignment == SeamAlignment::AutoMinTwist {
            align_ring_min_twist(&base_outer_rings[i - 1], &mut ring);
        }
        base_outer_rings.push(ring);

        for (h, hole_rings) in base_hole_rings.iter_mut().enumerate().take(hole_count) {
            let n_hole = evaluated
                .iter()
                .map(|s| s.holes_3d[h].len())
                .max()
                .unwrap_or(24)
                .max(16);
            let mut h_ring = resample_closed_loop_3d(&evaluated[i].holes_3d[h], n_hole)?;
            if polygon_signed_area_projected(&h_ring, axis_dir) > 0.0 {
                h_ring.reverse();
            }
            if i > 0 && params.seam_alignment == SeamAlignment::AutoMinTwist {
                align_ring_min_twist(&hole_rings[i - 1], &mut h_ring);
            }
            hole_rings.push(h_ring);
        }
    }

    let chord_len: f64 = evaluated
        .windows(2)
        .map(|w| (w[1].center - w[0].center).norm())
        .sum();
    if chord_len <= 1e-9 {
        return Err(CadError::InvalidParameter(
            "Loft sections have zero separation distance along the loft spine; place each section on a distinct 3D plane via section.plane (e.g. {\"base\":\"xy\",\"offset\":...} or {\"origin\":[x,y,z],\"normal\":[nx,ny,nz]}) or section.z_offset".to_string(),
        ));
    }

    let substeps = params
        .v_substeps
        .unwrap_or_else(|| {
            if params.interpolation == LoftInterpolation::SmoothSpline
                || !params.guide_curves.is_empty()
            {
                if k_sections >= 3 { 8 } else { 4 }
            } else {
                1
            }
        })
        .max(1);

    let total_spans = (k_sections - 1) * substeps;
    let m_stations = total_spans + 1;

    let sample_ring_station = |rings: &[Vec<Vector3<f64>>], t_global: f64| -> Vec<Vector3<f64>> {
        let nv = rings[0].len();
        let mut out = Vec::with_capacity(nv);
        for j in 0..nv {
            let col: Vec<Vector3<f64>> = rings.iter().map(|r| r[j]).collect();
            let p = match params.interpolation {
                LoftInterpolation::Linear => eval_polyline_arc_length(&col, t_global),
                LoftInterpolation::SmoothSpline => eval_catmull_rom_vec3(&col, t_global),
            };
            out.push(p);
        }
        out
    };

    let mut outer_stations: Vec<Vec<Vector3<f64>>> = (0..m_stations)
        .map(|s| {
            let t = (s as f64) / (total_spans as f64);
            sample_ring_station(&base_outer_rings, t)
        })
        .collect();

    if !params.guide_curves.is_empty() && outer_stations.len() >= 3 {
        let mut anchors: Vec<(usize, Vec<Vector3<f64>>)> = Vec::new();
        for (g_idx, curve) in params.guide_curves.iter().enumerate() {
            if curve.len() < 2 {
                return Err(CadError::InvalidParameter(format!(
                    "Guide curve {g_idx} must contain at least 2 3D points"
                )));
            }
            let c_vec: Vec<Vector3<f64>> = curve.iter().copied().map(vec3_of).collect();
            let p_start = c_vec[0];
            let anchor_j = (0..n_outer)
                .min_by(|&a, &b| {
                    let da = (base_outer_rings[0][a] - p_start).norm_squared();
                    let db = (base_outer_rings[0][b] - p_start).norm_squared();
                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                })
                .unwrap_or(0);
            anchors.push((anchor_j, c_vec));
        }

        for (s, station_slot) in outer_stations.iter_mut().enumerate().take(m_stations - 1).skip(1) {
            let t = (s as f64) / (total_spans as f64);
            let ring_orig = station_slot.clone();
            let mut ring_new = ring_orig.clone();
            for j in 0..n_outer {
                let mut weight_sum = 0.0_f64;
                let mut disp_sum = Vector3::zeros();
                for (anchor_j, g_pts) in &anchors {
                    let d_idx = ((j as isize - *anchor_j as isize).abs())
                        .min(n_outer as isize - (j as isize - *anchor_j as isize).abs())
                        as f64;
                    let ang_frac = d_idx / (n_outer as f64);
                    let w = (-ang_frac * ang_frac * 18.0).exp() + 1e-6;
                    let target = eval_catmull_rom_vec3(g_pts, t);
                    let delta = target - ring_orig[*anchor_j];
                    weight_sum += w;
                    disp_sum += delta * w;
                }
                if weight_sum > 1e-12 {
                    ring_new[j] = ring_orig[j] + disp_sum / weight_sum;
                }
            }
            *station_slot = ring_new;
        }
    }

    let mut hole_stations: Vec<Vec<Vec<Vector3<f64>>>> = Vec::with_capacity(hole_count);
    for base_rings in base_hole_rings.iter().take(hole_count) {
        let hs: Vec<Vec<Vector3<f64>>> = (0..m_stations)
            .map(|s| {
                let t = (s as f64) / (total_spans as f64);
                sample_ring_station(base_rings, t)
            })
            .collect();
        hole_stations.push(hs);
    }

    let mut acc = MeshAccum::default();
    let start_holes: Vec<Vec<Vector3<f64>>> = hole_stations.iter().map(|hs| hs[0].clone()).collect();
    let start_tangent = (outer_stations[1][0] - outer_stations[0][0])
        + (mean_vec3(&outer_stations[1]) - mean_vec3(&outer_stations[0]));
    let start_axis = if start_tangent.norm_squared() > 1e-14 {
        start_tangent.normalize()
    } else {
        evaluated[0].plane_normal
    };

    let last = m_stations - 1;
    let end_holes: Vec<Vec<Vector3<f64>>> = hole_stations.iter().map(|hs| hs[last].clone()).collect();
    let end_tangent = (outer_stations[last][0] - outer_stations[last - 1][0])
        + (mean_vec3(&outer_stations[last]) - mean_vec3(&outer_stations[last - 1]));
    let end_axis = if end_tangent.norm_squared() > 1e-14 {
        end_tangent.normalize()
    } else {
        evaluated[k_sections - 1].plane_normal
    };

    emit_planar_ring_cap(
        &mut acc,
        &outer_stations[0],
        &start_holes,
        -start_axis,
        1,
        "loft_start",
        vec!["cap_bottom".into(), "start".into()],
    )?;
    emit_planar_ring_cap(
        &mut acc,
        &outer_stations[last],
        &end_holes,
        end_axis,
        2,
        "loft_end",
        vec!["cap_top".into(), "end".into()],
    )?;
    emit_lofted_ring_skin(
        &mut acc,
        &outer_stations,
        false,
        false,
        3,
        "loft_side",
        vec!["side".into()],
    )?;
    for (h_idx, hs) in hole_stations.iter().enumerate() {
        // Hole rings are CW around +loft_axis, so forward quad skinning naturally faces inward into the hole.
        emit_lofted_ring_skin(
            &mut acc,
            hs,
            false,
            false,
            (4 + h_idx) as u32,
            &format!("loft_inner_{h_idx}"),
            vec!["inner_wall".into()],
        )?;
    }

    Ok(acc.into_mesh())
}

fn sample_sweep_path(
    path: &SweepPath,
    segments: usize,
) -> Result<(Vec<Vector3<f64>>, bool), CadError> {
    let segs = segments.clamp(4, 512);
    match path {
        SweepPath::Polyline { points } => {
            if points.len() < 2 {
                return Err(CadError::InvalidParameter(
                    "Sweep polyline path requires at least 2 points".to_string(),
                ));
            }
            let pts: Vec<Vector3<f64>> = points.iter().copied().map(vec3_of).collect();
            let closed = (pts[0] - *pts.last().unwrap()).norm() <= 1e-6 && pts.len() >= 4;
            let n_samples = if points.len() <= 2 {
                segs.min(16) + 1
            } else {
                points.len()
            };
            let out: Vec<Vector3<f64>> = if points.len() <= 2 {
                (0..n_samples)
                    .map(|k| eval_polyline_arc_length(&pts, (k as f64) / ((n_samples - 1) as f64)))
                    .collect()
            } else if closed {
                pts[..pts.len() - 1].to_vec()
            } else {
                pts
            };
            Ok((out, closed))
        }
        SweepPath::Spline { points } => {
            if points.len() < 2 {
                return Err(CadError::InvalidParameter(
                    "Sweep spline path requires at least 2 points".to_string(),
                ));
            }
            let pts: Vec<Vector3<f64>> = points.iter().copied().map(vec3_of).collect();
            let closed = (pts[0] - *pts.last().unwrap()).norm() <= 1e-6 && pts.len() >= 4;
            let count = if closed { segs } else { segs + 1 };
            let out: Vec<Vector3<f64>> = (0..count)
                .map(|k| {
                    let t = (k as f64) / (segs as f64);
                    eval_catmull_rom_vec3(&pts, t)
                })
                .collect();
            Ok((out, closed))
        }
        SweepPath::Helix {
            radius,
            pitch,
            turns,
            center,
            axis,
            is_right_hand,
        } => {
            if !radius.is_finite() || *radius <= 0.0 {
                return Err(CadError::InvalidParameter(
                    "Helix sweep radius must be > 0".to_string(),
                ));
            }
            if !pitch.is_finite() || pitch.abs() <= 1e-6 {
                return Err(CadError::InvalidParameter(
                    "Helix sweep pitch must be non-zero".to_string(),
                ));
            }
            if !turns.is_finite() || *turns <= 0.0 {
                return Err(CadError::InvalidParameter(
                    "Helix sweep turns must be > 0".to_string(),
                ));
            }
            let ax = vec3_of(*axis);
            if ax.norm_squared() <= 1e-14 {
                return Err(CadError::InvalidParameter(
                    "Helix axis must be non-zero".to_string(),
                ));
            }
            let z = ax.normalize();
            let tmp = if z.x.abs() < 0.9 {
                Vector3::new(1.0, 0.0, 0.0)
            } else {
                Vector3::new(0.0, 1.0, 0.0)
            };
            let u = z.cross(&tmp).normalize();
            let v = z.cross(&u).normalize();
            let c0 = vec3_of(*center);
            let total_steps = ((turns * (segs as f64)).round() as usize).clamp(8, 1024);
            let sign = if *is_right_hand { 1.0 } else { -1.0 };
            let total_h = pitch * turns;
            let out: Vec<Vector3<f64>> = (0..=total_steps)
                .map(|k| {
                    let frac = (k as f64) / (total_steps as f64);
                    let ang = sign * 2.0 * PI * turns * frac;
                    c0 + u * (radius * ang.cos())
                        + v * (radius * ang.sin())
                        + z * (total_h * (frac - 0.5))
                })
                .collect();
            Ok((out, false))
        }
    }
}

type SweepFrame = (Vector3<f64>, Vector3<f64>, Vector3<f64>);

fn compute_sweep_frames(
    pts: &[Vector3<f64>],
    closed: bool,
    orientation: SweepOrientation,
) -> Result<Vec<SweepFrame>, CadError> {
    let m = pts.len();
    if m < 2 {
        return Err(CadError::InvalidParameter(
            "Sweep path needs at least 2 sampled stations".to_string(),
        ));
    }

    let tangents: Vec<Vector3<f64>> = (0..m)
        .map(|i| {
            let d = if closed {
                pts[(i + 1) % m] - pts[(i + m - 1) % m]
            } else if i == 0 {
                pts[1] - pts[0]
            } else if i + 1 == m {
                pts[m - 1] - pts[m - 2]
            } else {
                pts[i + 1] - pts[i - 1]
            };
            if d.norm_squared() <= 1e-18 {
                Err(CadError::InvalidParameter(format!(
                    "Duplicate or degenerate sweep path points near station {i}"
                )))
            } else {
                Ok(d.normalize())
            }
        })
        .collect::<Result<Vec<_>, _>>()?;

    let t0 = tangents[0];
    let init_up = match orientation {
        SweepOrientation::FixedUp { up } => {
            let v = vec3_of(up);
            if v.norm_squared() <= 1e-14 {
                return Err(CadError::InvalidParameter(
                    "Sweep fixed_up vector must be non-zero".to_string(),
                ));
            }
            v.normalize()
        }
        _ => {
            if t0.z.abs() < 0.9 {
                Vector3::new(0.0, 0.0, 1.0)
            } else {
                Vector3::new(1.0, 0.0, 0.0)
            }
        }
    };

    let mut n0 = init_up - t0 * init_up.dot(&t0);
    if n0.norm_squared() <= 1e-12 {
        let fb = if t0.x.abs() < 0.9 {
            Vector3::new(1.0, 0.0, 0.0)
        } else {
            Vector3::new(0.0, 1.0, 0.0)
        };
        n0 = fb - t0 * fb.dot(&t0);
    }
    n0.normalize_mut();
    let b0 = t0.cross(&n0).normalize();

    let mut frames = Vec::with_capacity(m);
    frames.push((t0, n0, b0));

    for i in 1..m {
        let (prev_t, prev_n, _prev_b) = frames[i - 1];
        let curr_t = tangents[i];
        let mut curr_n = match orientation {
            SweepOrientation::FixedUp { up } => {
                let u = vec3_of(up).normalize();
                let proj = u - curr_t * u.dot(&curr_t);
                if proj.norm_squared() > 1e-10 {
                    proj.normalize()
                } else {
                    Rotation3::rotation_between(&prev_t, &curr_t)
                        .map(|r| r * prev_n)
                        .unwrap_or(prev_n)
                }
            }
            SweepOrientation::Frenet => {
                let prev_p = if i == 1 && !closed {
                    pts[0]
                } else {
                    pts[(i + m - 1) % m]
                };
                let next_p = if i + 1 == m && !closed {
                    pts[m - 1]
                } else {
                    pts[(i + 1) % m]
                };
                let curv = (next_p - pts[i]) - (pts[i] - prev_p);
                let proj = curv - curr_t * curv.dot(&curr_t);
                if proj.norm_squared() > 1e-12 {
                    let cand = proj.normalize();
                    if cand.dot(&prev_n) < 0.0 {
                        -cand
                    } else {
                        cand
                    }
                } else {
                    Rotation3::rotation_between(&prev_t, &curr_t)
                        .map(|r| r * prev_n)
                        .unwrap_or(prev_n)
                }
            }
            SweepOrientation::Rmf => {
                let rot = if prev_t.dot(&curr_t) < -0.9999 {
                    Rotation3::from_axis_angle(&Unit::new_normalize(prev_n), PI)
                } else {
                    Rotation3::rotation_between(&prev_t, &curr_t).unwrap_or_else(Rotation3::identity)
                };
                let cand = rot * prev_n;
                (cand - curr_t * cand.dot(&curr_t)).normalize()
            }
        };
        curr_n = (curr_n - curr_t * curr_n.dot(&curr_t)).normalize();
        let curr_b = curr_t.cross(&curr_n).normalize();
        frames.push((curr_t, curr_n, curr_b));
    }

    if closed && matches!(orientation, SweepOrientation::Rmf) && m >= 3 {
        let (_, end_n, _) = frames[m - 1];
        let (t_0, n_0, b_0) = frames[0];
        let proj = end_n - t_0 * end_n.dot(&t_0);
        if proj.norm_squared() > 1e-12 {
            let p_u = proj.normalize();
            let err_ang = p_u.dot(&b_0).atan2(p_u.dot(&n_0));
            for (i, frame) in frames.iter_mut().enumerate().take(m).skip(1) {
                let frac = (i as f64) / (m as f64);
                let fix = -err_ang * frac;
                let (t_i, n_i, b_i) = *frame;
                let new_n = (n_i * fix.cos() + b_i * fix.sin()).normalize();
                let new_b = t_i.cross(&new_n).normalize();
                *frame = (t_i, new_n, new_b);
            }
        }
    }

    Ok(frames)
}

/// Evaluates piecewise-linear scale at normalized path position `frac`, clamping outside `[s_min, s_max]`.
fn eval_scale_points(points: &[[f64; 2]], frac: f64) -> f64 {
    if points.len() == 1 || frac <= points[0][0] {
        return points[0][1];
    }
    for w in points.windows(2) {
        let [s0, sc0] = w[0];
        let [s1, sc1] = w[1];
        if frac <= s1 {
            let ds = s1 - s0;
            if ds <= 1e-12 {
                return sc1;
            }
            let u = ((frac - s0) / ds).clamp(0.0, 1.0);
            return sc0 + (sc1 - sc0) * u;
        }
    }
    points[points.len() - 1][1]
}

/// Sweeps a closed 2D profile (with optional holes and corner fillets) along a 3D path (`CAD-05`).
pub fn create_sweep_mesh(
    params: &SweepParams,
    settings: &TessellationSettings,
) -> Result<TriangleMesh, CadError> {
    if !params.scale_end.is_finite() || params.scale_end <= 1e-6 {
        return Err(CadError::InvalidParameter(
            "Sweep scale_end must be finite and > 0".to_string(),
        ));
    }
    for (idx, &[s, scale]) in params.scale_points.iter().enumerate() {
        if !s.is_finite() || !(0.0..=1.0).contains(&s) {
            return Err(CadError::InvalidParameter(format!(
                "Sweep scale_points[{idx}] position s must be finite and in [0.0, 1.0] (got {s})"
            )));
        }
        if !scale.is_finite() || scale <= 1e-6 {
            return Err(CadError::InvalidParameter(format!(
                "Sweep scale_points[{idx}] scale must be finite and > 1e-6 (got {scale})"
            )));
        }
    }
    let mut sorted_scale_points = params.scale_points.clone();
    sorted_scale_points.sort_by(|a, b| a[0].total_cmp(&b[0]));
    if !params.twist_deg.is_finite() {
        return Err(CadError::InvalidParameter(
            "Sweep twist_deg must be finite".to_string(),
        ));
    }

    let (outer_2d, _) = evaluate_ccw_sketch_loop(
        &params.profile,
        &params.segments,
        params.corner_fillet_radius,
        &params.vertex_fillets,
        settings,
        "sweep profile",
    )?;
    let mut holes_2d = Vec::new();
    let max_h = params.holes.len().max(params.hole_segments.len());
    for h_idx in 0..max_h {
        let poly = params.holes.get(h_idx).map(Vec::as_slice).unwrap_or(&[]);
        let segs = params
            .hole_segments
            .get(h_idx)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        if poly.is_empty() && segs.is_empty() {
            continue;
        }
        let (h_pts, _) =
            evaluate_cw_hole_loop(poly, segs, settings, &format!("sweep hole {h_idx}"))?;
        holes_2d.push(h_pts);
    }
    if !holes_2d.is_empty() {
        validate_holes_against_outer(&outer_2d, &holes_2d)?;
    }

    let (path_pts, closed) = sample_sweep_path(&params.path, params.path_segments)?;
    let frames = compute_sweep_frames(&path_pts, closed, params.orientation)?;
    let m = path_pts.len();

    let max_r = outer_2d
        .iter()
        .map(|&[u, v]| (u * u + v * v).sqrt())
        .fold(0.0_f64, f64::max);

    let mut outer_rings: Vec<Vec<Vector3<f64>>> = Vec::with_capacity(m);
    let mut hole_rings: Vec<Vec<Vec<Vector3<f64>>>> = vec![Vec::with_capacity(m); holes_2d.len()];

    for i in 0..m {
        let frac = if closed {
            (i as f64) / (m as f64)
        } else {
            (i as f64) / ((m - 1) as f64)
        };
        let scale = if sorted_scale_points.is_empty() {
            1.0 + (params.scale_end - 1.0) * frac
        } else {
            eval_scale_points(&sorted_scale_points, frac)
        };
        let twist = params.twist_deg * frac;
        let (_t, n_ax, b_ax) = frames[i];
        let origin = path_pts[i];

        if i > 0 && i + 1 < m && !closed {
            let d0 = path_pts[i] - path_pts[i - 1];
            let d1 = path_pts[i + 1] - path_pts[i];
            let l0 = d0.norm();
            let l1 = d1.norm();
            if l0 > 1e-12 && l1 > 1e-12 {
                let cos_a = (d0.dot(&d1) / (l0 * l1)).clamp(-1.0, 1.0);
                let bend_ang = cos_a.acos();
                if bend_ang > 1e-3 {
                    let approx_r = 0.5 * l0.min(l1) / (0.5 * bend_ang).tan().max(1e-6);
                    if scale * max_r > approx_r * 1.35 {
                        return Err(CadError::InvalidParameter(format!(
                            "Sweep path bend radius ({:.3} mm) is tighter than cross-section extent ({:.3} mm) near station {i}",
                            approx_r * 1000.0,
                            scale * max_r * 1000.0
                        )));
                    }
                }
            }
        }

        let o2 = transform_2d_loop(&outer_2d, scale, twist, [0.0, 0.0]);
        outer_rings.push(
            o2.iter()
                .map(|&[u, v]| origin + n_ax * u + b_ax * v)
                .collect(),
        );
        for (h_idx, h2_base) in holes_2d.iter().enumerate() {
            let h2 = transform_2d_loop(h2_base, scale, twist, [0.0, 0.0]);
            hole_rings[h_idx].push(
                h2.iter()
                    .map(|&[u, v]| origin + n_ax * u + b_ax * v)
                    .collect(),
            );
        }
    }

    let mut acc = MeshAccum::default();
    let mut face_id = 1u32;
    if !closed {
        let start_holes: Vec<Vec<Vector3<f64>>> = hole_rings.iter().map(|h| h[0].clone()).collect();
        let end_holes: Vec<Vec<Vector3<f64>>> = hole_rings.iter().map(|h| h[m - 1].clone()).collect();
        emit_planar_ring_cap(
            &mut acc,
            &outer_rings[0],
            &start_holes,
            -frames[0].0,
            face_id,
            "sweep_start",
            vec!["start".into()],
        )?;
        face_id += 1;
        emit_planar_ring_cap(
            &mut acc,
            &outer_rings[m - 1],
            &end_holes,
            frames[m - 1].0,
            face_id,
            "sweep_end",
            vec!["end".into()],
        )?;
        face_id += 1;
    }

    emit_lofted_ring_skin(
        &mut acc,
        &outer_rings,
        closed,
        false,
        face_id,
        "sweep_side",
        vec!["side".into()],
    )?;
    face_id += 1;

    for (h_idx, hs) in hole_rings.iter().enumerate() {
        // Hole rings are CW around +path_tangent, so forward quad skinning naturally faces inward into the hole.
        emit_lofted_ring_skin(
            &mut acc,
            hs,
            closed,
            false,
            face_id,
            &format!("sweep_inner_{h_idx}"),
            vec!["inner_wall".into()],
        )?;
        face_id += 1;
    }

    Ok(acc.into_mesh())
}

/// Thickens an open parametric `(u, v)` 3D surface grid `[rows][cols]` into a watertight closed solid (`CAD-06`).
pub fn create_thicken_surface_mesh(
    points_grid: &[Vec<[f64; 3]>],
    thickness: f64,
    thickness_grid: Option<&[Vec<f64>]>,
    symmetric: bool,
) -> Result<TriangleMesh, CadError> {
    let rows = points_grid.len();
    if rows < 2 {
        return Err(CadError::InvalidParameter(
            "thicken_surface requires at least 2 u-rows".to_string(),
        ));
    }
    let cols = points_grid[0].len();
    if cols < 2 || points_grid.iter().any(|r| r.len() != cols) {
        return Err(CadError::InvalidParameter(
            "thicken_surface requires a rectangular grid with at least 2 columns per row"
                .to_string(),
        ));
    }
    if let Some(tg) = thickness_grid {
        if tg.len() != rows || tg.iter().any(|r| r.len() != cols) {
            return Err(CadError::InvalidParameter(
                "thickness_grid dimensions must match points_grid dimensions".to_string(),
            ));
        }
    } else if !thickness.is_finite() || thickness <= 0.0 {
        return Err(CadError::InvalidParameter(
            "thicken_surface thickness must be finite and > 0".to_string(),
        ));
    }

    let mut normals = vec![vec![Vector3::zeros(); cols]; rows];
    for r in 0..rows {
        for c in 0..cols {
            let p = vec3_of(points_grid[r][c]);
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err(CadError::InvalidParameter(format!(
                    "Surface grid point [{r}][{c}] must be finite"
                )));
            }
            let du = if r == 0 {
                vec3_of(points_grid[1][c]) - p
            } else if r + 1 == rows {
                p - vec3_of(points_grid[rows - 2][c])
            } else {
                vec3_of(points_grid[r + 1][c]) - vec3_of(points_grid[r - 1][c])
            };
            let dv = if c == 0 {
                vec3_of(points_grid[r][1]) - p
            } else if c + 1 == cols {
                p - vec3_of(points_grid[r][cols - 2])
            } else {
                vec3_of(points_grid[r][c + 1]) - vec3_of(points_grid[r][c - 1])
            };
            let cr = du.cross(&dv);
            if cr.norm_squared() <= 1e-20 {
                return Err(CadError::InvalidParameter(format!(
                    "Degenerate surface tangent near grid node [{r}][{c}]"
                )));
            }
            normals[r][c] = cr.normalize();
        }
    }

    let mut top_pts = vec![vec![Vector3::zeros(); cols]; rows];
    let mut bot_pts = vec![vec![Vector3::zeros(); cols]; rows];
    for r in 0..rows {
        for c in 0..cols {
            let t_val = thickness_grid.map(|g| g[r][c]).unwrap_or(thickness);
            if !t_val.is_finite() || t_val <= 1e-6 {
                return Err(CadError::InvalidParameter(format!(
                    "Surface thickness at [{r}][{c}] must be finite and > 0 (got {t_val})"
                )));
            }
            let p = vec3_of(points_grid[r][c]);
            let n = normals[r][c];
            if symmetric {
                top_pts[r][c] = p + n * (0.5 * t_val);
                bot_pts[r][c] = p - n * (0.5 * t_val);
            } else {
                top_pts[r][c] = p + n * t_val;
                bot_pts[r][c] = p;
            }
        }
    }

    let mut acc = MeshAccum::default();

    let mut top_idx = vec![vec![0u32; cols]; rows];
    let mut bot_idx = vec![vec![0u32; cols]; rows];
    for r in 0..rows {
        for c in 0..cols {
            let pt = top_pts[r][c];
            let nt = normals[r][c];
            top_idx[r][c] = acc.vertices.len() as u32;
            acc.vertices
                .push(Vertex::new([pt.x, pt.y, pt.z], [nt.x, nt.y, nt.z]));
        }
    }
    for r in 0..(rows - 1) {
        for c in 0..(cols - 1) {
            acc.push_quad_indexed(
                top_idx[r][c],
                top_idx[r + 1][c],
                top_idx[r + 1][c + 1],
                top_idx[r][c + 1],
                1,
            );
        }
    }
    acc.faces.push(FaceInfo::new_descriptor(
        1,
        "surface_top",
        vec!["top".into()],
        FaceKind::Other,
        [normals[0][0].x, normals[0][0].y, normals[0][0].z],
        None,
    ));

    for r in 0..rows {
        for c in 0..cols {
            let pb = bot_pts[r][c];
            let nb = -normals[r][c];
            bot_idx[r][c] = acc.vertices.len() as u32;
            acc.vertices
                .push(Vertex::new([pb.x, pb.y, pb.z], [nb.x, nb.y, nb.z]));
        }
    }
    for r in 0..(rows - 1) {
        for c in 0..(cols - 1) {
            acc.push_quad_indexed(
                bot_idx[r][c],
                bot_idx[r][c + 1],
                bot_idx[r + 1][c + 1],
                bot_idx[r + 1][c],
                2,
            );
        }
    }
    acc.faces.push(FaceInfo::new_descriptor(
        2,
        "surface_bottom",
        vec!["bottom".into()],
        FaceKind::Other,
        [-normals[0][0].x, -normals[0][0].y, -normals[0][0].z],
        None,
    ));

    let mut perimeter: Vec<(Vector3<f64>, Vector3<f64>)> =
        Vec::with_capacity(2 * (rows + cols) - 4);
    for r in 0..rows {
        perimeter.push((top_pts[r][0], bot_pts[r][0]));
    }
    for c in 1..cols {
        perimeter.push((top_pts[rows - 1][c], bot_pts[rows - 1][c]));
    }
    for r in (0..(rows - 1)).rev() {
        perimeter.push((top_pts[r][cols - 1], bot_pts[r][cols - 1]));
    }
    for c in (1..(cols - 1)).rev() {
        perimeter.push((top_pts[0][c], bot_pts[0][c]));
    }

    let plen = perimeter.len();
    for k in 0..plen {
        let (t0, b0) = perimeter[k];
        let (t1, b1) = perimeter[(k + 1) % plen];
        let n_raw = (b0 - t0).cross(&(t1 - t0));
        let n_u = if n_raw.norm_squared() > 1e-24 {
            n_raw.normalize()
        } else {
            Vector3::new(1.0, 0.0, 0.0)
        };
        let n_arr = [n_u.x, n_u.y, n_u.z];
        let ia = acc.vertices.len() as u32;
        acc.vertices.push(Vertex::new([b0.x, b0.y, b0.z], n_arr));
        let ib = acc.vertices.len() as u32;
        acc.vertices.push(Vertex::new([b1.x, b1.y, b1.z], n_arr));
        let ic = acc.vertices.len() as u32;
        acc.vertices.push(Vertex::new([t1.x, t1.y, t1.z], n_arr));
        let id = acc.vertices.len() as u32;
        acc.vertices.push(Vertex::new([t0.x, t0.y, t0.z], n_arr));
        acc.push_quad_indexed(ia, ib, ic, id, 3);
    }
    acc.faces.push(FaceInfo::new_descriptor(
        3,
        "surface_edge",
        vec!["side".into()],
        FaceKind::Other,
        [1.0, 0.0, 0.0],
        None,
    ));

    Ok(acc.into_mesh())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;
    use crate::sketch::{PrincipalPlane, SketchPlane};

    #[test]
    fn test_cad04_loft_twisted_impeller_blade_and_hollow_shroud() {
        let settings = TessellationSettings::default();
        let sec0 = LoftSection {
            profile: vec![],
            segments: vec![SketchSegment::NacaAirfoil {
                code: "2412".to_string(),
                chord: 0.030,
                origin: [0.0, 0.0],
                angle_deg: 0.0,
                points: 24,
                thickness_scale: Some(1.0),
            }],
            holes: vec![],
            hole_segments: vec![],
            plane: SketchPlane::Xy,
            corner_fillet_radius: 0.0,
            vertex_fillets: vec![],
            twist_deg: -15.0,
            scale: 1.0,
            pivot: Some([0.015, 0.0]),
        };
        let sec1 = LoftSection {
            plane: SketchPlane::OffsetPrincipal {
                base: PrincipalPlane::Xy,
                offset: 0.025,
            },
            twist_deg: 5.0,
            scale: 0.85,
            ..sec0.clone()
        };
        let sec2 = LoftSection {
            plane: SketchPlane::OffsetPrincipal {
                base: PrincipalPlane::Xy,
                offset: 0.050,
            },
            twist_deg: 25.0,
            scale: 0.70,
            ..sec0.clone()
        };

        let blade = create_loft_mesh(
            &LoftParams {
                sections: vec![sec0, sec1, sec2],
                guide_curves: vec![],
                interpolation: LoftInterpolation::SmoothSpline,
                seam_alignment: SeamAlignment::AutoMinTwist,
                wall_thickness: 0.0,
                u_samples: None,
                v_substeps: Some(6),
                closed_caps: true,
            },
            None,
            None,
            &settings,
        )
        .expect("Loft NACA blade should succeed");
        let rep = validate_mesh(&blade, Some(0));
        assert_eq!(rep.status, "PASS", "loft blade issues: {:?}", rep.issues);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(blade.volume() > 0.0);

        let sq = LoftSection {
            profile: vec![
                [-0.02, -0.02],
                [0.02, -0.02],
                [0.02, 0.02],
                [-0.02, 0.02],
            ],
            segments: vec![],
            holes: vec![],
            hole_segments: vec![],
            plane: SketchPlane::Xy,
            corner_fillet_radius: 0.002,
            vertex_fillets: vec![],
            twist_deg: 0.0,
            scale: 1.0,
            pivot: None,
        };
        let circ = LoftSection {
            profile: vec![],
            segments: vec![SketchSegment::Circle {
                center: [0.0, 0.0],
                radius: 0.016,
            }],
            holes: vec![],
            hole_segments: vec![],
            plane: SketchPlane::OffsetPrincipal {
                base: PrincipalPlane::Xy,
                offset: 0.04,
            },
            corner_fillet_radius: 0.0,
            vertex_fillets: vec![],
            twist_deg: 0.0,
            scale: 1.0,
            pivot: None,
        };
        let duct = create_loft_mesh(
            &LoftParams {
                sections: vec![sq, circ],
                guide_curves: vec![],
                interpolation: LoftInterpolation::Linear,
                seam_alignment: SeamAlignment::AutoMinTwist,
                wall_thickness: 0.002,
                u_samples: Some(32),
                v_substeps: None,
                closed_caps: true,
            },
            None,
            None,
            &settings,
        )
        .expect("Hollow square-to-circle loft should succeed");
        let duct_rep = validate_mesh(&duct, Some(1));
        assert_eq!(duct_rep.status, "PASS", "hollow loft issues: {:?}", duct_rep.issues);
    }

    #[test]
    fn test_cad05_sweep_spline_and_closed_ring_with_hole() {
        let settings = TessellationSettings::default();
        let duct = create_sweep_mesh(
            &SweepParams {
                profile: vec![[-0.01, -0.006], [0.01, -0.006], [0.01, 0.006], [-0.01, 0.006]],
                segments: vec![],
                holes: vec![vec![[-0.007, -0.003], [-0.007, 0.003], [0.007, 0.003], [0.007, -0.003]]],
                hole_segments: vec![],
                corner_fillet_radius: 0.001,
                vertex_fillets: vec![],
                path: SweepPath::Spline {
                    points: vec![
                        [0.0, 0.0, 0.0],
                        [0.04, 0.015, 0.02],
                        [0.08, -0.010, 0.05],
                        [0.12, 0.0, 0.07],
                    ],
                },
                orientation: SweepOrientation::Rmf,
                twist_deg: 45.0,
                scale_end: 0.8,
                scale_points: vec![],
                path_segments: 36,
            },
            &settings,
        )
        .expect("Hollow spline sweep should succeed");
        let rep = validate_mesh(&duct, Some(1));
        assert_eq!(rep.status, "PASS", "sweep duct issues: {:?}", rep.issues);
        assert!(duct.volume() > 0.0);

        let ring = create_sweep_mesh(
            &SweepParams {
                profile: vec![],
                segments: vec![SketchSegment::Circle {
                    center: [0.0, 0.0],
                    radius: 0.004,
                }],
                holes: vec![],
                hole_segments: vec![],
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                path: SweepPath::Spline {
                    points: vec![
                        [0.03, 0.0, 0.0],
                        [0.0, 0.03, 0.0],
                        [-0.03, 0.0, 0.0],
                        [0.0, -0.03, 0.0],
                        [0.03, 0.0, 0.0],
                    ],
                },
                orientation: SweepOrientation::Rmf,
                twist_deg: 0.0,
                scale_end: 1.0,
                scale_points: vec![],
                path_segments: 48,
            },
            &settings,
        )
        .expect("Closed ring sweep should succeed");
        let ring_rep = validate_mesh(&ring, Some(1));
        assert_eq!(ring_rep.status, "PASS", "closed sweep issues: {:?}", ring_rep.issues);
    }

    #[test]
    fn test_cad05_sweep_variable_scale_points_d_profile() {
        let settings = TessellationSettings::default();
        // D-shaped cross-section (vertical chord + CCW semicircle arc), intentionally passed unsorted scale_points
        // covering clamping outside [0.1, 0.9] and piecewise-linear non-linear scaling.
        let d_segments = vec![
            SketchSegment::MoveTo { to: [0.0, -0.008] },
            SketchSegment::Arc {
                to: [0.0, 0.008],
                radius: None,
                center: Some([0.0, 0.0]),
                mid: None,
                bulge: None,
                ccw: Some(true),
                large_arc: false,
            },
            SketchSegment::Line { to: [0.0, -0.008] },
        ];
        let mesh = create_sweep_mesh(
            &SweepParams {
                profile: vec![],
                segments: d_segments.clone(),
                holes: vec![],
                hole_segments: vec![],
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                path: SweepPath::Spline {
                    points: vec![
                        [0.0, 0.0, 0.0],
                        [0.035, 0.015, 0.030],
                        [0.070, -0.012, 0.065],
                        [0.105, 0.004, 0.100],
                    ],
                },
                orientation: SweepOrientation::Rmf,
                twist_deg: 20.0,
                scale_end: 1.0,
                scale_points: vec![[0.9, 0.7], [0.1, 0.6], [0.45, 1.5], [0.7, 0.9]],
                path_segments: 40,
            },
            &settings,
        )
        .expect("Variable scale_points D-profile sweep should succeed");

        let rep = validate_mesh(&mesh, Some(0));
        assert_eq!(rep.status, "PASS", "variable scale sweep issues: {:?}", rep.issues);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(mesh.volume() > 0.0);

        // Verify clamping and piecewise-linear interpolation helper directly.
        let sorted = [[0.1, 0.6], [0.45, 1.5], [0.7, 0.9], [0.9, 0.7]];
        assert!((eval_scale_points(&sorted, 0.0) - 0.6).abs() < 1e-12);
        assert!((eval_scale_points(&sorted, 1.0) - 0.7).abs() < 1e-12);
        assert!((eval_scale_points(&sorted, 0.575) - 1.2).abs() < 1e-12);

        // Invalid scale_points s or scale should return InvalidParameter.
        let bad_s = create_sweep_mesh(
            &SweepParams {
                profile: vec![],
                segments: d_segments.clone(),
                holes: vec![],
                hole_segments: vec![],
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                path: SweepPath::Polyline {
                    points: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.05]],
                },
                orientation: SweepOrientation::Rmf,
                twist_deg: 0.0,
                scale_end: 1.0,
                scale_points: vec![[1.2, 1.0]],
                path_segments: 8,
            },
            &settings,
        );
        assert!(matches!(bad_s, Err(CadError::InvalidParameter(_))));

        let bad_scale = create_sweep_mesh(
            &SweepParams {
                profile: vec![],
                segments: d_segments,
                holes: vec![],
                hole_segments: vec![],
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                path: SweepPath::Polyline {
                    points: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.05]],
                },
                orientation: SweepOrientation::Rmf,
                twist_deg: 0.0,
                scale_end: 1.0,
                scale_points: vec![[0.5, 0.0]],
                path_segments: 8,
            },
            &settings,
        );
        assert!(matches!(bad_scale, Err(CadError::InvalidParameter(_))));
    }

    #[test]
    fn test_cad06_thicken_curved_impeller_blade_surface() {
        let rows = 8;
        let cols = 8;
        let mut grid = Vec::with_capacity(rows);
        let mut thick = Vec::with_capacity(rows);
        for r in 0..rows {
            let u = (r as f64) / ((rows - 1) as f64);
            let radius = 0.015 + u * 0.035;
            let mut row = Vec::with_capacity(cols);
            let mut trow = Vec::with_capacity(cols);
            for c in 0..cols {
                let v = (c as f64) / ((cols - 1) as f64);
                let theta = 0.8 * v + 0.35 * u;
                let z = (v - 0.5) * 0.018 + 0.004 * (PI * v).sin();
                row.push([radius * theta.cos(), radius * theta.sin(), z]);
                trow.push(0.0028 - 0.0010 * u);
            }
            grid.push(row);
            thick.push(trow);
        }
        let solid = create_thicken_surface_mesh(&grid, 0.002, Some(&thick), true)
            .expect("Thicken curved surface should succeed");
        let rep = validate_mesh(&solid, Some(0));
        assert_eq!(rep.status, "PASS", "thicken surface issues: {:?}", rep.issues);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(solid.volume() > 0.0);
    }
}
