//! 2D parametric sketch validation, corner filleting, hole bridging, triangulation, and 3D extrusion.

use std::f64::consts::PI;
use serde::{Deserialize, Serialize};

use crate::error::CadError;
use crate::tessellation::TessellationSettings;
use crate::topology::{FaceInfo, FaceKind, TriangleMesh, Vertex};

/// Principal coordinate plane on which a 2D sketch profile `(u, v)` is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SketchPlane {
    /// `(u, v) -> (x, y)`, extruded along `+Z` (`w -> z`).
    #[default]
    Xy,
    /// `(u, v) -> (x, z)`, extruded along `+Y` (`w -> y`).
    Xz,
    /// `(u, v) -> (y, z)`, extruded along `+X` (`w -> x`).
    Yz,
}

impl SketchPlane {
    /// Parses a plane name (`"xy"`, `"xz"`, `"yz"`, case-insensitive).
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "xy" => Ok(Self::Xy),
            "xz" => Ok(Self::Xz),
            "yz" => Ok(Self::Yz),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported sketch plane '{other}'. Supported planes are 'xy', 'xz', and 'yz'."
            ))),
        }
    }

    /// Canonical lowercase string identifier.
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Xy => "xy",
            Self::Xz => "xz",
            Self::Yz => "yz",
        }
    }

    /// Maps `(u, v, w)` into 3D coordinates `(x, y, z)`.
    #[inline]
    pub fn map_point(&self, u: f64, v: f64, w: f64) -> [f64; 3] {
        match self {
            Self::Xy => [u, v, w],
            Self::Xz => [u, w, v],
            Self::Yz => [w, u, v],
        }
    }

    /// Maps a unit normal/direction `(nu, nv, nw)` into 3D coordinates `(nx, ny, nz)`.
    #[inline]
    pub fn map_dir(&self, nu: f64, nv: f64, nw: f64) -> [f64; 3] {
        self.map_point(nu, nv, nw)
    }

    /// True if `(u, v, w) -> (x, y, z)` has negative determinant (requires triangle winding swap).
    #[inline]
    fn is_left_handed(&self) -> bool {
        matches!(self, Self::Xz)
    }

    fn cap_aliases(&self, is_top: bool) -> Vec<String> {
        match (self, is_top) {
            (Self::Xy, true) => vec!["top".into(), "max_z".into(), "+z".into()],
            (Self::Xy, false) => vec!["bottom".into(), "min_z".into(), "-z".into()],
            (Self::Xz, true) => vec!["top".into(), "max_y".into(), "+y".into()],
            (Self::Xz, false) => vec!["bottom".into(), "min_y".into(), "-y".into()],
            (Self::Yz, true) => vec!["top".into(), "max_x".into(), "+x".into()],
            (Self::Yz, false) => vec!["bottom".into(), "min_x".into(), "-x".into()],
        }
    }
}

#[inline]
fn sub2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

#[inline]
fn add2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

#[inline]
fn mul2(a: [f64; 2], s: f64) -> [f64; 2] {
    [a[0] * s, a[1] * s]
}

#[inline]
fn dot2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

#[inline]
fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[inline]
fn len2(a: [f64; 2]) -> f64 {
    dot2(a, a).sqrt()
}

#[inline]
fn dist_sq2(a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = sub2(a, b);
    dot2(d, d)
}

#[inline]
fn orient2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    cross2(sub2(b, a), sub2(c, a))
}

/// Computes the signed area of a closed 2D polygon (`> 0` for CCW, `< 0` for CW).
pub fn signed_area_2d(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    let n = poly.len();
    for i in 0..n {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % n];
        sum += p0[0] * p1[1] - p1[0] * p0[1];
    }
    0.5 * sum
}

fn point_on_segment_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], eps: f64) -> bool {
    let min_x = a[0].min(b[0]) - eps;
    let max_x = a[0].max(b[0]) + eps;
    let min_y = a[1].min(b[1]) - eps;
    let max_y = a[1].max(b[1]) + eps;
    if p[0] < min_x || p[0] > max_x || p[1] < min_y || p[1] > max_y {
        return false;
    }
    let ab = sub2(b, a);
    let len = len2(ab);
    if len <= eps {
        return dist_sq2(p, a) <= eps * eps;
    }
    cross2(ab, sub2(p, a)).abs() / len <= eps
}

/// Returns true if closed segments `[a, b]` and `[c, d]` intersect (including collinear overlap or touching).
fn segments_intersect_or_touch(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let eps = 1e-11;
    if a[0].max(b[0]) + eps < c[0].min(d[0])
        || c[0].max(d[0]) + eps < a[0].min(b[0])
        || a[1].max(b[1]) + eps < c[1].min(d[1])
        || c[1].max(d[1]) + eps < a[1].min(b[1])
    {
        return false;
    }

    let o1 = orient2(a, b, c);
    let o2 = orient2(a, b, d);
    let o3 = orient2(c, d, a);
    let o4 = orient2(c, d, b);

    let ab_len = len2(sub2(b, a)).max(1e-12);
    let cd_len = len2(sub2(d, c)).max(1e-12);
    let tol_ab = eps * ab_len;
    let tol_cd = eps * cd_len;

    if ((o1 > tol_ab && o2 < -tol_ab) || (o1 < -tol_ab && o2 > tol_ab))
        && ((o3 > tol_cd && o4 < -tol_cd) || (o3 < -tol_cd && o4 > tol_cd))
    {
        return true;
    }

    if o1.abs() <= tol_ab && point_on_segment_2d(c, a, b, eps) {
        return true;
    }
    if o2.abs() <= tol_ab && point_on_segment_2d(d, a, b, eps) {
        return true;
    }
    if o3.abs() <= tol_cd && point_on_segment_2d(a, c, d, eps) {
        return true;
    }
    if o4.abs() <= tol_cd && point_on_segment_2d(b, c, d, eps) {
        return true;
    }
    false
}

/// Returns true if open segments `(a, b)` and `(c, d)` properly cross in their interiors.
fn segments_properly_cross(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let eps = 1e-12;
    let o1 = orient2(a, b, c);
    let o2 = orient2(a, b, d);
    let o3 = orient2(c, d, a);
    let o4 = orient2(c, d, b);
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
}

fn clean_and_validate_polygon(raw: &[[f64; 2]], label: &str) -> Result<Vec<[f64; 2]>, CadError> {
    if raw.len() < 3 {
        return Err(CadError::InvalidParameter(format!(
            "{label} must contain at least 3 points, got {}",
            raw.len()
        )));
    }
    for (idx, pt) in raw.iter().enumerate() {
        if !pt[0].is_finite() || !pt[1].is_finite() {
            return Err(CadError::InvalidParameter(format!(
                "{label} vertex [{idx}] contains non-finite coordinates"
            )));
        }
    }

    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(raw.len());
    for &pt in raw {
        if let Some(&prev) = pts.last() {
            if dist_sq2(prev, pt) <= 1e-22 {
                continue;
            }
        }
        pts.push(pt);
    }
    if pts.len() >= 2 && dist_sq2(pts[0], *pts.last().unwrap()) <= 1e-22 {
        pts.pop();
    }

    if pts.len() < 3 {
        return Err(CadError::InvalidParameter(format!(
            "{label} must contain at least 3 distinct points after removing duplicates"
        )));
    }

    let area = signed_area_2d(&pts);
    if area.abs() <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "{label} has degenerate zero area ({area:.3e})"
        )));
    }

    let n = pts.len();
    for i in 0..n {
        let p_prev = pts[(i + n - 1) % n];
        let p_curr = pts[i];
        let p_next = pts[(i + 1) % n];
        let e1 = sub2(p_prev, p_curr);
        let e2 = sub2(p_next, p_curr);
        let l1 = len2(e1);
        let l2 = len2(e2);
        if l1 <= 1e-12 || l2 <= 1e-12 {
            return Err(CadError::InvalidParameter(format!(
                "{label} contains zero-length edge near vertex {i}"
            )));
        }
        let u1 = mul2(e1, 1.0 / l1);
        let u2 = mul2(e2, 1.0 / l2);
        if dot2(u1, u2) > 1.0 - 1e-12 && cross2(u1, u2).abs() <= 1e-9 {
            return Err(CadError::InvalidParameter(format!(
                "{label} contains a zero-angle foldback spike at vertex {i}"
            )));
        }
    }

    for i in 0..n {
        let i_next = (i + 1) % n;
        for j in (i + 2)..n {
            let j_next = (j + 1) % n;
            if i == 0 && j_next == 0 {
                continue;
            }
            if segments_intersect_or_touch(pts[i], pts[i_next], pts[j], pts[j_next]) {
                return Err(CadError::InvalidParameter(format!(
                    "{label} is self-intersecting between edges {i} and {j}"
                )));
            }
        }
    }

    Ok(pts)
}

fn point_in_polygon_strict(pt: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    let mut inside = false;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if point_on_segment_2d(pt, a, b, 1e-10) {
            return false;
        }
        let cond = (a[1] > pt[1]) != (b[1] > pt[1]);
        if cond {
            let x_intersect = a[0] + (pt[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if pt[0] < x_intersect {
                inside = !inside;
            }
        }
    }
    inside
}

fn polygons_edges_intersect(a: &[[f64; 2]], b: &[[f64; 2]]) -> bool {
    for i in 0..a.len() {
        let a0 = a[i];
        let a1 = a[(i + 1) % a.len()];
        for j in 0..b.len() {
            let b0 = b[j];
            let b1 = b[(j + 1) % b.len()];
            if segments_intersect_or_touch(a0, a1, b0, b1) {
                return true;
            }
        }
    }
    false
}

fn validate_holes_against_outer(
    outer: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
) -> Result<(), CadError> {
    for (h_idx, hole) in holes.iter().enumerate() {
        if polygons_edges_intersect(outer, hole) {
            return Err(CadError::InvalidParameter(format!(
                "Hole {h_idx} intersects or touches the outer sketch boundary"
            )));
        }
        for &pt in hole {
            if !point_in_polygon_strict(pt, outer) {
                return Err(CadError::InvalidParameter(format!(
                    "Hole {h_idx} lies outside the outer sketch boundary"
                )));
            }
        }
        for (h2_idx, hole2) in holes.iter().enumerate().skip(h_idx + 1) {
            if polygons_edges_intersect(hole, hole2) {
                return Err(CadError::InvalidParameter(format!(
                    "Hole {h_idx} intersects or touches hole {h2_idx}"
                )));
            }
            if point_in_polygon_strict(hole[0], hole2) || point_in_polygon_strict(hole2[0], hole) {
                return Err(CadError::InvalidParameter(format!(
                    "Hole {h_idx} and hole {h2_idx} are nested inside one another"
                )));
            }
        }
    }
    Ok(())
}

#[derive(Debug, Clone, Copy)]
struct LoopEdgeTag {
    start_idx: usize,
    end_idx: usize,
    is_arc: bool,
    group_id: usize,
}

/// Applies 2D circular corner fillets to a CCW outer polygon, returning the refined polygon and
/// per-edge metadata grouping arc segments per corner and straight segments per side.
fn fillet_ccw_polygon(
    poly: &[[f64; 2]],
    radius: f64,
    settings: &TessellationSettings,
) -> Result<(Vec<[f64; 2]>, Vec<LoopEdgeTag>), CadError> {
    let n = poly.len();
    if radius <= 1e-12 {
        let tags = (0..n)
            .map(|i| LoopEdgeTag {
                start_idx: i,
                end_idx: (i + 1) % n,
                is_arc: false,
                group_id: i,
            })
            .collect();
        return Ok((poly.to_vec(), tags));
    }

    struct CornerArc {
        t1: [f64; 2],
        t2: [f64; 2],
        arc_pts: Vec<[f64; 2]>,
    }

    let mut corners: Vec<Option<CornerArc>> = Vec::with_capacity(n);
    for i in 0..n {
        let p_prev = poly[(i + n - 1) % n];
        let p_curr = poly[i];
        let p_next = poly[(i + 1) % n];
        let e1 = sub2(p_prev, p_curr);
        let e2 = sub2(p_next, p_curr);
        let l1 = len2(e1);
        let l2 = len2(e2);
        let u1 = mul2(e1, 1.0 / l1);
        let u2 = mul2(e2, 1.0 / l2);

        let cos_theta = dot2(u1, u2).clamp(-1.0, 1.0);
        let theta = cos_theta.acos();
        if (PI - theta).abs() < 1e-5 {
            corners.push(None);
            continue;
        }
        if theta < 1e-5 {
            return Err(CadError::InvalidParameter(format!(
                "Cannot fillet degenerate zero-degree corner at vertex {i}"
            )));
        }

        let half_theta = 0.5 * theta;
        let t = radius / half_theta.tan();
        let max_half_edge = 0.5 * l1.min(l2);
        if t > 0.5 * l1 - 1e-9 || t > 0.5 * l2 - 1e-9 {
            return Err(CadError::InvalidParameter(format!(
                "corner_fillet_radius ({radius:.6} m) requires tangent offset ({t:.6} m) exceeding half the adjacent edge length ({max_half_edge:.6} m) at corner {i}"
            )));
        }

        let t1 = add2(p_curr, mul2(u1, t));
        let t2 = add2(p_curr, mul2(u2, t));
        let bisector = add2(u1, u2);
        let b_len = len2(bisector);
        if b_len <= 1e-12 {
            corners.push(None);
            continue;
        }
        let d = radius / half_theta.sin();
        let center = add2(p_curr, mul2(bisector, d / b_len));

        let r1 = sub2(t1, center);
        let r2 = sub2(t2, center);
        let a1 = r1[1].atan2(r1[0]);
        let sign = if cross2(r1, r2) >= 0.0 { 1.0 } else { -1.0 };
        let sweep = sign * (PI - theta);
        let n_seg = settings
            .calculate_segments_arc(radius, sweep.abs())
            .clamp(4, 32);

        let mut arc_pts = Vec::with_capacity(n_seg + 1);
        arc_pts.push(t1);
        for k in 1..n_seg {
            let ang = a1 + sweep * (k as f64) / (n_seg as f64);
            arc_pts.push([center[0] + radius * ang.cos(), center[1] + radius * ang.sin()]);
        }
        arc_pts.push(t2);

        corners.push(Some(CornerArc { t1, t2, arc_pts }));
    }

    let mut out_pts: Vec<[f64; 2]> = Vec::new();
    let mut edge_tags: Vec<LoopEdgeTag> = Vec::new();
    let mut next_group_id = 0usize;

    // Emit points and track whether each vertex pair is an arc or straight edge.
    // First emit corner arcs & connecting straight edges in order.
    let mut corner_start_end: Vec<(usize, usize)> = Vec::with_capacity(n);
    for i in 0..n {
        let g = next_group_id;
        next_group_id += 1;
        match &corners[i] {
            Some(c) => {
                let start_idx = out_pts.len();
                for pt in &c.arc_pts {
                    out_pts.push(*pt);
                }
                let end_idx = out_pts.len() - 1;
                for v in start_idx..end_idx {
                    edge_tags.push(LoopEdgeTag {
                        start_idx: v,
                        end_idx: v + 1,
                        is_arc: true,
                        group_id: g,
                    });
                }
                corner_start_end.push((start_idx, end_idx));
                let _ = (c.t1, c.t2);
            }
            None => {
                let idx = out_pts.len();
                out_pts.push(poly[i]);
                corner_start_end.push((idx, idx));
            }
        }
    }

    for i in 0..n {
        let next = (i + 1) % n;
        let from_idx = corner_start_end[i].1;
        let to_idx = corner_start_end[next].0;
        if dist_sq2(out_pts[from_idx], out_pts[to_idx]) > 1e-22 {
            let g = next_group_id;
            next_group_id += 1;
            edge_tags.push(LoopEdgeTag {
                start_idx: from_idx,
                end_idx: to_idx,
                is_arc: false,
                group_id: g,
            });
        }
    }

    // Reorder edge_tags to walk sequentially around the loop from start_idx 0 -> ... -> 0
    let m = out_pts.len();
    let mut ordered_tags: Vec<LoopEdgeTag> = Vec::with_capacity(m);
    for v in 0..m {
        let v_next = (v + 1) % m;
        if let Some(tag) = edge_tags
            .iter()
            .find(|t| t.start_idx == v && t.end_idx == v_next)
            .copied()
        {
            ordered_tags.push(tag);
        } else {
            let g = next_group_id;
            next_group_id += 1;
            ordered_tags.push(LoopEdgeTag {
                start_idx: v,
                end_idx: v_next,
                is_arc: false,
                group_id: g,
            });
        }
    }

    Ok((out_pts, ordered_tags))
}

/// Bridges a CW hole polygon into a CCW outer loop using Eberly's mutually-visible vertex algorithm.
fn bridge_hole_into_outer(
    outer_loop: &mut Vec<usize>,
    hole_loop: &[usize],
    pts: &[[f64; 2]],
) -> Result<(), CadError> {
    // 1. Find hole vertex M with maximum u (tie-break: max v)
    let mut m_pos = 0usize;
    for (idx, &v_idx) in hole_loop.iter().enumerate() {
        let p = pts[v_idx];
        let best = pts[hole_loop[m_pos]];
        if p[0] > best[0] + 1e-12 || ((p[0] - best[0]).abs() <= 1e-12 && p[1] > best[1]) {
            m_pos = idx;
        }
    }
    let m_idx = hole_loop[m_pos];
    let m = pts[m_idx];

    // 2. Raycast +u from M to find closest intersection with an outer loop edge (A, B)
    let n_out = outer_loop.len();
    let mut best_u = f64::INFINITY;
    let mut best_edge_i: Option<usize> = None;
    let mut best_s = 0.0_f64;

    for i in 0..n_out {
        let a_idx = outer_loop[i];
        let b_idx = outer_loop[(i + 1) % n_out];
        let a = pts[a_idx];
        let b = pts[b_idx];

        let dy = b[1] - a[1];
        if (a[1] <= m[1] && b[1] > m[1]) || (b[1] <= m[1] && a[1] > m[1]) {
            let s = (m[1] - a[1]) / dy;
            let u_hit = a[0] + s * (b[0] - a[0]);
            if u_hit >= m[0] - 1e-12 && u_hit < best_u {
                best_u = u_hit;
                best_edge_i = Some(i);
                best_s = s;
            }
        } else if dy.abs() <= 1e-13 && (a[1] - m[1]).abs() <= 1e-12 && a[0].max(b[0]) >= m[0] - 1e-12
        {
            let u_hit = a[0].min(b[0]).max(m[0]);
            if u_hit < best_u {
                best_u = u_hit;
                best_edge_i = Some(i);
                best_s = if a[0] <= b[0] { 0.0 } else { 1.0 };
            }
        }
    }

    let edge_i = best_edge_i.ok_or_else(|| {
        CadError::EvaluationError("Failed to find horizontal ray intersection for hole bridging".into())
    })?;
    let a_pos = edge_i;
    let b_pos = (edge_i + 1) % n_out;
    let a_idx = outer_loop[a_pos];
    let b_idx = outer_loop[b_pos];
    let a = pts[a_idx];
    let b = pts[b_idx];
    let hit_pt = [best_u, m[1]];

    // 3. Pick endpoint P of edge (A, B) with larger u (or exact vertex if hit is on endpoint)
    let mut vis_pos = if best_s <= 1e-9 {
        a_pos
    } else if best_s >= 1.0 - 1e-9 {
        b_pos
    } else if a[0] >= b[0] {
        a_pos
    } else {
        b_pos
    };
    let mut vis_idx = outer_loop[vis_pos];
    let mut p = pts[vis_idx];

    // 4. Check if any other vertex R in outer_loop lies inside triangle (M, hit_pt, P)
    let tri_area = orient2(m, hit_pt, p);
    if tri_area.abs() > 1e-15 {
        let mut best_cos = -2.0_f64;
        let mut best_dist_sq = f64::INFINITY;
        for (pos, &r_idx) in outer_loop.iter().enumerate() {
            if r_idx == vis_idx || r_idx == m_idx {
                continue;
            }
            let r = pts[r_idx];
            if dist_sq2(r, p) <= 1e-22 || dist_sq2(r, m) <= 1e-22 {
                continue;
            }
            if point_in_or_on_triangle(r, m, hit_pt, p) {
                let d = sub2(r, m);
                let l2 = dot2(d, d);
                if l2 <= 1e-22 {
                    continue;
                }
                let cos_ang = d[0] / l2.sqrt();
                if cos_ang > best_cos + 1e-12
                    || ((cos_ang - best_cos).abs() <= 1e-12 && l2 < best_dist_sq)
                {
                    best_cos = cos_ang;
                    best_dist_sq = l2;
                    vis_pos = pos;
                    vis_idx = r_idx;
                    p = r;
                }
            }
        }
    }
    let _ = p;

    // 5. Splice hole loop into outer_loop at vis_pos:
    // outer[0..=vis_pos] + hole[m_pos..] + hole[..=m_pos] + outer[vis_pos..]
    let h_len = hole_loop.len();
    let mut merged = Vec::with_capacity(n_out + h_len + 2);
    merged.extend_from_slice(&outer_loop[..=vis_pos]);
    for step in 0..=h_len {
        merged.push(hole_loop[(m_pos + step) % h_len]);
    }
    merged.extend_from_slice(&outer_loop[vis_pos..]);
    *outer_loop = merged;

    Ok(())
}

fn point_in_or_on_triangle(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let area2 = orient2(a, b, c);
    let sign = if area2 >= 0.0 { 1.0 } else { -1.0 };
    let o1 = orient2(a, b, p) * sign;
    let o2 = orient2(b, c, p) * sign;
    let o3 = orient2(c, a, p) * sign;
    let scale = area2.abs().max(1e-12);
    let eps = -1e-11 * scale.sqrt();
    o1 >= eps && o2 >= eps && o3 >= eps
}

fn min_angle_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    let ab = sub2(b, a);
    let bc = sub2(c, b);
    let ca = sub2(a, c);
    let lab = len2(ab);
    let lbc = len2(bc);
    let lca = len2(ca);
    if lab <= 1e-14 || lbc <= 1e-14 || lca <= 1e-14 {
        return 0.0;
    }
    let cos_a = (dot2(ab, mul2(ca, -1.0)) / (lab * lca)).clamp(-1.0, 1.0);
    let cos_b = (dot2(mul2(ab, -1.0), bc) / (lab * lbc)).clamp(-1.0, 1.0);
    let cos_c = (dot2(mul2(bc, -1.0), ca) / (lbc * lca)).clamp(-1.0, 1.0);
    cos_a.acos().min(cos_b.acos()).min(cos_c.acos())
}

/// Triangulates a CCW outer polygon with zero or more CW holes into triangles referencing `pts`.
fn triangulate_polygon_with_holes(
    pts: &[[f64; 2]],
    outer_count: usize,
    hole_ranges: &[(usize, usize)],
) -> Result<Vec<[usize; 3]>, CadError> {
    let mut active_loop: Vec<usize> = (0..outer_count).collect();

    if !hole_ranges.is_empty() {
        let mut sorted_holes: Vec<(f64, Vec<usize>)> = hole_ranges
            .iter()
            .map(|&(start, len)| {
                let indices: Vec<usize> = (start..start + len).collect();
                let max_u = indices
                    .iter()
                    .map(|&idx| pts[idx][0])
                    .fold(f64::NEG_INFINITY, f64::max);
                (max_u, indices)
            })
            .collect();
        sorted_holes.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));

        for (_, hole_indices) in sorted_holes {
            bridge_hole_into_outer(&mut active_loop, &hole_indices, pts)?;
        }
    }

    let mut tris = Vec::with_capacity(active_loop.len().saturating_sub(2));
    let mut guard = active_loop.len() * active_loop.len() + 16;

    while active_loop.len() > 3 && guard > 0 {
        guard -= 1;
        let len = active_loop.len();
        let mut best_ear: Option<(usize, f64)> = None;

        for i in 0..len {
            let p_idx = active_loop[(i + len - 1) % len];
            let c_idx = active_loop[i];
            let n_idx = active_loop[(i + 1) % len];

            if p_idx == c_idx || c_idx == n_idx || p_idx == n_idx {
                continue;
            }

            let p = pts[p_idx];
            let c = pts[c_idx];
            let n = pts[n_idx];

            let area2 = orient2(p, c, n);
            if area2 <= 1e-16 {
                continue;
            }

            let mut blocked = false;
            for (k, &q_idx) in active_loop.iter().enumerate() {
                if q_idx == p_idx || q_idx == c_idx || q_idx == n_idx {
                    continue;
                }
                let q = pts[q_idx];
                if dist_sq2(q, p) <= 1e-22 || dist_sq2(q, c) <= 1e-22 || dist_sq2(q, n) <= 1e-22 {
                    continue;
                }
                if point_in_or_on_triangle(q, p, c, n) {
                    blocked = true;
                    break;
                }
                let _ = k;
            }
            if blocked {
                continue;
            }

            // Ensure diagonal (p, n) does not properly cross any loop edge
            let mut diag_crosses = false;
            for e in 0..len {
                let e0 = active_loop[e];
                let e1 = active_loop[(e + 1) % len];
                if e0 == p_idx || e0 == n_idx || e1 == p_idx || e1 == n_idx {
                    continue;
                }
                if segments_properly_cross(p, n, pts[e0], pts[e1]) {
                    diag_crosses = true;
                    break;
                }
            }
            if diag_crosses {
                continue;
            }

            let quality = min_angle_2d(p, c, n);
            if best_ear.is_none_or(|(_, best_q)| quality > best_q) {
                best_ear = Some((i, quality));
            }
        }

        if let Some((ear_pos, _)) = best_ear {
            let p_idx = active_loop[(ear_pos + len - 1) % len];
            let c_idx = active_loop[ear_pos];
            let n_idx = active_loop[(ear_pos + 1) % len];
            tris.push([p_idx, c_idx, n_idx]);
            active_loop.remove(ear_pos);
        } else {
            // Fallback: strip a zero-area collinear vertex (e.g. from bridge coincidence)
            let mut stripped = false;
            for i in 0..len {
                let p_idx = active_loop[(i + len - 1) % len];
                let c_idx = active_loop[i];
                let n_idx = active_loop[(i + 1) % len];
                if p_idx == n_idx || orient2(pts[p_idx], pts[c_idx], pts[n_idx]).abs() <= 1e-14 {
                    active_loop.remove(i);
                    stripped = true;
                    break;
                }
            }
            if !stripped {
                return Err(CadError::EvaluationError(
                    "2D sketch ear-clipping triangulation failed to find a valid ear".into(),
                ));
            }
        }
    }

    if active_loop.len() == 3 {
        let a = active_loop[0];
        let b = active_loop[1];
        let c = active_loop[2];
        if a != b && b != c && a != c && orient2(pts[a], pts[b], pts[c]) > 1e-16 {
            tris.push([a, b, c]);
        }
    }

    if tris.is_empty() {
        return Err(CadError::EvaluationError(
            "2D sketch triangulation produced no valid triangles".into(),
        ));
    }

    Ok(tris)
}

/// Generates a watertight, outward-oriented 3D solid `TriangleMesh` by extruding a 2D closed profile
/// (with optional inner holes and 2D circular corner fillets) using default tessellation settings.
pub fn create_extrude_sketch(
    profile: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
    depth: f64,
    plane: SketchPlane,
    corner_fillet_radius: f64,
    centered: bool,
) -> Result<TriangleMesh, CadError> {
    create_extrude_sketch_with_settings(
        profile,
        holes,
        depth,
        plane,
        corner_fillet_radius,
        centered,
        &TessellationSettings::default(),
    )
}

/// Generates a watertight, outward-oriented 3D solid `TriangleMesh` by extruding a 2D closed profile
/// with adaptive tessellation settings.
pub fn create_extrude_sketch_with_settings(
    profile: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
    depth: f64,
    plane: SketchPlane,
    corner_fillet_radius: f64,
    centered: bool,
    settings: &TessellationSettings,
) -> Result<TriangleMesh, CadError> {
    if !depth.is_finite() || depth <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "Extrusion depth must be finite and positive (> 0), got: {depth}"
        )));
    }
    if !corner_fillet_radius.is_finite() || corner_fillet_radius < 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "corner_fillet_radius must be finite and >= 0, got: {corner_fillet_radius}"
        )));
    }

    let mut outer = clean_and_validate_polygon(profile, "Outer profile")?;
    if signed_area_2d(&outer) < 0.0 {
        outer.reverse();
    }

    let mut clean_holes = Vec::with_capacity(holes.len());
    for (idx, h) in holes.iter().enumerate() {
        let mut ch = clean_and_validate_polygon(h, &format!("Hole {idx}"))?;
        if signed_area_2d(&ch) > 0.0 {
            ch.reverse();
        }
        clean_holes.push(ch);
    }

    validate_holes_against_outer(&outer, &clean_holes)?;

    let (filleted_outer, outer_tags) =
        fillet_ccw_polygon(&outer, corner_fillet_radius, settings)?;

    if corner_fillet_radius > 1e-12 {
        // Ensure filleted outer polygon remains valid and encloses all holes
        let _ = clean_and_validate_polygon(&filleted_outer, "Filleted outer profile")?;
        validate_holes_against_outer(&filleted_outer, &clean_holes)?;
    }

    // Build unified 2D point table (outer first, then each hole)
    let mut pts_2d = Vec::new();
    let outer_count = filleted_outer.len();
    pts_2d.extend_from_slice(&filleted_outer);

    let mut hole_ranges = Vec::with_capacity(clean_holes.len());
    for h in &clean_holes {
        let start = pts_2d.len();
        pts_2d.extend_from_slice(h);
        hole_ranges.push((start, h.len()));
    }

    let cap_tris = triangulate_polygon_with_holes(&pts_2d, outer_count, &hole_ranges)?;

    let (w_bot, w_top) = if centered {
        (-0.5 * depth, 0.5 * depth)
    } else {
        (0.0, depth)
    };
    let flip_winding = plane.is_left_handed();

    // Compute minimum boundary edge length to subdivide tall thin walls along extrusion direction
    // without creating T-junctions on cap_top / cap_bottom.
    let mut min_edge_len = f64::INFINITY;
    for tag in &outer_tags {
        let l = len2(sub2(pts_2d[tag.end_idx], pts_2d[tag.start_idx]));
        if l > 1e-12 && l < min_edge_len {
            min_edge_len = l;
        }
    }
    for &(start, h_len) in &hole_ranges {
        for k in 0..h_len {
            let l = len2(sub2(
                pts_2d[start + (k + 1) % h_len],
                pts_2d[start + k],
            ));
            if l > 1e-12 && l < min_edge_len {
                min_edge_len = l;
            }
        }
    }
    let w_steps = if min_edge_len.is_finite() {
        ((depth / (min_edge_len * 4.0)).ceil() as usize).clamp(1, 16)
    } else {
        1
    };

    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let mut face_ids = Vec::new();
    let mut faces = Vec::new();

    // 1. Top Cap (fid = 1)
    let top_normal = plane.map_dir(0.0, 0.0, 1.0);
    let top_base = vertices.len() as u32;
    for &p in &pts_2d {
        vertices.push(Vertex::new(plane.map_point(p[0], p[1], w_top), top_normal));
    }
    for &[i0, i1, i2] in &cap_tris {
        let tri = if flip_winding {
            [top_base + i0 as u32, top_base + i2 as u32, top_base + i1 as u32]
        } else {
            [top_base + i0 as u32, top_base + i1 as u32, top_base + i2 as u32]
        };
        indices.push(tri);
        face_ids.push(1);
    }
    faces.push(FaceInfo::new_descriptor(
        1,
        "cap_top",
        plane.cap_aliases(true),
        FaceKind::Plane,
        top_normal,
        None,
    ));

    // 2. Bottom Cap (fid = 2)
    let bot_normal = plane.map_dir(0.0, 0.0, -1.0);
    let bot_base = vertices.len() as u32;
    for &p in &pts_2d {
        vertices.push(Vertex::new(plane.map_point(p[0], p[1], w_bot), bot_normal));
    }
    for &[i0, i1, i2] in &cap_tris {
        let tri = if flip_winding {
            [bot_base + i0 as u32, bot_base + i1 as u32, bot_base + i2 as u32]
        } else {
            [bot_base + i0 as u32, bot_base + i2 as u32, bot_base + i1 as u32]
        };
        indices.push(tri);
        face_ids.push(2);
    }
    faces.push(FaceInfo::new_descriptor(
        2,
        "cap_bottom",
        plane.cap_aliases(false),
        FaceKind::Plane,
        bot_normal,
        None,
    ));

    let mut next_fid = 3u32;

    // Helper closure to emit a single extruded wall segment from a -> b across w_steps
    let mut emit_wall_segment = |a: [f64; 2], b: [f64; 2], fid: u32| {
        let edge = sub2(b, a);
        let elen = len2(edge).max(1e-12);
        let n2 = [edge[1] / elen, -edge[0] / elen];
        let n3 = plane.map_dir(n2[0], n2[1], 0.0);

        let base = vertices.len() as u32;
        for step in 0..=w_steps {
            let t = (step as f64) / (w_steps as f64);
            let w = w_bot + (w_top - w_bot) * t;
            vertices.push(Vertex::new(plane.map_point(a[0], a[1], w), n3));
            vertices.push(Vertex::new(plane.map_point(b[0], b[1], w), n3));
        }

        for step in 0..w_steps {
            let row0 = base + (step as u32) * 2;
            let row1 = row0 + 2;
            let p0 = row0;
            let p1 = row0 + 1;
            let p2 = row1 + 1;
            let p3 = row1;

            // Split quad along shorter diagonal in 3D (all wall quads are rectangles so both diagonals equal)
            let (t1, t2) = if flip_winding {
                ([p0, p2, p1], [p0, p3, p2])
            } else {
                ([p0, p1, p2], [p0, p2, p3])
            };
            indices.push(t1);
            indices.push(t2);
            face_ids.push(fid);
            face_ids.push(fid);
        }
    };

    // 3. Outer Side Walls (`side_0..`)
    let mut side_counter = 0usize;
    let mut group_to_fid: Vec<(usize, u32)> = Vec::new();
    let extrude_axis = plane.map_dir(0.0, 0.0, 1.0);

    for tag in &outer_tags {
        let a = pts_2d[tag.start_idx];
        let b = pts_2d[tag.end_idx];
        let fid = if let Some(&(_, existing_fid)) =
            group_to_fid.iter().find(|&&(gid, _)| gid == tag.group_id)
        {
            existing_fid
        } else {
            let new_fid = next_fid;
            next_fid += 1;
            group_to_fid.push((tag.group_id, new_fid));

            let role = format!("side_{side_counter}");
            side_counter += 1;
            if tag.is_arc {
                faces.push(FaceInfo::new_descriptor(
                    new_fid,
                    role,
                    vec!["side".into(), "fillet".into()],
                    FaceKind::Cylinder,
                    extrude_axis,
                    Some(corner_fillet_radius),
                ));
            } else {
                let edge = sub2(b, a);
                let elen = len2(edge).max(1e-12);
                let n3 = plane.map_dir(edge[1] / elen, -edge[0] / elen, 0.0);
                faces.push(FaceInfo::new_descriptor(
                    new_fid,
                    role,
                    vec!["side".into()],
                    FaceKind::Plane,
                    n3,
                    None,
                ));
            }
            new_fid
        };
        emit_wall_segment(a, b, fid);
    }

    // 4. Inner Hole Walls (`inner_wall_0..`)
    let mut inner_counter = 0usize;
    for (h_idx, &(start, h_len)) in hole_ranges.iter().enumerate() {
        for k in 0..h_len {
            let a = pts_2d[start + k];
            let b = pts_2d[start + (k + 1) % h_len];
            let edge = sub2(b, a);
            let elen = len2(edge).max(1e-12);
            let n3 = plane.map_dir(edge[1] / elen, -edge[0] / elen, 0.0);

            let fid = next_fid;
            next_fid += 1;
            faces.push(FaceInfo::new_descriptor(
                fid,
                format!("inner_wall_{inner_counter}"),
                vec!["inner_wall".into(), format!("hole_{h_idx}")],
                FaceKind::Plane,
                n3,
                None,
            ));
            inner_counter += 1;
            emit_wall_segment(a, b, fid);
        }
    }

    Ok(TriangleMesh::with_faces(vertices, indices, face_ids, faces))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;

    #[test]
    fn test_l_bracket_with_corner_fillet() {
        // L-bracket profile in meters (100x80 mm outer, 20 mm flange thickness)
        let profile = vec![
            [0.0, 0.0],
            [0.10, 0.0],
            [0.10, 0.02],
            [0.02, 0.02],
            [0.02, 0.08],
            [0.0, 0.08],
        ];
        let depth = 0.03; // 30 mm
        let fillet_r = 0.004; // 4 mm
        let mesh = create_extrude_sketch(&profile, &[], depth, SketchPlane::Xy, fillet_r, true)
            .expect("L-bracket extrusion with corner fillet should succeed");

        let report = validate_mesh(&mesh, None);
        assert_eq!(report.status, "PASS", "issues: {:?}", report.issues);
        assert_eq!(report.topology.boundary_edges_count, 0);
        assert_eq!(report.topology.non_manifold_edges_count, 0);
        assert!(report.geometry.is_positive_volume);
        assert!(report.geometry.signed_volume > 0.0);

        // Expected area without fillet: 0.10*0.02 + 0.02*0.06 = 0.0032 m^2 -> vol = 9.6e-5 m^3
        // Fillet slightly changes area by (1 - pi/4)*r^2 on 5 convex and 1 concave corner.
        let expected_vol = 0.0032 * depth;
        assert!(
            (report.geometry.signed_volume - expected_vol).abs() < 5e-6,
            "unexpected volume: {} vs {}",
            report.geometry.signed_volume,
            expected_vol
        );

        assert!(mesh.faces.iter().any(|f| f.name == "cap_top"));
        assert!(mesh.faces.iter().any(|f| f.name == "cap_bottom"));
        assert!(mesh.faces.iter().any(|f| f.name == "side_0"));
        assert!(mesh
            .faces
            .iter()
            .any(|f| f.kind == FaceKind::Cylinder && f.aliases.iter().any(|a| a == "fillet")));
    }

    #[test]
    fn test_plate_with_polygonal_holes() {
        let outer = vec![[-0.05, -0.04], [0.05, -0.04], [0.05, 0.04], [-0.05, 0.04]];
        // Rectangular hole + triangular hole (intentionally mixed CW/CCW to test normalization)
        let hole_rect = vec![[-0.03, -0.015], [-0.03, 0.015], [-0.01, 0.015], [-0.01, -0.015]];
        let hole_tri = vec![[0.01, -0.01], [0.03, -0.01], [0.02, 0.02]];

        let mesh = create_extrude_sketch(
            &outer,
            &[hole_rect, hole_tri],
            0.01,
            SketchPlane::Xy,
            0.0,
            false,
        )
        .expect("Plate with holes should succeed");

        let report = validate_mesh(&mesh, None);
        assert_eq!(report.status, "PASS", "issues: {:?}", report.issues);
        assert_eq!(report.topology.boundary_edges_count, 0);
        assert_eq!(report.topology.genus.round() as i32, 2);

        // Exact volume = (0.10*0.08 - 0.02*0.03 - 0.5*0.02*0.03) * 0.01 = (0.008 - 0.0006 - 0.0003) * 0.01 = 7.1e-5 m^3
        let expected_vol = 7.1e-5;
        assert!(
            (report.geometry.signed_volume - expected_vol).abs() < 1e-8,
            "volume mismatch: {} vs {}",
            report.geometry.signed_volume,
            expected_vol
        );

        let aabb = mesh.bounding_box();
        assert!((aabb.min[2] - 0.0).abs() < 1e-9);
        assert!((aabb.max[2] - 0.01).abs() < 1e-9);
        assert!(mesh.faces.iter().any(|f| f.name == "inner_wall_0"));
    }

    #[test]
    fn test_extrude_all_planes_watertight_positive_volume() {
        let profile = vec![[0.0, 0.0], [0.04, 0.0], [0.04, 0.02], [0.0, 0.02]];
        for plane in [SketchPlane::Xy, SketchPlane::Xz, SketchPlane::Yz] {
            let mesh = create_extrude_sketch(&profile, &[], 0.015, plane, 0.0, true)
                .expect("Plane extrusion should succeed");
            let report = validate_mesh(&mesh, None);
            assert_eq!(
                report.status, "PASS",
                "plane {:?} failed: {:?}",
                plane, report.issues
            );
            assert_eq!(report.topology.boundary_edges_count, 0);
            assert_eq!(report.geometry.normals_vs_winding_mismatches, 0);
            assert!((report.geometry.signed_volume - 0.04 * 0.02 * 0.015).abs() < 1e-9);
        }
    }

    #[test]
    fn test_rejects_self_intersection_and_excessive_fillet() {
        // Bowtie self-intersecting polygon
        let bowtie = vec![[0.0, 0.0], [0.02, 0.02], [0.02, 0.0], [0.0, 0.02]];
        assert!(create_extrude_sketch(&bowtie, &[], 0.01, SketchPlane::Xy, 0.0, true).is_err());

        // Fillet radius exceeding half edge length
        let rect = vec![[0.0, 0.0], [0.01, 0.0], [0.01, 0.02], [0.0, 0.02]];
        assert!(create_extrude_sketch(&rect, &[], 0.01, SketchPlane::Xy, 0.006, true).is_err());
    }
}
