//! Solid cross-section cap generation for planar mesh clipping (`clip_plane`).
//!
//! Extracts closed intersection loops from a `TriangleMesh` sliced by a [`ClipPlane`],
//! classifies outer boundaries vs. holes via 2D even-odd containment, bridges holes into
//! their enclosing contours, and triangulates the resulting planar polygons with ear-clipping.

use std::collections::HashMap;

use mcp_cad_core::topology::TriangleMesh;

use crate::offscreen::ClipPlane;
use crate::shader::CadVertex;

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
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
fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let len_sq = dot3(v, v);
    if len_sq > 1e-24 && len_sq.is_finite() {
        let inv = len_sq.sqrt().recip();
        [v[0] * inv, v[1] * inv, v[2] * inv]
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// Builds a right-handed orthonormal basis `(u, v)` on `plane` such that `u × v = plane.normal`.
fn plane_basis(normal: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let n = normalize3(normal);
    let ref_up = if n[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = normalize3(cross3(ref_up, n));
    let v = normalize3(cross3(n, u));
    (u, v)
}

#[inline]
fn project_to_plane_2d(p: [f64; 3], origin: [f64; 3], u: [f64; 3], v: [f64; 3]) -> [f64; 2] {
    let d = sub3(p, origin);
    [dot3(d, u), dot3(d, v)]
}

#[inline]
fn intersect_edge_canonical(a: [f64; 3], da: f64, b: [f64; 3], db: f64) -> [f64; 3] {
    // Order endpoints lexicographically so shared edges across unwelded triangles
    // yield bit-identical intersection coordinates.
    let (p0, d0, p1, d1) = if (a[0], a[1], a[2]) <= (b[0], b[1], b[2]) {
        (a, da, b, db)
    } else {
        (b, db, a, da)
    };
    let denom = d0 - d1;
    let t = if denom.abs() > 1e-24 {
        (d0 / denom).clamp(0.0, 1.0)
    } else {
        0.5
    };
    [
        p0[0] + (p1[0] - p0[0]) * t,
        p0[1] + (p1[1] - p0[1]) * t,
        p0[2] + (p1[2] - p0[2]) * t,
    ]
}

struct PointWelder {
    cell_size: f64,
    snap_eps_sq: f64,
    grid: HashMap<(i64, i64), Vec<usize>>,
    pts_2d: Vec<[f64; 2]>,
    pts_3d: Vec<[f64; 3]>,
}

impl PointWelder {
    fn new(snap_eps: f64) -> Self {
        Self {
            cell_size: (snap_eps * 4.0).max(1e-9),
            snap_eps_sq: snap_eps * snap_eps,
            grid: HashMap::new(),
            pts_2d: Vec::new(),
            pts_3d: Vec::new(),
        }
    }

    fn insert(&mut self, p2: [f64; 2], p3: [f64; 3]) -> usize {
        let gx = (p2[0] / self.cell_size).floor() as i64;
        let gy = (p2[1] / self.cell_size).floor() as i64;
        let mut best_idx: Option<usize> = None;
        let mut best_d2 = self.snap_eps_sq;

        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(bucket) = self.grid.get(&(gx + dx, gy + dy)) {
                    for &idx in bucket {
                        let q = self.pts_2d[idx];
                        let d2 = (q[0] - p2[0]).powi(2) + (q[1] - p2[1]).powi(2);
                        if d2 <= best_d2 {
                            best_d2 = d2;
                            best_idx = Some(idx);
                        }
                    }
                }
            }
        }

        if let Some(idx) = best_idx {
            return idx;
        }

        let idx = self.pts_2d.len();
        self.pts_2d.push(p2);
        self.pts_3d.push(p3);
        self.grid.entry((gx, gy)).or_default().push(idx);
        idx
    }
}

#[inline]
fn signed_area_2d(loop_indices: &[usize], pts: &[[f64; 2]]) -> f64 {
    let n = loop_indices.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[loop_indices[i]];
        let b = pts[loop_indices[(i + 1) % n]];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum * 0.5
}

fn simplify_collinear_loop(loop_indices: &mut Vec<usize>, pts: &[[f64; 2]]) {
    if loop_indices.len() <= 3 {
        return;
    }
    let mut changed = true;
    while changed && loop_indices.len() > 3 {
        changed = false;
        let len = loop_indices.len();
        let mut i = 0usize;
        while i < loop_indices.len() && loop_indices.len() > 3 {
            let cur_len = loop_indices.len();
            let prev = pts[loop_indices[(i + cur_len - 1) % cur_len]];
            let curr = pts[loop_indices[i]];
            let next = pts[loop_indices[(i + 1) % cur_len]];
            let ax = curr[0] - prev[0];
            let ay = curr[1] - prev[1];
            let bx = next[0] - curr[0];
            let by = next[1] - curr[1];
            let la = (ax * ax + ay * ay).sqrt();
            let lb = (bx * bx + by * by).sqrt();
            if la <= 1e-12 || lb <= 1e-12 {
                loop_indices.remove(i);
                changed = true;
                continue;
            }
            let cross = ax * by - ay * bx;
            let dot = ax * bx + ay * by;
            if cross.abs() <= 1e-9 * la * lb && dot > 0.0 {
                loop_indices.remove(i);
                changed = true;
                continue;
            }
            i += 1;
        }
        if len == loop_indices.len() {
            break;
        }
    }
}

fn point_in_loop_2d(pt: [f64; 2], loop_indices: &[usize], pts: &[[f64; 2]]) -> bool {
    let n = loop_indices.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let pi = pts[loop_indices[i]];
        let pj = pts[loop_indices[j]];
        let intersect = ((pi[1] > pt[1]) != (pj[1] > pt[1]))
            && (pt[0] < (pj[0] - pi[0]) * (pt[1] - pi[1]) / (pj[1] - pi[1]) + pi[0]);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Picks an interior sample point on `loop_indices` for nesting tests (handles touching corners cleanly).
fn loop_test_point(loop_indices: &[usize], pts: &[[f64; 2]]) -> [f64; 2] {
    let p0 = pts[loop_indices[0]];
    let p1 = pts[loop_indices[1]];
    [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])]
}

#[inline]
fn cross_2d(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

#[inline]
fn same_pt_2d(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) <= 1e-20
}

#[inline]
fn point_in_triangle_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let c1 = cross_2d(a, b, p);
    let c2 = cross_2d(b, c, p);
    let c3 = cross_2d(c, a, p);
    let eps = -1e-12;
    c1 >= eps && c2 >= eps && c3 >= eps
}

/// Bridges a CW `hole` loop into a CCW `outer` loop using Eberly's rightmost-vertex visibility test.
fn bridge_hole_into_outer(outer: &mut Vec<usize>, hole: &[usize], pts: &[[f64; 2]]) {
    if outer.len() < 3 || hole.len() < 3 {
        return;
    }

    // 1. Find rightmost vertex M in the hole
    let mut hole_max_pos = 0usize;
    let mut m_pt = pts[hole[0]];
    for (hi, &v_idx) in hole.iter().enumerate().skip(1) {
        let p = pts[v_idx];
        if p[0] > m_pt[0] || ((p[0] - m_pt[0]).abs() <= 1e-12 && p[1] > m_pt[1]) {
            m_pt = p;
            hole_max_pos = hi;
        }
    }
    let m_idx = hole[hole_max_pos];

    // 2. Ray cast +X from M against edges of `outer` to find closest intersection I
    let mut best_ix = f64::INFINITY;
    let mut best_edge: Option<(usize, usize)> = None;
    let out_n = outer.len();
    for ei in 0..out_n {
        let a_pos = ei;
        let b_pos = (ei + 1) % out_n;
        let pa = pts[outer[a_pos]];
        let pb = pts[outer[b_pos]];

        // Consider edges straddling m_pt[1] (with right-pointing interior check)
        if (pa[1] <= m_pt[1] && pb[1] > m_pt[1]) || (pb[1] <= m_pt[1] && pa[1] > m_pt[1]) {
            let t = (m_pt[1] - pa[1]) / (pb[1] - pa[1]);
            let ix = pa[0] + t * (pb[0] - pa[0]);
            if ix >= m_pt[0] - 1e-12 && ix < best_ix {
                best_ix = ix;
                best_edge = Some((a_pos, b_pos));
            }
        } else if (pa[1] - m_pt[1]).abs() <= 1e-12 && (pb[1] - m_pt[1]).abs() <= 1e-12 {
            // Horizontal edge at exact ray height
            let min_x = pa[0].min(pb[0]);
            if min_x >= m_pt[0] - 1e-12 && min_x < best_ix {
                best_ix = min_x;
                best_edge = Some((a_pos, b_pos));
            }
        }
    }

    let Some((ea_pos, eb_pos)) = best_edge else {
        return;
    };

    let pa = pts[outer[ea_pos]];
    let pb = pts[outer[eb_pos]];
    let i_pt = [best_ix, m_pt[1]];

    // Candidate P is the endpoint of edge (A, B) with larger X
    let mut visible_pos = if pa[0] >= pb[0] { ea_pos } else { eb_pos };
    let p_pt = pts[outer[visible_pos]];

    // 3. Check all reflex vertices of `outer` inside triangle (M, I, P)
    let mut best_cos = -f64::INFINITY;
    let mut best_dist_sq = f64::INFINITY;
    let mut found_reflex = false;

    for vi in 0..out_n {
        if vi == visible_pos {
            continue;
        }
        let r_pt = pts[outer[vi]];
        if same_pt_2d(r_pt, m_pt) || same_pt_2d(r_pt, p_pt) {
            continue;
        }
        let prev_r = pts[outer[(vi + out_n - 1) % out_n]];
        let next_r = pts[outer[(vi + 1) % out_n]];
        if cross_2d(prev_r, r_pt, next_r) >= -1e-12 {
            continue; // Not reflex
        }

        // Check if R is inside triangle (M, I, P) regardless of (M, I, P) winding
        let tri_area = cross_2d(m_pt, i_pt, p_pt);
        let in_tri = if tri_area > 1e-18 {
            point_in_triangle_2d(r_pt, m_pt, i_pt, p_pt)
        } else if tri_area < -1e-18 {
            point_in_triangle_2d(r_pt, m_pt, p_pt, i_pt)
        } else {
            false
        };

        if in_tri {
            let dx = r_pt[0] - m_pt[0];
            let dy = r_pt[1] - m_pt[1];
            let d2 = dx * dx + dy * dy;
            if d2 <= 1e-20 {
                continue;
            }
            let cos_ang = dx / d2.sqrt();
            if !found_reflex
                || cos_ang > best_cos + 1e-12
                || ((cos_ang - best_cos).abs() <= 1e-12 && d2 < best_dist_sq)
            {
                found_reflex = true;
                best_cos = cos_ang;
                best_dist_sq = d2;
                visible_pos = vi;
            }
        }
    }

    // 4. Splice the hole into `outer` right after `visible_pos`:
    //    ... -> V -> M -> (rest of hole) -> M -> V -> ...
    let v_idx = outer[visible_pos];
    let h_len = hole.len();
    let mut bridge = Vec::with_capacity(h_len + 2);
    for k in 0..h_len {
        bridge.push(hole[(hole_max_pos + k) % h_len]);
    }
    bridge.push(m_idx);
    bridge.push(v_idx);

    outer.splice((visible_pos + 1)..(visible_pos + 1), bridge);
}

/// Ear-clips a CCW simple polygon (possibly containing bridge seams) into triangles.
fn triangulate_ccw_polygon_2d(poly: &[usize], pts: &[[f64; 2]]) -> Vec<[u32; 3]> {
    if poly.len() < 3 {
        return Vec::new();
    }
    let mut ring = poly.to_vec();
    let mut tris = Vec::with_capacity(ring.len().saturating_sub(2));

    let max_iters = ring.len() * 2 + 16;
    let mut iters = 0usize;

    while ring.len() > 3 && iters < max_iters {
        iters += 1;
        let len = ring.len();
        let mut clipped = false;

        for i in 0..len {
            let i_prev = ring[(i + len - 1) % len];
            let i_curr = ring[i];
            let i_next = ring[(i + 1) % len];

            let a = pts[i_prev];
            let b = pts[i_curr];
            let c = pts[i_next];

            let area2 = cross_2d(a, b, c);
            if area2 <= 1e-14 {
                continue;
            }

            let mut contains_other = false;
            for (k, &v_idx) in ring.iter().enumerate() {
                if k == (i + len - 1) % len || k == i || k == (i + 1) % len {
                    continue;
                }
                let p = pts[v_idx];
                if same_pt_2d(p, a) || same_pt_2d(p, b) || same_pt_2d(p, c) {
                    continue;
                }
                if point_in_triangle_2d(p, a, b, c) {
                    contains_other = true;
                    break;
                }
            }

            if !contains_other {
                tris.push([i_prev as u32, i_curr as u32, i_next as u32]);
                ring.remove(i);
                clipped = true;
                break;
            }
        }

        if !clipped {
            // Degenerate/collinear fallback: clip the convex vertex with largest normalized area
            let mut best_i: Option<usize> = None;
            let mut best_score = -f64::INFINITY;
            for i in 0..len {
                let a = pts[ring[(i + len - 1) % len]];
                let b = pts[ring[i]];
                let c = pts[ring[(i + 1) % len]];
                let area2 = cross_2d(a, b, c);
                if area2 > 1e-16 {
                    let perim_sq = (a[0] - b[0]).powi(2)
                        + (a[1] - b[1]).powi(2)
                        + (b[0] - c[0]).powi(2)
                        + (b[1] - c[1]).powi(2)
                        + (c[0] - a[0]).powi(2)
                        + (c[1] - a[1]).powi(2);
                    let score = area2 / perim_sq.max(1e-24);
                    if score > best_score {
                        best_score = score;
                        best_i = Some(i);
                    }
                }
            }
            if let Some(i) = best_i {
                let i_prev = ring[(i + len - 1) % len];
                let i_curr = ring[i];
                let i_next = ring[(i + 1) % len];
                tris.push([i_prev as u32, i_curr as u32, i_next as u32]);
                ring.remove(i);
            } else {
                // Remove zero-area spike vertex if any
                let mut removed = false;
                for i in 0..len {
                    let i_prev = ring[(i + len - 1) % len];
                    let i_curr = ring[i];
                    let i_next = ring[(i + 1) % len];
                    if cross_2d(pts[i_prev], pts[i_curr], pts[i_next]).abs() <= 1e-14 {
                        ring.remove(i);
                        removed = true;
                        break;
                    }
                }
                if !removed {
                    break;
                }
            }
        }
    }

    if ring.len() == 3 {
        let a = pts[ring[0]];
        let b = pts[ring[1]];
        let c = pts[ring[2]];
        if cross_2d(a, b, c) > 1e-16 {
            tris.push([ring[0] as u32, ring[1] as u32, ring[2] as u32]);
        }
    }

    tris
}

/// Builds closed cross-section cap triangles for a `TriangleMesh` sliced by `plane`.
///
/// The resulting cap lies on `plane`, has vertex normals equal to `plane.normal` (facing
/// toward the discarded half-space), and respects inner holes/cavities via 2D even-odd
/// containment and hole bridging.
pub(crate) fn build_clip_cap_geometry(
    mesh: &TriangleMesh,
    plane: &ClipPlane,
) -> (Vec<CadVertex>, Vec<[u32; 3]>) {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return (Vec::new(), Vec::new());
    }

    let bbox = mesh.bounding_box();
    let dx = bbox.max[0] - bbox.min[0];
    let dy = bbox.max[1] - bbox.min[1];
    let dz = bbox.max[2] - bbox.min[2];
    let diag = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-6);

    let sym_eps = (diag * 1e-10).max(1e-12);
    let snap_eps = (diag * 1e-5).max(1e-8);
    let min_loop_area = diag * diag * 1e-12;

    let (u, v) = plane_basis(plane.normal);
    let mut welder = PointWelder::new(snap_eps);
    let mut directed_edges: Vec<(usize, usize)> = Vec::new();

    for tri in &mesh.indices {
        let (Some(mv0), Some(mv1), Some(mv2)) = (
            mesh.vertices.get(tri[0] as usize),
            mesh.vertices.get(tri[1] as usize),
            mesh.vertices.get(tri[2] as usize),
        ) else {
            continue;
        };

        let p0 = mv0.position;
        let p1 = mv1.position;
        let p2 = mv2.position;

        let raw_d0 = plane.signed_distance(p0);
        let raw_d1 = plane.signed_distance(p1);
        let raw_d2 = plane.signed_distance(p2);

        let perturb = |d: f64| if d.abs() <= sym_eps { -sym_eps } else { d };
        let d0 = perturb(raw_d0);
        let d1 = perturb(raw_d1);
        let d2 = perturb(raw_d2);

        let min_d = d0.min(d1).min(d2);
        let max_d = d0.max(d1).max(d2);
        if min_d >= 0.0 || max_d <= 0.0 {
            continue;
        }

        let verts = [(p0, d0), (p1, d1), (p2, d2)];
        let mut crossings: [[f64; 3]; 2] = [[0.0; 3]; 2];
        let mut count = 0usize;
        for edge_idx in 0..3 {
            let (pa, da) = verts[edge_idx];
            let (pb, db) = verts[(edge_idx + 1) % 3];
            if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
                if count < 2 {
                    crossings[count] = intersect_edge_canonical(pa, da, pb, db);
                    count += 1;
                }
            }
        }
        if count != 2 {
            continue;
        }

        let mut seg_a = crossings[0];
        let mut seg_b = crossings[1];
        let tri_normal = cross3(sub3(p1, p0), sub3(p2, p0));
        let expected_dir = cross3(plane.normal, tri_normal);
        if dot3(sub3(seg_b, seg_a), expected_dir) < 0.0 {
            std::mem::swap(&mut seg_a, &mut seg_b);
        }

        let a2 = project_to_plane_2d(seg_a, plane.origin, u, v);
        let b2 = project_to_plane_2d(seg_b, plane.origin, u, v);
        let ia = welder.insert(a2, seg_a);
        let ib = welder.insert(b2, seg_b);
        if ia != ib {
            directed_edges.push((ia, ib));
        }
    }

    if directed_edges.len() < 3 {
        return (Vec::new(), Vec::new());
    }

    // Build adjacency lists for directed chaining (with undirected fallback if a mesh has flipped tris).
    let n_verts = welder.pts_2d.len();
    let mut out_adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n_verts];
    let mut in_adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n_verts];
    for (ei, &(a, b)) in directed_edges.iter().enumerate() {
        out_adj[a].push((ei, b));
        in_adj[b].push((ei, a));
    }

    let mut used = vec![false; directed_edges.len()];
    let mut raw_loops: Vec<Vec<usize>> = Vec::new();

    for start_ei in 0..directed_edges.len() {
        if used[start_ei] {
            continue;
        }
        used[start_ei] = true;
        let (s_a, s_b) = directed_edges[start_ei];
        let mut chain = vec![s_a, s_b];
        let mut curr = s_b;
        let mut closed = curr == s_a;

        while !closed {
            let mut next_choice: Option<(usize, usize)> = None;
            for &(ei, nb) in &out_adj[curr] {
                if !used[ei] {
                    next_choice = Some((ei, nb));
                    if nb == s_a {
                        break;
                    }
                }
            }
            if next_choice.is_none() {
                for &(ei, nb) in &in_adj[curr] {
                    if !used[ei] {
                        next_choice = Some((ei, nb));
                        if nb == s_a {
                            break;
                        }
                    }
                }
            }
            let Some((ei, nb)) = next_choice else {
                break;
            };
            used[ei] = true;
            curr = nb;
            if nb == s_a {
                closed = true;
                break;
            }
            chain.push(nb);
            if chain.len() > directed_edges.len() + 2 {
                break;
            }
        }

        // Check whether the loop closed (or endpoints are close enough to close safely).
        let is_closed = closed || {
            let pa = welder.pts_2d[s_a];
            let pb = welder.pts_2d[curr];
            (pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2) <= (diag * 1e-3).powi(2)
        };
        if is_closed && chain.len() >= 3 {
            simplify_collinear_loop(&mut chain, &welder.pts_2d);
            if chain.len() >= 3 {
                let area = signed_area_2d(&chain, &welder.pts_2d);
                if area.abs() > min_loop_area {
                    raw_loops.push(chain);
                }
            }
        }
    }

    if raw_loops.is_empty() {
        return (Vec::new(), Vec::new());
    }

    // Classify nesting depth via 2D even-odd rule so outer contours are CCW and holes are CW.
    let loop_count = raw_loops.len();
    let test_pts: Vec<[f64; 2]> = raw_loops
        .iter()
        .map(|l| loop_test_point(l, &welder.pts_2d))
        .collect();
    let loop_areas: Vec<f64> = raw_loops
        .iter()
        .map(|l| signed_area_2d(l, &welder.pts_2d))
        .collect();

    let mut depths = vec![0usize; loop_count];
    for i in 0..loop_count {
        let mut d = 0usize;
        for j in 0..loop_count {
            if i != j && point_in_loop_2d(test_pts[i], &raw_loops[j], &welder.pts_2d) {
                d += 1;
            }
        }
        depths[i] = d;
    }

    // Normalize loop windings: even depth => CCW (> 0), odd depth => CW (< 0)
    for (i, lp) in raw_loops.iter_mut().enumerate() {
        let want_ccw = depths[i] % 2 == 0;
        let is_ccw = loop_areas[i] > 0.0;
        if want_ccw != is_ccw {
            lp.reverse();
        }
    }

    // Assign each hole (odd depth) to its immediate enclosing outer loop (smallest area even-depth parent)
    let mut holes_for_outer: HashMap<usize, Vec<usize>> = HashMap::new();
    for i in 0..loop_count {
        if depths[i] % 2 == 1 {
            let mut best_parent: Option<usize> = None;
            let mut best_area = f64::INFINITY;
            for j in 0..loop_count {
                if i != j
                    && depths[j] % 2 == 0
                    && depths[j] < depths[i]
                    && point_in_loop_2d(test_pts[i], &raw_loops[j], &welder.pts_2d)
                {
                    let abs_area = loop_areas[j].abs();
                    if abs_area < best_area {
                        best_area = abs_area;
                        best_parent = Some(j);
                    }
                }
            }
            if let Some(parent) = best_parent {
                holes_for_outer.entry(parent).or_default().push(i);
            }
        }
    }

    let mut all_tris: Vec<[u32; 3]> = Vec::new();
    for i in 0..loop_count {
        if depths[i] % 2 != 0 {
            continue;
        }
        let mut outer = raw_loops[i].clone();
        if let Some(hole_indices) = holes_for_outer.get(&i) {
            // Sort child holes by max X descending so earlier bridges cannot block later bridges
            let mut sorted_holes = hole_indices.clone();
            sorted_holes.sort_by(|&ha, &hb| {
                let max_x = |h_idx: usize| -> f64 {
                    raw_loops[h_idx]
                        .iter()
                        .map(|&v_i| welder.pts_2d[v_i][0])
                        .fold(f64::NEG_INFINITY, f64::max)
                };
                max_x(hb)
                    .partial_cmp(&max_x(ha))
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
            for h_idx in sorted_holes {
                bridge_hole_into_outer(&mut outer, &raw_loops[h_idx], &welder.pts_2d);
            }
        }
        let tris = triangulate_ccw_polygon_2d(&outer, &welder.pts_2d);
        all_tris.extend(tris);
    }

    if all_tris.is_empty() {
        return (Vec::new(), Vec::new());
    }

    let n_f32 = [
        plane.normal[0] as f32,
        plane.normal[1] as f32,
        plane.normal[2] as f32,
    ];
    let verts: Vec<CadVertex> = welder
        .pts_3d
        .iter()
        .map(|p| CadVertex {
            position: [p[0] as f32, p[1] as f32, p[2] as f32],
            normal: n_f32,
        })
        .collect();

    (verts, all_tris)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::CameraPreset;
    use crate::offscreen::{ClipPlaneInput, ClipPlanePreset, OffscreenRenderer, ViewportCameraSpec, ViewportRenderOptions};
    use mcp_cad_core::csg::csg_difference;
    use mcp_cad_core::primitives::{create_box, create_cylinder};

    fn cap_area_3d(verts: &[CadVertex], tris: &[[u32; 3]]) -> f64 {
        let mut total = 0.0;
        for t in tris {
            let a = verts[t[0] as usize].position;
            let b = verts[t[1] as usize].position;
            let c = verts[t[2] as usize].position;
            let ab = [
                (b[0] - a[0]) as f64,
                (b[1] - a[1]) as f64,
                (b[2] - a[2]) as f64,
            ];
            let ac = [
                (c[0] - a[0]) as f64,
                (c[1] - a[1]) as f64,
                (c[2] - a[2]) as f64,
            ];
            let cr = cross3(ab, ac);
            total += 0.5 * dot3(cr, cr).sqrt();
        }
        total
    }

    #[test]
    fn test_solid_box_and_hollow_cylinder_cap_areas_and_colored_fill() {
        let box_mesh = create_box(2.0, 1.0, 0.5);
        let plane = ClipPlane::from_preset_bbox(
            ClipPlanePreset::MidX,
            box_mesh.bounding_box().min,
            box_mesh.bounding_box().max,
        );
        let (verts, tris) = build_clip_cap_geometry(&box_mesh, &plane);
        assert!(!tris.is_empty(), "Box clip cap must produce triangles");
        let area = cap_area_3d(&verts, &tris);
        assert!(
            (area - 0.5).abs() < 1e-4,
            "Expected box cross-section cap area = 0.5, got {area}"
        );

        // Hollow tube: outer R=0.5, inner bore R=0.25, height=1.0 along Z, sliced at mid_z
        let outer = create_cylinder(0.5, 1.0, 32);
        let inner = create_cylinder(0.25, 1.4, 32);
        let tube = csg_difference(&outer, &inner);
        let z_plane = ClipPlane::from_preset_bbox(
            ClipPlanePreset::MidZ,
            tube.bounding_box().min,
            tube.bounding_box().max,
        );
        let (t_verts, t_tris) = build_clip_cap_geometry(&tube, &z_plane);
        assert!(!t_tris.is_empty(), "Hollow tube cap must produce triangles");
        let t_area = cap_area_3d(&t_verts, &t_tris);
        let expected_ring = std::f64::consts::PI * (0.5_f64.powi(2) - 0.25_f64.powi(2));
        assert!(
            (t_area - expected_ring).abs() < 0.05,
            "Expected hollow ring cap area ~ {expected_ring:.4}, got {t_area:.4}"
        );

        // Render via both SoftwareCpu and default (WGPU) and verify orange interior fill pixels exist
        for renderer in [
            OffscreenRenderer::new_software_cpu(),
            OffscreenRenderer::new().expect("Renderer init"),
        ] {
            let opts = ViewportRenderOptions {
                camera: ViewportCameraSpec::Preset(CameraPreset::Top),
                clip_plane: Some(ClipPlaneInput::Preset(ClipPlanePreset::MidZ)),
                ..Default::default()
            };
            let png = renderer
                .render_mesh_png_with_options(&tube, &opts, 240, 240)
                .expect("Clipped tube render");
            let img = image::load_from_memory(&png).unwrap().to_rgba8();

            // Center pixel (120, 120) looks down through the empty bore -> should NOT be orange!
            let center_px = img.get_pixel(120, 120).0;
            let is_center_orange = center_px[0] > 180 && center_px[1] > 70 && center_px[1] < 160 && center_px[2] < 80;
            assert!(
                !is_center_orange,
                "Empty central bore must stay open (not filled orange), center={center_px:?}"
            );

            // Ring wall must have vivid orange cap pixels
            let orange_px = img
                .pixels()
                .filter(|p| p.0[0] > 170 && p.0[1] > 65 && p.0[1] < 155 && p.0[2] < 75)
                .count();
            assert!(
                orange_px > 500,
                "Expected solid cross-section orange fill pixels > 500, got {orange_px}"
            );
        }
    }
}
