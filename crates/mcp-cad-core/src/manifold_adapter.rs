//! Adapter between `mcp-cad-core` `TriangleMesh` and `manifold-rust` (`Manifold` / `MeshGLP<f64, u32>`).
//!
//! Provides lossless bidirectional conversion preserving `FaceInfo` and `face_id` provenance
//! across CSG boolean operations (`Union`, `Difference`, `Intersection`), along with crisp
//! crease-aware vertex normal computation.

use std::collections::{HashMap, HashSet};

use manifold_rust::manifold::Manifold;
use manifold_rust::types::{Error as ManifoldError, MeshGLP, OpType};
use nalgebra::Vector3;

use crate::error::CadError;
use crate::topology::{FaceInfo, FaceKind, TriangleMesh, Vertex};

/// Default dihedral crease angle (degrees) above which split vertex normals are emitted.
/// Preserves smooth shading on >=16-segment cylinders (<=22.5°) and spheres while keeping
/// 30° chamfers, 60° hex prism sides, and 90° box edges crisp.
pub const DEFAULT_FLAT_CREASE_DEG: f64 = 28.0;

/// Supported CSG boolean operations for the `manifold-rust` kernel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManifoldBoolOp {
    Union,
    Difference,
    Intersection,
}

impl From<ManifoldBoolOp> for OpType {
    fn from(op: ManifoldBoolOp) -> Self {
        match op {
            ManifoldBoolOp::Union => OpType::Add,
            ManifoldBoolOp::Difference => OpType::Subtract,
            ManifoldBoolOp::Intersection => OpType::Intersect,
        }
    }
}

#[inline]
fn clean_zero_vec3(v: [f64; 3]) -> [f64; 3] {
    [
        if v[0].abs() < 1e-15 { 0.0 } else { v[0] },
        if v[1].abs() < 1e-15 { 0.0 } else { v[1] },
        if v[2].abs() < 1e-15 { 0.0 } else { v[2] },
    ]
}

fn push_unique_alias(aliases: &mut Vec<String>, alias: String) {
    if !alias.is_empty() && !aliases.contains(&alias) {
        aliases.push(alias);
    }
}

#[inline]
fn uf_find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

#[inline]
fn uf_union(parent: &mut [usize], i: usize, j: usize) {
    let ri = uf_find(parent, i);
    let rj = uf_find(parent, j);
    if ri != rj {
        parent[rj] = ri;
    }
}

/// Welds split-normal vertices of `mesh` within an adaptive scale-relative spatial tolerance.
/// Returns `(vert_properties_xyz, welded_tris, original_tri_indices)`.
fn weld_positions_and_tris(mesh: &TriangleMesh) -> (Vec<f64>, Vec<[u32; 3]>, Vec<usize>) {
    let dims = mesh.bounding_box().dimensions();
    let diag = (dims[0] * dims[0] + dims[1] * dims[1] + dims[2] * dims[2])
        .sqrt()
        .max(1e-6);
    let weld_eps = (diag * 1e-7).max(1e-12);
    let weld_scale = 1.0 / weld_eps;
    let weld_eps_sq = weld_eps * weld_eps;

    let mut cell_to_welded: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(mesh.vertices.len());
    let mut vert_properties: Vec<f64> = Vec::with_capacity(mesh.vertices.len() * 3);
    let mut welded_vid_of: Vec<u32> = Vec::with_capacity(mesh.vertices.len());

    for v in &mesh.vertices {
        let p = v.position;
        let base = [
            (p[0] * weld_scale).round() as i64,
            (p[1] * weld_scale).round() as i64,
            (p[2] * weld_scale).round() as i64,
        ];
        let mut found = None;
        // Fast-path: check exact base cell first (hits on first lookup for ~95% of split-normal duplicates)
        if let Some(cands) = cell_to_welded.get(&base) {
            for &c in cands {
                let off = (c as usize) * 3;
                let d2 = (vert_properties[off] - p[0]).powi(2)
                    + (vert_properties[off + 1] - p[1]).powi(2)
                    + (vert_properties[off + 2] - p[2]).powi(2);
                if d2 <= weld_eps_sq {
                    found = Some(c);
                    break;
                }
            }
        }
        if found.is_none() {
            'search: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let key = [base[0] + dx, base[1] + dy, base[2] + dz];
                        if let Some(cands) = cell_to_welded.get(&key) {
                            for &c in cands {
                                let off = (c as usize) * 3;
                                let d2 = (vert_properties[off] - p[0]).powi(2)
                                    + (vert_properties[off + 1] - p[1]).powi(2)
                                    + (vert_properties[off + 2] - p[2]).powi(2);
                                if d2 <= weld_eps_sq {
                                    found = Some(c);
                                    break 'search;
                                }
                            }
                        }
                    }
                }
            }
        }
        let idx = match found {
            Some(c) => c,
            None => {
                let new_idx = (vert_properties.len() / 3) as u32;
                vert_properties.extend_from_slice(&p);
                cell_to_welded.entry(base).or_default().push(new_idx);
                new_idx
            }
        };
        welded_vid_of.push(idx);
    }

    let mut welded_tris = Vec::with_capacity(mesh.indices.len());
    let mut orig_tri_indices = Vec::with_capacity(mesh.indices.len());
    for (t_idx, tri) in mesh.indices.iter().enumerate() {
        let a = welded_vid_of[tri[0] as usize];
        let b = welded_vid_of[tri[1] as usize];
        let c = welded_vid_of[tri[2] as usize];
        if a != b && b != c && c != a {
            welded_tris.push([a, b, c]);
            orig_tri_indices.push(t_idx);
        }
    }

    (vert_properties, welded_tris, orig_tri_indices)
}

/// Infers deterministic face clusters on welded triangles using edge-adjacent dihedral continuity
/// (cos(25°) ≈ 0.9063) and registers corresponding `FaceInfo` descriptors in `face_registry`.
fn infer_face_ids_for_tris(
    vert_properties: &[f64],
    welded_tris: &[[u32; 3]],
    id_offset: u32,
    face_registry: &mut Vec<FaceInfo>,
) -> Vec<u32> {
    const SMOOTH_COS_THRESHOLD: f64 = 0.9063077870366499; // cos(25 deg)
    let n_tris = welded_tris.len();
    let mut tri_normals: Vec<Vector3<f64>> = Vec::with_capacity(n_tris);
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n_tris * 2);

    for (t_idx, tri) in welded_tris.iter().enumerate() {
        let p = |vid: u32| -> Vector3<f64> {
            let off = (vid as usize) * 3;
            Vector3::new(
                vert_properties[off],
                vert_properties[off + 1],
                vert_properties[off + 2],
            )
        };
        let cross = (p(tri[1]) - p(tri[0])).cross(&(p(tri[2]) - p(tri[0])));
        let len = cross.norm();
        tri_normals.push(if len > 1e-18 {
            cross / len
        } else {
            Vector3::new(0.0, 0.0, 1.0)
        });

        for e in 0..3 {
            let u = tri[e];
            let v = tri[(e + 1) % 3];
            let key = if u < v { (u, v) } else { (v, u) };
            edge_to_tris.entry(key).or_default().push(t_idx);
        }
    }

    let mut parent: Vec<usize> = (0..n_tris).collect();
    for tris_on_edge in edge_to_tris.values() {
        if tris_on_edge.len() >= 2 {
            let t0 = tris_on_edge[0];
            for &t1 in &tris_on_edge[1..] {
                if tri_normals[t0].dot(&tri_normals[t1]) >= SMOOTH_COS_THRESHOLD {
                    uf_union(&mut parent, t0, t1);
                }
            }
        }
    }

    let mut root_to_fid: HashMap<usize, u32> = HashMap::new();
    let mut root_normals: HashMap<usize, Vec<Vector3<f64>>> = HashMap::new();
    let mut next_id = id_offset + 1;
    let mut assigned = Vec::with_capacity(n_tris);

    for (t_idx, &tri_n) in tri_normals.iter().enumerate() {
        let root = uf_find(&mut parent, t_idx);
        let fid = *root_to_fid.entry(root).or_insert_with(|| {
            let id = next_id;
            next_id += 1;
            id
        });
        assigned.push(fid);
        root_normals.entry(root).or_default().push(tri_n);
    }

    let mut new_faces: Vec<FaceInfo> = Vec::with_capacity(root_to_fid.len());
    for (root, fid) in root_to_fid {
        let normals = &root_normals[&root];
        let sum: Vector3<f64> = normals.iter().copied().sum();
        let avg = if sum.norm() > 1e-12 {
            sum.normalize()
        } else {
            normals[0]
        };
        let is_planar = normals.iter().all(|n| n.dot(&avg) > 0.999);
        let (kind, normal_or_axis) = if is_planar {
            (FaceKind::Plane, clean_zero_vec3([avg.x, avg.y, avg.z]))
        } else {
            (FaceKind::Other, [0.0, 0.0, 1.0])
        };
        new_faces.push(FaceInfo::new_descriptor(
            fid,
            format!("face_{fid}"),
            vec![],
            kind,
            normal_or_axis,
            None,
        ));
    }
    new_faces.sort_by_key(|f| f.id);
    face_registry.extend(new_faces);

    assigned
}

/// Converts a `TriangleMesh` (possibly with split sharp-edge vertices or missing `face_ids`)
/// into a welded `Manifold` plus its reserved `run_original_id`, appending its `FaceInfo` entries
/// (offset past any pre-existing IDs in `face_registry`) into `face_registry`.
pub fn triangle_mesh_to_manifold(
    mesh: &TriangleMesh,
    face_registry: &mut Vec<FaceInfo>,
) -> Result<(Manifold, u32), CadError> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(CadError::CsgError(
            "Cannot convert empty TriangleMesh to Manifold".to_string(),
        ));
    }

    let id_offset = face_registry.iter().map(|f| f.id).max().unwrap_or(0);
    let (vert_properties, welded_tris, orig_tri_indices) = weld_positions_and_tris(mesh);
    if welded_tris.len() < 4 || vert_properties.len() < 12 {
        return Err(CadError::CsgError(
            "Mesh has fewer than 4 non-degenerate welded triangles/vertices".to_string(),
        ));
    }

    let has_valid_registry =
        !mesh.faces.is_empty() && mesh.face_ids.len() == mesh.indices.len();

    let face_id: Vec<u32> = if has_valid_registry {
        let mut known_ids: HashSet<u32> = HashSet::with_capacity(mesh.faces.len());
        let mut max_local_id = 0u32;
        for f in &mesh.faces {
            let shifted_id = f.id + id_offset;
            known_ids.insert(f.id);
            max_local_id = max_local_id.max(f.id);
            let mut shifted = f.clone();
            shifted.id = shifted_id;
            face_registry.push(shifted);
        }

        let mut fallback_id: Option<u32> = None;
        let mut out_fids = Vec::with_capacity(welded_tris.len());
        for &orig_t in &orig_tri_indices {
            let local_fid = mesh.face_ids[orig_t];
            if local_fid > 0 && known_ids.contains(&local_fid) {
                out_fids.push(local_fid + id_offset);
            } else {
                let fb = *fallback_id.get_or_insert_with(|| {
                    let id = id_offset + max_local_id + 1;
                    face_registry.push(FaceInfo::new_descriptor(
                        id,
                        format!("face_{id}"),
                        vec![],
                        FaceKind::Other,
                        [0.0, 0.0, 1.0],
                        None,
                    ));
                    id
                });
                out_fids.push(fb);
            }
        }
        out_fids
    } else {
        infer_face_ids_for_tris(&vert_properties, &welded_tris, id_offset, face_registry)
    };

    let mut tri_verts = Vec::with_capacity(welded_tris.len() * 3);
    for tri in &welded_tris {
        tri_verts.extend_from_slice(tri);
    }

    let orig_id = Manifold::reserve_ids(1);
    let mgl = MeshGLP::<f64, u32> {
        num_prop: 3,
        vert_properties,
        tri_verts,
        run_original_id: vec![orig_id],
        face_id,
        ..Default::default()
    };

    let manifold = Manifold::from_mesh_glp(&mgl);
    if manifold.status() != ManifoldError::NoError || manifold.is_empty() {
        return Err(CadError::CsgError(format!(
            "Manifold import failed: status={}, tris={}",
            manifold.status(),
            manifold.num_tri()
        )));
    }

    Ok((manifold, orig_id))
}

fn build_output_face_registry(
    face_registry: &[FaceInfo],
    cut_prefix_start_id: Option<u32>,
    tool_prefix: Option<&str>,
) -> Vec<FaceInfo> {
    let mut combined: Vec<FaceInfo> = Vec::with_capacity(face_registry.len());

    for fb in face_registry {
        let mut f = fb.clone();
        f.aliases.retain(|al| !al.starts_with("helix_meta:"));

        let is_cut_tool = cut_prefix_start_id.is_some_and(|start| fb.id >= start);
        if is_cut_tool {
            if f.kind == FaceKind::Plane {
                f.normal_or_axis = [
                    -f.normal_or_axis[0],
                    -f.normal_or_axis[1],
                    -f.normal_or_axis[2],
                ];
            }

            let is_dedicated_cutter = f.role.starts_with("hole_")
                || f.role.starts_with("keyway_")
                || f.role.starts_with("helical_")
                || f.name.starts_with("hole_")
                || f.name.starts_with("keyway_")
                || f.name.starts_with("cut:");

            if is_dedicated_cutter {
                push_unique_alias(&mut f.aliases, f.role.clone());
                push_unique_alias(&mut f.aliases, format!("cut:{}", f.role));
                if combined.iter().any(|existing| existing.name == f.name) {
                    let mut suffix = 1u32;
                    loop {
                        let candidate = format!("{}:{suffix}", f.role);
                        if !combined.iter().any(|existing| existing.name == candidate) {
                            f.name = candidate;
                            break;
                        }
                        suffix += 1;
                    }
                }
            } else {
                let prefix = tool_prefix.filter(|p| !p.is_empty()).unwrap_or("cut");
                let orig_name = fb.name.clone();
                let orig_role = fb.role.clone();
                let cut_name = if let Some(feat_alias) =
                    fb.aliases.iter().find(|al| al.starts_with("feat_"))
                {
                    format!("{prefix}:{feat_alias}")
                } else if let Some(ref orig_feat) = fb.origin_feature {
                    format!("{prefix}:{orig_feat}:{orig_name}")
                } else {
                    format!("{prefix}:{orig_name}")
                };

                f.name = if combined.iter().any(|existing| existing.name == cut_name) {
                    let mut suffix = 1u32;
                    loop {
                        let candidate = format!("{cut_name}:{suffix}");
                        if !combined.iter().any(|existing| existing.name == candidate) {
                            break candidate;
                        }
                        suffix += 1;
                    }
                } else {
                    cut_name
                };
                f.role = format!("{prefix}:{orig_role}");
                push_unique_alias(&mut f.aliases, format!("{prefix}:{orig_name}"));
                push_unique_alias(&mut f.aliases, format!("{prefix}:{orig_role}"));
                for al in &fb.aliases {
                    if !al.starts_with("helix_meta:") {
                        push_unique_alias(&mut f.aliases, format!("{prefix}:{al}"));
                    }
                }
                if fb.kind == FaceKind::Cylinder && orig_role == "side" {
                    push_unique_alias(&mut f.aliases, "hole_wall".to_string());
                    push_unique_alias(&mut f.aliases, "bore".to_string());
                }
            }
        } else if combined.iter().any(|existing| existing.name == f.name) {
            let base = if let Some(feat_alias) =
                fb.aliases.iter().find(|al| al.starts_with("feat_"))
            {
                feat_alias.clone()
            } else if let Some(ref orig_feat) = fb.origin_feature {
                format!("{orig_feat}:{}", fb.name)
            } else {
                let prefix = tool_prefix.filter(|p| !p.is_empty()).unwrap_or("tool");
                format!("{prefix}:{}", fb.name)
            };
            f.name = if combined.iter().any(|existing| existing.name == base) {
                let mut suffix = 1u32;
                loop {
                    let candidate = format!("{base}:{suffix}");
                    if !combined.iter().any(|existing| existing.name == candidate) {
                        break candidate;
                    }
                    suffix += 1;
                }
            } else {
                base
            };
        }

        combined.push(f);
    }

    combined
}

/// Converts a `Manifold` back into a `TriangleMesh` with crease-split vertex normals and
/// preserved `FaceInfo` / `face_ids` provenance.
pub fn manifold_to_triangle_mesh(
    m: &Manifold,
    face_registry: &[FaceInfo],
    cut_prefix_start_id: Option<u32>,
    flat_crease_deg: f64,
) -> TriangleMesh {
    manifold_to_triangle_mesh_impl(m, face_registry, cut_prefix_start_id, flat_crease_deg, None)
}

struct ExportedMeshBuffers {
    vertices: Vec<Vertex>,
    indices: Vec<[u32; 3]>,
    face_ids: Vec<u32>,
    has_normals: bool,
}

fn emit_crease_split_mesh(
    canon_pos: &[Vector3<f64>],
    tris: &[([u32; 3], Vector3<f64>, u32)],
    flat_crease_deg: f64,
) -> ExportedMeshBuffers {
    let cos_thresh = if flat_crease_deg > 0.0 {
        flat_crease_deg.clamp(0.1, 179.9).to_radians().cos()
    } else {
        std::f64::consts::FRAC_1_SQRT_2
    };

    // Per canonical vertex: list of (rep_dir, weighted_normal_sum)
    let mut vert_clusters: Vec<Vec<(Vector3<f64>, Vector3<f64>)>> =
        vec![Vec::new(); canon_pos.len()];
    let mut tri_corner_clusters: Vec<(usize, [usize; 3])> = Vec::with_capacity(tris.len());

    for (t_idx, &(tri, hint_n, _fid)) in tris.iter().enumerate() {
        let p0 = canon_pos[tri[0] as usize];
        let p1 = canon_pos[tri[1] as usize];
        let p2 = canon_pos[tri[2] as usize];
        let e01 = p1 - p0;
        let e12 = p2 - p1;
        let e20 = p0 - p2;
        let cross = e01.cross(&(-e20));
        let cross_norm = cross.norm();
        if cross_norm <= 1e-18 {
            continue;
        }
        let unit_n = if cross_norm > 1e-12 {
            cross / cross_norm
        } else {
            hint_n
        };

        let l01 = e01.norm();
        let l12 = e12.norm();
        let l20 = e20.norm();
        let a0 = ((-e20).dot(&e01) / (l20 * l01).max(1e-30))
            .clamp(-1.0, 1.0)
            .acos()
            .max(1e-6);
        let a1 = ((-e01).dot(&e12) / (l01 * l12).max(1e-30))
            .clamp(-1.0, 1.0)
            .acos()
            .max(1e-6);
        let a2 = ((-e12).dot(&e20) / (l12 * l20).max(1e-30))
            .clamp(-1.0, 1.0)
            .acos()
            .max(1e-6);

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

    let mut vert_cluster_to_out: Vec<Vec<u32>> = Vec::with_capacity(canon_pos.len());
    let mut vertices: Vec<Vertex> = Vec::with_capacity(canon_pos.len());
    for (vi, clusters) in vert_clusters.iter().enumerate() {
        let p = canon_pos[vi];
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
        let (tri, _, fid) = tris[t_idx];
        indices.push([
            vert_cluster_to_out[tri[0] as usize][c_ids[0]],
            vert_cluster_to_out[tri[1] as usize][c_ids[1]],
            vert_cluster_to_out[tri[2] as usize][c_ids[2]],
        ]);
        face_ids.push(fid);
    }

    ExportedMeshBuffers {
        vertices,
        indices,
        face_ids,
        has_normals: true,
    }
}

fn try_optimize_slivers_and_export(
    m: &Manifold,
    flat_crease_deg: f64,
) -> Option<ExportedMeshBuffers> {
    if m.num_prop() != 0 {
        return None;
    }
    let mgl_raw: MeshGLP<f64, u32> = m.get_mesh_glp(-1);
    let num_tri = mgl_raw.num_tri();
    if num_tri == 0 || num_tri > 25000 {
        return None;
    }

    let num_vert = mgl_raw.num_vert();
    let mut canon_pos: Vec<Vector3<f64>> = Vec::with_capacity(num_vert);
    let mut min_pt = Vector3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max_pt = Vector3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for i in 0..num_vert {
        let p = mgl_raw.get_vert_pos(i);
        let v = Vector3::new(p[0], p[1], p[2]);
        min_pt.x = min_pt.x.min(v.x);
        min_pt.y = min_pt.y.min(v.y);
        min_pt.z = min_pt.z.min(v.z);
        max_pt.x = max_pt.x.max(v.x);
        max_pt.y = max_pt.y.max(v.y);
        max_pt.z = max_pt.z.max(v.z);
        canon_pos.push(v);
    }
    let diag = (max_pt - min_pt).norm().max(1e-6);

    let mut tris: Vec<([u32; 3], Vector3<f64>, u32)> = Vec::with_capacity(num_tri);
    for t in 0..num_tri {
        let tv = mgl_raw.get_tri_verts(t);
        let p0 = canon_pos[tv[0] as usize];
        let p1 = canon_pos[tv[1] as usize];
        let p2 = canon_pos[tv[2] as usize];
        let cross = (p1 - p0).cross(&(p2 - p0));
        let len = cross.norm();
        let n = if len > 1e-12 {
            cross / len
        } else {
            Vector3::new(0.0, 0.0, 1.0)
        };
        let fid = mgl_raw.face_id.get(t).copied().unwrap_or(0);
        tris.push((tv, n, fid));
    }

    if !crate::csg::has_sliver_above_budget(&tris, &canon_pos) {
        return None;
    }

    crate::csg::optimize_csg_mesh_quality(&mut tris, &mut canon_pos, diag);
    Some(emit_crease_split_mesh(&canon_pos, &tris, flat_crease_deg))
}

fn export_manifold_direct(m: &Manifold, flat_crease_deg: f64) -> ExportedMeshBuffers {
    let m_normals = if flat_crease_deg > 0.0 {
        m.calculate_normals(0, flat_crease_deg)
    } else {
        m.clone()
    };
    let mgl: MeshGLP<f64, u32> = m_normals.get_mesh_glp(-1);
    let num_tri = mgl.num_tri();
    if num_tri == 0 {
        return ExportedMeshBuffers {
            vertices: Vec::new(),
            indices: Vec::new(),
            face_ids: Vec::new(),
            has_normals: false,
        };
    }

    let num_prop = (mgl.num_prop as usize).max(3);
    let num_vert = mgl.num_vert();
    let has_normals = num_prop >= 6;

    let mut vertices = Vec::with_capacity(num_vert);
    for i in 0..num_vert {
        let off = i * num_prop;
        let pos = [
            mgl.vert_properties[off],
            mgl.vert_properties[off + 1],
            mgl.vert_properties[off + 2],
        ];
        let normal = if has_normals {
            let nx = mgl.vert_properties[off + 3];
            let ny = mgl.vert_properties[off + 4];
            let nz = mgl.vert_properties[off + 5];
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            if len > 1e-12 && len.is_finite() {
                clean_zero_vec3([nx / len, ny / len, nz / len])
            } else {
                [0.0, 0.0, 1.0]
            }
        } else {
            [0.0, 0.0, 1.0]
        };
        vertices.push(Vertex::new(pos, normal));
    }

    let mut indices = Vec::with_capacity(num_tri);
    let mut face_ids = Vec::with_capacity(num_tri);
    for t in 0..num_tri {
        indices.push(mgl.get_tri_verts(t));
        face_ids.push(mgl.face_id.get(t).copied().unwrap_or(0));
    }
    ExportedMeshBuffers {
        vertices,
        indices,
        face_ids,
        has_normals,
    }
}

fn manifold_to_triangle_mesh_impl(
    m: &Manifold,
    face_registry: &[FaceInfo],
    cut_prefix_start_id: Option<u32>,
    flat_crease_deg: f64,
    tool_prefix: Option<&str>,
) -> TriangleMesh {
    if m.is_empty() || m.status() != ManifoldError::NoError {
        return TriangleMesh::empty();
    }

    let has_helical = face_registry.iter().any(|f| f.kind == FaceKind::Helical);
    let exported = if !has_helical {
        try_optimize_slivers_and_export(m, flat_crease_deg)
            .unwrap_or_else(|| export_manifold_direct(m, flat_crease_deg))
    } else {
        export_manifold_direct(m, flat_crease_deg)
    };
    let ExportedMeshBuffers {
        vertices,
        indices,
        mut face_ids,
        has_normals,
    } = exported;
    if indices.is_empty() {
        return TriangleMesh::empty();
    }

    let mut combined_faces =
        build_output_face_registry(face_registry, cut_prefix_start_id, tool_prefix);

    let known_ids: HashSet<u32> = combined_faces.iter().map(|f| f.id).collect();
    let mut next_fallback_id = combined_faces.iter().map(|f| f.id).max().unwrap_or(0) + 1;
    let mut zero_remap: Option<u32> = None;
    let mut missing_seen: HashSet<u32> = HashSet::new();

    for fid in &mut face_ids {
        if *fid == 0 {
            let assigned = *zero_remap.get_or_insert_with(|| {
                let id = next_fallback_id;
                next_fallback_id += 1;
                combined_faces.push(FaceInfo::new_descriptor(
                    id,
                    format!("face_{id}"),
                    vec![],
                    FaceKind::Other,
                    [0.0, 0.0, 1.0],
                    None,
                ));
                id
            });
            *fid = assigned;
        } else if !known_ids.contains(fid) && missing_seen.insert(*fid) {
            combined_faces.push(FaceInfo::new_descriptor(
                *fid,
                format!("face_{fid}"),
                vec![],
                FaceKind::Other,
                [0.0, 0.0, 1.0],
                None,
            ));
        }
    }

    let mut mesh = TriangleMesh::with_faces(vertices, indices, face_ids, combined_faces);
    if !has_normals {
        mesh.recompute_vertex_normals();
    }
    mesh
}

/// Executes a CSG boolean operation (`Union`, `Difference`, or `Intersection`) between two
/// meshes using `manifold-rust`, preserving `FaceInfo` and `face_id` provenance.
pub fn manifold_boolean(
    a: &TriangleMesh,
    b: &TriangleMesh,
    op: ManifoldBoolOp,
    tool_prefix: Option<&str>,
) -> Result<TriangleMesh, CadError> {
    match op {
        ManifoldBoolOp::Union => {
            if a.is_empty() {
                return Ok(b.clone());
            }
            if b.is_empty() {
                return Ok(a.clone());
            }
        }
        ManifoldBoolOp::Difference => {
            if a.is_empty() {
                return Ok(TriangleMesh::empty());
            }
            if b.is_empty() {
                return Ok(a.clone());
            }
        }
        ManifoldBoolOp::Intersection => {
            if a.is_empty() || b.is_empty() {
                return Ok(TriangleMesh::empty());
            }
        }
    }

    let mut face_registry: Vec<FaceInfo> = Vec::with_capacity(a.faces.len() + b.faces.len());
    let (m_a, _orig_a) = triangle_mesh_to_manifold(a, &mut face_registry)?;
    let max_a_id = face_registry.iter().map(|f| f.id).max().unwrap_or(0);
    let (m_b, _orig_b) = triangle_mesh_to_manifold(b, &mut face_registry)?;

    let m_res = m_a.boolean(&m_b, op.into());
    if m_res.status() != ManifoldError::NoError {
        return Err(CadError::CsgError(format!(
            "Manifold boolean {:?} failed: {}",
            op,
            m_res.status()
        )));
    }

    if m_res.is_empty() {
        if op == ManifoldBoolOp::Union {
            return Err(CadError::CsgError(
                "Manifold union produced empty mesh for non-empty inputs".to_string(),
            ));
        }
        return Ok(TriangleMesh::empty());
    }

    let cut_prefix_start_id = if op == ManifoldBoolOp::Difference {
        Some(max_a_id + 1)
    } else {
        None
    };

    let out = manifold_to_triangle_mesh_impl(
        &m_res,
        &face_registry,
        cut_prefix_start_id,
        DEFAULT_FLAT_CREASE_DEG,
        tool_prefix,
    );

    if out.is_empty() && op == ManifoldBoolOp::Union {
        return Err(CadError::CsgError(
            "Manifold export produced empty mesh for union".to_string(),
        ));
    }

    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;
    use crate::primitives::{
        create_box, create_cylinder, create_helical_cutter_with_settings, create_polygon_prism,
        cut_hole_with_settings,
    };
    use crate::tessellation::TessellationSettings;
    use std::f64::consts::PI;
    use std::time::Instant;

    #[test]
    fn test_manifold_flanged_bushing_watertight_and_cap_top_area() {
        let r_out = 15.0;
        let r_in = 10.0;
        let h_cyl = 50.0;
        let flange_w = 40.0;
        let flange_h = 10.0;
        let segments = 64;

        let cyl = create_cylinder(r_out, h_cyl, segments);
        let bore = create_cylinder(r_in, h_cyl + 2.0, segments);
        let mut flange = create_box(flange_w, flange_w, flange_h);
        flange.translate([0.0, 0.0, -15.0]);

        let with_flange = manifold_boolean(&cyl, &flange, ManifoldBoolOp::Union, None)
            .expect("cylinder + flange failed");
        let flanged = manifold_boolean(&with_flange, &bore, ManifoldBoolOp::Difference, None)
            .expect("(cylinder + flange) - bore failed");

        let report = validate_mesh(&flanged, Some(1));
        assert_eq!(report.status, "PASS", "issues={:?}", report.issues);
        assert!(report.topology.is_watertight);
        assert_eq!(report.topology.boundary_edges_count, 0);
        assert_eq!(report.topology.non_manifold_edges_count, 0);

        // Verify exact 64-gon annular cap_top area (0.000% polygonal face area error)
        let poly_factor = 0.5 * (segments as f64) * (2.0 * PI / (segments as f64)).sin();
        let expected_cap_top_area = poly_factor * (r_out * r_out - r_in * r_in);
        let cap_top = flanged
            .faces
            .iter()
            .find(|f| f.name == "cap_top")
            .expect("cap_top face must be preserved across manifold booleans");
        let area_err_pct =
            ((cap_top.area - expected_cap_top_area) / expected_cap_top_area).abs() * 100.0;
        assert!(
            area_err_pct < 1e-6,
            "cap_top area error = {area_err_pct:.9}% (area={}, expected={})",
            cap_top.area,
            expected_cap_top_area
        );
    }

    #[test]
    fn test_manifold_t08_hex_nut_helical_thread_watertight_and_fast() {
        let settings = TessellationSettings::default();
        let hex_blank = create_polygon_prism(6, 0.008, Some(0.017), None, Some(0.0008));
        let nut_drilled = cut_hole_with_settings(
            &hex_blank,
            [0.0, 0.0, 0.005],
            [0.0, 0.0, 1.0],
            0.00425,
            0.020,
            None,
            None,
            &settings,
        );
        let turns = 0.010 / 0.0015;
        let thread_cutter = create_helical_cutter_with_settings(
            0.005,
            0.0008,
            0.0015,
            0.010,
            -0.005,
            1,
            true,
            turns,
            "metric_60",
            &settings,
        );

        let t0 = Instant::now();
        let threaded = manifold_boolean(
            &nut_drilled,
            &thread_cutter,
            ManifoldBoolOp::Difference,
            None,
        )
        .expect("T08 helical thread boolean failed");
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let report = validate_mesh(&threaded, Some(1));
        assert!(
            report.topology.is_watertight,
            "T08 helical nut must be watertight: boundary={}",
            report.topology.boundary_edges_count
        );
        assert_eq!(report.topology.boundary_edges_count, 0);
        assert_eq!(report.topology.non_manifold_edges_count, 0);
        assert!(
            threaded.faces.iter().any(|f| f.role == "helical_groove"),
            "helical_groove face must survive"
        );
        assert!(
            elapsed_ms < 100.0,
            "T08 helical thread boolean took {elapsed_ms:.2} ms (expected < 100 ms)"
        );
    }

    #[test]
    fn test_manifold_rejects_open_mesh_and_csg_falls_back_to_bsp() {
        let mut open_box = create_box(1.0, 1.0, 1.0);
        // Remove 2 triangles (one face) to make the mesh open/non-watertight
        open_box.indices.truncate(open_box.indices.len() - 2);
        if !open_box.face_ids.is_empty() {
            open_box.face_ids.truncate(open_box.indices.len());
        }
        let closed_box = create_box(0.5, 0.5, 0.5);

        let err = manifold_boolean(&open_box, &closed_box, ManifoldBoolOp::Union, None)
            .expect_err("open mesh must be rejected by manifold_boolean");
        assert!(matches!(err, CadError::CsgError(_)));

        // Public csg_union must gracefully fall back to BSP without panicking
        let fallback_res = crate::csg::csg_union(&open_box, &closed_box);
        assert!(!fallback_res.indices.is_empty());
    }
}
