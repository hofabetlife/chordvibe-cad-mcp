//! Finite Element Analysis (FEA) and stress heatmap visualization tools.

use std::collections::HashMap;
use serde_json::{json, Value};

use mcp_cad_core::part::Part;
use mcp_cad_core::topology::{BoundingBox, TriangleMesh, Vertex};
use mcp_cad_fea::boundary::{
    AabbFace, BoundaryConditions, DirichletConstraint, DofComponent, NeumannLoad,
};
use mcp_cad_fea::tetra_mesh::{MeshDensity, TetrahedralMesh};
use mcp_cad_fea::{
    solve_multi_part_static_fea, AssemblyFeaOptions, AssemblyPartInput, TiedContactSpec,
};
use mcp_cad_viewer::camera::CameraPreset;

use crate::error::ServerError;
use crate::state::{EngineState, LengthUnit, SharedState};

/// Helper to parse camera presets from string.
pub fn parse_camera_preset(s: Option<&str>) -> CameraPreset {
    match s.map(|v| v.trim().to_ascii_lowercase()).as_deref() {
        Some("front") => CameraPreset::Front,
        Some("back") => CameraPreset::Back,
        Some("left") => CameraPreset::Left,
        Some("right") | Some("side") => CameraPreset::Right,
        Some("top") => CameraPreset::Top,
        Some("bottom") => CameraPreset::Bottom,
        _ => CameraPreset::Isometric,
    }
}

/// Strictly parses camera presets from JSON (`None` or `Value::Null` => `CameraPreset::Isometric`).
pub fn parse_camera_preset_strict(val: Option<&Value>) -> Result<CameraPreset, ServerError> {
    let Some(v) = val else {
        return Ok(CameraPreset::Isometric);
    };
    if v.is_null() {
        return Ok(CameraPreset::Isometric);
    }
    let s = v.as_str().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'camera_preset': expected a string ('isometric', 'front', 'back', 'left', 'right', 'top', or 'bottom')"
                .to_string(),
        )
    })?;
    match s.trim().to_ascii_lowercase().as_str() {
        "isometric" | "iso" => Ok(CameraPreset::Isometric),
        "front" => Ok(CameraPreset::Front),
        "back" => Ok(CameraPreset::Back),
        "left" => Ok(CameraPreset::Left),
        "right" | "side" => Ok(CameraPreset::Right),
        "top" => Ok(CameraPreset::Top),
        "bottom" => Ok(CameraPreset::Bottom),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'camera_preset' value '{other}': expected 'isometric', 'front', 'back', 'left', 'right', 'top', or 'bottom'"
        ))),
    }
}

/// Helper to parse AABB face names.
fn parse_aabb_face(s: &str) -> Option<AabbFace> {
    match s.to_lowercase().replace('-', "_").as_str() {
        "min_x" | "minx" | "-x" => Some(AabbFace::MinX),
        "max_x" | "maxx" | "+x" => Some(AabbFace::MaxX),
        "min_y" | "miny" | "-y" => Some(AabbFace::MinY),
        "max_y" | "maxy" | "+y" => Some(AabbFace::MaxY),
        "min_z" | "minz" | "-z" => Some(AabbFace::MinZ),
        "max_z" | "maxz" | "+z" => Some(AabbFace::MaxZ),
        _ => None,
    }
}

/// Helper to parse DOF constraint components from JSON (`"all"`, `"x"`, `"y"`, `"z"`, `"xy"`, `"xz"`, `"yz"`, or array).
fn parse_dof_components(val: Option<&Value>) -> Result<DofComponent, ServerError> {
    let Some(v) = val else {
        return Ok(DofComponent::All);
    };
    if let Some(s) = v.as_str() {
        return match s.trim().to_ascii_lowercase().as_str() {
            "all" | "xyz" => Ok(DofComponent::All),
            "x" => Ok(DofComponent::X),
            "y" => Ok(DofComponent::Y),
            "z" => Ok(DofComponent::Z),
            "xy" | "yx" => Ok(DofComponent::XY),
            "xz" | "zx" => Ok(DofComponent::XZ),
            "yz" | "zy" => Ok(DofComponent::YZ),
            other => Err(ServerError::InvalidArgument(format!(
                "Invalid 'components' value '{other}': expected 'all', 'x', 'y', 'z', 'xy', 'xz', or 'yz'"
            ))),
        };
    }
    if let Some(arr) = v.as_array() {
        let mut mask = [false, false, false];
        if arr.len() == 3 && arr.iter().all(|item| item.is_boolean()) {
            mask = [
                arr[0].as_bool().unwrap_or(true),
                arr[1].as_bool().unwrap_or(true),
                arr[2].as_bool().unwrap_or(true),
            ];
        } else {
            for item in arr {
                if let Some(axis) = item.as_str() {
                    match axis.trim().to_ascii_lowercase().as_str() {
                        "x" => mask[0] = true,
                        "y" => mask[1] = true,
                        "z" => mask[2] = true,
                        "all" => mask = [true, true, true],
                        other => {
                            return Err(ServerError::InvalidArgument(format!(
                                "Invalid axis '{other}' in 'components': expected 'x', 'y', or 'z'"
                            )))
                        }
                    }
                }
            }
        }
        return match mask {
            [true, true, true] => Ok(DofComponent::All),
            [true, false, false] => Ok(DofComponent::X),
            [false, true, false] => Ok(DofComponent::Y),
            [false, false, true] => Ok(DofComponent::Z),
            [true, true, false] => Ok(DofComponent::XY),
            [true, false, true] => Ok(DofComponent::XZ),
            [false, true, true] => Ok(DofComponent::YZ),
            [false, false, false] => Err(ServerError::InvalidArgument(
                "Invalid 'components' in fixed constraint: at least one axis must be constrained".to_string(),
            )),
        };
    }
    Err(ServerError::InvalidArgument(
        "Invalid 'components' in fixed constraint: expected 'all', 'x', 'y', 'z', or boolean/axis array".to_string(),
    ))
}

/// Helper to validate and extract a 3-element array of finite `f64` numbers.
fn parse_finite_vec3(arr: &[Value], field_name: &str) -> Result<[f64; 3], ServerError> {
    if arr.len() != 3 {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{field_name}': must be a 3-element array of finite numbers"
        )));
    }
    let mut out = [0.0; 3];
    for (i, item) in arr.iter().enumerate() {
        let val = item.as_f64().filter(|v| v.is_finite()).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid '{field_name}': element at index {i} must be a finite number"
            ))
        })?;
        out[i] = val;
    }
    Ok(out)
}

pub(super) type ResolvedFaceSelection<'a> =
    (String, Vec<&'a mcp_cad_core::FaceInfo>, Vec<[[f64; 3]; 3]>);

/// Resolves a face selector entry against `part.mesh` and extracts its 3D triangles and metadata.
pub(super) fn resolve_face_triangles_and_info<'a>(
    mesh: &'a TriangleMesh,
    selector: &Value,
    unit: crate::state::LengthUnit,
) -> Result<ResolvedFaceSelection<'a>, ServerError> {
    let matched_faces = super::cad::resolve_face_selector(mesh, selector, unit)?;
    let face_ids: Vec<u32> = matched_faces.iter().map(|f| f.id).collect();
    let label = matched_faces
        .iter()
        .map(|f| f.name.as_str())
        .collect::<Vec<_>>()
        .join("+");
    let triangles = mcp_cad_fea::extract_face_triangles(mesh, &face_ids);
    if triangles.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "FACE_NOT_FOUND: Resolved face '{label}' has 0 triangles on the current part mesh"
        )));
    }
    Ok((label, matched_faces, triangles))
}

/// Helper to parse a single `MeshDensity` value from a JSON string or number/object.
fn parse_mesh_density_level(val: &Value, k_to_m: f64) -> Result<MeshDensity, ServerError> {
    if let Some(s) = val.as_str() {
        match s.trim().to_ascii_lowercase().as_str() {
            "coarse" => Ok(MeshDensity::Coarse),
            "medium" => Ok(MeshDensity::Medium),
            "fine" => Ok(MeshDensity::Fine),
            other => Err(ServerError::InvalidArgument(format!(
                "Invalid mesh density level '{other}': expected 'coarse', 'medium', or 'fine'"
            ))),
        }
    } else if let Some(h_raw) = val.as_f64().filter(|v| v.is_finite() && *v > 0.0) {
        Ok(MeshDensity::Custom {
            max_element_size: h_raw * k_to_m,
        })
    } else if let Some(h_raw) = val
        .get("max_element_size")
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite() && *v > 0.0)
    {
        Ok(MeshDensity::Custom {
            max_element_size: h_raw * k_to_m,
        })
    } else {
        Err(ServerError::InvalidArgument(
            "Invalid entry in 'levels': expected 'coarse', 'medium', 'fine', or a positive element size".to_string(),
        ))
    }
}

/// Helper to parse optional `accuracy_mode` (`"fast"`, `"standard"`, or `"high"`).
fn parse_accuracy_mode(val: Option<&Value>) -> Result<Option<mcp_cad_fea::AccuracyMode>, ServerError> {
    let Some(v) = val else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let s = v.as_str().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'accuracy_mode': expected 'fast', 'standard', or 'high'".to_string(),
        )
    })?;
    match s.trim().to_ascii_lowercase().as_str() {
        "fast" => Ok(Some(mcp_cad_fea::AccuracyMode::Fast)),
        "standard" => Ok(Some(mcp_cad_fea::AccuracyMode::Standard)),
        "high" => Ok(Some(mcp_cad_fea::AccuracyMode::High)),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'accuracy_mode' value '{other}': expected 'fast', 'standard', or 'high'"
        ))),
    }
}

const TET4_SHEAR_LOCKING_WARNING: &str = "TET4_SHEAR_LOCKING_RISK: Linear TET4 elements may exhibit shear locking in bending; use element_order: 2 (TET10) or accuracy_mode: 'standard'.";

/// Parses optional `element_order`, defaulting to `Quadratic` (TET10) for `Standard`/`High`
/// accuracy modes and `Linear` (TET4) for `Fast`.
fn parse_element_order(
    val: Option<&Value>,
    effective_accuracy: mcp_cad_fea::AccuracyMode,
) -> Result<mcp_cad_fea::ElementOrder, ServerError> {
    match val {
        None | Some(Value::Null) => match effective_accuracy {
            mcp_cad_fea::AccuracyMode::Fast => Ok(mcp_cad_fea::ElementOrder::Linear),
            mcp_cad_fea::AccuracyMode::Standard | mcp_cad_fea::AccuracyMode::High => {
                Ok(mcp_cad_fea::ElementOrder::Quadratic)
            }
        },
        Some(v) => {
            if let Some(n) = v.as_u64() {
                match n {
                    1 => Ok(mcp_cad_fea::ElementOrder::Linear),
                    2 => Ok(mcp_cad_fea::ElementOrder::Quadratic),
                    other => Err(ServerError::InvalidArgument(format!(
                        "Invalid 'element_order' value {other}: expected 1 (linear TET4) or 2 (quadratic TET10)"
                    ))),
                }
            } else if let Some(f) = v.as_f64() {
                if (f - 1.0).abs() < 1e-9 {
                    Ok(mcp_cad_fea::ElementOrder::Linear)
                } else if (f - 2.0).abs() < 1e-9 {
                    Ok(mcp_cad_fea::ElementOrder::Quadratic)
                } else {
                    Err(ServerError::InvalidArgument(format!(
                        "Invalid 'element_order' value {f}: expected 1 (linear TET4) or 2 (quadratic TET10)"
                    )))
                }
            } else if let Some(s) = v.as_str() {
                match s.trim().to_ascii_lowercase().as_str() {
                    "1" | "tet4" | "linear" => Ok(mcp_cad_fea::ElementOrder::Linear),
                    "2" | "tet10" | "quadratic" => Ok(mcp_cad_fea::ElementOrder::Quadratic),
                    other => Err(ServerError::InvalidArgument(format!(
                        "Invalid 'element_order' value '{other}': expected 1 (linear TET4) or 2 (quadratic TET10)"
                    ))),
                }
            } else {
                Err(ServerError::InvalidArgument(
                    "Invalid 'element_order': expected 1 (linear TET4) or 2 (quadratic TET10)"
                        .to_string(),
                ))
            }
        }
    }
}

/// Appends the TET4 shear-locking risk warning when linear TET4 elements are used.
fn maybe_append_tet4_warning(
    report: &mut mcp_cad_fea::FeaReport,
    element_order: mcp_cad_fea::ElementOrder,
) {
    if element_order == mcp_cad_fea::ElementOrder::Linear
        && !report
            .diagnostics
            .notes
            .iter()
            .any(|n| n.starts_with("TET4_SHEAR_LOCKING_RISK:"))
    {
        report
            .diagnostics
            .notes
            .push(TET4_SHEAR_LOCKING_WARNING.to_string());
    }
}

/// Binds any positional point loads `(target_pos_m, force_n)` to the closest node in `tet_mesh`.
fn bind_positional_loads_to_mesh(
    base_boundary: &BoundaryConditions,
    positional_loads: &[([f64; 3], [f64; 3])],
    tet_mesh: &TetrahedralMesh,
) -> BoundaryConditions {
    let mut bc = base_boundary.clone();
    for &(target_pos, force) in positional_loads {
        let mut closest_node = 0;
        let mut min_dist_sq = f64::INFINITY;
        for node in &tet_mesh.nodes {
            let dx = node.position[0] - target_pos[0];
            let dy = node.position[1] - target_pos[1];
            let dz = node.position[2] - target_pos[2];
            let dist_sq = dx * dx + dy * dy + dz * dz;
            if dist_sq < min_dist_sq {
                min_dist_sq = dist_sq;
                closest_node = node.id;
            }
        }
        bc.neumann.push(NeumannLoad::NodalForce {
            node_id: closest_node,
            force,
        });
    }
    bc
}

/// Builds an outward-oriented FEA boundary surface mesh with crease-aware vertex normals
/// alongside per-vertex stress scalars and optional per-vertex displacements.
///
/// Splitting surface vertices at sharp creases (> 45°) prevents flat-face/side-wall normal
/// blending and eliminates camera-angle normal-flip shading artifacts (such as `Y = 0` seams
/// in `TOP` view caused by placeholder `[0, 1, 0]` normals).
pub(crate) fn build_fea_surface_mesh_and_scalars(
    tet_mesh: &TetrahedralMesh,
    nodal_scalars: &[f32],
    nodal_displacements: Option<&[[f64; 3]]>,
) -> (TriangleMesh, Vec<f32>, Vec<[f64; 3]>) {
    #[inline]
    fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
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
    fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }
    #[inline]
    fn norm3(a: [f64; 3]) -> f64 {
        dot3(a, a).sqrt()
    }

    let mut raw_tris: Vec<[usize; 3]> = Vec::new();
    let is_tet10 = tet_mesh.is_tet10();

    if is_tet10 {
        // Key by sorted corner indices -> (count, [c0, c1, c2], [m01, m12, m20], opposite_corner)
        let mut face_map: HashMap<[usize; 3], (usize, [usize; 3], [usize; 3], usize)> =
            HashMap::with_capacity(tet_mesh.tet10_elements.len() * 2);
        for ten in &tet_mesh.tet10_elements {
            let [n0, n1, n2, n3, m01, m12, m20, m03, m13, m23] = *ten;
            let faces = [
                ([n0, n1, n2], [m01, m12, m20], n3),
                ([n0, n2, n3], [m20, m23, m03], n1),
                ([n0, n3, n1], [m03, m13, m01], n2),
                ([n1, n3, n2], [m13, m23, m12], n0),
            ];
            for (corners, mids, opp) in faces {
                let mut sorted = corners;
                sorted.sort_unstable();
                let entry = face_map.entry(sorted).or_insert((0, corners, mids, opp));
                entry.0 += 1;
            }
        }
        raw_tris.reserve(face_map.len());
        for (_, (count, mut corners, mut mids, opp)) in face_map {
            if count != 1 {
                continue;
            }
            let pa = tet_mesh.nodes[corners[0]].position;
            let pb = tet_mesh.nodes[corners[1]].position;
            let pc = tet_mesh.nodes[corners[2]].position;
            let pd = tet_mesh.nodes[opp].position;
            if dot3(cross3(sub3(pb, pa), sub3(pc, pa)), sub3(pd, pa)) > 0.0 {
                corners.swap(1, 2);
                mids.swap(0, 2);
            }
            let [c0, c1, c2] = corners;
            let [m01, m12, m20] = mids;
            raw_tris.push([c0, m01, m20]);
            raw_tris.push([m01, c1, m12]);
            raw_tris.push([m20, m12, c2]);
            raw_tris.push([m01, m12, m20]);
        }
    } else {
        let mut face_map: HashMap<[usize; 3], (usize, [usize; 3], usize)> =
            HashMap::with_capacity(tet_mesh.elements.len() * 2);
        for elem in &tet_mesh.elements {
            let [n0, n1, n2, n3] = elem.node_indices;
            let faces = [
                ([n0, n1, n2], n3),
                ([n0, n2, n3], n1),
                ([n0, n3, n1], n2),
                ([n1, n3, n2], n0),
            ];
            for (corners, opp) in faces {
                let mut sorted = corners;
                sorted.sort_unstable();
                let entry = face_map.entry(sorted).or_insert((0, corners, opp));
                entry.0 += 1;
            }
        }
        raw_tris.reserve(face_map.len());
        for (_, (count, mut corners, opp)) in face_map {
            if count != 1 {
                continue;
            }
            let pa = tet_mesh.nodes[corners[0]].position;
            let pb = tet_mesh.nodes[corners[1]].position;
            let pc = tet_mesh.nodes[corners[2]].position;
            let pd = tet_mesh.nodes[opp].position;
            if dot3(cross3(sub3(pb, pa), sub3(pc, pa)), sub3(pd, pa)) > 0.0 {
                corners.swap(1, 2);
            }
            raw_tris.push(corners);
        }
    }

    if raw_tris.is_empty() {
        return (TriangleMesh::new(Vec::new(), Vec::new()), Vec::new(), Vec::new());
    }

    const CREASE_COS_THRESHOLD: f64 = std::f64::consts::FRAC_1_SQRT_2; // 45 deg
    // Per node: list of (rep_unit_normal, angle_weighted_normal_sum)
    let mut node_clusters: Vec<Vec<([f64; 3], [f64; 3])>> =
        vec![Vec::new(); tet_mesh.nodes.len()];
    let mut tri_clusters: Vec<([usize; 3], [usize; 3])> = Vec::with_capacity(raw_tris.len());

    for tri in raw_tris {
        let [i0, i1, i2] = tri;
        let v0 = tet_mesh.nodes[i0].position;
        let v1 = tet_mesh.nodes[i1].position;
        let v2 = tet_mesh.nodes[i2].position;

        let e01 = sub3(v1, v0);
        let e12 = sub3(v2, v1);
        let e20 = sub3(v0, v2);
        let neg_e20 = [-e20[0], -e20[1], -e20[2]];
        let neg_e01 = [-e01[0], -e01[1], -e01[2]];
        let neg_e12 = [-e12[0], -e12[1], -e12[2]];
        let cross = cross3(e01, neg_e20);
        let cross_norm = norm3(cross);
        if cross_norm <= 1e-18 {
            continue;
        }
        let unit_n = [
            cross[0] / cross_norm,
            cross[1] / cross_norm,
            cross[2] / cross_norm,
        ];

        let l01 = norm3(e01);
        let l12 = norm3(e12);
        let l20 = norm3(e20);
        let a0 = (dot3(neg_e20, e01) / (l20 * l01).max(1e-30))
            .clamp(-1.0, 1.0)
            .acos()
            .max(1e-6);
        let a1 = (dot3(neg_e01, e12) / (l01 * l12).max(1e-30))
            .clamp(-1.0, 1.0)
            .acos()
            .max(1e-6);
        let a2 = (dot3(neg_e12, e20) / (l12 * l20).max(1e-30))
            .clamp(-1.0, 1.0)
            .acos()
            .max(1e-6);

        let mut c_ids = [0usize; 3];
        for (slot, &(ni, angle)) in [(i0, a0), (i1, a1), (i2, a2)].iter().enumerate() {
            let clusters = &mut node_clusters[ni];
            let mut found = None;
            for (c_idx, (rep_n, accum)) in clusters.iter_mut().enumerate() {
                if dot3(*rep_n, unit_n) >= CREASE_COS_THRESHOLD {
                    accum[0] += unit_n[0] * angle;
                    accum[1] += unit_n[1] * angle;
                    accum[2] += unit_n[2] * angle;
                    let n_len = norm3(*accum);
                    if n_len > 1e-12 {
                        *rep_n = [accum[0] / n_len, accum[1] / n_len, accum[2] / n_len];
                    }
                    found = Some(c_idx);
                    break;
                }
            }
            c_ids[slot] = match found {
                Some(idx) => idx,
                None => {
                    let idx = clusters.len();
                    clusters.push((
                        unit_n,
                        [unit_n[0] * angle, unit_n[1] * angle, unit_n[2] * angle],
                    ));
                    idx
                }
            };
        }
        tri_clusters.push((tri, c_ids));
    }

    let mut vertices = Vec::with_capacity(tri_clusters.len());
    let mut out_scalars = Vec::with_capacity(tri_clusters.len());
    let mut out_disps = Vec::with_capacity(if nodal_displacements.is_some() {
        tri_clusters.len()
    } else {
        0
    });
    let mut vert_lookup: HashMap<(usize, usize), u32> = HashMap::with_capacity(tet_mesh.nodes.len());

    let mut get_or_insert_vert = |node_id: usize, cluster_id: usize| -> u32 {
        if let Some(&vid) = vert_lookup.get(&(node_id, cluster_id)) {
            return vid;
        }
        let n_vec = node_clusters[node_id]
            .get(cluster_id)
            .map(|&(rep, accum)| {
                let len = norm3(accum);
                if len > 1e-12 {
                    [accum[0] / len, accum[1] / len, accum[2] / len]
                } else {
                    rep
                }
            })
            .unwrap_or([0.0, 0.0, 1.0]);
        let vid = vertices.len() as u32;
        vertices.push(Vertex::new(tet_mesh.nodes[node_id].position, n_vec));
        out_scalars.push(nodal_scalars.get(node_id).copied().unwrap_or(0.0));
        if let Some(disps) = nodal_displacements {
            out_disps.push(disps.get(node_id).copied().unwrap_or([0.0; 3]));
        }
        vert_lookup.insert((node_id, cluster_id), vid);
        vid
    };

    let mut indices = Vec::with_capacity(tri_clusters.len());
    for (tri, c_ids) in tri_clusters {
        let v0 = get_or_insert_vert(tri[0], c_ids[0]);
        let v1 = get_or_insert_vert(tri[1], c_ids[1]);
        let v2 = get_or_insert_vert(tri[2], c_ids[2]);
        indices.push([v0, v1, v2]);
    }

    (TriangleMesh::new(vertices, indices), out_scalars, out_disps)
}

/// 11. `run_fea_analysis`: Tetrahedralizes a part (or tied multi-part assembly via `part_ids`),
///     solves 3D linear elasticity, and computes FoS (and optionally runs a multi-level mesh
///     convergence study in single-part mode when `convergence_study: true`).
struct SinglePartFeaSolved {
    response: Value,
    report: mcp_cad_fea::result::FeaReport,
    tet_mesh: TetrahedralMesh,
    tet_surface_mesh: TriangleMesh,
    tet_surface_scalars: Vec<f32>,
    part_revision: u64,
    fea_case: Option<String>,
}

/// Runs `run_fea_analysis` without holding `SharedState` locks during heavy meshing/solving (`BUG-04`).
pub fn run_fea_analysis_shared(args: &Value, state: &SharedState) -> Result<Value, ServerError> {
    if args.get("part_ids").is_some_and(|v| !v.is_null()) {
        if args.get("part_id").is_some_and(|v| !v.is_null()) {
            return Err(ServerError::InvalidArgument(
                "Provide either 'part_id' or 'part_ids', not both".to_string(),
            ));
        }
        let mut guard = state.write();
        return run_multi_part_fea_analysis(args, &mut guard);
    }

    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?
        .to_string();

    let (part_snapshot, unit) = {
        let guard = state.read();
        let unit = guard.resolve_length_unit(args)?;
        let part = guard
            .parts
            .get(&part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;
        if part.mesh.vertices.is_empty() {
            return Err(ServerError::InvalidArgument(
                "Cannot run FEA on empty part. Add geometric features first.".to_string(),
            ));
        }
        (part.clone(), unit)
    };

    let solved = execute_single_part_fea(args, &part_id, &part_snapshot, unit)?;

    {
        let mut guard = state.write();
        guard.send_gui_fea(&solved.tet_surface_mesh, &solved.tet_surface_scalars);
        guard.fea.record(
            &part_id,
            solved.part_revision,
            solved.fea_case.as_deref(),
            solved.report,
            solved.tet_mesh,
        );
    }

    Ok(solved.response)
}

pub fn run_fea_analysis(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    if args.get("part_ids").is_some_and(|v| !v.is_null()) {
        if args.get("part_id").is_some_and(|v| !v.is_null()) {
            return Err(ServerError::InvalidArgument(
                "Provide either 'part_id' or 'part_ids', not both".to_string(),
            ));
        }
        return run_multi_part_fea_analysis(args, state);
    }

    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let unit = state.resolve_length_unit(args)?;

    let part = state
        .parts
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    if part.mesh.vertices.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Cannot run FEA on empty part. Add geometric features first.".to_string(),
        ));
    }

    let solved = execute_single_part_fea(args, part_id, part, unit)?;
    state.send_gui_fea(&solved.tet_surface_mesh, &solved.tet_surface_scalars);
    state.fea.record(
        part_id,
        solved.part_revision,
        solved.fea_case.as_deref(),
        solved.report,
        solved.tet_mesh,
    );
    Ok(solved.response)
}

fn execute_single_part_fea(
    args: &Value,
    part_id: &str,
    part: &Part,
    unit: LengthUnit,
) -> Result<SinglePartFeaSolved, ServerError> {
    let k_to_m = unit.to_meters_factor();

    let convergence_study = match args.get("convergence_study") {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Invalid 'convergence_study': expected a boolean (true or false)".to_string(),
            ))
        }
    };

    let study_levels: Vec<MeshDensity> = if let Some(levels_val) = args.get("levels") {
        if !levels_val.is_null() {
            let arr = levels_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'levels': expected an array of at least 2 mesh density levels (e.g. ['coarse', 'medium', 'fine'])"
                        .to_string(),
                )
            })?;
            if arr.len() < 2 {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'levels': at least 2 mesh density levels are required for a convergence study".to_string(),
                ));
            }
            let mut parsed = Vec::with_capacity(arr.len());
            for item in arr {
                parsed.push(parse_mesh_density_level(item, k_to_m)?);
            }
            parsed
        } else {
            vec![MeshDensity::Coarse, MeshDensity::Medium, MeshDensity::Fine]
        }
    } else {
        vec![MeshDensity::Coarse, MeshDensity::Medium, MeshDensity::Fine]
    };

    let max_seconds: Option<f64> = if let Some(ms_val) = args.get("max_seconds") {
        if !ms_val.is_null() {
            let s = ms_val.as_f64().filter(|v| v.is_finite() && *v >= 0.0).ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'max_seconds': must be a non-negative finite number in seconds".to_string(),
                )
            })?;
            Some(s)
        } else {
            None
        }
    } else {
        None
    };

    let accuracy_mode_opt = parse_accuracy_mode(args.get("accuracy_mode"))?;
    let effective_accuracy = accuracy_mode_opt.unwrap_or(mcp_cad_fea::AccuracyMode::Standard);
    let element_order = parse_element_order(args.get("element_order"), effective_accuracy)?;

    let density = match args.get("mesh_density").and_then(|v| v.as_str()).map(|s| s.to_lowercase()).as_deref() {
        Some("fine") => MeshDensity::Fine,
        Some("medium") => MeshDensity::Medium,
        Some("coarse") => MeshDensity::Coarse,
        _ => match effective_accuracy {
            mcp_cad_fea::AccuracyMode::High => MeshDensity::Medium,
            _ => MeshDensity::Coarse,
        },
    };

    // 2. Setup boundary conditions (mesh-independent base constraints + optional positional point loads)
    let mut base_boundary = BoundaryConditions::new();
    let mut positional_loads: Vec<([f64; 3], [f64; 3])> = Vec::new();
    let mut dirichlet_added = false;

    // Check fixed_plane (origin and tolerance in active length_unit)
    if let Some(fp_val) = args.get("fixed_plane") {
        if !fp_val.is_null() {
            let fp = fp_val.as_object().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'fixed_plane': expected an object with 'origin' and 'normal' arrays".to_string(),
                )
            })?;
            let orig_val = fp.get("origin").and_then(|v| v.as_array()).ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'fixed_plane': missing or non-array 'origin' [x, y, z]".to_string(),
                )
            })?;
            let norm_val = fp.get("normal").and_then(|v| v.as_array()).ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'fixed_plane': missing or non-array 'normal' [nx, ny, nz]".to_string(),
                )
            })?;
            let orig_raw = parse_finite_vec3(orig_val, "fixed_plane.origin")?;
            let normal = parse_finite_vec3(norm_val, "fixed_plane.normal")?;
            let norm_len_sq = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
            if norm_len_sq <= 1e-18 {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'fixed_plane': 'normal' vector must be non-zero".to_string(),
                ));
            }
            let origin = [
                orig_raw[0] * k_to_m,
                orig_raw[1] * k_to_m,
                orig_raw[2] * k_to_m,
            ];
            let tolerance = if let Some(tol_val) = fp.get("tolerance") {
                if !tol_val.is_null() {
                    let t = tol_val.as_f64().filter(|v| v.is_finite() && *v > 0.0).ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Invalid 'fixed_plane': 'tolerance' must be a positive finite number".to_string(),
                        )
                    })?;
                    t * k_to_m
                } else {
                    1e-3
                }
            } else {
                1e-3
            };
            base_boundary.fix_plane(origin, normal, tolerance);
            dirichlet_added = true;
        }
    }

    // Check fixed_faces (supports both legacy AABB face strings and named CAD faces; rejects unrecognized/empty entries)
    if let Some(ff_val) = args.get("fixed_faces") {
        if !ff_val.is_null() {
            let faces = ff_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'fixed_faces': expected a non-empty array of face names (e.g. ['min_x', 'cap_bottom'])"
                        .to_string(),
                )
            })?;
            if faces.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Unconstrained FEA model: 'fixed_faces' array cannot be empty; specify at least one fixed boundary face"
                        .to_string(),
                ));
            }
            for f in faces {
                if let Some(f_str) = f.as_str() {
                    if f_str.trim().is_empty() {
                        return Err(ServerError::InvalidArgument(
                            "Invalid 'fixed_faces': face name cannot be empty".to_string(),
                        ));
                    }
                    if let Some(face) = parse_aabb_face(f_str) {
                        base_boundary.fix_aabb_face(face, 1e-4);
                        dirichlet_added = true;
                    } else {
                        let (label, _, triangles) = resolve_face_triangles_and_info(&part.mesh, f, unit)?;
                        base_boundary.fix_surface_triangles(Some(label), triangles, 0.0, DofComponent::All);
                        dirichlet_added = true;
                    }
                } else {
                    let (label, _, triangles) = resolve_face_triangles_and_info(&part.mesh, f, unit)?;
                    base_boundary.fix_surface_triangles(Some(label), triangles, 0.0, DofComponent::All);
                    dirichlet_added = true;
                }
            }
        }
    }

    // Check 'fixed' parameter (array or single FaceSelector object/string)
    if let Some(fixed_val) = args.get("fixed") {
        if !fixed_val.is_null() {
            let fixed_items: Vec<&Value> = if let Some(arr) = fixed_val.as_array() {
                if arr.is_empty() {
                    return Err(ServerError::InvalidArgument(
                        "Unconstrained FEA model: 'fixed' array cannot be empty; specify at least one fixed boundary constraint"
                            .to_string(),
                    ));
                }
                arr.iter().collect()
            } else {
                vec![fixed_val]
            };

            for item in fixed_items {
                let components = parse_dof_components(item.get("components"))?;
                let tol_m = item
                    .get("tolerance")
                    .and_then(|v| v.as_f64())
                    .map(|t| t * k_to_m)
                    .unwrap_or(0.0);

                let aabb_opt = item
                    .as_str()
                    .or_else(|| item.get("face").and_then(|v| v.as_str()))
                    .or_else(|| item.get("face_id").and_then(|v| v.as_str()))
                    .and_then(parse_aabb_face);

                if let Some(aabb_face) = aabb_opt {
                    base_boundary.dirichlet.push(
                        mcp_cad_fea::boundary::DirichletConstraint::FixedAabbFace {
                            face: aabb_face,
                            tolerance: if tol_m > 0.0 { tol_m } else { 1e-4 },
                            components,
                        },
                    );
                    dirichlet_added = true;
                } else {
                    let (label, _, triangles) = resolve_face_triangles_and_info(&part.mesh, item, unit)?;
                    base_boundary.fix_surface_triangles(Some(label), triangles, tol_m, components);
                    dirichlet_added = true;
                }
            }
        }
    }

    // Reject unconstrained FEA models instead of silently injecting MinX (BUG-017 / BUG-019)
    if !dirichlet_added {
        return Err(ServerError::InvalidArgument(
            "Unconstrained FEA model: at least one fixed boundary constraint ('fixed', 'fixed_faces', or 'fixed_plane') is required to prevent rigid body motion".to_string(),
        ));
    }

    // Applied loads
    let mut loads_added = false;
    let explicit_loads_key = args.get("applied_forces").is_some_and(|v| !v.is_null())
        || args.get("applied_force").is_some_and(|v| !v.is_null())
        || args.get("loads").is_some_and(|v| !v.is_null());

    // Helper closure to parse and register a single load object (from 'loads' or 'applied_forces')
    let mut process_load_obj = |load_obj: &Value| -> Result<(), ServerError> {
        if !load_obj.is_object() {
            return Err(ServerError::InvalidArgument(
                "Invalid load entry in 'applied_forces' / 'loads': expected a JSON object".to_string(),
            ));
        }

        let has_face_selector = load_obj.get("face").is_some()
            || load_obj.get("faces").is_some()
            || load_obj.get("face_id").is_some()
            || load_obj.get("where").is_some();

        let tol_m = load_obj
            .get("tolerance")
            .and_then(|v| v.as_f64())
            .map(|t| t * k_to_m)
            .unwrap_or(0.0);

        let f_raw_opt = load_obj
            .get("force")
            .or_else(|| load_obj.get("force_vector"))
            .or_else(|| load_obj.get("total_force"));

        let pressure_pa_opt = if let Some(p_val) = load_obj
            .get("pressure")
            .or_else(|| load_obj.get("pressure_mpa"))
        {
            if !p_val.is_null() {
                let p_mpa = p_val.as_f64().filter(|v| v.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Load 'pressure' must be a finite number in MPa".to_string(),
                    )
                })?;
                Some(p_mpa * 1.0e6)
            } else {
                None
            }
        } else if let Some(p_val) = load_obj.get("pressure_pa") {
            if !p_val.is_null() {
                let p_pa = p_val.as_f64().filter(|v| v.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Load 'pressure_pa' must be a finite number in Pa".to_string(),
                    )
                })?;
                Some(p_pa)
            } else {
                None
            }
        } else {
            None
        };

        let moment_val_opt = load_obj
            .get("moment")
            .or_else(|| load_obj.get("torque"))
            .or_else(|| load_obj.get("moment_nm"))
            .filter(|v| !v.is_null());

        if has_face_selector {
            let aabb_opt = load_obj
                .get("face")
                .and_then(|v| v.as_str())
                .or_else(|| load_obj.get("face_id").and_then(|v| v.as_str()))
                .and_then(parse_aabb_face);

            if let Some(aabb_face) = aabb_opt {
                if pressure_pa_opt.is_none() && moment_val_opt.is_none() {
                    let f_raw = f_raw_opt.ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Each entry in 'loads' / 'applied_forces' must specify 'force' / 'force_vector' ([Fx, Fy, Fz] in N)".to_string(),
                        )
                    })?;
                    let f_vec = f_raw.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Load 'force' must be a 3-element array [Fx, Fy, Fz] in Newtons (N)".to_string(),
                        )
                    })?;
                    let force = parse_finite_vec3(f_vec, "force")?;
                    base_boundary.add_aabb_face_force(
                        aabb_face,
                        if tol_m > 0.0 { tol_m } else { 1e-4 },
                        force,
                    );
                    loads_added = true;
                    return Ok(());
                }
            }

            let (label, matched_faces, triangles) =
                resolve_face_triangles_and_info(&part.mesh, load_obj, unit)?;

            let mut applied_any_on_face = false;

            if let Some(f_raw) = f_raw_opt {
                if !f_raw.is_null() {
                    let f_vec = f_raw.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Load 'force' must be a 3-element array [Fx, Fy, Fz] in Newtons (N)".to_string(),
                        )
                    })?;
                    let force = parse_finite_vec3(f_vec, "force")?;
                    base_boundary.add_surface_triangles_force(Some(label.clone()), triangles.clone(), tol_m, force);
                    loads_added = true;
                    applied_any_on_face = true;
                }
            }

            if let Some(pressure_pa) = pressure_pa_opt {
                base_boundary.add_surface_triangles_pressure(Some(label.clone()), triangles.clone(), tol_m, pressure_pa);
                loads_added = true;
                applied_any_on_face = true;
            }

            if let Some(m_val) = moment_val_opt {
                let moment_nm = if let Some(m_arr) = m_val.as_array() {
                    if m_arr.len() != 3 {
                        return Err(ServerError::InvalidArgument(
                            "Load 'moment' must be a 3-element array [Mx, My, Mz] in N*m or a scalar".to_string(),
                        ));
                    }
                    parse_finite_vec3(m_arr, "moment")?
                } else if let Some(m_scalar) = m_val.as_f64().filter(|v| v.is_finite()) {
                    let axis = matched_faces
                        .first()
                        .map(|f| f.normal_or_axis)
                        .unwrap_or([0.0, 0.0, 1.0]);
                    [axis[0] * m_scalar, axis[1] * m_scalar, axis[2] * m_scalar]
                } else {
                    return Err(ServerError::InvalidArgument(
                        "Load 'moment' must be a 3-element array [Mx, My, Mz] in N*m or a finite scalar".to_string(),
                    ));
                };

                base_boundary.add_surface_triangles_moment(Some(label), triangles, tol_m, moment_nm);
                loads_added = true;
                applied_any_on_face = true;
            }

            if !applied_any_on_face {
                return Err(ServerError::InvalidArgument(
                    "Each entry in 'loads' must specify 'force' ([Fx, Fy, Fz] in N), 'pressure' (in MPa), or 'moment' ([Mx, My, Mz] in N*m)".to_string(),
                ));
            }
            return Ok(());
        }

        if pressure_pa_opt.is_some() || moment_val_opt.is_some() {
            return Err(ServerError::InvalidArgument(
                "Applying 'pressure' or 'moment' in 'loads' / 'applied_forces' requires a target face selector ('face', 'faces', 'face_id', or 'where')".to_string(),
            ));
        }

        let f_raw = f_raw_opt.filter(|v| !v.is_null()).ok_or_else(|| {
            ServerError::InvalidArgument(
                "At least one applied force or pressure must be specified: each entry in 'applied_forces' must include 'force_vector' (or 'force') as [Fx, Fy, Fz] in Newtons (N)".to_string(),
            )
        })?;
        let f_vec = f_raw.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Load 'force_vector' / 'force' in 'applied_forces' must be a 3-element array [Fx, Fy, Fz] in Newtons (N)".to_string(),
            )
        })?;
        let force = parse_finite_vec3(f_vec, "force_vector")?;

        if let Some(pos_raw) = load_obj.get("position") {
            if !pos_raw.is_null() {
                let pos_val = pos_raw.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Invalid 'position' in 'applied_forces': expected a 3-element coordinate array [x, y, z]".to_string(),
                    )
                })?;
                let pos_coords = parse_finite_vec3(pos_val, "position")?;
                let target_pos = [
                    pos_coords[0] * k_to_m,
                    pos_coords[1] * k_to_m,
                    pos_coords[2] * k_to_m,
                ];
                positional_loads.push((target_pos, force));
                loads_added = true;
            } else {
                base_boundary.add_aabb_face_force(AabbFace::MaxX, 1e-4, force);
                loads_added = true;
            }
        } else {
            // No explicit position or face selector: apply to MaxX face
            base_boundary.add_aabb_face_force(AabbFace::MaxX, 1e-4, force);
            loads_added = true;
        }
        Ok(())
    };

    // Check 'loads' parameter (array or single object)
    if let Some(loads_val) = args.get("loads") {
        if !loads_val.is_null() {
            let loads_list: Vec<&Value> = if let Some(arr) = loads_val.as_array() {
                arr.iter().collect()
            } else if loads_val.is_object() {
                vec![loads_val]
            } else {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'loads': expected a non-empty array of load objects or a single load object".to_string(),
                ));
            };
            for load_obj in loads_list {
                process_load_obj(load_obj)?;
            }
        }
    }

    // Check applied_forces array or applied_force object
    if let Some(af_val) = args.get("applied_forces") {
        if !af_val.is_null() {
            let arr = af_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'applied_forces': expected a non-empty array of load objects".to_string(),
                )
            })?;
            for force_obj in arr {
                process_load_obj(force_obj)?;
            }
        }
    }
    if let Some(single) = args.get("applied_force") {
        if !single.is_null() {
            process_load_obj(single)?;
        }
    }

    // Reject explicit empty loads; only apply default load when neither loads, applied_forces, nor applied_force was passed
    if !loads_added {
        if explicit_loads_key {
            return Err(ServerError::InvalidArgument(
                "At least one applied force or pressure must be specified in 'applied_forces' or 'loads'".to_string(),
            ));
        }
        base_boundary.add_aabb_face_force(AabbFace::MaxX, 1e-4, [0.0, -1000.0, 0.0]);
    }

    // 3. Execute single-level FEA or multi-level convergence study
    let part_revision = part.revision;
    let fea_case_opt = args
        .get("fea_case")
        .or_else(|| args.get("case"))
        .and_then(|v| v.as_str())
        .map(|s| s.to_string());

    let aabb_diag = {
        let d = part.mesh.bounding_box().dimensions();
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-3)
    };
    let load_refinement_zones: Vec<mcp_cad_fea::RefinementZone> = positional_loads
        .iter()
        .map(|&(pos, _)| mcp_cad_fea::RefinementZone::new(pos, (aabb_diag * 0.08).max(5e-3), 1))
        .collect();

    let (mut report, tet_mesh, study_report_opt) = if convergence_study {
        let surface_mesh = if part.mesh.indices.is_empty() && !part.dag.nodes.is_empty() {
            let settings = mcp_cad_core::tessellation::TessellationSettings::default();
            part.dag
                .evaluate_with_settings(&settings)
                .map_err(|e| ServerError::Internal(e.to_string()))?
        } else {
            part.mesh.clone()
        };
        let (rep, mesh, study_rep) = if effective_accuracy != mcp_cad_fea::AccuracyMode::Fast {
            mcp_cad_fea::run_fea_with_convergence_with_accuracy(
                part_id,
                &surface_mesh,
                &part.material,
                &study_levels,
                effective_accuracy,
                element_order,
                &load_refinement_zones,
                max_seconds,
                None,
                |m| Ok(bind_positional_loads_to_mesh(&base_boundary, &positional_loads, m)),
            )?
        } else {
            mcp_cad_fea::run_fea_with_convergence_with_order(
                part_id,
                &surface_mesh,
                &part.material,
                &study_levels,
                element_order,
                max_seconds,
                None,
                |m| Ok(bind_positional_loads_to_mesh(&base_boundary, &positional_loads, m)),
            )?
        };
        (rep, mesh, Some(study_rep))
    } else {
        let initial_tet_mesh = match effective_accuracy {
            mcp_cad_fea::AccuracyMode::Standard | mcp_cad_fea::AccuracyMode::High => {
                let mut opts = mcp_cad_fea::ConformingMeshOptions::for_accuracy_mode(
                    effective_accuracy,
                    density,
                );
                opts.element_order = element_order;
                opts.refinement.zones.extend(load_refinement_zones.clone());
                TetrahedralMesh::from_mesh_conforming(&part.mesh, &opts)?
            }
            mcp_cad_fea::AccuracyMode::Fast => {
                let base_tet_mesh = TetrahedralMesh::from_mesh(&part.mesh, density)?;
                if base_tet_mesh.is_empty() {
                    return Err(ServerError::Internal(
                        "Tetrahedral meshing produced an empty mesh".to_string(),
                    ));
                }
                match element_order {
                    mcp_cad_fea::ElementOrder::Linear => base_tet_mesh,
                    mcp_cad_fea::ElementOrder::Quadratic => base_tet_mesh.to_tet10(),
                }
            }
        };
        if initial_tet_mesh.is_empty() {
            return Err(ServerError::Internal(
                "Tetrahedral meshing produced an empty mesh".to_string(),
            ));
        }
        let boundary = bind_positional_loads_to_mesh(&base_boundary, &positional_loads, &initial_tet_mesh);
        let rep = mcp_cad_fea::analyze_mesh(part_id, &initial_tet_mesh, &part.material, &boundary, None)?;
        (rep, initial_tet_mesh, None)
    };

    maybe_append_tet4_warning(&mut report, element_order);

    let is_boundary_conforming = tet_mesh.is_boundary_conforming();

    // Build FEA heatmap mesh and normalized stresses for interactive GUI
    let (tet_surface_mesh, tet_surface_scalars, _) =
        build_fea_surface_mesh_and_scalars(&tet_mesh, &report.normalized_stresses, None);

    let mut out = json!({
        "max_von_mises_mpa": report.max_stress_von_mises_pa / 1.0e6,
        "max_stress_excluding_constraint_zone_mpa": report.diagnostics.max_stress_excluding_constraint_zone / 1.0e6,
        "yield_strength_mpa": report.yield_strength_pa / 1.0e6,
        "safety_factor": report.factor_of_safety,
        "max_displacement_mm": report.max_displacement_m * 1000.0,
        "status": report.verdict,
        "verdict": report.verdict,
        "confidence": report.confidence,
        "diagnostics": report.diagnostics,
        "warnings": report.diagnostics.notes,
        "element_order": report.element_order,
        "accuracy_mode": effective_accuracy,
        "boundary_conforming": is_boundary_conforming,
        "node_count": report.node_count,
        "element_count": report.element_count,
        "computation_time_ms": report.computation_time_ms,
        "part_revision": part_revision,
        "fea_case": fea_case_opt,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });

    if let Some(ref acc) = report.accuracy {
        if let Some(obj) = out.as_object_mut() {
            obj.insert("accuracy".to_string(), serde_json::to_value(acc).unwrap_or(Value::Null));
        }
    }
    if let Some(ref study) = study_report_opt {
        if let Some(obj) = out.as_object_mut() {
            obj.insert(
                "convergence_study".to_string(),
                serde_json::to_value(study).unwrap_or(Value::Null),
            );
        }
    }

    Ok(SinglePartFeaSolved {
        response: out,
        report,
        tet_mesh,
        tet_surface_mesh,
        tet_surface_scalars,
        part_revision,
        fea_case: fea_case_opt,
    })
}

fn parse_opt_str_strict<'a>(args: &'a Value, field: &str) -> Result<Option<&'a str>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    v.as_str()
        .map(Some)
        .ok_or_else(|| ServerError::InvalidArgument(format!("Invalid '{field}': must be a string")))
}

fn parse_opt_f64_strict(args: &Value, field: &str) -> Result<Option<f64>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    v.as_f64()
        .filter(|x| x.is_finite())
        .map(Some)
        .ok_or_else(|| {
            ServerError::InvalidArgument(format!("Invalid '{field}': must be a finite number"))
        })
}

fn parse_opt_bool_strict(args: &Value, field: &str) -> Result<Option<bool>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    v.as_bool()
        .map(Some)
        .ok_or_else(|| ServerError::InvalidArgument(format!("Invalid '{field}': must be a boolean")))
}

/// Extracts CAD surface triangles lying on a specific AABB face of `mesh`.
fn extract_aabb_face_triangles(mesh: &TriangleMesh, face: AabbFace) -> Vec<[[f64; 3]; 3]> {
    let aabb = mesh.bounding_box();
    let tol = 1e-4;
    let (axis, target) = match face {
        AabbFace::MinX => (0, aabb.min[0]),
        AabbFace::MaxX => (0, aabb.max[0]),
        AabbFace::MinY => (1, aabb.min[1]),
        AabbFace::MaxY => (1, aabb.max[1]),
        AabbFace::MinZ => (2, aabb.min[2]),
        AabbFace::MaxZ => (2, aabb.max[2]),
    };
    let mut tris = Vec::new();
    for &[i0, i1, i2] in &mesh.indices {
        let p0 = mesh.vertices[i0 as usize].position;
        let p1 = mesh.vertices[i1 as usize].position;
        let p2 = mesh.vertices[i2 as usize].position;
        if (p0[axis] - target).abs() <= tol
            && (p1[axis] - target).abs() <= tol
            && (p2[axis] - target).abs() <= tol
        {
            tris.push([p0, p1, p2]);
        }
    }
    tris
}

fn part_touches_global_aabb_face(
    part_aabb: &BoundingBox,
    global_aabb: &BoundingBox,
    face: AabbFace,
    tol: f64,
) -> bool {
    match face {
        AabbFace::MinX => (part_aabb.min[0] - global_aabb.min[0]).abs() <= tol,
        AabbFace::MaxX => (part_aabb.max[0] - global_aabb.max[0]).abs() <= tol,
        AabbFace::MinY => (part_aabb.min[1] - global_aabb.min[1]).abs() <= tol,
        AabbFace::MaxY => (part_aabb.max[1] - global_aabb.max[1]).abs() <= tol,
        AabbFace::MinZ => (part_aabb.min[2] - global_aabb.min[2]).abs() <= tol,
        AabbFace::MaxZ => (part_aabb.max[2] - global_aabb.max[2]).abs() <= tol,
    }
}

fn aabb_intersects_plane(aabb: &BoundingBox, origin: [f64; 3], normal: [f64; 3], tol: f64) -> bool {
    let len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if len <= 1e-18 {
        return false;
    }
    let n = [normal[0] / len, normal[1] / len, normal[2] / len];
    let c = aabb.center();
    let half = [
        (aabb.max[0] - aabb.min[0]) * 0.5,
        (aabb.max[1] - aabb.min[1]) * 0.5,
        (aabb.max[2] - aabb.min[2]) * 0.5,
    ];
    let dist_center = ((c[0] - origin[0]) * n[0]
        + (c[1] - origin[1]) * n[1]
        + (c[2] - origin[2]) * n[2])
        .abs();
    let proj_extent = half[0] * n[0].abs() + half[1] * n[1].abs() + half[2] * n[2].abs();
    dist_center <= proj_extent + tol.max(1e-4)
}

fn resolve_explicit_part_idx(
    val: Option<&Value>,
    part_id_to_idx: &HashMap<String, usize>,
) -> Result<Option<usize>, ServerError> {
    let Some(v) = val else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let pid = v
        .as_str()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| {
            ServerError::InvalidArgument("Invalid 'part_id': expected a non-empty string".to_string())
        })?;
    let &idx = part_id_to_idx.get(pid).ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Referenced 'part_id' '{pid}' is not present in 'part_ids'"
        ))
    })?;
    Ok(Some(idx))
}

type MultiPartFaceMatch<'a> = (usize, String, Vec<&'a mcp_cad_core::FaceInfo>, Vec<[[f64; 3]; 3]>);

fn resolve_face_across_assembly<'a>(
    parts: &[&'a Part],
    selector: &Value,
    explicit_idx: Option<usize>,
    unit: crate::state::LengthUnit,
) -> Result<MultiPartFaceMatch<'a>, ServerError> {
    if let Some(idx) = explicit_idx {
        let (label, faces, tris) = resolve_face_triangles_and_info(&parts[idx].mesh, selector, unit)?;
        return Ok((idx, label, faces, tris));
    }

    let mut matches = Vec::new();
    let mut first_err: Option<ServerError> = None;
    for (idx, part) in parts.iter().enumerate() {
        match resolve_face_triangles_and_info(&part.mesh, selector, unit) {
            Ok((label, faces, tris)) => matches.push((idx, label, faces, tris)),
            Err(e) => {
                if first_err.is_none() {
                    first_err = Some(e);
                }
            }
        }
    }

    match matches.len() {
        1 => Ok(matches.into_iter().next().expect("single match")),
        0 => Err(first_err.unwrap_or_else(|| {
            ServerError::InvalidArgument(
                "FACE_NOT_FOUND: Face selector matched no faces on any part in 'part_ids'".to_string(),
            )
        })),
        _ => Err(ServerError::InvalidArgument(
            "AMBIGUOUS_FACE_SELECTOR: Face selector matched multiple parts in 'part_ids'; specify 'part_id' on the boundary/load entry"
                .to_string(),
        )),
    }
}

fn find_closest_surface_triangle(
    parts: &[&Part],
    explicit_idx: Option<usize>,
    target_pos: [f64; 3],
) -> (usize, [[f64; 3]; 3]) {
    let indices: Vec<usize> = match explicit_idx {
        Some(idx) => vec![idx],
        None => (0..parts.len()).collect(),
    };
    let mut best_part = indices[0];
    let mut best_tri = [[0.0; 3]; 3];
    let mut best_dist = f64::INFINITY;

    for idx in indices {
        let mesh = &parts[idx].mesh;
        for &[i0, i1, i2] in &mesh.indices {
            let a = mesh.vertices[i0 as usize].position;
            let b = mesh.vertices[i1 as usize].position;
            let c = mesh.vertices[i2 as usize].position;
            let d = mcp_cad_fea::point_to_triangle_distance_3d(target_pos, a, b, c);
            if d < best_dist {
                best_dist = d;
                best_part = idx;
                best_tri = [a, b, c];
            }
        }
    }
    (best_part, best_tri)
}

fn distribute_aabb_force_across_parts(
    parts: &[&Part],
    part_aabbs: &[BoundingBox],
    global_aabb: &BoundingBox,
    face: AabbFace,
    tol_m: f64,
    total_force: [f64; 3],
    per_part_loads: &mut [Vec<NeumannLoad>],
) -> Result<(), ServerError> {
    let eff_tol = if tol_m > 0.0 { tol_m } else { 1e-4 };
    let touching: Vec<usize> = (0..parts.len())
        .filter(|&i| part_touches_global_aabb_face(&part_aabbs[i], global_aabb, face, eff_tol))
        .collect();
    if touching.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "FACE_NOT_FOUND: No part in 'part_ids' lies on global AABB face '{face:?}'"
        )));
    }
    if touching.len() == 1 {
        per_part_loads[touching[0]].push(NeumannLoad::AabbFaceForce {
            face,
            tolerance: eff_tol,
            total_force,
        });
        return Ok(());
    }

    let areas: Vec<f64> = touching
        .iter()
        .map(|&idx| {
            extract_aabb_face_triangles(&parts[idx].mesh, face)
                .into_iter()
                .map(|[a, b, c]| {
                    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                    let cx = ab[1] * ac[2] - ab[2] * ac[1];
                    let cy = ab[2] * ac[0] - ab[0] * ac[2];
                    let cz = ab[0] * ac[1] - ab[1] * ac[0];
                    0.5 * (cx * cx + cy * cy + cz * cz).sqrt()
                })
                .sum()
        })
        .collect();
    let total_area: f64 = areas.iter().sum();

    for (k, &idx) in touching.iter().enumerate() {
        let frac = if total_area > 1e-18 {
            areas[k] / total_area
        } else {
            1.0 / touching.len() as f64
        };
        per_part_loads[idx].push(NeumannLoad::AabbFaceForce {
            face,
            tolerance: eff_tol,
            total_force: [
                total_force[0] * frac,
                total_force[1] * frac,
                total_force[2] * frac,
            ],
        });
    }
    Ok(())
}

/// Multi-part coupled static FEA handler (`OPT-14`) invoked when `part_ids` is provided.
fn run_multi_part_fea_analysis(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let arr = args
        .get("part_ids")
        .and_then(|v| v.as_array())
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'part_ids': expected a non-empty array of part ID strings".to_string(),
            )
        })?;
    if arr.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Invalid 'part_ids': array cannot be empty".to_string(),
        ));
    }

    let mut part_ids = Vec::with_capacity(arr.len());
    let mut part_id_to_idx: HashMap<String, usize> = HashMap::with_capacity(arr.len());
    for (i, item) in arr.iter().enumerate() {
        let pid = item
            .as_str()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'part_ids[{i}]': expected a non-empty part ID string"
                ))
            })?;
        if part_id_to_idx.contains_key(pid) {
            return Err(ServerError::InvalidArgument(format!(
                "Duplicate part_id '{pid}' in 'part_ids'"
            )));
        }
        part_id_to_idx.insert(pid.to_string(), i);
        part_ids.push(pid.to_string());
    }

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();

    if parse_opt_bool_strict(args, "convergence_study")?.unwrap_or(false) {
        return Err(ServerError::InvalidArgument(
            "Invalid 'convergence_study': convergence_study is not supported in multi-part 'part_ids' mode"
                .to_string(),
        ));
    }

    let accuracy_mode_opt = parse_accuracy_mode(args.get("accuracy_mode"))?;
    let effective_accuracy = accuracy_mode_opt.unwrap_or(mcp_cad_fea::AccuracyMode::Standard);
    let element_order = parse_element_order(args.get("element_order"), effective_accuracy)?;
    let density = match parse_opt_str_strict(args, "mesh_density")?
        .map(|s| s.trim().to_ascii_lowercase())
        .as_deref()
    {
        Some("fine") => MeshDensity::Fine,
        Some("medium") => MeshDensity::Medium,
        Some("coarse") => MeshDensity::Coarse,
        Some(other) => {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid 'mesh_density' value '{other}': expected 'coarse', 'medium', or 'fine'"
            )))
        }
        None => match effective_accuracy {
            mcp_cad_fea::AccuracyMode::High => MeshDensity::Medium,
            _ => MeshDensity::Coarse,
        },
    };
    let fea_case_opt = parse_opt_str_strict(args, "fea_case")?
        .or(parse_opt_str_strict(args, "case")?)
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());

    let mut parts: Vec<&Part> = Vec::with_capacity(part_ids.len());
    for pid in &part_ids {
        let part = state
            .parts
            .get(pid)
            .ok_or_else(|| ServerError::PartNotFound(pid.clone()))?;
        if part.mesh.vertices.is_empty() {
            return Err(ServerError::InvalidArgument(
                "Cannot run FEA on empty part. Add geometric features first.".to_string(),
            ));
        }
        parts.push(part);
    }

    let part_aabbs: Vec<BoundingBox> = parts.iter().map(|p| p.mesh.bounding_box()).collect();
    let mut g_min = [f64::INFINITY; 3];
    let mut g_max = [f64::NEG_INFINITY; 3];
    for bb in &part_aabbs {
        for axis in 0..3 {
            g_min[axis] = g_min[axis].min(bb.min[axis]);
            g_max[axis] = g_max[axis].max(bb.max[axis]);
        }
    }
    let global_aabb = BoundingBox::new(g_min, g_max);

    let mut per_part_fixed: Vec<Vec<DirichletConstraint>> = vec![Vec::new(); parts.len()];
    let mut per_part_loads: Vec<Vec<NeumannLoad>> = vec![Vec::new(); parts.len()];
    let mut dirichlet_added = false;

    // Parse fixed_plane
    if let Some(fp_val) = args.get("fixed_plane").filter(|v| !v.is_null()) {
        let fp = fp_val.as_object().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'fixed_plane': expected an object with 'origin' and 'normal' arrays".to_string(),
            )
        })?;
        let orig_val = fp.get("origin").and_then(|v| v.as_array()).ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'fixed_plane': missing or non-array 'origin' [x, y, z]".to_string(),
            )
        })?;
        let norm_val = fp.get("normal").and_then(|v| v.as_array()).ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'fixed_plane': missing or non-array 'normal' [nx, ny, nz]".to_string(),
            )
        })?;
        let orig_raw = parse_finite_vec3(orig_val, "fixed_plane.origin")?;
        let normal = parse_finite_vec3(norm_val, "fixed_plane.normal")?;
        if normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2] <= 1e-18 {
            return Err(ServerError::InvalidArgument(
                "Invalid 'fixed_plane': 'normal' vector must be non-zero".to_string(),
            ));
        }
        let origin = [orig_raw[0] * k_to_m, orig_raw[1] * k_to_m, orig_raw[2] * k_to_m];
        let tolerance = match fp.get("tolerance").filter(|v| !v.is_null()) {
            Some(tol_val) => {
                let t = tol_val.as_f64().filter(|v| v.is_finite() && *v > 0.0).ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Invalid 'fixed_plane': 'tolerance' must be a positive finite number".to_string(),
                    )
                })?;
                t * k_to_m
            }
            None => 1e-3,
        };
        let explicit_idx = resolve_explicit_part_idx(fp.get("part_id"), &part_id_to_idx)?;
        let constraint = DirichletConstraint::FixedPlane {
            origin,
            normal,
            tolerance,
            components: DofComponent::All,
        };
        if let Some(idx) = explicit_idx {
            per_part_fixed[idx].push(constraint);
            dirichlet_added = true;
        } else {
            let mut any_hit = false;
            for (idx, bb) in part_aabbs.iter().enumerate() {
                if aabb_intersects_plane(bb, origin, normal, tolerance) {
                    per_part_fixed[idx].push(constraint.clone());
                    any_hit = true;
                }
            }
            if !any_hit {
                return Err(mcp_cad_fea::FeaError::NoBoundaryNodesMatched { tolerance }.into());
            }
            dirichlet_added = true;
        }
    }

    // Parse fixed_faces
    if let Some(ff_val) = args.get("fixed_faces").filter(|v| !v.is_null()) {
        let faces = ff_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'fixed_faces': expected a non-empty array of face names or selectors"
                    .to_string(),
            )
        })?;
        if faces.is_empty() {
            return Err(ServerError::InvalidArgument(
                "Unconstrained FEA model: 'fixed_faces' array cannot be empty; specify at least one fixed boundary face"
                    .to_string(),
            ));
        }
        for f in faces {
            let explicit_idx = resolve_explicit_part_idx(f.get("part_id"), &part_id_to_idx)?;
            let aabb_opt = f
                .as_str()
                .or_else(|| f.get("face").and_then(|v| v.as_str()))
                .or_else(|| f.get("face_id").and_then(|v| v.as_str()))
                .map(|s| {
                    if s.trim().is_empty() {
                        Err(ServerError::InvalidArgument(
                            "Invalid 'fixed_faces': face name cannot be empty".to_string(),
                        ))
                    } else {
                        Ok(s)
                    }
                })
                .transpose()?
                .and_then(parse_aabb_face);

            if let Some(face) = aabb_opt {
                if let Some(idx) = explicit_idx {
                    per_part_fixed[idx].push(DirichletConstraint::FixedAabbFace {
                        face,
                        tolerance: 1e-4,
                        components: DofComponent::All,
                    });
                    dirichlet_added = true;
                } else {
                    let mut any_hit = false;
                    for (idx, bb) in part_aabbs.iter().enumerate() {
                        if part_touches_global_aabb_face(bb, &global_aabb, face, 1e-4) {
                            per_part_fixed[idx].push(DirichletConstraint::FixedAabbFace {
                                face,
                                tolerance: 1e-4,
                                components: DofComponent::All,
                            });
                            any_hit = true;
                        }
                    }
                    if !any_hit {
                        return Err(ServerError::InvalidArgument(format!(
                            "FACE_NOT_FOUND: No part in 'part_ids' lies on global AABB face '{face:?}'"
                        )));
                    }
                    dirichlet_added = true;
                }
            } else {
                let (idx, label, _, triangles) =
                    resolve_face_across_assembly(&parts, f, explicit_idx, unit)?;
                per_part_fixed[idx].push(DirichletConstraint::FixedSurfaceTriangles {
                    face_name: Some(label),
                    triangles,
                    tolerance: 0.0,
                    components: DofComponent::All,
                });
                dirichlet_added = true;
            }
        }
    }

    // Parse fixed
    if let Some(fixed_val) = args.get("fixed").filter(|v| !v.is_null()) {
        let fixed_items: Vec<&Value> = if let Some(arr) = fixed_val.as_array() {
            if arr.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Unconstrained FEA model: 'fixed' array cannot be empty; specify at least one fixed boundary constraint"
                        .to_string(),
                ));
            }
            arr.iter().collect()
        } else {
            vec![fixed_val]
        };

        for item in fixed_items {
            let components = parse_dof_components(item.get("components"))?;
            let tol_m = parse_opt_f64_strict(item, "tolerance")?
                .map(|t| t * k_to_m)
                .unwrap_or(0.0);
            let explicit_idx = resolve_explicit_part_idx(item.get("part_id"), &part_id_to_idx)?;
            let aabb_opt = item
                .as_str()
                .or_else(|| item.get("face").and_then(|v| v.as_str()))
                .or_else(|| item.get("face_id").and_then(|v| v.as_str()))
                .and_then(parse_aabb_face);

            if let Some(face) = aabb_opt {
                let eff_tol = if tol_m > 0.0 { tol_m } else { 1e-4 };
                if let Some(idx) = explicit_idx {
                    per_part_fixed[idx].push(DirichletConstraint::FixedAabbFace {
                        face,
                        tolerance: eff_tol,
                        components,
                    });
                    dirichlet_added = true;
                } else {
                    let mut any_hit = false;
                    for (idx, bb) in part_aabbs.iter().enumerate() {
                        if part_touches_global_aabb_face(bb, &global_aabb, face, eff_tol) {
                            per_part_fixed[idx].push(DirichletConstraint::FixedAabbFace {
                                face,
                                tolerance: eff_tol,
                                components,
                            });
                            any_hit = true;
                        }
                    }
                    if !any_hit {
                        return Err(ServerError::InvalidArgument(format!(
                            "FACE_NOT_FOUND: No part in 'part_ids' lies on global AABB face '{face:?}'"
                        )));
                    }
                    dirichlet_added = true;
                }
            } else {
                let (idx, label, _, triangles) =
                    resolve_face_across_assembly(&parts, item, explicit_idx, unit)?;
                per_part_fixed[idx].push(DirichletConstraint::FixedSurfaceTriangles {
                    face_name: Some(label),
                    triangles,
                    tolerance: tol_m,
                    components,
                });
                dirichlet_added = true;
            }
        }
    }

    if !dirichlet_added {
        return Err(ServerError::InvalidArgument(
            "Unconstrained FEA model: at least one fixed boundary constraint ('fixed', 'fixed_faces', or 'fixed_plane') is required to prevent rigid body motion"
                .to_string(),
        ));
    }

    // Parse loads / applied_forces / applied_force
    let mut loads_added = false;
    let explicit_loads_key = args.get("applied_forces").is_some_and(|v| !v.is_null())
        || args.get("applied_force").is_some_and(|v| !v.is_null())
        || args.get("loads").is_some_and(|v| !v.is_null());

    let mut process_load_obj = |load_obj: &Value| -> Result<(), ServerError> {
        if !load_obj.is_object() {
            return Err(ServerError::InvalidArgument(
                "Invalid load entry in 'applied_forces' / 'loads': expected a JSON object"
                    .to_string(),
            ));
        }

        let explicit_idx = resolve_explicit_part_idx(load_obj.get("part_id"), &part_id_to_idx)?;
        let has_face_selector = load_obj.get("face").is_some()
            || load_obj.get("faces").is_some()
            || load_obj.get("face_id").is_some()
            || load_obj.get("where").is_some();

        let tol_m = parse_opt_f64_strict(load_obj, "tolerance")?
            .map(|t| t * k_to_m)
            .unwrap_or(0.0);

        let f_raw_opt = load_obj
            .get("force")
            .or_else(|| load_obj.get("force_vector"))
            .or_else(|| load_obj.get("total_force"));

        let pressure_pa_opt = if let Some(p_val) = load_obj
            .get("pressure")
            .or_else(|| load_obj.get("pressure_mpa"))
            .filter(|v| !v.is_null())
        {
            let p_mpa = p_val.as_f64().filter(|v| v.is_finite()).ok_or_else(|| {
                ServerError::InvalidArgument("Load 'pressure' must be a finite number in MPa".to_string())
            })?;
            Some(p_mpa * 1.0e6)
        } else if let Some(p_val) = load_obj.get("pressure_pa").filter(|v| !v.is_null()) {
            let p_pa = p_val.as_f64().filter(|v| v.is_finite()).ok_or_else(|| {
                ServerError::InvalidArgument("Load 'pressure_pa' must be a finite number in Pa".to_string())
            })?;
            Some(p_pa)
        } else {
            None
        };

        let moment_val_opt = load_obj
            .get("moment")
            .or_else(|| load_obj.get("torque"))
            .or_else(|| load_obj.get("moment_nm"))
            .filter(|v| !v.is_null());

        if has_face_selector {
            let aabb_opt = load_obj
                .get("face")
                .and_then(|v| v.as_str())
                .or_else(|| load_obj.get("face_id").and_then(|v| v.as_str()))
                .and_then(parse_aabb_face);

            if let Some(aabb_face) = aabb_opt {
                if pressure_pa_opt.is_none() && moment_val_opt.is_none() {
                    let f_raw = f_raw_opt.ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Each entry in 'loads' / 'applied_forces' must specify 'force' / 'force_vector' ([Fx, Fy, Fz] in N)".to_string(),
                        )
                    })?;
                    let f_vec = f_raw.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Load 'force' must be a 3-element array [Fx, Fy, Fz] in Newtons (N)".to_string(),
                        )
                    })?;
                    let force = parse_finite_vec3(f_vec, "force")?;
                    if let Some(idx) = explicit_idx {
                        per_part_loads[idx].push(NeumannLoad::AabbFaceForce {
                            face: aabb_face,
                            tolerance: if tol_m > 0.0 { tol_m } else { 1e-4 },
                            total_force: force,
                        });
                    } else {
                        distribute_aabb_force_across_parts(
                            &parts,
                            &part_aabbs,
                            &global_aabb,
                            aabb_face,
                            tol_m,
                            force,
                            &mut per_part_loads,
                        )?;
                    }
                    loads_added = true;
                    return Ok(());
                }
            }

            let (idx, label, matched_faces, triangles) =
                resolve_face_across_assembly(&parts, load_obj, explicit_idx, unit)?;
            let mut applied_any = false;

            if let Some(f_raw) = f_raw_opt.filter(|v| !v.is_null()) {
                let f_vec = f_raw.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Load 'force' must be a 3-element array [Fx, Fy, Fz] in Newtons (N)".to_string(),
                    )
                })?;
                let force = parse_finite_vec3(f_vec, "force")?;
                per_part_loads[idx].push(NeumannLoad::SurfaceTrianglesForce {
                    face_name: Some(label.clone()),
                    triangles: triangles.clone(),
                    tolerance: tol_m,
                    total_force: force,
                });
                loads_added = true;
                applied_any = true;
            }
            if let Some(pressure_pa) = pressure_pa_opt {
                per_part_loads[idx].push(NeumannLoad::SurfaceTrianglesPressure {
                    face_name: Some(label.clone()),
                    triangles: triangles.clone(),
                    tolerance: tol_m,
                    pressure_pa,
                });
                loads_added = true;
                applied_any = true;
            }
            if let Some(m_val) = moment_val_opt {
                let moment_nm = if let Some(m_arr) = m_val.as_array() {
                    if m_arr.len() != 3 {
                        return Err(ServerError::InvalidArgument(
                            "Load 'moment' must be a 3-element array [Mx, My, Mz] in N*m or a scalar".to_string(),
                        ));
                    }
                    parse_finite_vec3(m_arr, "moment")?
                } else if let Some(m_scalar) = m_val.as_f64().filter(|v| v.is_finite()) {
                    let axis = matched_faces
                        .first()
                        .map(|f| f.normal_or_axis)
                        .unwrap_or([0.0, 0.0, 1.0]);
                    [axis[0] * m_scalar, axis[1] * m_scalar, axis[2] * m_scalar]
                } else {
                    return Err(ServerError::InvalidArgument(
                        "Load 'moment' must be a 3-element array [Mx, My, Mz] in N*m or a finite scalar".to_string(),
                    ));
                };
                per_part_loads[idx].push(NeumannLoad::SurfaceTrianglesMoment {
                    face_name: Some(label),
                    triangles,
                    tolerance: tol_m,
                    moment_nm,
                });
                loads_added = true;
                applied_any = true;
            }
            if !applied_any {
                return Err(ServerError::InvalidArgument(
                    "Each entry in 'loads' must specify 'force' ([Fx, Fy, Fz] in N), 'pressure' (in MPa), or 'moment' ([Mx, My, Mz] in N*m)".to_string(),
                ));
            }
            return Ok(());
        }

        if pressure_pa_opt.is_some() || moment_val_opt.is_some() {
            return Err(ServerError::InvalidArgument(
                "Applying 'pressure' or 'moment' in 'loads' / 'applied_forces' requires a target face selector ('face', 'faces', 'face_id', or 'where')".to_string(),
            ));
        }

        let f_raw = f_raw_opt.filter(|v| !v.is_null()).ok_or_else(|| {
            ServerError::InvalidArgument(
                "At least one applied force or pressure must be specified: each entry in 'applied_forces' must include 'force_vector' (or 'force') as [Fx, Fy, Fz] in Newtons (N)".to_string(),
            )
        })?;
        let f_vec = f_raw.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Load 'force_vector' / 'force' in 'applied_forces' must be a 3-element array [Fx, Fy, Fz] in Newtons (N)".to_string(),
            )
        })?;
        let force = parse_finite_vec3(f_vec, "force_vector")?;

        if let Some(pos_raw) = load_obj.get("position").filter(|v| !v.is_null()) {
            let pos_val = pos_raw.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'position' in 'applied_forces': expected a 3-element coordinate array [x, y, z]".to_string(),
                )
            })?;
            let pos_coords = parse_finite_vec3(pos_val, "position")?;
            let target_pos = [
                pos_coords[0] * k_to_m,
                pos_coords[1] * k_to_m,
                pos_coords[2] * k_to_m,
            ];
            let (idx, tri) = find_closest_surface_triangle(&parts, explicit_idx, target_pos);
            per_part_loads[idx].push(NeumannLoad::SurfaceTrianglesForce {
                face_name: Some("point_load".to_string()),
                triangles: vec![tri],
                tolerance: if tol_m > 0.0 { tol_m } else { 5e-3 },
                total_force: force,
            });
            loads_added = true;
        } else if let Some(idx) = explicit_idx {
            per_part_loads[idx].push(NeumannLoad::AabbFaceForce {
                face: AabbFace::MaxX,
                tolerance: 1e-4,
                total_force: force,
            });
            loads_added = true;
        } else {
            distribute_aabb_force_across_parts(
                &parts,
                &part_aabbs,
                &global_aabb,
                AabbFace::MaxX,
                tol_m,
                force,
                &mut per_part_loads,
            )?;
            loads_added = true;
        }
        Ok(())
    };

    if let Some(loads_val) = args.get("loads").filter(|v| !v.is_null()) {
        let loads_list: Vec<&Value> = if let Some(arr) = loads_val.as_array() {
            arr.iter().collect()
        } else if loads_val.is_object() {
            vec![loads_val]
        } else {
            return Err(ServerError::InvalidArgument(
                "Invalid 'loads': expected a non-empty array of load objects or a single load object"
                    .to_string(),
            ));
        };
        for load_obj in loads_list {
            process_load_obj(load_obj)?;
        }
    }
    if let Some(af_val) = args.get("applied_forces").filter(|v| !v.is_null()) {
        let arr = af_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'applied_forces': expected a non-empty array of load objects".to_string(),
            )
        })?;
        for force_obj in arr {
            process_load_obj(force_obj)?;
        }
    }
    if let Some(single) = args.get("applied_force").filter(|v| !v.is_null()) {
        process_load_obj(single)?;
    }

    if !loads_added {
        if explicit_loads_key {
            return Err(ServerError::InvalidArgument(
                "At least one applied force or pressure must be specified in 'applied_forces' or 'loads'"
                    .to_string(),
            ));
        }
        distribute_aabb_force_across_parts(
            &parts,
            &part_aabbs,
            &global_aabb,
            AabbFace::MaxX,
            1e-4,
            [0.0, -1000.0, 0.0],
            &mut per_part_loads,
        )?;
    }

    // Parse tied_contacts
    let mut tied_specs: Vec<TiedContactSpec> = Vec::new();
    if let Some(tc_val) = args.get("tied_contacts").filter(|v| !v.is_null()) {
        let tc_arr = tc_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'tied_contacts': expected an array of { part_a, face_a, part_b, face_b, tolerance? } objects"
                    .to_string(),
            )
        })?;

        for (i, item) in tc_arr.iter().enumerate() {
            let obj = item.as_object().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'tied_contacts[{i}]': expected a JSON object"
                ))
            })?;

            let part_a = obj
                .get("part_a")
                .and_then(|v| v.as_str())
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Missing or invalid 'part_a' in 'tied_contacts[{i}]'"
                    ))
                })?;
            let part_b = obj
                .get("part_b")
                .and_then(|v| v.as_str())
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Missing or invalid 'part_b' in 'tied_contacts[{i}]'"
                    ))
                })?;

            let &idx_a = part_id_to_idx.get(part_a).ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'tied_contacts[{i}].part_a': '{part_a}' is not in 'part_ids'"
                ))
            })?;
            let &idx_b = part_id_to_idx.get(part_b).ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'tied_contacts[{i}].part_b': '{part_b}' is not in 'part_ids'"
                ))
            })?;
            if idx_a == idx_b {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'tied_contacts[{i}]': cannot tie part '{part_a}' to itself"
                )));
            }

            let resolve_tied_face =
                |face_val_opt: Option<&Value>, mesh: &TriangleMesh, side: &str| -> Result<Vec<[[f64; 3]; 3]>, ServerError> {
                    let Some(fv) = face_val_opt.filter(|v| !v.is_null()) else {
                        return Ok(Vec::new());
                    };
                    if let Some(s) = fv.as_str() {
                        if s.trim().is_empty() {
                            return Err(ServerError::InvalidArgument(format!(
                                "Invalid 'tied_contacts[{i}].{side}': face name cannot be empty"
                            )));
                        }
                        if let Some(aabb_face) = parse_aabb_face(s) {
                            let tris = extract_aabb_face_triangles(mesh, aabb_face);
                            if tris.is_empty() {
                                return Err(ServerError::InvalidArgument(format!(
                                    "FACE_NOT_FOUND: No triangles on AABB face '{s}' for 'tied_contacts[{i}].{side}'"
                                )));
                            }
                            return Ok(tris);
                        }
                    }
                    let (_, _, tris) = resolve_face_triangles_and_info(mesh, fv, unit)?;
                    Ok(tris)
                };

            let face_a_triangles =
                resolve_tied_face(obj.get("face_a"), &parts[idx_a].mesh, "face_a")?;
            let face_b_triangles =
                resolve_tied_face(obj.get("face_b"), &parts[idx_b].mesh, "face_b")?;

            let tolerance_m = match obj.get("tolerance").filter(|v| !v.is_null()) {
                Some(t_val) => {
                    let t = t_val.as_f64().filter(|v| v.is_finite() && *v > 0.0).ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Invalid 'tolerance' in 'tied_contacts[{i}]': must be a positive finite number"
                        ))
                    })?;
                    t * k_to_m
                }
                None => 0.0,
            };

            tied_specs.push(TiedContactSpec {
                part_a: part_a.to_string(),
                face_a_triangles,
                part_b: part_b.to_string(),
                face_b_triangles,
                tolerance_m,
            });
        }
    }

    let assembly_inputs: Vec<AssemblyPartInput> = parts
        .iter()
        .enumerate()
        .map(|(i, p)| AssemblyPartInput {
            part_id: p.id.clone(),
            surface_mesh: p.mesh.clone(),
            material: p.material.clone(),
            fixed_conditions: std::mem::take(&mut per_part_fixed[i]),
            load_conditions: std::mem::take(&mut per_part_loads[i]),
        })
        .collect();

    let assembly_opts = AssemblyFeaOptions {
        density,
        element_order,
        accuracy_mode: effective_accuracy,
        ..AssemblyFeaOptions::default()
    };

    let mut report = solve_multi_part_static_fea(&assembly_inputs, &tied_specs, Some(assembly_opts))?;

    // Populate FeaCache for each part (so get_fea_heatmap_image works on any part)
    // and build a combined GUI stress preview mesh.
    let mut combined_vertices = Vec::new();
    let mut combined_indices = Vec::new();
    let mut combined_stresses = Vec::new();

    for pr in &mut report.per_part_results {
        maybe_append_tet4_warning(&mut pr.report, element_order);
        let part_rev = state.parts.get(&pr.part_id).map(|p| p.revision).unwrap_or(0);
        let (part_surf, part_scalars, _) = build_fea_surface_mesh_and_scalars(
            &pr.tet_mesh,
            &pr.report.normalized_stresses,
            None,
        );
        let v_offset = combined_vertices.len() as u32;
        combined_vertices.extend_from_slice(&part_surf.vertices);
        for [a, b, c] in part_surf.indices {
            combined_indices.push([v_offset + a, v_offset + b, v_offset + c]);
        }
        combined_stresses.extend_from_slice(&part_scalars);

        state.fea.record(
            &pr.part_id,
            part_rev,
            fea_case_opt.as_deref(),
            pr.report.clone(),
            pr.tet_mesh.clone(),
        );
    }

    let combined_mesh = TriangleMesh::new(combined_vertices, combined_indices);
    state.send_gui_fea(&combined_mesh, &combined_stresses);

    let per_part_json: Vec<Value> = report
        .per_part_results
        .iter()
        .map(|pr| {
            json!({
                "part_id": pr.part_id,
                "max_von_mises_mpa": pr.max_von_mises_mpa,
                "max_stress_excluding_constraint_zone_mpa": pr.max_stress_excluding_constraint_zone_mpa,
                "max_displacement_mm": pr.max_displacement_mm,
                "yield_strength_mpa": pr.yield_strength_mpa,
                "safety_factor": pr.safety_factor,
                "verdict": pr.verdict,
                "reaction_force": pr.reaction_force,
                "interface_force_n": pr.interface_force_n,
                "node_count": pr.node_count,
                "element_count": pr.element_count,
                "confidence": pr.report.confidence,
                "diagnostics": pr.report.diagnostics,
            })
        })
        .collect();

    Ok(json!({
        "mode": "multi_part",
        "part_ids": report.part_ids,
        "per_part_results": per_part_json,
        "max_von_mises_mpa": report.max_von_mises_mpa,
        "max_displacement_mm": report.max_displacement_mm,
        "min_safety_factor": report.min_safety_factor,
        "safety_factor": report.min_safety_factor,
        "status": report.verdict,
        "verdict": report.verdict,
        "diagnostics": report.diagnostics,
        "element_order": report.diagnostics.element_order,
        "accuracy_mode": effective_accuracy,
        "node_count": report.diagnostics.total_nodes,
        "element_count": report.diagnostics.total_elements,
        "computation_time_ms": report.computation_time_ms,
        "fea_case": fea_case_opt,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// 36. `run_fea_from_simulation` (P3-T7): Automatically extracts connected joint reaction forces,
///     torques, and D'Alembert inertial accelerations from the most recent physics simulation (`P3-T6`),
///     maps each joint's force and torque couple onto the part's tetrahedral mesh (via named CAD faces
///     from `P2-T8` or nodes within `load_radius` of `anchor_local`), applies D'Alembert inertial relief
///     (`-m*a` + `m*g` volume forces) with a minimal 6-DOF 3-2-1 kinematic support, verifies static
///     equilibrium (`P3-T2`), and returns the full FEA report with a `source` provenance block.
pub fn run_fea_from_simulation(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let raw_part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;
    let part_id = raw_part_id.trim();
    if part_id.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Argument 'part_id' must be a non-empty string".to_string(),
        ));
    }

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let summary = state.last_simulation.as_ref().ok_or_else(|| {
        ServerError::InvalidArgument(
            "No physics simulation has been run yet; execute run_physics_simulation before calling run_fea_from_simulation"
                .to_string(),
        )
    })?;

    let part = state
        .parts
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    if part.mesh.vertices.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Cannot run FEA on empty part. Add geometric features first.".to_string(),
        ));
    }

    let selector = match args.get("select") {
        None | Some(Value::Null) => mcp_cad_physics::telemetry::LoadCaseSelector::PeakForce,
        Some(Value::String(s)) => match s.trim().to_ascii_lowercase().as_str() {
            "peak_force" => mcp_cad_physics::telemetry::LoadCaseSelector::PeakForce,
            "peak_torque" => mcp_cad_physics::telemetry::LoadCaseSelector::PeakTorque,
            other => {
                if let Some(rest) = other.strip_prefix("time_s:") {
                    let t = rest.trim().parse::<f64>().map_err(|_| {
                        ServerError::InvalidArgument(format!(
                            "Argument 'select' has invalid timestamp '{s}'. Supported: 'peak_force', 'peak_torque', or a non-negative finite number (seconds)"
                        ))
                    })?;
                    if !t.is_finite() || t < 0.0 {
                        return Err(ServerError::InvalidArgument(format!(
                            "Argument 'select' timestamp must be a finite non-negative number (>= 0.0), got {t}"
                        )));
                    }
                    mcp_cad_physics::telemetry::LoadCaseSelector::AtTime(t)
                } else if let Ok(t) = other.parse::<f64>() {
                    if !t.is_finite() || t < 0.0 {
                        return Err(ServerError::InvalidArgument(format!(
                            "Argument 'select' timestamp must be a finite non-negative number (>= 0.0), got {t}"
                        )));
                    }
                    mcp_cad_physics::telemetry::LoadCaseSelector::AtTime(t)
                } else {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'select' has unknown mode '{s}'. Supported: 'peak_force', 'peak_torque', or a non-negative finite number (seconds)"
                    )));
                }
            }
        },
        Some(Value::Number(n)) => {
            let t = n.as_f64().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Argument 'select' timestamp must be a finite non-negative number (>= 0.0)"
                        .to_string(),
                )
            })?;
            if !t.is_finite() || t < 0.0 {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'select' timestamp must be a finite non-negative number (>= 0.0), got {t}"
                )));
            }
            mcp_cad_physics::telemetry::LoadCaseSelector::AtTime(t)
        }
        Some(Value::Object(map)) => {
            let t = map
                .get("time_s")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Argument 'select' object must contain a finite non-negative 'time_s' number"
                            .to_string(),
                    )
                })?;
            if !t.is_finite() || t < 0.0 {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'select' timestamp must be a finite non-negative number (>= 0.0), got {t}"
                )));
            }
            mcp_cad_physics::telemetry::LoadCaseSelector::AtTime(t)
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'select' must be 'peak_force', 'peak_torque', or a finite non-negative number (seconds)"
                    .to_string(),
            ));
        }
    };


    let load_case = state
        .physics_world
        .extract_part_load_case(summary, part_id, selector)?;

    let load_radius_m: Option<f64> = if let Some(lr_val) = args.get("load_radius") {
        if !lr_val.is_null() {
            let r = lr_val
                .as_f64()
                .filter(|v| v.is_finite() && *v > 0.0)
                .ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Invalid 'load_radius': expected a positive finite number in active length_unit"
                            .to_string(),
                    )
                })?;
            Some(r * k_to_m)
        } else {
            None
        }
    } else {
        None
    };

    let convergence_study = match args.get("convergence_study") {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Invalid 'convergence_study': expected a boolean (true or false)".to_string(),
            ))
        }
    };

    let study_levels: Vec<MeshDensity> = if let Some(levels_val) = args.get("levels") {
        if !levels_val.is_null() {
            let arr = levels_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'levels': expected an array of at least 2 mesh density levels (e.g. ['coarse', 'medium', 'fine'])"
                        .to_string(),
                )
            })?;
            if arr.len() < 2 {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'levels': at least 2 mesh density levels are required for a convergence study"
                        .to_string(),
                ));
            }
            let mut parsed = Vec::with_capacity(arr.len());
            for item in arr {
                parsed.push(parse_mesh_density_level(item, k_to_m)?);
            }
            parsed
        } else {
            vec![MeshDensity::Coarse, MeshDensity::Medium, MeshDensity::Fine]
        }
    } else {
        vec![MeshDensity::Coarse, MeshDensity::Medium, MeshDensity::Fine]
    };

    let max_seconds: Option<f64> = if let Some(ms_val) = args.get("max_seconds") {
        if !ms_val.is_null() {
            let s = ms_val
                .as_f64()
                .filter(|v| v.is_finite() && *v >= 0.0)
                .ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Invalid 'max_seconds': must be a non-negative finite number in seconds"
                            .to_string(),
                    )
                })?;
            Some(s)
        } else {
            None
        }
    } else {
        None
    };

    let accuracy_mode_opt = parse_accuracy_mode(args.get("accuracy_mode"))?;
    let effective_accuracy = accuracy_mode_opt.unwrap_or(mcp_cad_fea::AccuracyMode::Standard);
    let element_order = parse_element_order(args.get("element_order"), effective_accuracy)?;

    let density = match args.get("mesh_density") {
        None | Some(Value::Null) => MeshDensity::Medium,
        Some(v) => parse_mesh_density_level(v, k_to_m)?,
    };

    // Build joint load specifications (matching each joint anchor to a named CAD face or load_radius)
    let joint_faces_map = args.get("joint_faces").and_then(|v| v.as_object());
    let mut joint_specs = Vec::with_capacity(load_case.joints.len());

    for j in &load_case.joints {
        let (matched_face_name, face_triangles) = if let Some(explicit_sel) =
            joint_faces_map.and_then(|m| m.get(&j.joint_id))
        {
            let (label, _, tris) = resolve_face_triangles_and_info(&part.mesh, explicit_sel, unit)?;
            (Some(label), Some(tris))
        } else if let Some((face_name, tris)) =
            mcp_cad_fea::match_joint_anchor_to_cad_face(&part.mesh, j.anchor_local, load_radius_m)
        {
            (Some(face_name), Some(tris))
        } else {
            (None, None)
        };

        joint_specs.push(mcp_cad_fea::SimulationJointLoadSpec {
            joint_id: j.joint_id.clone(),
            joint_type: j.joint_type.clone(),
            anchor_local_m: j.anchor_local,
            force_n: j.force,
            torque_nm: j.torque,
            matched_face_name,
            face_triangles,
        });
    }

    let inertia_spec = mcp_cad_fea::SimulationInertialLoadSpec {
        mass_kg: load_case.inertia.mass_kg,
        center_of_mass_local_m: load_case.inertia.center_of_mass_local,
        linear_acceleration_mps2: load_case.inertia.linear_acceleration,
        angular_acceleration_rad_s2: load_case.inertia.angular_acceleration,
        angular_velocity_rad_s: load_case.inertia.angular_velocity,
        gravity_local_mps2: load_case.inertia.gravity_local,
    };

    let part_revision = part.revision;
    let fea_case_opt = args
        .get("fea_case")
        .or_else(|| args.get("case"))
        .and_then(|v| v.as_str())
        .map(|s| s.to_string());

    let sim_aabb_diag = {
        let d = part.mesh.bounding_box().dimensions();
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-3)
    };
    let joint_refinement_zones: Vec<mcp_cad_fea::RefinementZone> = joint_specs
        .iter()
        .map(|j| {
            let r = load_radius_m.unwrap_or_else(|| (sim_aabb_diag * 0.08).max(5e-3));
            mcp_cad_fea::RefinementZone::new(j.anchor_local_m, r, 1)
        })
        .collect();

    let (mut report, tet_mesh, study_report_opt, sim_source) = if convergence_study {
        let surface_mesh = if part.mesh.indices.is_empty() && !part.dag.nodes.is_empty() {
            let settings = mcp_cad_core::tessellation::TessellationSettings::default();
            part.dag
                .evaluate_with_settings(&settings)
                .map_err(|e| ServerError::Internal(e.to_string()))?
        } else {
            part.mesh.clone()
        };
        let last_source_cell: std::cell::RefCell<Option<mcp_cad_fea::FeaSimulationSource>> =
            std::cell::RefCell::new(None);
        let (rep, mesh, study_rep) = if effective_accuracy != mcp_cad_fea::AccuracyMode::Fast {
            mcp_cad_fea::run_fea_with_convergence_with_accuracy(
                part_id,
                &surface_mesh,
                &part.material,
                &study_levels,
                effective_accuracy,
                element_order,
                &joint_refinement_zones,
                max_seconds,
                None,
                |m| {
                    let (bc, src) = mcp_cad_fea::build_simulation_boundary_conditions(
                        m,
                        &joint_specs,
                        &inertia_spec,
                        load_radius_m,
                        load_case.time_s,
                        &load_case.select,
                        load_case.step_index,
                        k_from_m,
                    )?;
                    *last_source_cell.borrow_mut() = Some(src);
                    Ok(bc)
                },
            )?
        } else {
            mcp_cad_fea::run_fea_with_convergence_with_order(
                part_id,
                &surface_mesh,
                &part.material,
                &study_levels,
                element_order,
                max_seconds,
                None,
                |m| {
                    let (bc, src) = mcp_cad_fea::build_simulation_boundary_conditions(
                        m,
                        &joint_specs,
                        &inertia_spec,
                        load_radius_m,
                        load_case.time_s,
                        &load_case.select,
                        load_case.step_index,
                        k_from_m,
                    )?;
                    *last_source_cell.borrow_mut() = Some(src);
                    Ok(bc)
                },
            )?
        };
        let src = last_source_cell.into_inner().ok_or_else(|| {
            ServerError::Internal("Failed to synthesize simulation boundary conditions".to_string())
        })?;
        (rep, mesh, Some(study_rep), src)
    } else {
        let tet_mesh = match effective_accuracy {
            mcp_cad_fea::AccuracyMode::Standard | mcp_cad_fea::AccuracyMode::High => {
                let mut opts = mcp_cad_fea::ConformingMeshOptions::for_accuracy_mode(
                    effective_accuracy,
                    density,
                );
                opts.element_order = element_order;
                opts.refinement.zones.extend(joint_refinement_zones.clone());
                TetrahedralMesh::from_mesh_conforming(&part.mesh, &opts)?
            }
            mcp_cad_fea::AccuracyMode::Fast => {
                let base_tet_mesh = TetrahedralMesh::from_mesh(&part.mesh, density)?;
                if base_tet_mesh.is_empty() {
                    return Err(ServerError::Internal(
                        "Tetrahedral meshing produced an empty mesh".to_string(),
                    ));
                }
                match element_order {
                    mcp_cad_fea::ElementOrder::Linear => base_tet_mesh,
                    mcp_cad_fea::ElementOrder::Quadratic => base_tet_mesh.to_tet10(),
                }
            }
        };
        if tet_mesh.is_empty() {
            return Err(ServerError::Internal(
                "Tetrahedral meshing produced an empty mesh".to_string(),
            ));
        }
        let (bc, src) = mcp_cad_fea::build_simulation_boundary_conditions(
            &tet_mesh,
            &joint_specs,
            &inertia_spec,
            load_radius_m,
            load_case.time_s,
            &load_case.select,
            load_case.step_index,
            k_from_m,
        )?;
        let rep = mcp_cad_fea::analyze_mesh(part_id, &tet_mesh, &part.material, &bc, None)?;
        (rep, tet_mesh, None, src)
    };

    let is_boundary_conforming = tet_mesh.is_boundary_conforming();

    report = report.with_source(sim_source.clone());
    maybe_append_tet4_warning(&mut report, element_order);

    // Send FEA heatmap mesh and normalized stresses to interactive GUI
    let (tet_surface_mesh, tet_surface_scalars, _) =
        build_fea_surface_mesh_and_scalars(&tet_mesh, &report.normalized_stresses, None);
    state.send_gui_fea(&tet_surface_mesh, &tet_surface_scalars);

    let peak_loc = if report.critical_node_stress < tet_mesh.nodes.len() {
        let p = tet_mesh.nodes[report.critical_node_stress].position;
        [p[0] * k_from_m, p[1] * k_from_m, p[2] * k_from_m]
    } else {
        [0.0, 0.0, 0.0]
    };

    state.fea.record(
        part_id,
        part_revision,
        fea_case_opt.as_deref(),
        report.clone(),
        tet_mesh,
    );

    let mut out = json!({
        "part_id": part_id,
        "max_von_mises_mpa": report.max_stress_von_mises_pa / 1.0e6,
        "max_stress_excluding_constraint_zone_mpa": report.diagnostics.max_stress_excluding_constraint_zone / 1.0e6,
        "yield_strength_mpa": report.yield_strength_pa / 1.0e6,
        "safety_factor": report.factor_of_safety,
        "max_displacement_mm": report.max_displacement_m * 1000.0,
        "peak_stress_location": peak_loc,
        "critical_node_stress": report.critical_node_stress,
        "critical_node_displacement": report.critical_node_displacement,
        "status": report.verdict,
        "verdict": report.verdict,
        "confidence": report.confidence,
        "diagnostics": report.diagnostics,
        "warnings": report.diagnostics.notes,
        "element_order": report.element_order,
        "accuracy_mode": effective_accuracy,
        "boundary_conforming": is_boundary_conforming,
        "node_count": report.node_count,
        "element_count": report.element_count,
        "computation_time_ms": report.computation_time_ms,
        "part_revision": part_revision,
        "fea_case": fea_case_opt,
        "source": sim_source,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });

    if let Some(ref acc) = report.accuracy {
        if let Some(obj) = out.as_object_mut() {
            obj.insert(
                "accuracy".to_string(),
                serde_json::to_value(acc).unwrap_or(Value::Null),
            );
        }
    }
    if let Some(ref study) = study_report_opt {
        if let Some(obj) = out.as_object_mut() {
            obj.insert(
                "convergence_study".to_string(),
                serde_json::to_value(study).unwrap_or(Value::Null),
            );
        }
    }

    crate::tools::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut out);

    Ok(out)
}

/// 12. `get_fea_heatmap_image`: Captures an offscreen 3D render of the von Mises stress heatmap.
pub fn get_fea_heatmap_image(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'part_id'".to_string())
        })?;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let (width, height) = crate::path_safety::validate_render_dimensions(args, 800, 600)?;
    let (mut options, preset) = crate::tools::render::parse_viewport_render_options(
        args,
        mcp_cad_viewer::DebugRenderMode::None,
        k_to_m,
    )?;

    // Check if report exists; if not, run default FEA analysis first
    if !state.fea.has_heatmap_data(part_id) {
        run_fea_analysis(args, state)?;
    }

    if options.show_annotations {
        options.annotations = crate::tools::render::collect_fea_annotations(state, part_id);
        options
            .annotations
            .extend(crate::tools::render::collect_physics_annotations(
                state,
                Some(part_id),
            ));
    }

    let report = state
        .fea
        .reports
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    let tet_mesh = state
        .fea
        .meshes
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    // Construct outward-oriented external boundary surface mesh with crease-aware normals
    let (tet_surface_mesh, tet_surface_scalars, _) =
        build_fea_surface_mesh_and_scalars(tet_mesh, &report.normalized_stresses, None);

    options.fea_legend = Some(mcp_cad_viewer::FeaColorbarLegend {
        min_mpa: 0.0,
        max_mpa: report.max_stress_von_mises_pa / 1.0e6,
        yield_strength_mpa: Some(report.yield_strength_pa / 1.0e6),
        safety_factor: Some(report.factor_of_safety),
    });

    let image_base64 = state
        .offscreen_renderer
        .render_fea_heatmap_base64_with_options(
            &tet_surface_mesh,
            &tet_surface_scalars,
            &options,
            width,
            height,
        )?;

    let legend = json!({
        "min_mpa": 0.0,
        "max_mpa": report.max_stress_von_mises_pa / 1.0e6,
        "yield_strength_mpa": report.yield_strength_pa / 1.0e6,
        "factor_of_safety": report.factor_of_safety,
        "verdict": report.verdict,
        "colormap_scale": [
            "blue (0.0 MPa - lowest stress)",
            "cyan",
            "green (safe)",
            "yellow (moderate)",
            "red (peak stress)"
        ]
    });

    let layout_str = match options.layout {
        mcp_cad_viewer::offscreen::ViewportLayoutMode::Single => "single",
        mcp_cad_viewer::offscreen::ViewportLayoutMode::Multiview2x2 => "multiview_2x2",
    };

    let fea_rev = state.fea.revisions.get(part_id).copied().unwrap_or(0);
    let part_rev = state.parts.get(part_id).map(|p| p.revision).unwrap_or(0);
    let stale = fea_rev != part_rev;
    let freshness = if stale { "STALE" } else { "FRESH" };

    Ok(json!({
        "image_base64": image_base64,
        "colormap_legend": legend,
        "camera_preset": format!("{preset:?}"),
        "layout": layout_str,
        "clip_plane_applied": options.clip_plane.is_some(),
        "show_annotations": options.show_annotations,
        "annotations_count": options.annotations.len(),
        "width": width,
        "height": height,
        "stale": stale,
        "freshness": freshness,
        "fea_revision": fea_rev,
        "part_revision": part_rev,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::cad::{add_feature_primitive, create_part};

    #[test]
    fn test_p2_t16_fea_rejects_unrecognized_fixed_faces_and_empty_or_invalid_applied_forces() {
        let mut state = EngineState::new().expect("EngineState init");
        let p_res = create_part(
            &json!({
                "part_id": "beam_t16",
                "name": "BeamT16",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(p_res["part_id"], "beam_t16");

        add_feature_primitive(
            &json!({
                "part_id": "beam_t16",
                "primitive_type": "box",
                "width": 100.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        // 1. Typo in fixed_faces with trailing whitespace ("min_z ") must return InvalidArgument (FACE_NOT_FOUND)
        let err_typo = run_fea_analysis(
            &json!({
                "part_id": "beam_t16",
                "fixed_faces": ["min_z "],
                "applied_forces": [{"force_vector": [0.0, -500.0, 0.0]}]
            }),
            &mut state,
        )
        .expect_err("Unrecognized fixed_faces entry 'min_z ' must fail");
        let body_typo = err_typo.to_error_body();
        assert_eq!(body_typo.code, "FACE_NOT_FOUND");

        // 2. Empty fixed_faces array must fail with FEA_UNCONSTRAINED
        let err_empty_ff = run_fea_analysis(
            &json!({
                "part_id": "beam_t16",
                "fixed_faces": [],
                "applied_forces": [{"force_vector": [0.0, -500.0, 0.0]}]
            }),
            &mut state,
        )
        .expect_err("Empty fixed_faces array must fail");
        assert_eq!(err_empty_ff.to_error_body().code, "FEA_UNCONSTRAINED");

        // 3. Empty applied_forces: [] must fail with FEA_NO_LOADS instead of returning 0.0 MPa PASS
        let err_empty_loads = run_fea_analysis(
            &json!({
                "part_id": "beam_t16",
                "fixed_faces": ["min_x"],
                "applied_forces": []
            }),
            &mut state,
        )
        .expect_err("Empty applied_forces array must fail");
        let body_empty_loads = err_empty_loads.to_error_body();
        assert_eq!(body_empty_loads.code, "FEA_NO_LOADS");
        assert_eq!(body_empty_loads.param.as_deref(), Some("applied_forces"));

        // 4. Non-empty applied_forces with unrecognized force key (no force/force_vector) must fail with FEA_NO_LOADS
        let err_bad_key = run_fea_analysis(
            &json!({
                "part_id": "beam_t16",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"wrong_key": [0.0, -500.0, 0.0]}]
            }),
            &mut state,
        )
        .expect_err("applied_forces entry without force/force_vector must fail");
        let body_bad_key = err_bad_key.to_error_body();
        assert_eq!(body_bad_key.code, "FEA_NO_LOADS");
        assert_eq!(body_bad_key.param.as_deref(), Some("applied_forces"));

        // 5. Malformed position (2 elements instead of 3) in applied_forces must fail with INVALID_ARGUMENT
        let err_bad_pos = run_fea_analysis(
            &json!({
                "part_id": "beam_t16",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"position": [50.0, 0.0], "force_vector": [0.0, -500.0, 0.0]}]
            }),
            &mut state,
        )
        .expect_err("2-element position in applied_forces must fail");
        let body_bad_pos = err_bad_pos.to_error_body();
        assert_eq!(body_bad_pos.code, "INVALID_ARGUMENT");
        assert_eq!(body_bad_pos.param.as_deref(), Some("position"));

        // 6. Valid applied_forces with 'force' alias or 'face_id': 'max_x' succeeds with positive stress
        let ok_res = run_fea_analysis(
            &json!({
                "part_id": "beam_t16",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force": [0.0, -500.0, 0.0]}]
            }),
            &mut state,
        )
        .expect("Valid applied_forces with face_id='max_x' and force must succeed");
        assert!(ok_res["max_von_mises_mpa"].as_f64().unwrap() > 0.0);
    }

    #[test]
    fn test_p3_t2_run_fea_analysis_diagnostics_confidence_and_mesh_invalid() {
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "part_id": "beam_p3t2",
                "name": "BeamP3T2",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "beam_p3t2",
                "primitive_type": "box",
                "width": 100.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        // 1. Valid cantilever beam returns diagnostics, confidence, and max_stress_excluding_constraint_zone_mpa
        let res = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t2",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "mesh_density": "medium"
            }),
            &mut state,
        )
        .expect("Cantilever run_fea_analysis must succeed");

        assert_eq!(res["verdict"], "PASS");
        assert_eq!(res["confidence"], "low");
        let diag = &res["diagnostics"];
        assert_eq!(diag["mesh_closed"], true);
        let eq_err = diag["equilibrium_error_pct"].as_f64().unwrap();
        assert!(
            eq_err < 1e-4,
            "equilibrium_error_pct on cantilever must be < 1e-4, got {eq_err}"
        );
        assert_eq!(diag["constrained_rigid_body_modes_ok"], true);
        assert_eq!(diag["critical_node_near_constraint"], true);
        let excl_mpa = res["max_stress_excluding_constraint_zone_mpa"]
            .as_f64()
            .unwrap();
        assert!(excl_mpa > 0.0);
        assert!(diag["element_quality"]["min"].as_f64().unwrap() > 0.0);
        assert!(diag["element_quality"]["mean"].as_f64().unwrap() > 0.0);
        let notes = diag["notes"].as_array().unwrap();
        assert!(
            notes
                .iter()
                .any(|n| n.as_str().unwrap_or("").contains("CONSTRAINT_SINGULARITY")),
            "notes must contain CONSTRAINT_SINGULARITY warning: {notes:?}"
        );

        // 2. Corrupt the part mesh by dropping one triangle -> non-watertight mesh -> MESH_INVALID
        {
            let part = state.parts.get_mut("beam_p3t2").unwrap();
            part.mesh.indices.pop();
        }

        let err_open = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t2",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}]
            }),
            &mut state,
        )
        .expect_err("Non-watertight mesh must be rejected with MESH_INVALID");
        let err_body = err_open.to_error_body();
        assert_eq!(err_body.code, "MESH_INVALID");
        assert_eq!(err_body.param.as_deref(), Some("part_id"));
        let details = &err_body.details;
        assert!(
            details["boundary_edges_count"].as_u64().unwrap_or(0) >= 3,
            "details must report boundary_edges_count >= 3, got {details}"
        );
        assert_eq!(details["is_watertight"], false);
        assert!(err_body.hint.is_some());
    }

    #[test]
    fn test_p3_t3_run_fea_analysis_convergence_study_and_timeout() {
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "part_id": "beam_p3t3",
                "name": "BeamP3T3",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "beam_p3t3",
                "primitive_type": "box",
                "width": 200.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        // 1. Default convergence_study: true runs ["coarse", "medium", "fine"] and populates accuracy + convergence_study
        let res = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t3",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "convergence_study": true
            }),
            &mut state,
        )
        .expect("run_fea_analysis with convergence_study=true must succeed");

        let acc = &res["accuracy"];
        assert!(acc.is_object(), "Response must include accuracy object: {res}");
        assert_eq!(acc["converged"], false);
        assert_eq!(acc["verdict"], "NOT_CONVERGED");
        assert_eq!(acc["partial_result"], false);
        assert_eq!(res["confidence"], "low");

        let levels = acc["levels"].as_array().expect("accuracy.levels must be an array");
        assert_eq!(levels.len(), 3);
        assert_eq!(levels[0]["density"], "coarse");
        assert_eq!(levels[1]["density"], "medium");
        assert_eq!(levels[2]["density"], "fine");
        assert!(levels[0]["element_count"].as_u64().unwrap() < levels[1]["element_count"].as_u64().unwrap());
        assert!(levels[1]["element_count"].as_u64().unwrap() < levels[2]["element_count"].as_u64().unwrap());
        assert!(levels[2]["max_von_mises_mpa"].as_f64().unwrap() > 0.0);
        assert!(levels[2]["max_displacement_mm"].as_f64().unwrap() > 0.0);
        assert!(acc["stress_change_pct"].as_f64().is_some());
        assert!(acc["displacement_change_pct"].as_f64().is_some());
        assert!(acc["recommendation"].as_str().unwrap().contains("NOT_CONVERGED"));

        // 2. Custom levels ["coarse", "medium"] with max_seconds = 0.0 triggers partial_result = true
        let res_partial = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t3",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "convergence_study": true,
                "levels": ["coarse", "medium"],
                "max_seconds": 0.0
            }),
            &mut state,
        )
        .expect("run_fea_analysis with max_seconds=0.0 must return partial result");

        let acc_p = &res_partial["accuracy"];
        assert_eq!(acc_p["partial_result"], true);
        assert_eq!(acc_p["converged"], false);
        assert_eq!(acc_p["verdict"], "NOT_CONVERGED");
        assert_eq!(res_partial["confidence"], "low");
        assert_eq!(acc_p["levels"].as_array().unwrap().len(), 1);

        // 3. Invalid levels (< 2 entries or unknown level name) must return INVALID_ARGUMENT
        let err_levels = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t3",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "convergence_study": true,
                "levels": ["coarse"]
            }),
            &mut state,
        )
        .expect_err("Single level in levels must fail");
        assert_eq!(err_levels.to_error_body().code, "INVALID_ARGUMENT");

        let err_bad_level = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t3",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "convergence_study": true,
                "levels": ["coarse", "ultra_fine"]
            }),
            &mut state,
        )
        .expect_err("Unknown level name in levels must fail");
        assert_eq!(err_bad_level.to_error_body().code, "INVALID_ARGUMENT");
    }

    #[test]
    fn test_p3_t4_run_fea_analysis_tet10_element_order() {
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "part_id": "beam_p3t4",
                "name": "BeamP3T4",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "beam_p3t4",
                "primitive_type": "box",
                "width": 200.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        // 1. Explicit element_order = 1 (TET4) on Medium mesh emits TET4_SHEAR_LOCKING_RISK warning
        let res_tet4 = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t4",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "mesh_density": "medium",
                "element_order": 1
            }),
            &mut state,
        )
        .expect("TET4 run_fea_analysis must succeed");
        assert_eq!(res_tet4["element_order"], 1);
        let tet4_warnings = res_tet4["warnings"].as_array().expect("warnings array");
        assert!(
            tet4_warnings
                .iter()
                .any(|w| w.as_str().unwrap_or("").contains("TET4_SHEAR_LOCKING_RISK")),
            "Linear TET4 run must include TET4_SHEAR_LOCKING_RISK warning: {tet4_warnings:?}"
        );

        // 2. Omitted accuracy_mode & element_order defaults to accuracy_mode='standard' + TET10 (element_order=2)
        let res_tet10 = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t4",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "mesh_density": "medium"
            }),
            &mut state,
        )
        .expect("Default TET10 run_fea_analysis must succeed");
        assert_eq!(res_tet10["accuracy_mode"], "standard");
        assert_eq!(res_tet10["element_order"], 2);
        let tet10_warnings = res_tet10["warnings"].as_array().expect("warnings array");
        assert!(
            !tet10_warnings
                .iter()
                .any(|w| w.as_str().unwrap_or("").contains("TET4_SHEAR_LOCKING_RISK")),
            "TET10 default run must not emit TET4_SHEAR_LOCKING_RISK warning: {tet10_warnings:?}"
        );
        assert!(
            res_tet10["node_count"].as_u64().unwrap() > res_tet4["node_count"].as_u64().unwrap(),
            "TET10 mesh must have mid-edge nodes (> TET4 node_count)"
        );
        assert_eq!(res_tet10["element_count"], res_tet4["element_count"]);

        // Analytical deflection for 200x20x20mm steel cantilever (E = 200 GPa, F = -1000 N):
        // delta_eb = F * L^3 / (3 * E * I) = 1.0000 mm (Timoshenko = 1.0078 mm).
        let disp_tet4 = res_tet4["max_displacement_mm"].as_f64().unwrap();
        let disp_tet10 = res_tet10["max_displacement_mm"].as_f64().unwrap();
        let err_tet4_pct = ((disp_tet4 - 1.0).abs() / 1.0) * 100.0;
        let err_tet10_pct = ((disp_tet10 - 1.0).abs() / 1.0) * 100.0;
        assert!(
            err_tet10_pct < 5.0 && err_tet10_pct < err_tet4_pct,
            "TET10 deflection error ({err_tet10_pct:.2}%) must be < 5% and lower than TET4 ({err_tet4_pct:.2}%)"
        );

        // 3. Invalid element_order = 3 must return INVALID_ARGUMENT
        let err_order = run_fea_analysis(
            &json!({
                "part_id": "beam_p3t4",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -1000.0, 0.0]}],
                "element_order": 3
            }),
            &mut state,
        )
        .expect_err("element_order = 3 must be rejected");
        assert_eq!(err_order.to_error_body().code, "INVALID_ARGUMENT");
    }

    #[test]
    fn test_p3_t7_run_fea_from_simulation_cantilever_gravity() {
        use crate::tools::physics::{create_joint, run_physics_simulation};

        let mut state = EngineState::new().expect("EngineState init");

        // 1. Fixed wall at x in [-20, 0] mm and cantilever beam at x in [0, 200] mm (200x20x20 mm)
        create_part(
            &json!({
                "part_id": "wall_p3t7",
                "name": "WallP3T7",
                "material": "steel_structural_aisi1020",
                "is_fixed": true
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "wall_p3t7",
                "primitive_type": "box",
                "params": { "width": 20.0, "depth": 60.0, "height": 60.0 },
                "position": [-20.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "part_id": "beam_p3t7",
                "name": "BeamP3T7",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "beam_p3t7",
                "primitive_type": "box",
                "params": { "width": 200.0, "depth": 20.0, "height": 20.0 },
                "position": [100.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();

        // Calling run_fea_from_simulation before run_physics_simulation must fail with INVALID_ARGUMENT
        let err_before_sim = run_fea_from_simulation(
            &json!({ "part_id": "beam_p3t7" }),
            &mut state,
        )
        .expect_err("Must fail when no physics simulation has been run");
        assert_eq!(err_before_sim.to_error_body().code, "INVALID_ARGUMENT");

        // Connect wall and beam with Fixed joint at root x = 0 mm
        create_joint(
            &json!({
                "joint_id": "weld_root",
                "joint_type": "fixed",
                "part_a": "wall_p3t7",
                "part_b": "beam_p3t7",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();

        run_physics_simulation(
            &json!({
                "duration_seconds": 0.4,
                "step_size_ms": 5.0
            }),
            &mut state,
        )
        .unwrap();

        // Analytical root bending stress under gravity self-weight:
        // L = 0.20 m, b = h = 0.02 m, rho = 7850 kg/m^3, g = 9.81 m/s^2
        // w = rho * b * h * g, M_root = w * L^2 / 2, I = b * h^3 / 12
        // sigma_analytical = (M_root * (h / 2)) / I = 3 * rho * g * L^2 / h = 0.462051 MPa
        let rho = 7850.0_f64;
        let g = 9.81_f64;
        let l_m = 0.20_f64;
        let h_m = 0.02_f64;
        let sigma_analytical_mpa = (3.0 * rho * g * l_m * l_m / h_m) / 1.0e6;

        // Run simulation-driven FEA (default TET10, medium density)
        let res = run_fea_from_simulation(
            &json!({
                "part_id": "beam_p3t7",
                "select": "peak_force",
                "mesh_density": "medium"
            }),
            &mut state,
        )
        .expect("run_fea_from_simulation must succeed");

        let vm_mpa = res["max_von_mises_mpa"].as_f64().unwrap();
        let eq_err_pct = res["diagnostics"]["equilibrium_error_pct"].as_f64().unwrap();
        let rbm_ok = res["diagnostics"]["constrained_rigid_body_modes_ok"]
            .as_bool()
            .unwrap();
        let rel_stress_err_pct = ((vm_mpa - sigma_analytical_mpa).abs() / sigma_analytical_mpa) * 100.0;

        assert!(
            eq_err_pct < 1.0,
            "equilibrium_error_pct must be < 1%, got {eq_err_pct:.6}%"
        );
        assert!(rbm_ok, "3-2-1 minimal support must constrain all 6 rigid-body modes");
        assert!(
            rel_stress_err_pct < 20.0,
            "Cantilever root von Mises stress ({vm_mpa:.4} MPa) must be close to analytical ({sigma_analytical_mpa:.4} MPa), error = {rel_stress_err_pct:.2}%"
        );

        // Verify source metadata block
        let source = &res["source"];
        assert!(source.is_object(), "Response must include 'source' object");
        assert!(source["simulation_time_s"].as_f64().unwrap() > 0.0);
        assert_eq!(source["select"], "peak_force");
        assert_eq!(source["inertial_relief_applied"], true);
        assert_eq!(source["support_mode"], "3-2-1_inertial_relief");
        let joints_src = source["joints"].as_array().unwrap();
        assert_eq!(joints_src.len(), 1);
        assert_eq!(joints_src[0]["joint_id"], "weld_root");
        assert_eq!(joints_src[0]["matched_face"], "left");
        assert!(joints_src[0]["matched_node_count"].as_u64().unwrap() >= 9);

        // Also verify explicit load_radius fallback (small radius = 6.0 mm < 0.5 * face_radius) with linear TET4
        let res_radius = run_fea_from_simulation(
            &json!({
                "part_id": "beam_p3t7",
                "select": 0.25,
                "load_radius": 6.0,
                "mesh_density": "coarse",
                "element_order": 1
            }),
            &mut state,
        )
        .expect("run_fea_from_simulation with explicit load_radius must succeed");
        assert_eq!(res_radius["element_order"], 1);
        assert!(
            res_radius["diagnostics"]["equilibrium_error_pct"]
                .as_f64()
                .unwrap()
                < 1.0
        );
        assert!(res_radius["source"]["joints"][0]["load_radius"].is_number());
    }

    #[test]
    fn test_p3_t7_run_fea_from_simulation_rotating_rod_inertial_relief() {
        use crate::tools::physics::{create_joint, run_physics_simulation, set_joint_motor};

        let mut state = EngineState::new().expect("EngineState init");
        state.physics_world.set_gravity([0.0, 0.0, 0.0]);

        // Rotating rod in zero gravity (P3-T6(b)): L = 200 mm, b = h = 20 mm, Revolute joint at x = 0 mm
        create_part(
            &json!({
                "part_id": "hub_p3t7",
                "name": "HubP3T7",
                "material": "steel_structural_aisi1020",
                "is_fixed": true
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "hub_p3t7",
                "primitive_type": "box",
                "params": { "width": 20.0, "depth": 20.0, "height": 20.0 },
                "position": [0.0, 0.0, -40.0]
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "part_id": "rod_p3t7",
                "name": "RodP3T7",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "rod_p3t7",
                "primitive_type": "box",
                "params": { "width": 200.0, "depth": 20.0, "height": 20.0 },
                "position": [100.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();

        create_joint(
            &json!({
                "joint_id": "rev_pin",
                "joint_type": "revolute",
                "part_a": "hub_p3t7",
                "part_b": "rod_p3t7",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();

        set_joint_motor(
            &json!({
                "joint_id": "rev_pin",
                "target_velocity": 10.0,
                "max_force": 5000.0
            }),
            &mut state,
        )
        .unwrap();

        run_physics_simulation(
            &json!({
                "duration_seconds": 0.4,
                "step_size_ms": 2.0
            }),
            &mut state,
        )
        .unwrap();

        // At t = 0.35 s, the rod spins at steady omega = 10 rad/s in zero gravity:
        // Net joint force Sigma_F = [-m * omega^2 * (L/2), 0, 0] != 0.
        // D'Alembert inertial relief (-m * a) balances the pivot reaction force with a 3-2-1 support.
        // Analytical root centrifugal tensile stress: sigma_root = 0.5 * rho * omega^2 * L^2 = 0.0157 MPa.
        let res = run_fea_from_simulation(
            &json!({
                "part_id": "rod_p3t7",
                "select": 0.35,
                "mesh_density": "coarse",
                "element_order": 2
            }),
            &mut state,
        )
        .expect("run_fea_from_simulation on rotating rod must succeed");

        let eq_err_pct = res["diagnostics"]["equilibrium_error_pct"].as_f64().unwrap();
        assert!(
            eq_err_pct < 1.0,
            "Rotating rod equilibrium_error_pct must be < 1%, got {eq_err_pct:.6}%"
        );
        assert_eq!(res["diagnostics"]["constrained_rigid_body_modes_ok"], true);
        assert_eq!(res["source"]["inertial_relief_applied"], true);

        let vm_mpa = res["max_von_mises_mpa"].as_f64().unwrap();
        let sigma_centrifugal_mpa = (0.5 * 7850.0 * 100.0 * 0.20 * 0.20) / 1.0e6; // 0.0157 MPa
        let rel_err_pct = ((vm_mpa - sigma_centrifugal_mpa).abs() / sigma_centrifugal_mpa) * 100.0;
        assert!(
            rel_err_pct < 20.0,
            "Rotating rod peak centrifugal stress ({vm_mpa:.5} MPa) must match analytical ({sigma_centrifugal_mpa:.5} MPa), error = {rel_err_pct:.2}%"
        );
    }

    #[test]
    fn test_parse_accuracy_mode_variants() {
        assert_eq!(parse_accuracy_mode(None).unwrap(), None);
        assert_eq!(parse_accuracy_mode(Some(&Value::Null)).unwrap(), None);
        assert_eq!(
            parse_accuracy_mode(Some(&json!("fast"))).unwrap(),
            Some(mcp_cad_fea::AccuracyMode::Fast)
        );
        assert_eq!(
            parse_accuracy_mode(Some(&json!("Standard"))).unwrap(),
            Some(mcp_cad_fea::AccuracyMode::Standard)
        );
        assert_eq!(
            parse_accuracy_mode(Some(&json!("HIGH"))).unwrap(),
            Some(mcp_cad_fea::AccuracyMode::High)
        );
        assert!(parse_accuracy_mode(Some(&json!("ultra"))).is_err());
        assert!(parse_accuracy_mode(Some(&json!(2))).is_err());
    }

    #[test]
    fn test_opt06_fast_mode_defaults_to_tet4_with_warning() {
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "part_id": "beam_opt06",
                "name": "BeamOpt06",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "beam_opt06",
                "primitive_type": "box",
                "width": 100.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        let res_fast = run_fea_analysis(
            &json!({
                "part_id": "beam_opt06",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -500.0, 0.0]}],
                "accuracy_mode": "fast"
            }),
            &mut state,
        )
        .expect("accuracy_mode='fast' must succeed");

        assert_eq!(res_fast["accuracy_mode"], "fast");
        assert_eq!(res_fast["element_order"], 1);
        let warnings = res_fast["warnings"].as_array().expect("warnings array");
        assert!(
            warnings
                .iter()
                .any(|w| w.as_str().unwrap_or("").contains("TET4_SHEAR_LOCKING_RISK")),
            "accuracy_mode='fast' must emit TET4_SHEAR_LOCKING_RISK warning: {warnings:?}"
        );
    }

    #[test]
    fn test_p5_t138_parse_camera_preset_strict_and_heatmap_validation() {
        assert_eq!(parse_camera_preset_strict(None).unwrap(), CameraPreset::Isometric);
        assert_eq!(parse_camera_preset_strict(Some(&Value::Null)).unwrap(), CameraPreset::Isometric);
        assert_eq!(parse_camera_preset_strict(Some(&json!("isometric"))).unwrap(), CameraPreset::Isometric);
        assert_eq!(parse_camera_preset_strict(Some(&json!(" ISO "))).unwrap(), CameraPreset::Isometric);
        assert_eq!(parse_camera_preset_strict(Some(&json!("front"))).unwrap(), CameraPreset::Front);
        assert_eq!(parse_camera_preset_strict(Some(&json!("back"))).unwrap(), CameraPreset::Back);
        assert_eq!(parse_camera_preset_strict(Some(&json!("left"))).unwrap(), CameraPreset::Left);
        assert_eq!(parse_camera_preset_strict(Some(&json!("top"))).unwrap(), CameraPreset::Top);
        assert_eq!(parse_camera_preset_strict(Some(&json!("bottom"))).unwrap(), CameraPreset::Bottom);
        assert_eq!(parse_camera_preset_strict(Some(&json!("right"))).unwrap(), CameraPreset::Right);
        assert_eq!(parse_camera_preset_strict(Some(&json!("side"))).unwrap(), CameraPreset::Right);

        assert_eq!(parse_camera_preset(Some("back")), CameraPreset::Back);
        assert_eq!(parse_camera_preset(Some("LEFT")), CameraPreset::Left);
        assert_eq!(parse_camera_preset(Some("bottom")), CameraPreset::Bottom);

        for bad in [json!(123), json!(true), json!(""), json!("   "), json!("diagonal")] {
            let err = parse_camera_preset_strict(Some(&bad)).expect_err("Invalid camera_preset must fail");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("camera_preset"));
        }

        let mut state = EngineState::new().expect("EngineState init");
        let err = get_fea_heatmap_image(
            &json!({
                "part_id": "any_part",
                "camera_preset": "diagonal"
            }),
            &mut state,
        )
        .expect_err("get_fea_heatmap_image must reject invalid camera_preset");
        assert_eq!(err.to_error_body().code, "INVALID_ARGUMENT");
    }

    #[test]
    fn test_opt10_get_fea_heatmap_image_multiview_clip_orbit_and_annotations() {
        use base64::Engine;
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "part_id": "beam_opt10",
                "name": "BeamOpt10",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "beam_opt10",
                "primitive_type": "box",
                "width": 100.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        run_fea_analysis(
            &json!({
                "part_id": "beam_opt10",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -500.0, 0.0]}],
                "accuracy_mode": "fast"
            }),
            &mut state,
        )
        .unwrap();

        // 1. multiview_2x2 + clip_plane + show_annotations
        let mv = get_fea_heatmap_image(
            &json!({
                "part_id": "beam_opt10",
                "layout": "multiview_2x2",
                "clip_plane": "mid_z",
                "show_annotations": true,
                "width": 240,
                "height": 180
            }),
            &mut state,
        )
        .expect("OPT-10 FEA multiview + clip + annotations must succeed");
        assert_eq!(mv["layout"], "multiview_2x2");
        assert_eq!(mv["clip_plane_applied"], true);
        assert_eq!(mv["show_annotations"], true);
        assert!(mv["annotations_count"].as_u64().unwrap_or(0) >= 1);
        let bytes = base64::prelude::BASE64_STANDARD
            .decode(mv["image_base64"].as_str().unwrap())
            .unwrap();
        assert_eq!(&bytes[0..8], &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        let png_w = u32::from_be_bytes(bytes[16..20].try_into().unwrap());
        let png_h = u32::from_be_bytes(bytes[20..24].try_into().unwrap());
        assert_eq!((png_w, png_h), (240, 180));

        // 2. camera_orbit + bottom preset
        let orbit_ok = get_fea_heatmap_image(
            &json!({
                "part_id": "beam_opt10",
                "camera_orbit": { "azimuth_deg": 45.0, "elevation_deg": -25.0, "zoom": 1.1 },
                "width": 120,
                "height": 90
            }),
            &mut state,
        )
        .expect("OPT-10 FEA camera_orbit must succeed");
        assert_eq!(orbit_ok["layout"], "single");

        let bottom_ok = get_fea_heatmap_image(
            &json!({
                "part_id": "beam_opt10",
                "camera_preset": "bottom",
                "width": 120,
                "height": 90
            }),
            &mut state,
        )
        .expect("OPT-10 FEA bottom preset must succeed");
        assert_eq!(bottom_ok["camera_preset"], "Bottom");

        // 3. Invalid OPT-10 args fail with INVALID_ARGUMENT
        for (bad_args, param) in [
            (json!({ "part_id": "beam_opt10", "layout": "grid" }), "layout"),
            (json!({ "part_id": "beam_opt10", "clip_plane": { "origin": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 0.0] } }), "clip_plane"),
            (json!({ "part_id": "beam_opt10", "show_annotations": "true" }), "show_annotations"),
            (json!({ "part_id": "beam_opt10", "camera_target": [0.0, 0.0, 0.0] }), "camera_target"),
        ] {
            let err = get_fea_heatmap_image(&bad_args, &mut state)
                .expect_err("Invalid OPT-10 FEA arg must fail");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some(param));
        }
    }

    #[test]
    fn test_opt14_run_fea_analysis_multi_part_tied_contacts_and_heatmap() {
        use base64::Engine;
        let mut state = EngineState::new().expect("EngineState init");

        // Two-part tied cantilever: part_a [0..50mm], part_b [50..100mm], cross-section 20x20mm
        create_part(
            &json!({
                "part_id": "support_opt14",
                "name": "SupportOpt14",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "support_opt14",
                "primitive_type": "box",
                "params": { "width": 50.0, "height": 20.0, "depth": 20.0, "position": [25.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "part_id": "arm_opt14",
                "name": "ArmOpt14",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "arm_opt14",
                "primitive_type": "box",
                "params": { "width": 50.0, "height": 20.0, "depth": 20.0, "position": [75.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        // 1. Explicit tied_contacts with part-qualified fixed/loads
        let res = run_fea_analysis(
            &json!({
                "part_ids": ["support_opt14", "arm_opt14"],
                "tied_contacts": [
                    {
                        "part_a": "support_opt14",
                        "face_a": "max_x",
                        "part_b": "arm_opt14",
                        "face_b": "min_x",
                        "tolerance": 0.5
                    }
                ],
                "fixed": [{ "part_id": "support_opt14", "face": "min_x" }],
                "loads": [{ "part_id": "arm_opt14", "face": "max_x", "force": [0.0, -1000.0, 0.0] }],
                "mesh_density": "coarse",
                "element_order": 2
            }),
            &mut state,
        )
        .expect("Multi-part run_fea_analysis with tied_contacts must succeed");

        assert_eq!(res["mode"], "multi_part");
        assert_eq!(res["part_ids"], json!(["support_opt14", "arm_opt14"]));
        assert_eq!(res["verdict"], "PASS");
        let per_part = res["per_part_results"].as_array().unwrap();
        assert_eq!(per_part.len(), 2);

        let diag = &res["diagnostics"];
        assert!(diag["tied_node_pairs"].as_u64().unwrap() >= 9);
        assert!(
            diag["equilibrium_error_pct"].as_f64().unwrap() < 1e-3,
            "Global equilibrium error must be < 0.001%, got {}",
            diag["equilibrium_error_pct"]
        );
        assert!(per_part[0]["max_von_mises_mpa"].as_f64().unwrap() > 10.0);
        assert!((per_part[0]["reaction_force"][1].as_f64().unwrap() - 1000.0).abs() < 1e-2);
        assert!(res["max_displacement_mm"].as_f64().unwrap() > 0.05);

        // Verify FeaCache was populated for BOTH parts so get_fea_heatmap_image works on either
        for pid in ["support_opt14", "arm_opt14"] {
            let hm = get_fea_heatmap_image(
                &json!({ "part_id": pid, "width": 120, "height": 90 }),
                &mut state,
            )
            .expect("get_fea_heatmap_image must succeed on each part in assembly");
            let bytes = base64::prelude::BASE64_STANDARD
                .decode(hm["image_base64"].as_str().unwrap())
                .unwrap();
            assert_eq!(&bytes[0..8], &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        }

        // 2. Omitted tied_contacts triggers auto-detection, and global AABB fixed_faces/loads work
        let res_auto = run_fea_analysis(
            &json!({
                "part_ids": ["support_opt14", "arm_opt14"],
                "fixed_faces": ["min_x"],
                "loads": [{ "face": "max_x", "force": [0.0, -500.0, 0.0] }],
                "accuracy_mode": "fast"
            }),
            &mut state,
        )
        .expect("Multi-part run_fea_analysis with auto-detected tied contact must succeed");
        assert_eq!(res_auto["mode"], "multi_part");
        assert!(res_auto["diagnostics"]["tied_node_pairs"].as_u64().unwrap() > 0);
        assert_eq!(res_auto["diagnostics"]["interfaces"][0]["auto_detected"], true);
        assert!(res_auto["diagnostics"]["equilibrium_error_pct"].as_f64().unwrap() < 1e-3);

        // 3. Strict validation error checks
        for bad_args in [
            json!({
                "part_id": "support_opt14",
                "part_ids": ["support_opt14", "arm_opt14"],
                "fixed_faces": ["min_x"]
            }),
            json!({
                "part_ids": [],
                "fixed_faces": ["min_x"]
            }),
            json!({
                "part_ids": ["support_opt14", "arm_opt14"],
                "tied_contacts": [{ "part_a": "support_opt14", "part_b": "unknown_part" }],
                "fixed_faces": ["min_x"]
            }),
            json!({
                "part_ids": ["support_opt14", "arm_opt14"],
                "tied_contacts": [{ "part_a": "support_opt14", "part_b": "arm_opt14", "tolerance": -1.0 }],
                "fixed_faces": ["min_x"]
            }),
        ] {
            let err = run_fea_analysis(&bad_args, &mut state)
                .expect_err("Invalid multi-part FEA args must fail");
            assert_eq!(err.to_error_body().code, "INVALID_ARGUMENT");
        }
    }

    #[test]
    fn test_coil_spring_static_tet10_and_nonblocking_shared_state() {
        let shared = EngineState::new().expect("EngineState init").into_shared();
        {
            let mut guard = shared.write();
            super::super::recipes::apply_recipe(
                &json!({
                    "recipe": "coil_spring",
                    "params": { "part_id": "spring_fea_test" }
                }),
                &mut guard,
            )
            .expect("coil_spring recipe");
        }

        let shared_bg = std::sync::Arc::clone(&shared);
        let handle = std::thread::spawn(move || {
            run_fea_analysis_shared(
                &json!({
                    "part_id": "spring_fea_test",
                    "mesh_density": "coarse",
                    "element_order": 2,
                    "accuracy_mode": "standard",
                    "fixed": [{ "face": "cap_bottom" }],
                    "loads": [{ "face": "cap_top", "force": [0.0, 0.0, 100.0] }]
                }),
                &shared_bg,
            )
        });

        // Verify read access (e.g. list_parts) is not blocked while TET10 FEA is solving
        std::thread::sleep(std::time::Duration::from_millis(150));
        let t_read = std::time::Instant::now();
        let part_count = {
            let guard = shared.read();
            guard.parts.len()
        };
        assert_eq!(part_count, 1);
        assert!(
            t_read.elapsed() < std::time::Duration::from_secs(1),
            "EngineState read lock was blocked for {:?} during run_fea_analysis_shared",
            t_read.elapsed()
        );

        let fea_res = handle
            .join()
            .expect("FEA thread join")
            .expect("coil_spring TET10 FEA must succeed");
        assert_eq!(fea_res["element_order"], 2);
        assert!(fea_res["max_von_mises_mpa"].as_f64().unwrap() > 100.0);
        assert!(fea_res["max_displacement_mm"].as_f64().unwrap() > 1.0);
    }

    #[test]
    fn test_get_fea_heatmap_top_view_no_y0_seam_and_has_colorbar_legend() {
        use base64::Engine;
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "part_id": "plate_sym",
                "name": "SymPlate",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "plate_sym",
                "primitive_type": "box",
                "width": 100.0,
                "height": 60.0,
                "depth": 12.0
            }),
            &mut state,
        )
        .unwrap();

        // Symmetric axial tension along +X: stress is uniform & symmetric about Y = 0
        run_fea_analysis(
            &json!({
                "part_id": "plate_sym",
                "fixed_faces": ["min_x"],
                "applied_forces": [{"face_id": "max_x", "force_vector": [10000.0, 0.0, 0.0]}],
                "mesh_density": "coarse"
            }),
            &mut state,
        )
        .expect("Symmetric plate FEA must succeed");

        let img_res = get_fea_heatmap_image(
            &json!({
                "part_id": "plate_sym",
                "camera_preset": "top",
                "width": 400,
                "height": 300
            }),
            &mut state,
        )
        .expect("get_fea_heatmap_image top view must succeed");

        let bytes = base64::prelude::BASE64_STANDARD
            .decode(img_res["image_base64"].as_str().unwrap())
            .unwrap();
        let (img_w, _img_h, rgba) = mcp_cad_viewer::offscreen::decode_png_rgba(&bytes).unwrap();
        let pixel_at = |x: u32, y: u32| -> [u8; 4] {
            let off = ((y * img_w + x) * 4) as usize;
            [rgba[off], rgba[off + 1], rgba[off + 2], rgba[off + 3]]
        };

        // Sample rows just above and below the horizontal centerline Y = 0 (y = 142 vs y = 157)
        // across the centered plate (x = 130..250). With true +Z normals on the top face,
        // there must be NO shading flip across Y = 0!
        let mut lum_above = 0.0_f64;
        let mut lum_below = 0.0_f64;
        let mut count = 0usize;
        for x in 130..250 {
            let pa = pixel_at(x, 142);
            let pb = pixel_at(x, 157);
            lum_above += (pa[0] as f64) + (pa[1] as f64) + (pa[2] as f64);
            lum_below += (pb[0] as f64) + (pb[1] as f64) + (pb[2] as f64);
            count += 1;
        }
        let avg_above = lum_above / (count as f64 * 3.0);
        let avg_below = lum_below / (count as f64 * 3.0);
        assert!(
            (avg_above - avg_below).abs() < 6.0,
            "TOP view must not have a shading jump across Y=0: avg_above={avg_above:.2}, avg_below={avg_below:.2}"
        );

        // Verify top-right colorbar legend is present on the PNG
        let mut legend_red_px = 0usize;
        for y in 10..200 {
            for x in 290..395 {
                let p = pixel_at(x, y);
                if p[0] > 230 && p[1] < 40 && p[2] < 40 {
                    legend_red_px += 1;
                }
            }
        }
        assert!(
            legend_red_px >= 10,
            "get_fea_heatmap_image PNG must include colorbar legend, got red pixels={legend_red_px}"
        );
    }
}


