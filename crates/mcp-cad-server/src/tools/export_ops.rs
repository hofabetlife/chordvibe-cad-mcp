//! Multi-format CAD/Assembly export tools: ISO 10303-21 STEP (`export_step`),
//! 3D Manufacturing Format (`export_3mf`), and binary glTF 2.0 (`export_glb`) in Pure Rust (`OPT-16`).

use std::borrow::Cow;
use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::path::{Path, PathBuf};

use crc32fast::Hasher as Crc32Hasher;
use flate2::write::DeflateEncoder;
use flate2::Compression;
use serde_json::{json, Value};

use mcp_cad_core::part::Part;
use mcp_cad_core::tessellation::TessellationSettings;
use mcp_cad_core::topology::TriangleMesh;

use crate::error::ServerError;
use crate::state::EngineState;

#[cfg(feature = "step-export")]
use monstertruck_io::step::save::{CompleteStepDisplay, StepHeaderDescriptor, StepModel, StepModels};

/// Conversion factor from internal SI meters (`m`) to engineering millimeters (`mm`).
const MM_PER_M: f64 = 1000.0;

// ============================================================================
// Shared Argument & Path Validation Helpers
// ============================================================================

/// Strictly parses an optional string argument by key (`None` or `Value::Null` => `Ok(None)`).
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

/// Strictly parses an optional boolean argument by key (`None` or `Value::Null` => `Ok(None)`).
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

/// Strictly parses `filepath` / `file_path` and validates it against the workspace sandbox.
fn parse_filepath_arg(args: &Value) -> Result<(String, PathBuf), ServerError> {
    let mut resolved_filepath: Option<(&'static str, String)> = None;
    for field in ["filepath", "file_path"] {
        if let Some(raw_fp) = parse_opt_str_strict(args, field)? {
            let trimmed = raw_fp.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument '{field}' cannot be empty"
                )));
            }
            if resolved_filepath.is_none() {
                resolved_filepath = Some((field, trimmed.to_string()));
            }
        }
    }
    let (param_name, raw_path) = resolved_filepath.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'filepath'".to_string())
    })?;
    let resolved = crate::path_safety::resolve_workspace_path(&raw_path, param_name)?;
    Ok((raw_path, resolved))
}

/// Resolves target parts from `part_id` or `part_ids` (or all non-empty parts in `state` when allowed).
fn resolve_part_selection<'a>(
    args: &Value,
    state: &'a EngineState,
    allow_scene_default: bool,
) -> Result<Vec<&'a Part>, ServerError> {
    let single_opt = match parse_opt_str_strict(args, "part_id")? {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'part_id' cannot be empty".to_string(),
                ));
            }
            Some(trimmed.to_string())
        }
        None => None,
    };

    let list_opt = match args.get("part_ids") {
        None | Some(Value::Null) => None,
        Some(Value::Array(arr)) => {
            if arr.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'part_ids' cannot be empty".to_string(),
                ));
            }
            let mut ids = Vec::with_capacity(arr.len());
            let mut seen = HashSet::with_capacity(arr.len());
            for (idx, item) in arr.iter().enumerate() {
                let raw = item.as_str().ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'part_ids[{idx}]': must be a non-empty string"
                    ))
                })?;
                let trimmed = raw.trim();
                if trimmed.is_empty() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Invalid 'part_ids[{idx}]': cannot be empty"
                    )));
                }
                if seen.insert(trimmed.to_string()) {
                    ids.push(trimmed.to_string());
                }
            }
            Some(ids)
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Invalid 'part_ids': must be an array of non-empty strings".to_string(),
            ));
        }
    };

    match (single_opt, list_opt) {
        (Some(_), Some(_)) => Err(ServerError::InvalidArgument(
            "Provide either 'part_id' or 'part_ids', not both".to_string(),
        )),
        (Some(pid), None) => {
            let part = state
                .parts
                .get(&pid)
                .ok_or(ServerError::PartNotFound(pid))?;
            Ok(vec![part])
        }
        (None, Some(pids)) => {
            let mut parts = Vec::with_capacity(pids.len());
            for pid in pids {
                let part = state
                    .parts
                    .get(&pid)
                    .ok_or(ServerError::PartNotFound(pid))?;
                parts.push(part);
            }
            Ok(parts)
        }
        (None, None) => {
            if !allow_scene_default {
                return Err(ServerError::InvalidArgument(
                    "Missing required argument 'part_id' (or 'part_ids')".to_string(),
                ));
            }
            let mut parts: Vec<&Part> = state
                .parts
                .values()
                .filter(|p| {
                    (!p.mesh().vertices.is_empty() && !p.mesh().indices.is_empty())
                        || p.dag.nodes.iter().any(|n| n.enabled)
                })
                .collect();
            parts.sort_by(|a, b| a.id.cmp(&b.id));
            if parts.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "No non-empty parts available in the scene to export. Create and model a part first."
                        .to_string(),
                ));
            }
            Ok(parts)
        }
    }
}

/// Returns the part's triangle mesh without mutating `Part` or incrementing `part.revision`.
fn resolve_part_mesh<'a>(part: &'a Part) -> Result<Cow<'a, TriangleMesh>, ServerError> {
    let mesh = part.mesh();
    if !mesh.vertices.is_empty() && !mesh.indices.is_empty() {
        return Ok(Cow::Borrowed(mesh));
    }
    if part.dag.nodes.iter().any(|n| n.enabled) {
        let evaluated = part
            .dag
            .evaluate_with_settings(&TessellationSettings::default())?;
        if !evaluated.vertices.is_empty() && !evaluated.indices.is_empty() {
            return Ok(Cow::Owned(evaluated));
        }
    }
    Err(ServerError::InvalidArgument(format!(
        "Part '{}' has no geometry (empty mesh). Add features before exporting.",
        part.id
    )))
}

/// Ensures the parent directory of `path` exists.
fn ensure_parent_dir(path: &Path) -> Result<(), ServerError> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    Ok(())
}

// ============================================================================
// Shared Material Color / PBR Style Mapping
// ============================================================================

#[derive(Debug, Clone, Copy)]
pub(crate) struct MaterialPbrStyle {
    pub(crate) rgba: [f32; 4],
    pub(crate) metallic: f32,
    pub(crate) roughness: f32,
}

/// Maps a material identifier or description to realistic PBR appearance properties.
pub(crate) fn material_pbr_style(material_name: &str) -> MaterialPbrStyle {
    let lower = material_name.trim().to_ascii_lowercase();
    if lower.contains("aluminum") || lower.contains("aluminium") || lower.contains("alu_") || lower.contains("6061") {
        MaterialPbrStyle {
            rgba: [0.82, 0.85, 0.88, 1.0],
            metallic: 0.92,
            roughness: 0.25,
        }
    } else if lower.contains("steel") || lower.contains("aisi") || lower.contains("iron") {
        MaterialPbrStyle {
            rgba: [0.64, 0.67, 0.72, 1.0],
            metallic: 0.90,
            roughness: 0.35,
        }
    } else if lower.contains("titanium") || lower.contains("ti6al4v") || lower.contains("ti_6al") {
        MaterialPbrStyle {
            rgba: [0.58, 0.57, 0.54, 1.0],
            metallic: 0.85,
            roughness: 0.38,
        }
    } else if lower.contains("brass") || lower.contains("bronze") || lower.contains("c360") {
        MaterialPbrStyle {
            rgba: [0.85, 0.68, 0.28, 1.0],
            metallic: 0.90,
            roughness: 0.28,
        }
    } else if lower.contains("copper") {
        MaterialPbrStyle {
            rgba: [0.85, 0.45, 0.30, 1.0],
            metallic: 0.92,
            roughness: 0.26,
        }
    } else if lower.contains("pla") {
        MaterialPbrStyle {
            rgba: [0.20, 0.52, 0.85, 1.0],
            metallic: 0.0,
            roughness: 0.55,
        }
    } else if lower.contains("petg") {
        MaterialPbrStyle {
            rgba: [0.16, 0.68, 0.58, 1.0],
            metallic: 0.0,
            roughness: 0.40,
        }
    } else if lower.contains("nylon") || lower.contains("pa12") || lower.contains("pa6") || lower.contains("abs") || lower.contains("polymer") || lower.contains("plastic") {
        MaterialPbrStyle {
            rgba: [0.88, 0.87, 0.84, 1.0],
            metallic: 0.0,
            roughness: 0.60,
        }
    } else if lower.contains("glass") || lower.contains("pyrex") || lower.contains("borosilicate") {
        MaterialPbrStyle {
            rgba: [0.78, 0.92, 0.96, 0.45],
            metallic: 0.0,
            roughness: 0.08,
        }
    } else {
        MaterialPbrStyle {
            rgba: [0.72, 0.77, 0.84, 1.0],
            metallic: 0.30,
            roughness: 0.50,
        }
    }
}

/// Formats `[r, g, b, a]` in `[0.0, 1.0]` as 3MF `#RRGGBBAA` hex color string.
fn rgba_to_3mf_hex(rgba: [f32; 4]) -> String {
    let to_u8 = |c: f32| (c.clamp(0.0, 1.0) * 255.0).round() as u8;
    format!(
        "#{:02X}{:02X}{:02X}{:02X}",
        to_u8(rgba[0]),
        to_u8(rgba[1]),
        to_u8(rgba[2]),
        to_u8(rgba[3])
    )
}

/// Resolves the effective PBR style for `part`, applying any per-part `part.color` override
/// on top of its material's metallic/roughness properties.
pub(crate) fn part_effective_pbr_style(part: &Part) -> MaterialPbrStyle {
    let mut style = material_pbr_style(&part.material.name);
    if let Some(ref hex) = part.color {
        if let Some(rgba) = mcp_cad_core::part::color_hex_to_rgba(hex) {
            style.rgba = rgba;
        }
    }
    style
}

/// Resolves the effective `[r, g, b, a]` display color for `part`.
pub(crate) fn part_effective_rgba(part: &Part) -> [f32; 4] {
    part_effective_pbr_style(part).rgba
}

/// Resolves the canonical `#RRGGBB` / `#RRGGBBAA` display color hex for `part`.
pub(crate) fn part_effective_color_hex(part: &Part) -> String {
    if let Some(ref hex) = part.color {
        return hex.clone();
    }
    mcp_cad_core::part::rgba_to_color_hex(material_pbr_style(&part.material.name).rgba)
}

// ============================================================================
// 1. ISO 10303-21 STEP Export (`export_step`)
// ============================================================================

/// Exports a parametric B-Rep CAD part (or multi-part assembly via `part_ids`)
/// as an ISO 10303-21 AP214 STEP file in engineering millimeters (`mm`).
#[cfg(feature = "step-export")]
pub fn export_step(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let (_raw_path, resolved_path) = parse_filepath_arg(args)?;
    let allow_faceted_fallback = parse_opt_bool_strict(args, "allow_faceted_fallback")?.unwrap_or(false);
    let raw_path = args
        .get("filepath")
        .or_else(|| args.get("file_path"))
        .and_then(|v| v.as_str())
        .map(|s| s.trim().to_string())
        .unwrap_or_default();
    let parts = resolve_part_selection(args, state, false)?;

    let mut solids = Vec::with_capacity(parts.len());
    let mut warnings: Vec<String> = Vec::new();
    let mut exact_count = 0usize;
    let mut faceted_count = 0usize;

    for part in &parts {
        match build_brep_solid_for_part(part) {
            Ok(solid) => {
                exact_count += 1;
                solids.push(solid);
            }
            Err(ServerError::InvalidArgument(_)) if allow_faceted_fallback => {
                let solid = build_faceted_brep_solid_from_mesh(part)?;
                faceted_count += 1;
                warnings.push(format!(
                    "Part '{}' exported as faceted B-Rep STEP fallback (triangulated planar faces) because it contains non-analytical features (e.g. twist/loft/sweep/curve_tube/mesh boolean)",
                    part.id
                ));
                solids.push(solid);
            }
            Err(err) => return Err(err),
        }
    }

    let export_mode = match (exact_count, faceted_count) {
        (_, 0) => "exact_brep",
        (0, _) => "faceted_brep_fallback",
        _ => "mixed_brep_and_faceted",
    };

    let compressed: Vec<_> = solids.iter().map(|s| s.compress()).collect();
    let file_name = resolved_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("export.step")
        .to_string();
    let header = StepHeaderDescriptor {
        file_name,
        organization_system: "MCP-CAD Engine".to_string(),
        ..Default::default()
    };

    let step_string = if compressed.len() == 1 {
        CompleteStepDisplay::new(StepModel::from(&compressed[0]), header).to_string()
    } else {
        let step_models: StepModels<'_, _, _, _> = compressed.iter().collect();
        CompleteStepDisplay::new(step_models, header).to_string()
    };

    if !step_string.starts_with("ISO-10303-21;")
        || !step_string.trim_end().ends_with("END-ISO-10303-21;")
    {
        return Err(ServerError::Internal(
            "Generated STEP payload failed ISO-10303-21 framing validation".to_string(),
        ));
    }

    let step_entities_count = step_string
        .lines()
        .filter(|line| line.trim_start().starts_with('#'))
        .count();

    ensure_parent_dir(&resolved_path)?;
    std::fs::write(&resolved_path, step_string.as_bytes())?;

    let part_ids: Vec<&str> = parts.iter().map(|p| p.id.as_str()).collect();
    let mut resp = json!({
        "status": "exported",
        "format": "STEP",
        "schema": "AP214",
        "export_mode": export_mode,
        "warnings": warnings,
        "filepath": raw_path,
        "file_path": raw_path,
        "file_size_bytes": step_string.len(),
        "step_entities_count": step_entities_count,
        "parts_exported": parts.len(),
        "part_ids": part_ids,
        "unit": "mm"
    });
    if parts.len() == 1 {
        if let Some(obj) = resp.as_object_mut() {
            obj.insert("part_id".to_string(), json!(parts[0].id));
        }
    }
    Ok(resp)
}

/// Graceful fallback when `mcp-cad-server` is compiled without the `step-export` feature.
#[cfg(not(feature = "step-export"))]
pub fn export_step(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let _ = parse_filepath_arg(args)?;
    let _ = parse_opt_bool_strict(args, "allow_faceted_fallback")?;
    let _ = resolve_part_selection(args, state, false)?;
    Err(ServerError::InvalidArgument(
        "STEP export is unavailable because 'mcp-cad-server' was built without the 'step-export' feature. Enable 'step-export' or use 'export_stl' / 'export_3mf' instead."
            .to_string(),
    ))
}

#[cfg(feature = "step-export")]
mod step_brep {
    use std::f64::consts::{FRAC_1_SQRT_2, PI};

    use mcp_cad_core::dag::{FeatureNode, FeatureOp};
    use mcp_cad_core::part::Part;
    use mcp_cad_core::sketch::SketchPlane;
    use monstertruck_modeling as mt;
    use monstertruck_modeling::builder::SweepAngle;
    use monstertruck_modeling::{EuclideanSpace, InnerSpace, MetricSpace, ParametricSurface3D};
    use uuid::Uuid;

    use crate::error::ServerError;

    use super::MM_PER_M;

    /// Context for structured B-Rep diagnostics (`BREP_BOOLEAN_ERROR` / non-analytical hints).
    #[derive(Clone, Copy)]
    struct BrepOpCtx<'a> {
        part_id: &'a str,
        feature_id: Option<&'a str>,
        feature_type: &'a str,
    }

    fn feature_op_type_name(op: &FeatureOp) -> &'static str {
        match op {
            FeatureOp::AddBox { .. } => "AddBox",
            FeatureOp::AddCylinder { .. } => "AddCylinder",
            FeatureOp::AddCone { .. } => "AddCone",
            FeatureOp::AddSphere { .. } => "AddSphere",
            FeatureOp::AddPolygonPrism { .. } => "AddPolygonPrism",
            FeatureOp::AddRevolve { .. } => "AddRevolve",
            FeatureOp::ExtrudeSketch { .. } => "ExtrudeSketch",
            FeatureOp::CutHole { .. } => "CutHole",
            FeatureOp::Transform { .. } => "Transform",
            FeatureOp::LinearPattern { .. } => "LinearPattern",
            FeatureOp::CircularPattern { .. } => "CircularPattern",
            FeatureOp::ImportedMesh { .. } => "ImportedMesh",
            FeatureOp::SculptStroke { .. } => "SculptStroke",
            FeatureOp::SubdivideMesh { .. } => "SubdivideMesh",
            FeatureOp::BooleanDifferenceMesh { .. } => "BooleanDifferenceMesh",
            FeatureOp::BooleanUnionMesh { .. } => "BooleanUnionMesh",
            FeatureOp::BooleanIntersectionMesh { .. } => "BooleanIntersectionMesh",
            FeatureOp::CutHelicalGroove { .. } => "CutHelicalGroove",
            FeatureOp::CutMetricThread { .. } => "CutMetricThread",
            FeatureOp::Mirror { .. } => "Mirror",
            FeatureOp::PrimitiveBoolean { .. } => "PrimitiveBoolean",
            _ => "Other",
        }
    }

    /// Returns a human-friendly error instructing clients to use mesh exports for non-analytical ops.
    fn non_brep_err(part_id: &str, feature_id: Option<&str>, feature_desc: &str) -> ServerError {
        let feat_ctx = match feature_id {
            Some(fid) => format!("{feature_desc}, feature_id={fid}"),
            None => feature_desc.to_string(),
        };
        ServerError::InvalidArgument(format!(
            "Part '{part_id}' contains non-analytical or mesh-based geometry ({feat_ctx}) that cannot be exported to exact B-Rep STEP. Use 'export_stl' or 'export_3mf' instead."
        ))
    }

    /// Builds a 4x4 transform matrix `T(translation_mm) * Rz(yaw) * Ry(pitch) * Rx(roll) * S(scale)`.
    fn build_matrix4(
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        scale: [f64; 3],
    ) -> mt::Matrix4 {
        let t = mt::Matrix4::from_translation(mt::Vector3::new(
            translation_mm[0],
            translation_mm[1],
            translation_mm[2],
        ));
        let rx = mt::Matrix4::from_angle_x(mt::Rad(rotation_deg[0].to_radians()));
        let ry = mt::Matrix4::from_angle_y(mt::Rad(rotation_deg[1].to_radians()));
        let rz = mt::Matrix4::from_angle_z(mt::Rad(rotation_deg[2].to_radians()));
        let s = mt::Matrix4::from_nonuniform_scale(scale[0], scale[1], scale[2]);
        t * rz * ry * rx * s
    }

    /// Applies optional primitive `position` (in m -> mm) and `rotation_deg` to a B-Rep `Solid`.
    fn apply_opt_pos_rot(
        solid: mt::Solid,
        position_m: Option<[f64; 3]>,
        rotation_deg: Option<[f64; 3]>,
    ) -> Result<mt::Solid, ServerError> {
        let pos_m = position_m.unwrap_or([0.0, 0.0, 0.0]);
        let rot = rotation_deg.unwrap_or([0.0, 0.0, 0.0]);
        if pos_m.iter().any(|v| !v.is_finite()) || rot.iter().any(|v| !v.is_finite()) {
            return Err(ServerError::InvalidArgument(
                "Feature position/rotation contains non-finite values".to_string(),
            ));
        }
        if pos_m == [0.0, 0.0, 0.0] && rot == [0.0, 0.0, 0.0] {
            return Ok(solid);
        }
        let mat = build_matrix4(
            [
                pos_m[0] * MM_PER_M,
                pos_m[1] * MM_PER_M,
                pos_m[2] * MM_PER_M,
            ],
            rot,
            [1.0, 1.0, 1.0],
        );
        Ok(mt::builder::transformed(&solid, mat))
    }

    /// Computes a right-handed orthonormal frame `(u, v, w)` with `w = dir.normalize()`.
    fn orthonormal_frame(dir: mt::Vector3) -> (mt::Vector3, mt::Vector3, mt::Vector3) {
        let w = mt::InnerSpace::normalize(dir);
        let ref_vec = if w.z.abs() < 0.9 {
            mt::Vector3::unit_z()
        } else {
            mt::Vector3::unit_x()
        };
        let u = mt::InnerSpace::normalize(ref_vec.cross(w));
        let v = mt::InnerSpace::normalize(w.cross(u));
        (u, v, w)
    }

    /// Computes `[t_min, t_max]` along `unit_dir` from `origin` and minimal AABB extent (in mm).
    fn solid_projection_and_min_span(
        solid: &mt::Solid,
        origin: mt::Point3,
        unit_dir: mt::Vector3,
    ) -> (f64, f64, f64) {
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        let mut min_pt = [f64::INFINITY; 3];
        let mut max_pt = [f64::NEG_INFINITY; 3];

        let mut visit = |p: mt::Point3| {
            let t = mt::InnerSpace::dot(p - origin, unit_dir);
            t_min = t_min.min(t);
            t_max = t_max.max(t);
            min_pt[0] = min_pt[0].min(p.x);
            min_pt[1] = min_pt[1].min(p.y);
            min_pt[2] = min_pt[2].min(p.z);
            max_pt[0] = max_pt[0].max(p.x);
            max_pt[1] = max_pt[1].max(p.y);
            max_pt[2] = max_pt[2].max(p.z);
        };

        for v in solid.vertex_iter() {
            visit(v.point());
        }
        for edge in solid.edge_iter() {
            let curve = edge.curve();
            let (t0, t1) = mt::BoundedCurve::range_tuple(&curve);
            for k in 1..=3 {
                let u = t0 + (t1 - t0) * (k as f64) / 4.0;
                visit(mt::ParametricCurve::subs(&curve, u));
            }
        }

        let span_x = (max_pt[0] - min_pt[0]).max(0.0);
        let span_y = (max_pt[1] - min_pt[1]).max(0.0);
        let span_z = (max_pt[2] - min_pt[2]).max(0.0);
        let min_dim = span_x.min(span_y).min(span_z).max(1e-3);
        (t_min, t_max, min_dim)
    }

    /// Computes the bounding box `(min, max)` of a `Solid` by sampling vertices and edge curves.
    pub(super) fn solid_aabb(solid: &mt::Solid) -> ([f64; 3], [f64; 3]) {
        let mut min_pt = [f64::INFINITY; 3];
        let mut max_pt = [f64::NEG_INFINITY; 3];
        let mut visit = |p: mt::Point3| {
            min_pt[0] = min_pt[0].min(p.x);
            min_pt[1] = min_pt[1].min(p.y);
            min_pt[2] = min_pt[2].min(p.z);
            max_pt[0] = max_pt[0].max(p.x);
            max_pt[1] = max_pt[1].max(p.y);
            max_pt[2] = max_pt[2].max(p.z);
        };
        for v in solid.vertex_iter() {
            visit(v.point());
        }
        for edge in solid.edge_iter() {
            let curve = edge.curve();
            let (t0, t1) = mt::BoundedCurve::range_tuple(&curve);
            for k in 1..=3 {
                let u = t0 + (t1 - t0) * (k as f64) / 4.0;
                visit(mt::ParametricCurve::subs(&curve, u));
            }
        }
        (min_pt, max_pt)
    }

    fn aabbs_overlap_or_touch(
        min_a: &[f64; 3],
        max_a: &[f64; 3],
        min_b: &[f64; 3],
        max_b: &[f64; 3],
        tol: f64,
    ) -> bool {
        (0..3).all(|i| max_a[i] + tol >= min_b[i] && max_b[i] + tol >= min_a[i])
    }

    fn aabbs_have_coplanar_or_tangent_boundary(
        min_a: &[f64; 3],
        max_a: &[f64; 3],
        min_b: &[f64; 3],
        max_b: &[f64; 3],
        tol: f64,
    ) -> bool {
        (0..3).any(|i| {
            (min_a[i] - min_b[i]).abs() <= tol
                || (max_a[i] - max_b[i]).abs() <= tol
                || (min_a[i] - max_b[i]).abs() <= tol
                || (max_a[i] - min_b[i]).abs() <= tol
        })
    }

    fn is_valid_boolean_output(
        a: &mt::Solid,
        b: &mt::Solid,
        out: &mt::Solid,
        is_union: bool,
        require_single_shell: bool,
    ) -> bool {
        let boundaries = out.boundaries();
        if boundaries.is_empty() || boundaries.iter().any(|sh| sh.is_empty()) {
            return false;
        }
        if require_single_shell
            && is_union
            && a.boundaries().len() == 1
            && b.boundaries().len() == 1
            && boundaries.len() != 1
        {
            return false;
        }
        true
    }

    /// Executes a B-Rep boolean (`or` when `is_union`, `difference` otherwise) in a
    /// scale-normalized coordinate frame (`max_extent = 4.0`) for `monstertruck-solid` robustness,
    /// with a microscopic centroid-scale fallback for coplanar/tangent boundary degeneracies.
    fn brep_boolean_op(
        a: &mt::Solid,
        b: &mt::Solid,
        is_union: bool,
        op_label: &str,
        ctx: BrepOpCtx<'_>,
    ) -> Result<mt::Solid, ServerError> {
        let (min_a, max_a) = solid_aabb(a);
        let (min_b, max_b) = solid_aabb(b);
        let max_extent = (0..3)
            .map(|i| (max_a[i].max(max_b[i]) - min_a[i].min(min_b[i])).max(0.0))
            .fold(0.0_f64, f64::max);
        let norm_scale = if max_extent > 1e-6 {
            4.0 / max_extent
        } else {
            1.0
        };
        let a_norm = mt::builder::transformed(a, mt::Matrix4::from_scale(norm_scale));
        let b_norm = mt::builder::transformed(b, mt::Matrix4::from_scale(norm_scale));
        let inv_scale = mt::Matrix4::from_scale(1.0 / norm_scale);

        let aabb_tol = (max_extent * 1e-3).max(1e-3);
        let coplanar_or_tangent =
            aabbs_have_coplanar_or_tangent_boundary(&min_a, &max_a, &min_b, &max_b, aabb_tol);

        let mut last_err = None;
        for tol in [0.01, 0.02, 0.005, 0.002] {
            let res = if is_union {
                monstertruck_solid::or(&a_norm, &b_norm, tol)
            } else {
                monstertruck_solid::difference(&a_norm, &b_norm, tol)
            };
            match res {
                Ok(out_norm)
                    if is_valid_boolean_output(&a_norm, &b_norm, &out_norm, is_union, false) =>
                {
                    return Ok(mt::builder::transformed(&out_norm, inv_scale));
                }
                Ok(_) => {}
                Err(e) => last_err = Some(e),
            }
        }

        // Micro-perturbation fallback around b's AABB center when coplanar/tangent faces break classic SSI.
        if aabbs_overlap_or_touch(&min_a, &max_a, &min_b, &max_b, aabb_tol) {
            let cb = mt::Vector3::new(
                0.5 * (min_b[0] + max_b[0]) * norm_scale,
                0.5 * (min_b[1] + max_b[1]) * norm_scale,
                0.5 * (min_b[2] + max_b[2]) * norm_scale,
            );
            let scale_factors: &[f64] = if is_union {
                &[0.999, 1.001, 0.998, 1.002, 0.995, 1.005]
            } else {
                &[1.001, 1.002, 1.005]
            };
            for &sf in scale_factors {
                let mat = mt::Matrix4::from_translation(cb)
                    * mt::Matrix4::from_scale(sf)
                    * mt::Matrix4::from_translation(-cb);
                let b_pert = mt::builder::transformed(&b_norm, mat);
                let require_single = sf < 1.0;
                for &tol in &[0.01, 0.005, 0.002, 0.001] {
                    let res = if is_union {
                        monstertruck_solid::or(&a_norm, &b_pert, tol)
                    } else {
                        monstertruck_solid::difference(&a_norm, &b_pert, tol)
                    };
                    match res {
                        Ok(out_norm)
                            if is_valid_boolean_output(
                                &a_norm,
                                &b_pert,
                                &out_norm,
                                is_union,
                                require_single,
                            ) =>
                        {
                            return Ok(mt::builder::transformed(&out_norm, inv_scale));
                        }
                        Ok(_) => {}
                        Err(e) => last_err = Some(e),
                    }
                }
            }

            // Flush-contact fallback for unions: nudge b slightly toward a's AABB center or along
            // principal axes so zero-overlap face-to-face features (e.g. a flange sitting at z=28) intersect.
            if is_union {
                let ca = mt::Vector3::new(
                    0.5 * (min_a[0] + max_a[0]) * norm_scale,
                    0.5 * (min_a[1] + max_a[1]) * norm_scale,
                    0.5 * (min_a[2] + max_a[2]) * norm_scale,
                );
                let diff = ca - cb;
                let dist = mt::InnerSpace::magnitude(diff);
                let mut nudge_vecs: Vec<mt::Vector3> = Vec::with_capacity(8);
                if dist > 1e-6 {
                    let dir = diff / dist;
                    nudge_vecs.push(dir * 0.002);
                    nudge_vecs.push(dir * 0.005);
                }
                for d in [
                    mt::Vector3::new(0.0, 0.0, -0.005),
                    mt::Vector3::new(0.0, 0.0, 0.005),
                    mt::Vector3::new(-0.005, 0.0, 0.0),
                    mt::Vector3::new(0.005, 0.0, 0.0),
                    mt::Vector3::new(0.0, -0.005, 0.0),
                    mt::Vector3::new(0.0, 0.005, 0.0),
                ] {
                    nudge_vecs.push(d);
                }
                for offset in nudge_vecs {
                    let b_nudged = mt::builder::translated(&b_norm, offset);
                    for &tol in &[0.002, 0.001, 0.005, 0.01] {
                        if let Ok(out_norm) = monstertruck_solid::or(&a_norm, &b_nudged, tol) {
                            if is_valid_boolean_output(&a_norm, &b_nudged, &out_norm, true, true) {
                                return Ok(mt::builder::transformed(&out_norm, inv_scale));
                            }
                        }
                    }
                }
            }
        }

        let reason = match last_err {
            Some(e) => format!("{e:?}"),
            None => "boolean produced disconnected or empty boundary shell".to_string(),
        };
        let hint = if coplanar_or_tangent {
            "B-Rep boolean failed near coplanar or tangent faces. Build the unified 2D contour with 'extrude_sketch' (without tangent primitive seams), ensure a small overlap between solids, or export via 'export_stl' / 'export_3mf'."
        } else {
            "Ensure the combined solids overlap cleanly (non-disjoint) with finite analytical geometry, or export via 'export_stl' / 'export_3mf'."
        };

        Err(ServerError::BrepBoolean {
            part_id: ctx.part_id.to_string(),
            feature_id: ctx.feature_id.map(str::to_string),
            feature_type: ctx.feature_type.to_string(),
            op_label: op_label.to_string(),
            reason,
            coplanar_or_tangent,
            hint: hint.to_string(),
        })
    }

    /// Constructs a centered B-Rep box in mm.
    fn make_brep_box(w: f64, h: f64, d: f64) -> Result<mt::Solid, ServerError> {
        if !w.is_finite() || !h.is_finite() || !d.is_finite() || w <= 0.0 || h <= 0.0 || d <= 0.0 {
            return Err(ServerError::InvalidArgument(format!(
                "Box dimensions must be positive and finite, got {w}x{h}x{d} mm"
            )));
        }
        let bbox = mt::BoundingBox::from_iter([
            mt::Point3::new(-0.5 * w, -0.5 * h, -0.5 * d),
            mt::Point3::new(0.5 * w, 0.5 * h, 0.5 * d),
        ]);
        Ok(mt::primitive::cuboid(bbox))
    }

    /// Constructs a B-Rep cylinder along Z in `[-h/2, +h/2]` (mm).
    fn make_brep_cylinder(radius: f64, height: f64) -> Result<mt::Solid, ServerError> {
        if !radius.is_finite() || !height.is_finite() || radius <= 0.0 || height <= 0.0 {
            return Err(ServerError::InvalidArgument(format!(
                "Cylinder radius and height must be positive, got r={radius}, h={height} mm"
            )));
        }
        let z0 = -0.5 * height;
        let v = mt::builder::vertex(mt::Point3::new(radius, 0.0, z0));
        let wire: mt::Wire = mt::builder::revolve(
            &v,
            mt::Point3::new(0.0, 0.0, z0),
            mt::Vector3::unit_z(),
            SweepAngle::Closed,
            4,
        );
        let base_disk = mt::builder::try_attach_plane(vec![wire]).map_err(|e| {
            ServerError::Internal(format!("Failed to attach plane to cylinder base: {e}"))
        })?;
        Ok(mt::builder::extrude(
            &base_disk,
            mt::Vector3::new(0.0, 0.0, height),
        ))
    }

    /// Constructs a B-Rep cone or frustum along Z in `[-h/2, +h/2]` (mm).
    fn make_brep_cone(
        r_bot: f64,
        r_top: f64,
        height: f64,
    ) -> Result<mt::Solid, ServerError> {
        if !height.is_finite()
            || !r_bot.is_finite()
            || !r_top.is_finite()
            || height <= 0.0
            || r_bot < 0.0
            || r_top < 0.0
            || (r_bot <= 1e-9 && r_top <= 1e-9)
        {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid cone dimensions: r_bot={r_bot}, r_top={r_top}, h={height} mm"
            )));
        }
        if (r_bot - r_top).abs() <= 1e-9 {
            return make_brep_cylinder(r_bot, height);
        }

        let h2 = 0.5 * height;
        // Ordered CW in (r, z) half-plane so revolving around +Z yields outward normals.
        let mut pts = Vec::with_capacity(4);
        pts.push(mt::Point3::new(0.0, 0.0, h2));
        if r_top > 1e-9 {
            pts.push(mt::Point3::new(r_top, 0.0, h2));
        }
        if r_bot > 1e-9 {
            pts.push(mt::Point3::new(r_bot, 0.0, -h2));
        }
        pts.push(mt::Point3::new(0.0, 0.0, -h2));

        let verts = mt::builder::vertices(pts);
        let edges: Vec<mt::Edge> = verts
            .windows(2)
            .map(|pair| mt::builder::line(&pair[0], &pair[1]))
            .collect();
        let wire = mt::Wire::from(edges);
        let shell = mt::builder::revolve_wire(
            &wire,
            mt::Point3::origin(),
            mt::Vector3::unit_z(),
            SweepAngle::Closed,
            4,
        );
        Ok(mt::Solid::new(vec![shell]))
    }

    /// Constructs a B-Rep sphere centered at the origin with radius `r` (mm).
    fn make_brep_sphere(radius: f64) -> Result<mt::Solid, ServerError> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(ServerError::InvalidArgument(format!(
                "Sphere radius must be positive, got r={radius} mm"
            )));
        }
        let v_top = mt::builder::vertex(mt::Point3::new(0.0, 0.0, radius));
        let v_eq = mt::builder::vertex(mt::Point3::new(radius, 0.0, 0.0));
        let v_bot = mt::builder::vertex(mt::Point3::new(0.0, 0.0, -radius));
        let arc_top = mt::builder::circle_arc(
            &v_top,
            &v_eq,
            mt::Point3::new(radius * FRAC_1_SQRT_2, 0.0, radius * FRAC_1_SQRT_2),
        );
        let arc_bot = mt::builder::circle_arc(
            &v_eq,
            &v_bot,
            mt::Point3::new(radius * FRAC_1_SQRT_2, 0.0, -radius * FRAC_1_SQRT_2),
        );
        let wire = mt::Wire::from(vec![arc_top, arc_bot]);
        let shell = mt::builder::revolve_wire(
            &wire,
            mt::Point3::origin(),
            mt::Vector3::unit_z(),
            SweepAngle::Closed,
            4,
        );
        Ok(mt::Solid::new(vec![shell]))
    }

    /// Builds a closed CCW regular polygon wire in XY at height `z` (mm).
    fn polygon_wire_at_z(sides: usize, radius: f64, z: f64) -> mt::Wire {
        let pts = (0..sides).map(|i| {
            let theta = (i as f64) * 2.0 * PI / (sides as f64);
            mt::Point3::new(radius * theta.cos(), radius * theta.sin(), z)
        });
        let verts = mt::builder::vertices(pts);
        let mut edges = Vec::with_capacity(sides);
        for i in 0..sides {
            edges.push(mt::builder::line(&verts[i], &verts[(i + 1) % sides]));
        }
        mt::Wire::from(edges)
    }

    /// Constructs a regular polygonal prism (optionally chamfered) along Z in `[-h/2, +h/2]` (mm).
    fn make_brep_polygon_prism(
        sides: usize,
        height: f64,
        width_across_flats: Option<f64>,
        radius: Option<f64>,
        chamfer: Option<f64>,
    ) -> Result<mt::Solid, ServerError> {
        if sides < 3 || !height.is_finite() || height <= 0.0 {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid polygon prism parameters: sides={sides}, height={height} mm"
            )));
        }
        let half_angle = PI / (sides as f64);
        let circumradius = if let Some(waf) = width_across_flats.filter(|w| w.is_finite() && *w > 1e-9)
        {
            waf / (2.0 * half_angle.cos())
        } else if let Some(r) = radius.filter(|r| r.is_finite() && *r > 1e-9) {
            r
        } else {
            return Err(ServerError::InvalidArgument(
                "Polygon prism requires positive width_across_flats or radius".to_string(),
            ));
        };

        let h2 = 0.5 * height;
        let c_val = chamfer.unwrap_or(0.0);
        if c_val > 1e-9 {
            let tan_alpha = (PI / 6.0).tan();
            let mut c_r = c_val.min(circumradius * 0.45);
            let mut c_z = c_r * tan_alpha;
            if c_z > height * 0.40 {
                c_z = height * 0.40;
                c_r = c_z / tan_alpha;
            }
            let r_cap = (circumradius - c_r).max(circumradius * 0.20);
            let w0 = polygon_wire_at_z(sides, r_cap, -h2);
            let w1 = polygon_wire_at_z(sides, circumradius, -h2 + c_z);
            let w2 = polygon_wire_at_z(sides, circumradius, h2 - c_z);
            let w3 = polygon_wire_at_z(sides, r_cap, h2);

            let mut shell = mt::builder::try_skin_wires(&[w0.clone(), w1, w2, w3.clone()])
                .map_err(|e| {
                    ServerError::Internal(format!("Failed to skin chamfered prism: {e}"))
                })?;
            let bot_face = mt::builder::try_attach_plane(vec![w0.inverse()]).map_err(|e| {
                ServerError::Internal(format!("Failed to attach prism bottom face: {e}"))
            })?;
            let top_face = mt::builder::try_attach_plane(vec![w3]).map_err(|e| {
                ServerError::Internal(format!("Failed to attach prism top face: {e}"))
            })?;
            shell.push(bot_face);
            shell.push(top_face);
            return Ok(mt::Solid::new(vec![shell]));
        }

        let wire = polygon_wire_at_z(sides, circumradius, -h2);
        let mut base: mt::Face = mt::builder::try_attach_plane(vec![wire]).map_err(|e| {
            ServerError::Internal(format!("Failed to attach prism base plane: {e}"))
        })?;
        if base.oriented_surface().normal(0.5, 0.5).z < 0.0 {
            base.invert();
        }
        Ok(mt::builder::extrude(
            &base,
            mt::Vector3::new(0.0, 0.0, height),
        ))
    }

    fn signed_area_2d(pts: &[[f64; 2]]) -> f64 {
        let mut area = 0.0;
        for i in 0..pts.len() {
            let j = (i + 1) % pts.len();
            area += pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1];
        }
        0.5 * area
    }

    /// Constructs a revolved B-Rep solid from a 2D `[r, z]` profile (in mm) around `+Z`.
    fn make_brep_revolve(profile_mm: &[[f64; 2]], angle_deg: f64) -> Result<mt::Solid, ServerError> {
        if profile_mm.len() < 3 {
            return Err(ServerError::InvalidArgument(
                "Revolve profile must contain at least 3 points".to_string(),
            ));
        }
        if !angle_deg.is_finite() || angle_deg <= 0.0 || angle_deg > 360.0 {
            return Err(ServerError::InvalidArgument(format!(
                "Revolve angle_deg must be in (0, 360], got {angle_deg}"
            )));
        }

        let mut pts: Vec<[f64; 2]> = Vec::with_capacity(profile_mm.len());
        for &[r_raw, z] in profile_mm {
            if !r_raw.is_finite() || !z.is_finite() || r_raw < -1e-6 {
                return Err(ServerError::InvalidArgument(
                    "Revolve profile contains invalid or negative radius".to_string(),
                ));
            }
            let r = if r_raw.abs() <= 1e-6 { 0.0 } else { r_raw };
            if let Some(&prev) = pts.last() {
                if (r - prev[0]).hypot(z - prev[1]) <= 1e-6 {
                    continue;
                }
            }
            pts.push([r, z]);
        }
        if pts.len() >= 2 {
            let first = pts[0];
            let last = *pts.last().unwrap();
            if (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-6 {
                pts.pop();
            }
        }
        if pts.len() < 3 || signed_area_2d(&pts).abs() <= 1e-9 {
            return Err(ServerError::InvalidArgument(
                "Revolve profile is degenerate".to_string(),
            ));
        }
        // CW in (r, z) makes plane normal +Y (forward revolve direction) and side walls outward.
        if signed_area_2d(&pts) > 0.0 {
            pts.reverse();
        }

        let is_full = (angle_deg - 360.0).abs() <= 1e-4;
        let all_off_axis = pts.iter().all(|p| p[0] > 1e-6);

        if all_off_axis {
            let verts = mt::builder::vertices(
                pts.iter().map(|&[r, z]| mt::Point3::new(r, 0.0, z)),
            );
            let n = verts.len();
            let edges: Vec<mt::Edge> = (0..n)
                .map(|i| mt::builder::line(&verts[i], &verts[(i + 1) % n]))
                .collect();
            let wire = mt::Wire::from(edges);
            let mut face: mt::Face = mt::profile::attach_plane_normalized(vec![wire]).map_err(|e| {
                ServerError::Internal(format!("Failed to attach plane to revolve profile: {e}"))
            })?;
            if face.oriented_surface().normal(0.5, 0.5).y < 0.0 {
                face.invert();
            }
            let sweep = if is_full {
                SweepAngle::Closed
            } else {
                SweepAngle::Partial(mt::Rad(angle_deg.to_radians()))
            };
            return Ok(mt::builder::revolve(
                &face,
                mt::Point3::origin(),
                mt::Vector3::unit_z(),
                sweep,
                4,
            ));
        }

        // Profile touches the Z axis: strip degenerate on-axis segments and revolve open chain.
        let n = pts.len();
        let on_axis = |p: [f64; 2]| p[0] <= 1e-6;
        let mut open_chains: Vec<Vec<[f64; 2]>> = Vec::new();
        let start_idx = (0..n).find(|&i| on_axis(pts[i]) && !on_axis(pts[(i + 1) % n]));
        let Some(s_idx) = start_idx else {
            return Err(ServerError::InvalidArgument(
                "Revolve profile has no valid off-axis boundary".to_string(),
            ));
        };

        let mut curr_chain = Vec::new();
        for step in 0..n {
            let idx = (s_idx + step) % n;
            let next_idx = (idx + 1) % n;
            let a = pts[idx];
            let b = pts[next_idx];
            if on_axis(a) && on_axis(b) {
                if !curr_chain.is_empty() {
                    open_chains.push(std::mem::take(&mut curr_chain));
                }
                continue;
            }
            if curr_chain.is_empty() {
                curr_chain.push(a);
            }
            curr_chain.push(b);
            if on_axis(b) {
                open_chains.push(std::mem::take(&mut curr_chain));
            }
        }
        if !curr_chain.is_empty() {
            open_chains.push(curr_chain);
        }
        if open_chains.len() != 1 || open_chains[0].len() < 2 {
            return Err(ServerError::InvalidArgument(
                "Revolve profile with multiple axis crossings is unsupported in B-Rep STEP export; use 'export_stl' or 'export_3mf'"
                    .to_string(),
            ));
        }

        let chain = &open_chains[0];
        let verts = mt::builder::vertices(
            chain.iter().map(|&[r, z]| mt::Point3::new(r, 0.0, z)),
        );
        let edges: Vec<mt::Edge> = verts
            .windows(2)
            .map(|pair| mt::builder::line(&pair[0], &pair[1]))
            .collect();
        let wire = mt::Wire::from(edges);

        if is_full {
            let shell = mt::builder::revolve_wire(
                &wire,
                mt::Point3::origin(),
                mt::Vector3::unit_z(),
                SweepAngle::Closed,
                4,
            );
            return Ok(mt::Solid::new(vec![shell]));
        }

        // Partial revolution touching Z axis: close start and end planar faces.
        let angle_rad = angle_deg.to_radians();
        let mut shell = mt::builder::revolve_wire(
            &wire,
            mt::Point3::origin(),
            mt::Vector3::unit_z(),
            SweepAngle::Partial(mt::Rad(angle_rad)),
            4,
        );
        let closed_verts = mt::builder::vertices(
            pts.iter().map(|&[r, z]| mt::Point3::new(r, 0.0, z)),
        );
        let m = closed_verts.len();
        let closed_edges: Vec<mt::Edge> = (0..m)
            .map(|i| mt::builder::line(&closed_verts[i], &closed_verts[(i + 1) % m]))
            .collect();
        let mut start_face: mt::Face =
            mt::profile::attach_plane_normalized(vec![mt::Wire::from(closed_edges)]).map_err(
                |e| ServerError::Internal(format!("Failed to attach revolve start cap: {e}")),
            )?;
        if start_face.oriented_surface().normal(0.5, 0.5).y > 0.0 {
            start_face.invert();
        }
        let end_face = mt::builder::rotated(
            &start_face.inverse(),
            mt::Point3::origin(),
            mt::Vector3::unit_z(),
            mt::Rad(angle_rad),
        );
        shell.push(start_face);
        shell.push(end_face);
        Ok(mt::Solid::new(vec![shell]))
    }

    /// Builds a closed 3D `Wire` on `plane` at height `w_val` from a 2D polygon with optional corner fillets.
    fn build_sketch_wire_3d(
        poly_mm: &[[f64; 2]],
        plane: &SketchPlane,
        w_val: f64,
        corner_fillet_r_mm: f64,
    ) -> Result<mt::Wire, ServerError> {
        let map_pt = |p: [f64; 2]| {
            let [x, y, z] = plane.map_point(p[0], p[1], w_val);
            mt::Point3::new(x, y, z)
        };

        let mut pts: Vec<[f64; 2]> = Vec::with_capacity(poly_mm.len());
        for &p in poly_mm {
            if !p[0].is_finite() || !p[1].is_finite() {
                return Err(ServerError::InvalidArgument(
                    "Sketch profile contains non-finite coordinates".to_string(),
                ));
            }
            if let Some(&prev) = pts.last() {
                if (p[0] - prev[0]).hypot(p[1] - prev[1]) <= 1e-9 {
                    continue;
                }
            }
            pts.push(p);
        }
        if pts.len() >= 2 {
            let first = pts[0];
            let last = *pts.last().unwrap();
            if (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-9 {
                pts.pop();
            }
        }
        if pts.len() < 3 {
            return Err(ServerError::InvalidArgument(
                "Sketch polygon must contain at least 3 distinct points".to_string(),
            ));
        }

        if corner_fillet_r_mm <= 1e-9 {
            let verts = mt::builder::vertices(pts.iter().map(|&p| map_pt(p)));
            let n = verts.len();
            let edges: Vec<mt::Edge> = (0..n)
                .map(|i| mt::builder::line(&verts[i], &verts[(i + 1) % n]))
                .collect();
            return Ok(mt::Wire::from(edges));
        }

        // Analytical corner filleting (straight segments + exact circular arcs)
        let n = pts.len();
        struct ArcCorner {
            t1: [f64; 2],
            t2: [f64; 2],
            mid: [f64; 2],
        }
        let mut corners: Vec<Option<ArcCorner>> = Vec::with_capacity(n);
        for i in 0..n {
            let p_prev = pts[(i + n - 1) % n];
            let p_curr = pts[i];
            let p_next = pts[(i + 1) % n];
            let e1 = [p_prev[0] - p_curr[0], p_prev[1] - p_curr[1]];
            let e2 = [p_next[0] - p_curr[0], p_next[1] - p_curr[1]];
            let l1 = e1[0].hypot(e1[1]);
            let l2 = e2[0].hypot(e2[1]);
            if l1 <= 1e-9 || l2 <= 1e-9 {
                return Err(ServerError::InvalidArgument(
                    "Sketch polygon contains zero-length edge".to_string(),
                ));
            }
            let u1 = [e1[0] / l1, e1[1] / l1];
            let u2 = [e2[0] / l2, e2[1] / l2];
            let theta = (u1[0] * u2[0] + u1[1] * u2[1]).clamp(-1.0, 1.0).acos();
            if (PI - theta).abs() < 1e-5 {
                corners.push(None);
                continue;
            }
            if theta < 1e-5 {
                return Err(ServerError::InvalidArgument(
                    "Cannot fillet degenerate zero-degree sketch corner".to_string(),
                ));
            }
            let half_theta = 0.5 * theta;
            let t = corner_fillet_r_mm / half_theta.tan();
            if t > 0.5 * l1 - 1e-6 || t > 0.5 * l2 - 1e-6 {
                return Err(ServerError::InvalidArgument(format!(
                    "corner_fillet_radius ({corner_fillet_r_mm:.4} mm) exceeds half adjacent edge length"
                )));
            }
            let t1 = [p_curr[0] + u1[0] * t, p_curr[1] + u1[1] * t];
            let t2 = [p_curr[0] + u2[0] * t, p_curr[1] + u2[1] * t];
            let bis = [u1[0] + u2[0], u1[1] + u2[1]];
            let b_len = bis[0].hypot(bis[1]);
            if b_len <= 1e-9 {
                corners.push(None);
                continue;
            }
            let d = corner_fillet_r_mm / half_theta.sin();
            let center = [p_curr[0] + bis[0] * d / b_len, p_curr[1] + bis[1] * d / b_len];
            let r1 = [t1[0] - center[0], t1[1] - center[1]];
            let r2 = [t2[0] - center[0], t2[1] - center[1]];
            let a1 = r1[1].atan2(r1[0]);
            let sign = if r1[0] * r2[1] - r1[1] * r2[0] >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let a_mid = a1 + 0.5 * sign * (PI - theta);
            let mid = [
                center[0] + corner_fillet_r_mm * a_mid.cos(),
                center[1] + corner_fillet_r_mm * a_mid.sin(),
            ];
            corners.push(Some(ArcCorner { t1, t2, mid }));
        }

        let mut start_verts = Vec::with_capacity(n);
        let mut end_verts = Vec::with_capacity(n);
        for i in 0..n {
            match &corners[i] {
                Some(c) => {
                    start_verts.push(mt::builder::vertex(map_pt(c.t1)));
                    end_verts.push(mt::builder::vertex(map_pt(c.t2)));
                }
                None => {
                    let v = mt::builder::vertex(map_pt(pts[i]));
                    start_verts.push(v.clone());
                    end_verts.push(v);
                }
            }
        }

        let mut edges = Vec::new();
        for i in 0..n {
            if let Some(c) = &corners[i] {
                edges.push(mt::builder::circle_arc(
                    &start_verts[i],
                    &end_verts[i],
                    map_pt(c.mid),
                ));
            }
            let next = (i + 1) % n;
            let p_a = end_verts[i].point();
            let p_b = start_verts[next].point();
            if p_a.distance(p_b) > 1e-7 {
                edges.push(mt::builder::line(&end_verts[i], &start_verts[next]));
            }
        }
        Ok(mt::Wire::from(edges))
    }

    /// Constructs an extruded B-Rep solid from a 2D sketch profile + optional holes (in mm).
    fn make_brep_extrude_sketch(
        profile_m: &[[f64; 2]],
        holes_m: &[Vec<[f64; 2]>],
        depth_m: f64,
        plane: SketchPlane,
        corner_fillet_radius_m: f64,
        centered: bool,
    ) -> Result<mt::Solid, ServerError> {
        if !depth_m.is_finite() || depth_m <= 1e-9 {
            return Err(ServerError::InvalidArgument(format!(
                "Extrusion depth must be positive, got {depth_m}"
            )));
        }
        if !corner_fillet_radius_m.is_finite() || corner_fillet_radius_m < 0.0 {
            return Err(ServerError::InvalidArgument(format!(
                "corner_fillet_radius must be non-negative, got {corner_fillet_radius_m}"
            )));
        }

        let depth_mm = depth_m * MM_PER_M;
        let fillet_mm = corner_fillet_radius_m * MM_PER_M;
        let w_bot = if centered { -0.5 * depth_mm } else { 0.0 };

        let scale_poly = |poly: &[[f64; 2]]| -> Vec<[f64; 2]> {
            poly.iter()
                .map(|p| [p[0] * MM_PER_M, p[1] * MM_PER_M])
                .collect()
        };

        let mut wires = Vec::with_capacity(1 + holes_m.len());
        wires.push(build_sketch_wire_3d(
            &scale_poly(profile_m),
            &plane,
            w_bot,
            fillet_mm,
        )?);
        for hole in holes_m {
            wires.push(build_sketch_wire_3d(&scale_poly(hole), &plane, w_bot, 0.0)?);
        }

        let [dx, dy, dz] = plane.map_dir(0.0, 0.0, depth_mm);
        let extrude_dir = mt::Vector3::new(dx, dy, dz);
        let mut base: mt::Face = mt::profile::attach_plane_normalized(wires).map_err(|e| {
            ServerError::InvalidArgument(format!("Invalid sketch profile for B-Rep extrusion: {e}"))
        })?;
        let n = base.oriented_surface().normal(0.5, 0.5);
        if n.dot(extrude_dir) < 0.0 {
            base.invert();
        }
        Ok(mt::builder::extrude(&base, extrude_dir))
    }

    /// Evaluates a standalone additive analytical `FeatureOp` into a `Solid` (in mm).
    fn build_additive_brep(part_id: &str, op: &FeatureOp) -> Result<mt::Solid, ServerError> {
        match op {
            FeatureOp::AddBox {
                width,
                height,
                depth,
                position,
                rotation_deg,
            } => {
                let s = make_brep_box(width * MM_PER_M, height * MM_PER_M, depth * MM_PER_M)?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::AddCylinder {
                radius,
                height,
                position,
                rotation_deg,
                ..
            } => {
                let s = make_brep_cylinder(radius * MM_PER_M, height * MM_PER_M)?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::AddCone {
                radius_bottom,
                radius_top,
                height,
                position,
                rotation_deg,
                ..
            } => {
                let s = make_brep_cone(
                    radius_bottom * MM_PER_M,
                    radius_top * MM_PER_M,
                    height * MM_PER_M,
                )?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::AddSphere {
                radius,
                position,
                rotation_deg,
                ..
            } => {
                let s = make_brep_sphere(radius * MM_PER_M)?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::AddPolygonPrism {
                sides,
                height,
                width_across_flats,
                radius,
                chamfer,
                position,
                rotation_deg,
            } => {
                let s = make_brep_polygon_prism(
                    *sides,
                    height * MM_PER_M,
                    width_across_flats.map(|w| w * MM_PER_M),
                    radius.map(|r| r * MM_PER_M),
                    chamfer.map(|c| c * MM_PER_M),
                )?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::AddRevolve {
                profile,
                angle_deg,
                position,
                rotation_deg,
                operation,
                ..
            } => {
                if *operation != mcp_cad_core::SketchBooleanOp::Add {
                    return Err(non_brep_err(part_id, None, "AddRevolve(cut/intersect)"));
                }
                let prof_mm: Vec<[f64; 2]> = profile
                    .iter()
                    .map(|p| [p[0] * MM_PER_M, p[1] * MM_PER_M])
                    .collect();
                let s = make_brep_revolve(&prof_mm, *angle_deg)?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::ExtrudeSketch {
                profile,
                segments,
                holes,
                hole_segments,
                depth,
                plane,
                corner_fillet_radius,
                vertex_fillets,
                centered,
                position,
                rotation_deg,
                operation,
                draft_angle_deg,
                twist_deg,
                ..
            } => {
                if !segments.is_empty()
                    || !hole_segments.is_empty()
                    || !vertex_fillets.is_empty()
                    || *operation != mcp_cad_core::SketchBooleanOp::Add
                    || draft_angle_deg.abs() > 1e-9
                    || twist_deg.abs() > 1e-9
                    || !matches!(plane, SketchPlane::Xy | SketchPlane::Xz | SketchPlane::Yz)
                {
                    return Err(non_brep_err(
                        part_id,
                        None,
                        "ExtrudeSketch (curves/cut/draft/twist/datum)",
                    ));
                }
                let s = make_brep_extrude_sketch(
                    profile,
                    holes,
                    *depth,
                    plane.clone(),
                    *corner_fillet_radius,
                    *centered,
                )?;
                apply_opt_pos_rot(s, *position, *rotation_deg)
            }
            FeatureOp::AddSpurGear { .. } => Err(non_brep_err(part_id, None, "AddSpurGear")),
            FeatureOp::AddInternalGear { .. } => Err(non_brep_err(part_id, None, "AddInternalGear")),
            FeatureOp::AddSpline { .. } => Err(non_brep_err(part_id, None, "AddSpline")),
            FeatureOp::AddWheelRim { .. } => Err(non_brep_err(part_id, None, "AddWheelRim")),
            FeatureOp::AddHelix { .. } => Err(non_brep_err(part_id, None, "AddHelix")),
            FeatureOp::AddSculptClaySphere { .. } => {
                Err(non_brep_err(part_id, None, "AddSculptClaySphere"))
            }
            FeatureOp::AddSculptBustBlank { .. } => {
                Err(non_brep_err(part_id, None, "AddSculptBustBlank"))
            }
            FeatureOp::AddCurveTube { .. } => Err(non_brep_err(part_id, None, "AddCurveTube")),
            _ => Err(non_brep_err(part_id, None, "non-additive feature")),
        }
    }

    fn is_additive_op(op: &FeatureOp) -> bool {
        matches!(
            op,
            FeatureOp::AddBox { .. }
                | FeatureOp::AddCylinder { .. }
                | FeatureOp::AddCone { .. }
                | FeatureOp::AddSphere { .. }
                | FeatureOp::AddPolygonPrism { .. }
                | FeatureOp::AddRevolve {
                    operation: mcp_cad_core::SketchBooleanOp::Add,
                    ..
                }
                | FeatureOp::ExtrudeSketch {
                    operation: mcp_cad_core::SketchBooleanOp::Add,
                    ..
                }
                | FeatureOp::AddSpurGear { .. }
                | FeatureOp::AddInternalGear { .. }
                | FeatureOp::AddSpline { .. }
                | FeatureOp::AddWheelRim { .. }
                | FeatureOp::AddHelix { .. }
                | FeatureOp::AddSculptClaySphere { .. }
                | FeatureOp::AddSculptBustBlank { .. }
                | FeatureOp::AddCurveTube { .. }
        )
    }

    /// Cuts a cylindrical hole (with optional DIN 6885 keyway) from `solid` via B-Rep `difference`.
    #[allow(clippy::too_many_arguments)]
    fn apply_cut_hole(
        solid: mt::Solid,
        center_m: [f64; 3],
        normal: [f64; 3],
        radius_m: f64,
        depth_m: f64,
        keyway_width_m: Option<f64>,
        keyway_depth_m: Option<f64>,
        ctx: BrepOpCtx<'_>,
    ) -> Result<mt::Solid, ServerError> {
        if !radius_m.is_finite()
            || !depth_m.is_finite()
            || radius_m <= 0.0
            || depth_m <= 0.0
            || center_m.iter().any(|v| !v.is_finite())
            || normal.iter().any(|v| !v.is_finite())
        {
            return Err(ServerError::InvalidArgument(
                "CutHole parameters must be positive and finite".to_string(),
            ));
        }
        let norm_v = mt::Vector3::new(normal[0], normal[1], normal[2]);
        let norm_len = mt::InnerSpace::magnitude(norm_v);
        if norm_len <= 1e-12 {
            return Err(ServerError::InvalidArgument(
                "CutHole normal must be non-zero".to_string(),
            ));
        }
        let unit_norm = norm_v / norm_len;
        let center_mm = mt::Point3::new(
            center_m[0] * MM_PER_M,
            center_m[1] * MM_PER_M,
            center_m[2] * MM_PER_M,
        );
        let radius_mm = radius_m * MM_PER_M;
        let depth_mm = depth_m * MM_PER_M;

        let (t_min, t_max, _) = solid_projection_and_min_span(&solid, center_mm, unit_norm);
        let span = (t_max - t_min).max(0.0);
        let margin = (depth_mm * 0.05).clamp(1.0, 50.0);

        let (t_high, t_low) = if span > 1e-6 && depth_mm >= span - 0.1 {
            (t_max + margin, t_min - margin)
        } else {
            let t_entry = if t_max.abs() <= 0.1 { 0.0 } else { t_max };
            let mut t_bottom = t_entry - depth_mm;
            if span > 1e-6 && (t_bottom - t_min).abs() < 0.5 {
                if depth_mm >= span * 0.95 {
                    t_bottom = t_min - margin;
                } else {
                    t_bottom = t_min + 1.0;
                }
            }
            (t_entry + margin, t_bottom)
        };

        let tool_height = (t_high - t_low).max(0.01);
        let tool_center = center_mm + unit_norm * (0.5 * (t_high + t_low));
        let drill_dir = -unit_norm;
        let (u, v, w) = orthonormal_frame(drill_dir);
        let tool_xform = mt::Matrix4::from_cols(
            u.extend(0.0),
            v.extend(0.0),
            w.extend(0.0),
            tool_center.to_homogeneous(),
        );

        let cyl_local = make_brep_cylinder(radius_mm, tool_height)?;
        let hole_tool = mt::builder::transformed(&cyl_local, tool_xform);

        let mut out = brep_boolean_op(&solid, &hole_tool, false, "CutHole", ctx)?;

        if let (Some(kw_m), Some(kd_m)) = (keyway_width_m, keyway_depth_m) {
            let kw = kw_m * MM_PER_M;
            let kd = kd_m * MM_PER_M;
            if kw > 1e-3 && kd > 1e-3 {
                let bbox = mt::BoundingBox::from_iter([
                    mt::Point3::new(-0.5 * kw, 0.0, -0.5 * tool_height),
                    mt::Point3::new(0.5 * kw, radius_mm + kd, 0.5 * tool_height),
                ]);
                let keyway_tool =
                    mt::builder::transformed(&mt::primitive::cuboid(bbox), tool_xform);
                out = brep_boolean_op(&out, &keyway_tool, false, "CutHole keyway", ctx)?;
            }
        }
        Ok(out)
    }

    fn resolve_pattern_target<'a>(
        enabled_nodes: &[&'a FeatureNode],
        current_idx: usize,
        target_id: Uuid,
    ) -> Result<&'a FeatureNode, ServerError> {
        if let Some(target) = enabled_nodes[..current_idx]
            .iter()
            .copied()
            .find(|n| n.id == target_id)
        {
            return Ok(target);
        }
        Err(ServerError::InvalidArgument(format!(
            "Pattern target feature_id '{target_id}' must reference an enabled preceding feature"
        )))
    }

    #[derive(Clone, Copy)]
    struct ZCylSpec {
        cx: f64,
        cy: f64,
        r: f64,
        z0: f64,
        z1: f64,
    }

    #[derive(Clone, Copy)]
    struct ZBoxSpec {
        x0: f64,
        x1: f64,
        y0: f64,
        y1: f64,
        z0: f64,
        z1: f64,
    }

    fn as_axis_aligned_zcyl(op: &FeatureOp) -> Option<ZCylSpec> {
        let FeatureOp::AddCylinder {
            radius,
            height,
            position,
            rotation_deg,
            ..
        } = op
        else {
            return None;
        };
        if let Some([rx, ry, _rz]) = rotation_deg {
            if rx.abs() > 1e-6 || ry.abs() > 1e-6 {
                return None;
            }
        }
        let pos = position.unwrap_or([0.0, 0.0, 0.0]);
        let r = *radius * MM_PER_M;
        let h = *height * MM_PER_M;
        let cz = pos[2] * MM_PER_M;
        Some(ZCylSpec {
            cx: pos[0] * MM_PER_M,
            cy: pos[1] * MM_PER_M,
            r,
            z0: cz - 0.5 * h,
            z1: cz + 0.5 * h,
        })
    }

    fn as_axis_aligned_zbox(op: &FeatureOp) -> Option<ZBoxSpec> {
        let FeatureOp::AddBox {
            width,
            height,
            depth,
            position,
            rotation_deg,
        } = op
        else {
            return None;
        };
        if let Some([rx, ry, rz]) = rotation_deg {
            if rx.abs() > 1e-6 || ry.abs() > 1e-6 || rz.abs() > 1e-6 {
                return None;
            }
        }
        let pos = position.unwrap_or([0.0, 0.0, 0.0]);
        let cx = pos[0] * MM_PER_M;
        let cy = pos[1] * MM_PER_M;
        let cz = pos[2] * MM_PER_M;
        let hw = 0.5 * *width * MM_PER_M;
        let hh = 0.5 * *height * MM_PER_M;
        let hd = 0.5 * *depth * MM_PER_M;
        Some(ZBoxSpec {
            x0: cx - hw,
            x1: cx + hw,
            y0: cy - hh,
            y1: cy + hh,
            z0: cz - hd,
            z1: cz + hd,
        })
    }

    /// Attempts to merge a coplanar-Z tangent `AddCylinder` + `AddBox` (+ optional second `AddCylinder`)
    /// run at the start of a DAG into a single exact analytical extruded B-Rep solid (`line` + `circle_arc`)
    /// without intermediate boolean seams or height steps.
    fn try_merge_initial_cyl_box_run(nodes: &[&FeatureNode]) -> Result<Option<(mt::Solid, usize)>, ServerError> {
        if nodes.len() < 2 {
            return Ok(None);
        }
        let (cyl1, bx, consumed_two) = match (
            as_axis_aligned_zcyl(&nodes[0].op),
            as_axis_aligned_zbox(&nodes[1].op),
        ) {
            (Some(c), Some(b)) => (c, b, 2usize),
            _ => match (
                as_axis_aligned_zbox(&nodes[0].op),
                as_axis_aligned_zcyl(&nodes[1].op),
            ) {
                (Some(b), Some(c)) => (c, b, 2usize),
                _ => return Ok(None),
            },
        };

        let tol = 1e-4;
        if (cyl1.z0 - bx.z0).abs() > tol || (cyl1.z1 - bx.z1).abs() > tol {
            return Ok(None);
        }
        // Horizontal X-bridging: box Y spans [cyl1.cy - r, cyl1.cy + r] and cyl1.cx is near bx.x0 or bx.x1
        let y_match = (bx.y0 - (cyl1.cy - cyl1.r)).abs() <= tol
            && (bx.y1 - (cyl1.cy + cyl1.r)).abs() <= tol;
        if !y_match {
            return Ok(None);
        }
        let at_left = (cyl1.cx - bx.x0).abs() <= tol;
        let at_right = (cyl1.cx - bx.x1).abs() <= tol;
        if !at_left && !at_right {
            return Ok(None);
        }

        let mut left_arc = at_left;
        let mut right_arc = at_right;
        let mut consumed = consumed_two;

        if nodes.len() >= 3 {
            if let Some(cyl2) = as_axis_aligned_zcyl(&nodes[2].op) {
                if (cyl2.z0 - bx.z0).abs() <= tol
                    && (cyl2.z1 - bx.z1).abs() <= tol
                    && (cyl2.r - cyl1.r).abs() <= tol
                    && (cyl2.cy - cyl1.cy).abs() <= tol
                {
                    if !left_arc && (cyl2.cx - bx.x0).abs() <= tol {
                        left_arc = true;
                        consumed = 3;
                    } else if !right_arc && (cyl2.cx - bx.x1).abs() <= tol {
                        right_arc = true;
                        consumed = 3;
                    }
                }
            }
        }

        let r = cyl1.r;
        let cy = cyl1.cy;
        let z0 = cyl1.z0;
        let z1 = cyl1.z1;
        let v_tl = mt::builder::vertex(mt::Point3::new(bx.x0, cy + r, z0));
        let v_bl = mt::builder::vertex(mt::Point3::new(bx.x0, cy - r, z0));
        let v_br = mt::builder::vertex(mt::Point3::new(bx.x1, cy - r, z0));
        let v_tr = mt::builder::vertex(mt::Point3::new(bx.x1, cy + r, z0));

        let mut edges = Vec::with_capacity(4);
        // Left boundary: top-left -> bottom-left
        if left_arc {
            edges.push(mt::builder::circle_arc(
                &v_tl,
                &v_bl,
                mt::Point3::new(bx.x0 - r, cy, z0),
            ));
        } else {
            edges.push(mt::builder::line(&v_tl, &v_bl));
        }
        // Bottom edge: bottom-left -> bottom-right
        edges.push(mt::builder::line(&v_bl, &v_br));
        // Right boundary: bottom-right -> top-right
        if right_arc {
            edges.push(mt::builder::circle_arc(
                &v_br,
                &v_tr,
                mt::Point3::new(bx.x1 + r, cy, z0),
            ));
        } else {
            edges.push(mt::builder::line(&v_br, &v_tr));
        }
        // Top edge: top-right -> top-left
        edges.push(mt::builder::line(&v_tr, &v_tl));

        let wire = mt::Wire::from(edges);
        let mut base: mt::Face = mt::profile::attach_plane_normalized(vec![wire]).map_err(|e| {
            ServerError::Internal(format!(
                "Failed to attach plane to merged Cylinder+Box profile: {e}"
            ))
        })?;
        let extrude_dir = mt::Vector3::new(0.0, 0.0, z1 - z0);
        if base.oriented_surface().normal(0.5, 0.5).dot(extrude_dir) < 0.0 {
            base.invert();
        }
        let solid = mt::builder::extrude(&base, extrude_dir);
        Ok(Some((solid, consumed)))
    }

    /// Translates an entire parametric `Part` DAG into an analytical B-Rep `Solid` in millimeters.
    pub fn build_brep_solid_for_part(part: &Part) -> Result<mt::Solid, ServerError> {
        let enabled: Vec<&FeatureNode> = part.dag.nodes.iter().filter(|n| n.enabled).collect();
        if enabled.is_empty() {
            if !part.mesh().vertices.is_empty() {
                return Err(non_brep_err(&part.id, None, "ImportedMesh / raw triangle mesh"));
            }
            return Err(ServerError::InvalidArgument(format!(
                "Part '{}' has no enabled geometry features to export.",
                part.id
            )));
        }

        let mut current: Option<mt::Solid> = None;
        let mut start_idx = 0usize;
        if let Some((merged_solid, consumed)) = try_merge_initial_cyl_box_run(&enabled)? {
            current = Some(merged_solid);
            start_idx = consumed;
        }

        for (idx, node) in enabled.iter().enumerate().skip(start_idx) {
            let node_id_str = node.id.to_string();
            let feat_type = feature_op_type_name(&node.op);
            let ctx = BrepOpCtx {
                part_id: &part.id,
                feature_id: Some(&node_id_str),
                feature_type: feat_type,
            };

            if is_additive_op(&node.op) {
                let prim = build_additive_brep(&part.id, &node.op)?;
                current = match current {
                    None => Some(prim),
                    Some(existing) => {
                        let label = format!("union on feature '{}'", node.name);
                        let merged = brep_boolean_op(&existing, &prim, true, &label, ctx)?;
                        Some(merged)
                    }
                };
                continue;
            }

            match &node.op {
                FeatureOp::CutHole {
                    center,
                    normal,
                    radius,
                    depth,
                    keyway_width,
                    keyway_depth,
                } => {
                    let solid = current.ok_or_else(|| {
                        ServerError::InvalidArgument("Cannot cut hole in empty solid".to_string())
                    })?;
                    current = Some(apply_cut_hole(
                        solid,
                        *center,
                        *normal,
                        *radius,
                        *depth,
                        *keyway_width,
                        *keyway_depth,
                        ctx,
                    )?);
                }
                FeatureOp::Transform {
                    translation,
                    rotation_deg,
                    scale,
                } => {
                    let solid = current.ok_or_else(|| {
                        ServerError::InvalidArgument("Cannot transform empty solid".to_string())
                    })?;
                    if scale.iter().any(|s| !s.is_finite() || *s <= 0.0)
                        || translation.iter().any(|t| !t.is_finite())
                        || rotation_deg.iter().any(|r| !r.is_finite())
                    {
                        return Err(ServerError::InvalidArgument(
                            "Transform requires finite translation/rotation and strictly positive scale components"
                                .to_string(),
                        ));
                    }
                    let mat = build_matrix4(
                        [
                            translation[0] * MM_PER_M,
                            translation[1] * MM_PER_M,
                            translation[2] * MM_PER_M,
                        ],
                        *rotation_deg,
                        *scale,
                    );
                    current = Some(mt::builder::transformed(&solid, mat));
                }
                FeatureOp::LinearPattern {
                    direction,
                    count,
                    spacing,
                    direction_2,
                    count_2,
                    spacing_2,
                    feature_id,
                } => {
                    let mut solid = current.ok_or_else(|| {
                        ServerError::InvalidArgument("Cannot pattern empty solid".to_string())
                    })?;
                    if *count < 2 || !spacing.is_finite() || *spacing <= 1e-12 {
                        return Err(ServerError::InvalidArgument(
                            "Invalid LinearPattern count/spacing".to_string(),
                        ));
                    }
                    let d1_raw = mt::Vector3::new(direction[0], direction[1], direction[2]);
                    if mt::InnerSpace::magnitude(d1_raw) <= 1e-12 {
                        return Err(ServerError::InvalidArgument(
                            "LinearPattern direction cannot be zero".to_string(),
                        ));
                    }
                    let u1 = mt::InnerSpace::normalize(d1_raw);
                    let (u2, c2, s2) = match (direction_2, count_2, spacing_2) {
                        (None, None, None) => (mt::Vector3::new(0.0, 0.0, 0.0), 1usize, 0.0),
                        (Some(d2), Some(n2), Some(sp2))
                            if *n2 >= 2 && sp2.is_finite() && *sp2 > 1e-12 =>
                        {
                            let d2_v = mt::Vector3::new(d2[0], d2[1], d2[2]);
                            if mt::InnerSpace::magnitude(d2_v) <= 1e-12 {
                                return Err(ServerError::InvalidArgument(
                                    "LinearPattern direction_2 cannot be zero".to_string(),
                                ));
                            }
                            (mt::InnerSpace::normalize(d2_v), *n2, *sp2)
                        }
                        _ => {
                            return Err(ServerError::InvalidArgument(
                                "Invalid LinearPattern 2D grid parameters".to_string(),
                            ));
                        }
                    };

                    if let Some(tid) = feature_id {
                        let target = resolve_pattern_target(&enabled, idx, *tid)?;
                        match &target.op {
                            FeatureOp::CutHole {
                                center,
                                normal,
                                radius,
                                depth,
                                keyway_width,
                                keyway_depth,
                            } => {
                                for j in 0..c2 {
                                    for i in 0..*count {
                                        if i == 0 && j == 0 {
                                            continue;
                                        }
                                        let off = u1 * ((i as f64) * spacing)
                                            + u2 * ((j as f64) * s2);
                                        let nc = [
                                            center[0] + off.x,
                                            center[1] + off.y,
                                            center[2] + off.z,
                                        ];
                                        solid = apply_cut_hole(
                                            solid,
                                            nc,
                                            *normal,
                                            *radius,
                                            *depth,
                                            *keyway_width,
                                            *keyway_depth,
                                            ctx,
                                        )?;
                                    }
                                }
                            }
                            op if is_additive_op(op) => {
                                let base = build_additive_brep(&part.id, op)?;
                                for j in 0..c2 {
                                    for i in 0..*count {
                                        if i == 0 && j == 0 {
                                            continue;
                                        }
                                        let off_mm = (u1 * ((i as f64) * spacing)
                                            + u2 * ((j as f64) * s2))
                                            * MM_PER_M;
                                        let copy = mt::builder::translated(&base, off_mm);
                                        solid = brep_boolean_op(
                                            &solid,
                                            &copy,
                                            true,
                                            "LinearPattern union",
                                            ctx,
                                        )?;
                                    }
                                }
                            }
                            _ => {
                                return Err(non_brep_err(
                                    &part.id,
                                    Some(&node_id_str),
                                    "LinearPattern target",
                                ))
                            }
                        }
                    } else {
                        let base = solid.clone();
                        for j in 0..c2 {
                            for i in 0..*count {
                                if i == 0 && j == 0 {
                                    continue;
                                }
                                let off_mm = (u1 * ((i as f64) * spacing)
                                    + u2 * ((j as f64) * s2))
                                    * MM_PER_M;
                                let copy = mt::builder::translated(&base, off_mm);
                                solid = brep_boolean_op(
                                    &solid,
                                    &copy,
                                    true,
                                    "LinearPattern union",
                                    ctx,
                                )?;
                            }
                        }
                    }
                    current = Some(solid);
                }
                FeatureOp::CircularPattern {
                    axis_origin,
                    axis_direction,
                    count,
                    total_angle_deg,
                    feature_id,
                } => {
                    let mut solid = current.ok_or_else(|| {
                        ServerError::InvalidArgument("Cannot pattern empty solid".to_string())
                    })?;
                    if *count < 2
                        || !total_angle_deg.is_finite()
                        || total_angle_deg.abs() <= 1e-9
                        || total_angle_deg.abs() > 360.0 + 1e-6
                    {
                        return Err(ServerError::InvalidArgument(
                            "Invalid CircularPattern parameters".to_string(),
                        ));
                    }
                    let ax_raw = mt::Vector3::new(
                        axis_direction[0],
                        axis_direction[1],
                        axis_direction[2],
                    );
                    if mt::InnerSpace::magnitude(ax_raw) <= 1e-12 {
                        return Err(ServerError::InvalidArgument(
                            "CircularPattern axis_direction cannot be zero".to_string(),
                        ));
                    }
                    let ax = mt::InnerSpace::normalize(ax_raw);
                    let origin_mm = mt::Point3::new(
                        axis_origin[0] * MM_PER_M,
                        axis_origin[1] * MM_PER_M,
                        axis_origin[2] * MM_PER_M,
                    );
                    let full = (total_angle_deg.abs() - 360.0).abs() <= 1e-6;
                    let step_deg = if full {
                        total_angle_deg / (*count as f64)
                    } else {
                        total_angle_deg / ((*count - 1) as f64)
                    };

                    if let Some(tid) = feature_id {
                        let target = resolve_pattern_target(&enabled, idx, *tid)?;
                        match &target.op {
                            FeatureOp::CutHole {
                                center,
                                normal,
                                radius,
                                depth,
                                keyway_width,
                                keyway_depth,
                            } => {
                                let orig_m =
                                    mt::Point3::new(axis_origin[0], axis_origin[1], axis_origin[2]);
                                for k in 1..*count {
                                    let ang = mt::Rad(((k as f64) * step_deg).to_radians());
                                    let rot = mt::Matrix3::from_axis_angle(ax, ang);
                                    let c_rel = mt::Point3::new(center[0], center[1], center[2])
                                        - orig_m;
                                    let nc = orig_m + rot * c_rel;
                                    let nn = rot * mt::Vector3::new(normal[0], normal[1], normal[2]);
                                    solid = apply_cut_hole(
                                        solid,
                                        [nc.x, nc.y, nc.z],
                                        [nn.x, nn.y, nn.z],
                                        *radius,
                                        *depth,
                                        *keyway_width,
                                        *keyway_depth,
                                        ctx,
                                    )?;
                                }
                            }
                            op if is_additive_op(op) => {
                                let base = build_additive_brep(&part.id, op)?;
                                for k in 1..*count {
                                    let ang = mt::Rad(((k as f64) * step_deg).to_radians());
                                    let copy = mt::builder::rotated(&base, origin_mm, ax, ang);
                                    solid = brep_boolean_op(
                                        &solid,
                                        &copy,
                                        true,
                                        "CircularPattern union",
                                        ctx,
                                    )?;
                                }
                            }
                            _ => {
                                return Err(non_brep_err(
                                    &part.id,
                                    Some(&node_id_str),
                                    "CircularPattern target",
                                ))
                            }
                        }
                    } else {
                        let base = solid.clone();
                        for k in 1..*count {
                            let ang = mt::Rad(((k as f64) * step_deg).to_radians());
                            let copy = mt::builder::rotated(&base, origin_mm, ax, ang);
                            solid = brep_boolean_op(
                                &solid,
                                &copy,
                                true,
                                "CircularPattern union",
                                ctx,
                            )?;
                        }
                    }
                    current = Some(solid);
                }
                FeatureOp::ImportedMesh { .. } => {
                    return Err(non_brep_err(&part.id, Some(&node_id_str), "ImportedMesh"))
                }
                FeatureOp::SculptStroke { .. } => {
                    return Err(non_brep_err(&part.id, Some(&node_id_str), "SculptStroke"))
                }
                FeatureOp::SubdivideMesh { .. } => {
                    return Err(non_brep_err(&part.id, Some(&node_id_str), "SubdivideMesh"))
                }
                FeatureOp::BooleanDifferenceMesh { .. } => {
                    return Err(non_brep_err(
                        &part.id,
                        Some(&node_id_str),
                        "BooleanDifferenceMesh",
                    ))
                }
                FeatureOp::BooleanUnionMesh { .. } => {
                    return Err(non_brep_err(&part.id, Some(&node_id_str), "BooleanUnionMesh"))
                }
                FeatureOp::BooleanIntersectionMesh { .. } => {
                    return Err(non_brep_err(
                        &part.id,
                        Some(&node_id_str),
                        "BooleanIntersectionMesh",
                    ))
                }
                FeatureOp::CutHelicalGroove { .. } | FeatureOp::CutMetricThread { .. } => {
                    return Err(non_brep_err(
                        &part.id,
                        Some(&node_id_str),
                        "CutHelicalGroove",
                    ))
                }
                FeatureOp::PrimitiveBoolean { inner, operation } => {
                    if is_additive_op(inner) && *operation == mcp_cad_core::SketchBooleanOp::Add {
                        let prim = build_additive_brep(&part.id, inner)?;
                        current = match current {
                            None => Some(prim),
                            Some(existing) => {
                                let label = format!("union on feature '{}'", node.name);
                                Some(brep_boolean_op(&existing, &prim, true, &label, ctx)?)
                            }
                        };
                    } else if is_additive_op(inner)
                        && *operation == mcp_cad_core::SketchBooleanOp::Cut
                    {
                        let existing = current.ok_or_else(|| {
                            ServerError::InvalidArgument(
                                "Cannot cut primitive from empty solid".to_string(),
                            )
                        })?;
                        let tool = build_additive_brep(&part.id, inner)?;
                        let label = format!("cut on feature '{}'", node.name);
                        current = Some(brep_boolean_op(&existing, &tool, false, &label, ctx)?);
                    } else {
                        return Err(non_brep_err(
                            &part.id,
                            Some(&node_id_str),
                            "PrimitiveBoolean(intersect/non-brep)",
                        ));
                    }
                }
                FeatureOp::ExtrudeSketch {
                    profile,
                    segments,
                    holes,
                    hole_segments,
                    depth,
                    plane,
                    corner_fillet_radius,
                    vertex_fillets,
                    centered,
                    position,
                    rotation_deg,
                    operation,
                    draft_angle_deg,
                    twist_deg,
                    through_all,
                } => {
                    if *operation == mcp_cad_core::SketchBooleanOp::Cut
                        && segments.is_empty()
                        && hole_segments.is_empty()
                        && vertex_fillets.is_empty()
                        && draft_angle_deg.abs() <= 1e-9
                        && twist_deg.abs() <= 1e-9
                        && !*through_all
                        && matches!(plane, SketchPlane::Xy | SketchPlane::Xz | SketchPlane::Yz)
                    {
                        let existing = current.ok_or_else(|| {
                            ServerError::InvalidArgument(
                                "Cannot cut sketch from empty solid".to_string(),
                            )
                        })?;
                        let s = make_brep_extrude_sketch(
                            profile,
                            holes,
                            *depth,
                            plane.clone(),
                            *corner_fillet_radius,
                            *centered,
                        )?;
                        let tool = apply_opt_pos_rot(s, *position, *rotation_deg)?;
                        let label = format!("cut on feature '{}'", node.name);
                        current = Some(brep_boolean_op(&existing, &tool, false, &label, ctx)?);
                    } else {
                        return Err(non_brep_err(
                            &part.id,
                            Some(&node_id_str),
                            "ExtrudeSketch (curves/cut/draft/twist/datum)",
                        ));
                    }
                }
                FeatureOp::AddRevolve { .. } => {
                    return Err(non_brep_err(
                        &part.id,
                        Some(&node_id_str),
                        "AddRevolve(cut/intersect)",
                    ));
                }
                FeatureOp::Mirror { .. } => {
                    return Err(non_brep_err(&part.id, Some(&node_id_str), "Mirror"))
                }
                _ => return Err(non_brep_err(&part.id, Some(&node_id_str), feat_type)),
            }
        }

        current.ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Part '{}' produced no B-Rep solid from its feature tree",
                part.id
            ))
        })
    }

    /// Builds a faceted B-Rep `Solid` (triangulated planar faces, in mm) from a part's triangle mesh.
    pub(super) fn build_faceted_brep_solid_from_mesh(part: &Part) -> Result<mt::Solid, ServerError> {
        let mesh = super::resolve_part_mesh(part)?;
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ServerError::InvalidArgument(format!(
                "Part '{}' has an empty mesh and cannot be exported as faceted B-Rep STEP",
                part.id
            )));
        }

        // Weld vertices within 1e-6 m (1e-3 mm) in millimeter space.
        const WELD_TOL_MM: f64 = 1e-3;
        const WELD_TOL_SQ_MM: f64 = WELD_TOL_MM * WELD_TOL_MM;
        let inv_cell = 1.0 / WELD_TOL_MM;

        let mut spatial: std::collections::HashMap<(i64, i64, i64), Vec<usize>> =
            std::collections::HashMap::with_capacity(mesh.vertices.len());
        let mut welded_pts: Vec<mt::Point3> = Vec::with_capacity(mesh.vertices.len());
        let mut welded_verts: Vec<mt::Vertex> = Vec::with_capacity(mesh.vertices.len());
        let mut orig_to_welded: Vec<usize> = Vec::with_capacity(mesh.vertices.len());

        for (v_idx, v) in mesh.vertices.iter().enumerate() {
            if v.position.iter().any(|c| !c.is_finite()) {
                return Err(ServerError::InvalidArgument(format!(
                    "Part '{}' mesh vertex {v_idx} contains non-finite coordinates",
                    part.id
                )));
            }
            let p_mm = mt::Point3::new(
                v.position[0] * MM_PER_M,
                v.position[1] * MM_PER_M,
                v.position[2] * MM_PER_M,
            );
            let gx = (p_mm.x * inv_cell).round() as i64;
            let gy = (p_mm.y * inv_cell).round() as i64;
            let gz = (p_mm.z * inv_cell).round() as i64;

            let mut found = None;
            'neighbor: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(bucket) = spatial.get(&(gx + dx, gy + dy, gz + dz)) {
                            for &cand in bucket {
                                if p_mm.distance2(welded_pts[cand]) <= WELD_TOL_SQ_MM {
                                    found = Some(cand);
                                    break 'neighbor;
                                }
                            }
                        }
                    }
                }
            }

            let w_idx = match found {
                Some(idx) => idx,
                None => {
                    let idx = welded_pts.len();
                    welded_pts.push(p_mm);
                    welded_verts.push(mt::builder::vertex(p_mm));
                    spatial.entry((gx, gy, gz)).or_default().push(idx);
                    idx
                }
            };
            orig_to_welded.push(w_idx);
        }

        let mut edge_cache: std::collections::HashMap<(usize, usize), mt::Edge> =
            std::collections::HashMap::with_capacity(mesh.indices.len() * 2);
        let mut get_directed_edge = |u: usize, v: usize| -> mt::Edge {
            let key = if u < v { (u, v) } else { (v, u) };
            let canonical = edge_cache
                .entry(key)
                .or_insert_with(|| mt::builder::line(&welded_verts[key.0], &welded_verts[key.1]));
            if u < v {
                canonical.clone()
            } else {
                canonical.inverse()
            }
        };

        let mut shell = mt::Shell::new();
        for (tri_idx, tri) in mesh.indices.iter().enumerate() {
            let i0 = tri[0] as usize;
            let i1 = tri[1] as usize;
            let i2 = tri[2] as usize;
            if i0 >= orig_to_welded.len()
                || i1 >= orig_to_welded.len()
                || i2 >= orig_to_welded.len()
            {
                return Err(ServerError::InvalidArgument(format!(
                    "Part '{}' mesh triangle {tri_idx} has out-of-bounds vertex index",
                    part.id
                )));
            }
            let a = orig_to_welded[i0];
            let b = orig_to_welded[i1];
            let c = orig_to_welded[i2];
            if a == b || b == c || c == a {
                continue;
            }

            let p0 = welded_pts[a];
            let p1 = welded_pts[b];
            let p2 = welded_pts[c];
            let e_ab = p1 - p0;
            let e_bc = p2 - p1;
            let e_ca = p0 - p2;
            let max_edge = mt::InnerSpace::magnitude(e_ab)
                .max(mt::InnerSpace::magnitude(e_bc))
                .max(mt::InnerSpace::magnitude(e_ca));
            let tri_normal = e_ab.cross(p2 - p0);
            let area2 = mt::InnerSpace::magnitude(tri_normal);
            if !area2.is_finite() || area2 <= 1e-12 || area2 <= 1e-10 * max_edge {
                continue;
            }

            let wire = mt::Wire::from(vec![
                get_directed_edge(a, b),
                get_directed_edge(b, c),
                get_directed_edge(c, a),
            ]);
            let mut face: mt::Face =
                mt::profile::attach_plane_normalized(vec![wire]).map_err(|e| {
                    ServerError::InvalidArgument(format!(
                        "Failed to construct planar faceted face on part '{}' triangle {tri_idx}: {e}",
                        part.id
                    ))
                })?;
            if face.oriented_surface().normal(0.5, 0.5).dot(tri_normal) < 0.0 {
                face.invert();
            }
            shell.push(face);
        }

        if shell.is_empty() {
            return Err(ServerError::InvalidArgument(format!(
                "Part '{}' mesh produced no valid non-degenerate faces for faceted B-Rep STEP export",
                part.id
            )));
        }

        let shells = shell.connected_components();
        if shells.is_empty() {
            return Err(ServerError::InvalidArgument(format!(
                "Part '{}' mesh produced no connected shells for faceted B-Rep STEP export",
                part.id
            )));
        }
        let solid = mt::Solid::try_new(shells).map_err(|e| {
            ServerError::InvalidArgument(format!(
                "Part '{}' mesh cannot form a closed manifold faceted B-Rep solid: {e}",
                part.id
            ))
        })?;
        let _ = solid.compress();
        Ok(solid)
    }
}

#[cfg(feature = "step-export")]
use step_brep::{build_brep_solid_for_part, build_faceted_brep_solid_from_mesh};

// ============================================================================
// 2. Pure-Rust PKZIP Writer + 3MF Export (`export_3mf`)
// ============================================================================

/// Writes a valid PKZIP archive containing `entries` using `crc32fast` and `flate2` Deflate.
fn write_zip_entries(entries: &[(&str, &[u8])]) -> Result<Vec<u8>, ServerError> {
    struct CentralRecord<'a> {
        name: &'a str,
        crc32: u32,
        compressed_size: u32,
        uncompressed_size: u32,
        method: u16,
        local_offset: u32,
    }

    let mut out = Vec::new();
    let mut records = Vec::with_capacity(entries.len());

    // DOS fixed timestamp: 2025-01-01 00:00:00
    let dos_time: u16 = 0;
    let dos_date: u16 = 0x5A21;
    let flags: u16 = 0x0800; // UTF-8 filename flag

    for &(name, raw) in entries {
        let mut hasher = Crc32Hasher::new();
        hasher.update(raw);
        let crc32 = hasher.finalize();

        let mut encoder = DeflateEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(raw)?;
        let deflated = encoder.finish()?;

        let (method, payload): (u16, &[u8]) = if deflated.len() < raw.len() {
            (8, &deflated)
        } else {
            (0, raw)
        };

        let local_offset = u32::try_from(out.len()).map_err(|_| {
            ServerError::InvalidArgument("3MF archive exceeds 4 GiB ZIP32 limit".to_string())
        })?;
        let compressed_size = u32::try_from(payload.len()).map_err(|_| {
            ServerError::InvalidArgument("3MF entry exceeds 4 GiB ZIP32 limit".to_string())
        })?;
        let uncompressed_size = u32::try_from(raw.len()).map_err(|_| {
            ServerError::InvalidArgument("3MF entry exceeds 4 GiB ZIP32 limit".to_string())
        })?;
        let name_bytes = name.as_bytes();
        let name_len = u16::try_from(name_bytes.len()).map_err(|_| {
            ServerError::InvalidArgument("ZIP entry filename too long".to_string())
        })?;

        // Local File Header (30 bytes + name)
        out.extend_from_slice(&0x0403_4B50_u32.to_le_bytes());
        out.extend_from_slice(&20_u16.to_le_bytes()); // version needed
        out.extend_from_slice(&flags.to_le_bytes());
        out.extend_from_slice(&method.to_le_bytes());
        out.extend_from_slice(&dos_time.to_le_bytes());
        out.extend_from_slice(&dos_date.to_le_bytes());
        out.extend_from_slice(&crc32.to_le_bytes());
        out.extend_from_slice(&compressed_size.to_le_bytes());
        out.extend_from_slice(&uncompressed_size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0_u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_bytes);
        out.extend_from_slice(payload);

        records.push(CentralRecord {
            name,
            crc32,
            compressed_size,
            uncompressed_size,
            method,
            local_offset,
        });
    }

    let cd_offset = u32::try_from(out.len()).map_err(|_| {
        ServerError::InvalidArgument("3MF archive exceeds 4 GiB ZIP32 limit".to_string())
    })?;

    for rec in &records {
        let name_bytes = rec.name.as_bytes();
        let name_len = name_bytes.len() as u16;
        // Central Directory Header (46 bytes + name)
        out.extend_from_slice(&0x0201_4B50_u32.to_le_bytes());
        out.extend_from_slice(&20_u16.to_le_bytes()); // version made by
        out.extend_from_slice(&20_u16.to_le_bytes()); // version needed
        out.extend_from_slice(&flags.to_le_bytes());
        out.extend_from_slice(&rec.method.to_le_bytes());
        out.extend_from_slice(&dos_time.to_le_bytes());
        out.extend_from_slice(&dos_date.to_le_bytes());
        out.extend_from_slice(&rec.crc32.to_le_bytes());
        out.extend_from_slice(&rec.compressed_size.to_le_bytes());
        out.extend_from_slice(&rec.uncompressed_size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0_u16.to_le_bytes()); // extra len
        out.extend_from_slice(&0_u16.to_le_bytes()); // comment len
        out.extend_from_slice(&0_u16.to_le_bytes()); // disk start
        out.extend_from_slice(&0_u16.to_le_bytes()); // internal attrs
        out.extend_from_slice(&0_u32.to_le_bytes()); // external attrs
        out.extend_from_slice(&rec.local_offset.to_le_bytes());
        out.extend_from_slice(name_bytes);
    }

    let cd_size = (out.len() as u32).saturating_sub(cd_offset);
    let entry_count = u16::try_from(records.len()).map_err(|_| {
        ServerError::InvalidArgument("Too many entries for ZIP32 archive".to_string())
    })?;

    // End of Central Directory (22 bytes)
    out.extend_from_slice(&0x0605_4B50_u32.to_le_bytes());
    out.extend_from_slice(&0_u16.to_le_bytes()); // disk number
    out.extend_from_slice(&0_u16.to_le_bytes()); // cd start disk
    out.extend_from_slice(&entry_count.to_le_bytes());
    out.extend_from_slice(&entry_count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0_u16.to_le_bytes()); // comment len

    Ok(out)
}

/// Escapes XML special characters for safe attribute/element interpolation.
fn escape_xml(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

/// Formats a millimeter coordinate cleanly without trailing zeros.
fn format_mm_coord(val_m: f64) -> String {
    let mm = val_m * MM_PER_M;
    let rounded = (mm * 1e6).round() / 1e6;
    let clean = if rounded.abs() < 1e-12 { 0.0 } else { rounded };
    format!("{clean}")
}

/// Exports one or more CAD parts as a 3MF (`.3mf` OPC ZIP container) in millimeters (`mm`).
pub fn export_3mf(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let (raw_path, resolved_path) = parse_filepath_arg(args)?;
    let parts = resolve_part_selection(args, state, true)?;

    let mut meshes = Vec::with_capacity(parts.len());
    for part in &parts {
        meshes.push(resolve_part_mesh(part)?);
    }

    // Deduplicate base materials by (material name, 3MF displaycolor)
    let mut mat_indices: HashMap<(&str, String), usize> = HashMap::new();
    let mut mat_entries: Vec<(&str, String)> = Vec::new();
    let mut part_mat_idx = Vec::with_capacity(parts.len());
    for part in &parts {
        let mname = part.material.name.as_str();
        let hex = rgba_to_3mf_hex(part_effective_rgba(part));
        let key = (mname, hex.clone());
        let idx = if let Some(&existing) = mat_indices.get(&key) {
            existing
        } else {
            let new_idx = mat_entries.len();
            mat_entries.push((mname, hex));
            mat_indices.insert(key, new_idx);
            new_idx
        };
        part_mat_idx.push(idx);
    }

    let mut model_xml = String::with_capacity(4096);
    model_xml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    model_xml.push_str(
        "<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n",
    );
    model_xml.push_str("  <metadata name=\"Application\">MCP-CAD Engine</metadata>\n");
    model_xml.push_str("  <resources>\n");
    model_xml.push_str("    <basematerials id=\"1\">\n");
    for (mname, hex) in &mat_entries {
        model_xml.push_str(&format!(
            "      <base name=\"{}\" displaycolor=\"{}\" />\n",
            escape_xml(mname),
            hex
        ));
    }
    model_xml.push_str("    </basematerials>\n");

    let mut total_triangles = 0usize;
    let mut object_ids = Vec::with_capacity(parts.len());
    for (i, (part, mesh)) in parts.iter().zip(meshes.iter()).enumerate() {
        let obj_id = i + 2; // id="1" is reserved for <basematerials>
        object_ids.push(obj_id);
        let pindex = part_mat_idx[i];
        let obj_name = if part.name.trim().is_empty() {
            part.id.as_str()
        } else {
            part.name.as_str()
        };
        model_xml.push_str(&format!(
            "    <object id=\"{obj_id}\" name=\"{}\" type=\"model\" pid=\"1\" pindex=\"{pindex}\">\n",
            escape_xml(obj_name)
        ));
        model_xml.push_str("      <mesh>\n        <vertices>\n");
        for v in &mesh.vertices {
            model_xml.push_str(&format!(
                "          <vertex x=\"{}\" y=\"{}\" z=\"{}\" />\n",
                format_mm_coord(v.position[0]),
                format_mm_coord(v.position[1]),
                format_mm_coord(v.position[2]),
            ));
        }
        model_xml.push_str("        </vertices>\n        <triangles>\n");
        for tri in &mesh.indices {
            model_xml.push_str(&format!(
                "          <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\" />\n",
                tri[0], tri[1], tri[2]
            ));
        }
        total_triangles += mesh.indices.len();
        model_xml.push_str("        </triangles>\n      </mesh>\n    </object>\n");
    }
    model_xml.push_str("  </resources>\n  <build>\n");
    for obj_id in object_ids {
        model_xml.push_str(&format!("    <item objectid=\"{obj_id}\" />\n"));
    }
    model_xml.push_str("  </build>\n</model>\n");

    let content_types_xml = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n\
  <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\" />\n\
  <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\" />\n\
</Types>\n";

    let rels_xml = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n\
  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\" />\n\
</Relationships>\n";

    let zip_bytes = write_zip_entries(&[
        ("[Content_Types].xml", content_types_xml.as_bytes()),
        ("_rels/.rels", rels_xml.as_bytes()),
        ("3D/3dmodel.model", model_xml.as_bytes()),
    ])?;

    ensure_parent_dir(&resolved_path)?;
    std::fs::write(&resolved_path, &zip_bytes)?;

    let part_ids: Vec<&str> = parts.iter().map(|p| p.id.as_str()).collect();
    Ok(json!({
        "status": "exported",
        "format": "3MF",
        "filepath": raw_path,
        "file_path": raw_path,
        "file_size_bytes": zip_bytes.len(),
        "parts_exported": parts.len(),
        "part_ids": part_ids,
        "triangles_count": total_triangles,
        "unit": "mm"
    }))
}

// ============================================================================
// 3. Pure-Rust glTF 2.0 Binary Export (`export_glb`)
// ============================================================================

/// Exports one or more CAD parts as a glTF 2.0 binary (`.glb`) asset with PBR materials.
pub fn export_glb(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let (raw_path, resolved_path) = parse_filepath_arg(args)?;

    let (glb_unit_str, unit_scale) = match parse_opt_str_strict(args, "glb_unit")? {
        None => ("m", 1.0_f64),
        Some(s) => match s.trim().to_ascii_lowercase().as_str() {
            "m" | "meter" | "meters" | "metre" | "metres" => ("m", 1.0_f64),
            "mm" | "millimeter" | "millimeters" | "millimetre" | "millimetres" => ("mm", MM_PER_M),
            other => {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'glb_unit' '{other}'. Supported values are 'm' and 'mm'."
                )));
            }
        },
    };

    let parts = resolve_part_selection(args, state, true)?;
    let mut meshes = Vec::with_capacity(parts.len());
    for part in &parts {
        meshes.push(resolve_part_mesh(part)?);
    }

    let mut bin_buf: Vec<u8> = Vec::new();
    let mut buffer_views = Vec::new();
    let mut accessors = Vec::new();
    let mut gltf_meshes = Vec::new();
    let mut gltf_nodes = Vec::new();
    let mut gltf_materials = Vec::new();
    let mut mat_map: HashMap<(&str, String), usize> = HashMap::new();
    let mut total_triangles = 0usize;

    for (idx, (part, mesh)) in parts.iter().zip(meshes.iter()).enumerate() {
        // Material (deduplicated by material name + effective display color)
        let mname = part.material.name.as_str();
        let style = part_effective_pbr_style(part);
        let color_key = part_effective_color_hex(part);
        let mat_key = (mname, color_key);
        let mat_idx = if let Some(&existing) = mat_map.get(&mat_key) {
            existing
        } else {
            let new_idx = gltf_materials.len();
            let mat_display_name = if part.color.is_some() {
                format!("{mname} ({})", mat_key.1)
            } else {
                mname.to_string()
            };
            let mut mat_obj = json!({
                "name": mat_display_name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": style.rgba,
                    "metallicFactor": style.metallic,
                    "roughnessFactor": style.roughness
                }
            });
            if style.rgba[3] < 0.999 {
                if let Some(obj) = mat_obj.as_object_mut() {
                    obj.insert("alphaMode".to_string(), json!("BLEND"));
                }
            }
            gltf_materials.push(mat_obj);
            mat_map.insert(mat_key, new_idx);
            new_idx
        };

        // 1. POSITION bufferView + accessor
        let pos_offset = bin_buf.len();
        let mut min_pos = [f32::INFINITY; 3];
        let mut max_pos = [f32::NEG_INFINITY; 3];
        for v in &mesh.vertices {
            let p = [
                (v.position[0] * unit_scale) as f32,
                (v.position[1] * unit_scale) as f32,
                (v.position[2] * unit_scale) as f32,
            ];
            for axis in 0..3 {
                min_pos[axis] = min_pos[axis].min(p[axis]);
                max_pos[axis] = max_pos[axis].max(p[axis]);
                bin_buf.extend_from_slice(&p[axis].to_le_bytes());
            }
        }
        let pos_len = bin_buf.len() - pos_offset;
        let pos_bv_idx = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": pos_offset,
            "byteLength": pos_len,
            "target": 34962
        }));
        let pos_acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": pos_bv_idx,
            "byteOffset": 0,
            "componentType": 5126,
            "count": mesh.vertices.len(),
            "type": "VEC3",
            "min": min_pos,
            "max": max_pos
        }));

        // 2. NORMAL bufferView + accessor (unit f32 vectors)
        let norm_offset = bin_buf.len();
        for v in &mesh.vertices {
            let nx = v.normal[0] as f32;
            let ny = v.normal[1] as f32;
            let nz = v.normal[2] as f32;
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            let unit_n = if len.is_finite() && len > 1e-6 {
                [nx / len, ny / len, nz / len]
            } else {
                [0.0_f32, 0.0_f32, 1.0_f32]
            };
            for c in unit_n {
                bin_buf.extend_from_slice(&c.to_le_bytes());
            }
        }
        let norm_len = bin_buf.len() - norm_offset;
        let norm_bv_idx = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": norm_offset,
            "byteLength": norm_len,
            "target": 34962
        }));
        let norm_acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": norm_bv_idx,
            "byteOffset": 0,
            "componentType": 5126,
            "count": mesh.vertices.len(),
            "type": "VEC3"
        }));

        // 3. INDICES bufferView + accessor (SCALAR UNSIGNED_INT)
        let idx_offset = bin_buf.len();
        for tri in &mesh.indices {
            bin_buf.extend_from_slice(&tri[0].to_le_bytes());
            bin_buf.extend_from_slice(&tri[1].to_le_bytes());
            bin_buf.extend_from_slice(&tri[2].to_le_bytes());
        }
        total_triangles += mesh.indices.len();
        let idx_len = bin_buf.len() - idx_offset;
        let idx_bv_idx = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": idx_offset,
            "byteLength": idx_len,
            "target": 34963
        }));
        let idx_acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": idx_bv_idx,
            "byteOffset": 0,
            "componentType": 5125,
            "count": mesh.indices.len() * 3,
            "type": "SCALAR"
        }));

        let part_name = if part.name.trim().is_empty() {
            part.id.as_str()
        } else {
            part.name.as_str()
        };
        gltf_meshes.push(json!({
            "name": part_name,
            "primitives": [{
                "attributes": {
                    "POSITION": pos_acc_idx,
                    "NORMAL": norm_acc_idx
                },
                "indices": idx_acc_idx,
                "material": mat_idx,
                "mode": 4
            }]
        }));
        gltf_nodes.push(json!({
            "name": part_name,
            "mesh": idx
        }));
    }

    // Pad BIN buffer to 4-byte boundary with 0x00
    let padded_bin_len = (bin_buf.len() + 3) & !3;
    bin_buf.resize(padded_bin_len, 0x00);

    let scene_nodes: Vec<usize> = (0..gltf_nodes.len()).collect();
    let gltf_doc = json!({
        "asset": {
            "version": "2.0",
            "generator": "MCP-CAD Engine"
        },
        "scene": 0,
        "scenes": [{
            "name": "MCP-CAD Scene",
            "nodes": scene_nodes
        }],
        "nodes": gltf_nodes,
        "meshes": gltf_meshes,
        "materials": gltf_materials,
        "buffers": [{
            "byteLength": bin_buf.len()
        }],
        "bufferViews": buffer_views,
        "accessors": accessors
    });

    let mut json_bytes = serde_json::to_vec(&gltf_doc)?;
    // Pad JSON chunk to 4-byte boundary with ASCII spaces (0x20)
    let padded_json_len = (json_bytes.len() + 3) & !3;
    json_bytes.resize(padded_json_len, 0x20);

    let json_len = u32::try_from(json_bytes.len()).map_err(|_| {
        ServerError::InvalidArgument("GLB JSON chunk exceeds 4 GiB limit".to_string())
    })?;
    let bin_len = u32::try_from(bin_buf.len()).map_err(|_| {
        ServerError::InvalidArgument("GLB BIN chunk exceeds 4 GiB limit".to_string())
    })?;
    let total_len = 12_u32
        .checked_add(8 + json_len)
        .and_then(|v| v.checked_add(8 + bin_len))
        .ok_or_else(|| {
            ServerError::InvalidArgument("GLB total file size exceeds 4 GiB limit".to_string())
        })?;

    let mut glb = Vec::with_capacity(total_len as usize);
    // GLB Header (12 bytes): magic "glTF", version 2, total length
    glb.extend_from_slice(&0x4654_6C67_u32.to_le_bytes());
    glb.extend_from_slice(&2_u32.to_le_bytes());
    glb.extend_from_slice(&total_len.to_le_bytes());
    // JSON Chunk (8 + json_len)
    glb.extend_from_slice(&json_len.to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534A_u32.to_le_bytes());
    glb.extend_from_slice(&json_bytes);
    // BIN Chunk (8 + bin_len)
    glb.extend_from_slice(&bin_len.to_le_bytes());
    glb.extend_from_slice(&0x004E_4942_u32.to_le_bytes());
    glb.extend_from_slice(&bin_buf);

    ensure_parent_dir(&resolved_path)?;
    std::fs::write(&resolved_path, &glb)?;

    let part_ids: Vec<&str> = parts.iter().map(|p| p.id.as_str()).collect();
    Ok(json!({
        "status": "exported",
        "format": "GLB",
        "filepath": raw_path,
        "file_path": raw_path,
        "file_size_bytes": glb.len(),
        "parts_exported": parts.len(),
        "part_ids": part_ids,
        "triangles_count": total_triangles,
        "glb_unit": glb_unit_str
    }))
}

// ============================================================================
// Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    use flate2::read::DeflateDecoder;
    use mcp_cad_core::dag::FeatureOp;
    use mcp_cad_core::material::MaterialRegistry;
    #[cfg(feature = "step-export")]
    use mcp_cad_core::primitives::create_box;
    #[cfg(feature = "step-export")]
    use mcp_cad_core::sketch::SketchPlane;

    fn temp_out_path(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join("mcp_cad_opt16_tests");
        let _ = std::fs::create_dir_all(&dir);
        dir.join(format!("{}_{}", uuid::Uuid::new_v4().simple(), name))
    }

    fn make_box_with_hole_part(id: &str, name: &str, material_id: &str) -> Part {
        let reg = MaterialRegistry::new();
        let mat = reg.get(material_id).expect("builtin material").clone();
        let mut part = Part::new(id, name, mat);
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.04,
                height: 0.04,
                depth: 0.02,
                position: None,
                rotation_deg: None,
            },
            Some("Base Plate".into()),
        );
        part.dag.add_feature(
            FeatureOp::CutHole {
                center: [0.0, 0.0, 0.01],
                normal: [0.0, 0.0, 1.0],
                radius: 0.005,
                depth: 0.025,
                keyway_width: None,
                keyway_depth: None,
            },
            Some("Center Bore".into()),
        );
        part.rebuild().expect("rebuild box+hole");
        part
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_opt16_export_step_box_with_hole_and_rejects_sculpt_or_imported_mesh() {
        let mut state = EngineState::new().unwrap();
        let part = make_box_with_hole_part("plate_1", "Mounting Plate", "aluminum_6061_t6");
        let rev_before = part.revision;
        state.parts.insert(part.id.clone(), part);

        let step_path = temp_out_path("plate.step");
        let step_str = step_path.to_string_lossy().to_string();

        let res = export_step(
            &json!({
                "part_id": "plate_1",
                "filepath": step_str
            }),
            &state,
        )
        .expect("export_step must succeed on analytical box + cut_hole");

        assert_eq!(res["status"], "exported");
        assert_eq!(res["format"], "STEP");
        assert_eq!(res["schema"], "AP214");
        assert_eq!(res["unit"], "mm");
        assert!(res["step_entities_count"].as_u64().unwrap() > 20);
        assert_eq!(state.parts.get("plate_1").unwrap().revision, rev_before);

        let contents = std::fs::read_to_string(&step_path).expect("read STEP file");
        assert!(contents.starts_with("ISO-10303-21;"));
        assert!(contents.trim_end().ends_with("END-ISO-10303-21;"));
        assert!(contents.contains("SI_UNIT(.MILLI.,.METRE.)"));
        let _ = std::fs::remove_file(&step_path);

        // Sculpt clay sphere must be rejected with clear hint to use export_stl / export_3mf
        let mat = state.materials.get("pla_filament_3dprint").unwrap().clone();
        let mut sculpt_part = Part::new("clay_1", "Clay Blank", mat.clone());
        sculpt_part.dag.add_feature(
            FeatureOp::AddSculptClaySphere {
                radius: 0.02,
                subdivisions: 2,
                position: None,
                rotation_deg: None,
            },
            Some("Clay Sphere".into()),
        );
        sculpt_part.rebuild().unwrap();
        state.parts.insert(sculpt_part.id.clone(), sculpt_part);

        let bad_step_path = temp_out_path("sculpt_fail.step");
        let err = export_step(
            &json!({
                "part_id": "clay_1",
                "filepath": bad_step_path.to_string_lossy()
            }),
            &state,
        )
        .expect_err("export_step must reject sculpt_clay_sphere");
        let msg = err.to_string();
        assert!(
            msg.contains("export_stl") && msg.contains("export_3mf"),
            "Expected hint to use export_stl/export_3mf, got: {msg}"
        );

        // ImportedMesh must also be rejected with clear hint
        let mut imported_part = Part::new("imp_1", "Imported STL", mat);
        imported_part.dag.add_feature(
            FeatureOp::ImportedMesh {
                mesh: create_box(0.01, 0.01, 0.01),
            },
            Some("Imported".into()),
        );
        imported_part.rebuild().unwrap();
        state.parts.insert(imported_part.id.clone(), imported_part);

        let err2 = export_step(
            &json!({
                "part_id": "imp_1",
                "filepath": bad_step_path.to_string_lossy()
            }),
            &state,
        )
        .expect_err("export_step must reject ImportedMesh");
        let msg2 = err2.to_string();
        assert!(
            msg2.contains("export_stl") && msg2.contains("export_3mf"),
            "Expected hint to use export_stl/export_3mf, got: {msg2}"
        );
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_opt16_export_step_additional_analytical_primitives_and_transform() {
        let mut state = EngineState::new().unwrap();
        let mat = state.materials.get("steel_structural_aisi1020").unwrap().clone();
        let mut part = Part::new("combo", "Analytical Combo", mat);
        part.dag.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![[-0.02, -0.02], [0.02, -0.02], [0.02, 0.02], [-0.02, 0.02]],
                segments: vec![],
                holes: vec![vec![[-0.005, -0.005], [0.005, -0.005], [0.005, 0.005], [-0.005, 0.005]]],
                hole_segments: vec![],
                depth: 0.01,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.003,
                vertex_fillets: vec![],
                centered: true,
                position: None,
                rotation_deg: None,
                operation: mcp_cad_core::SketchBooleanOp::Add,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
            },
            Some("Filleted Sketch".into()),
        );
        part.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.004,
                height: 0.02,
                segments: 24,
                position: Some([0.012, 0.0, 0.01]),
                rotation_deg: None,
            },
            Some("Boss".into()),
        );
        part.dag.add_feature(
            FeatureOp::Transform {
                translation: [0.01, 0.0, 0.0],
                rotation_deg: [0.0, 0.0, 45.0],
                scale: [1.0, 1.0, 1.0],
            },
            Some("Move".into()),
        );
        part.rebuild().unwrap();
        state.parts.insert(part.id.clone(), part);

        // Also verify cone, sphere, polygon prism, revolve
        let mut p2 = Part::new("rev_cone", "Revolve Cone", state.materials.get("brass_c360").unwrap().clone());
        p2.dag.add_feature(
            FeatureOp::AddCone {
                radius_bottom: 0.015,
                radius_top: 0.005,
                height: 0.02,
                segments: 24,
                position: None,
                rotation_deg: None,
            },
            Some("Cone".into()),
        );
        p2.rebuild().unwrap();
        state.parts.insert(p2.id.clone(), p2);

        let mut p3 = Part::new("hex_sph", "Hex Sphere", state.materials.get("titanium_grade5_ti6al4v").unwrap().clone());
        p3.dag.add_feature(
            FeatureOp::AddPolygonPrism {
                sides: 6,
                height: 0.01,
                width_across_flats: Some(0.02),
                radius: None,
                chamfer: None,
                position: None,
                rotation_deg: None,
            },
            Some("Hex".into()),
        );
        p3.dag.add_feature(
            FeatureOp::AddSphere {
                radius: 0.006,
                sectors: 16,
                stacks: 8,
                position: Some([0.0, 0.0, 0.008]),
                rotation_deg: None,
            },
            Some("Ball".into()),
        );
        p3.rebuild().unwrap();
        state.parts.insert(p3.id.clone(), p3);

        let mut p4 = Part::new("rev_bushing", "Revolve Bushing", state.materials.get("nylon_pa12").unwrap().clone());
        p4.dag.add_feature(
            FeatureOp::AddRevolve {
                profile: vec![
                    [0.005, -0.01],
                    [0.015, -0.01],
                    [0.015, -0.005],
                    [0.010, -0.005],
                    [0.010, 0.01],
                    [0.005, 0.01],
                ],
                angle_deg: 360.0,
                segments: 24,
                position: None,
                rotation_deg: None,
                operation: mcp_cad_core::SketchBooleanOp::Add,
            },
            Some("Bushing".into()),
        );
        p4.rebuild().unwrap();
        state.parts.insert(p4.id.clone(), p4);

        let step_path = temp_out_path("assembly.step");
        let res = export_step(
            &json!({
                "part_ids": ["combo", "rev_cone", "hex_sph", "rev_bushing"],
                "filepath": step_path.to_string_lossy()
            }),
            &state,
        )
        .expect("assembly export_step must succeed");

        assert_eq!(res["parts_exported"], 4);
        let text = std::fs::read_to_string(&step_path).unwrap();
        assert!(text.starts_with("ISO-10303-21;"));
        assert!(text.trim_end().ends_with("END-ISO-10303-21;"));
        let _ = std::fs::remove_file(&step_path);
    }

    #[test]
    fn test_opt16_export_3mf_two_part_assembly_pkzip_and_millimeter_xml() {
        let mut state = EngineState::new().unwrap();
        let p1 = make_box_with_hole_part("base_plate", "Base Plate", "aluminum_6061_t6");
        let reg = MaterialRegistry::new();
        let mut p2 = Part::new(
            "pin_1",
            "Dowel Pin",
            reg.get("steel_carbon_aisi1045").unwrap().clone(),
        );
        p2.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.005,
                height: 0.03,
                segments: 24,
                position: Some([0.05, 0.0, 0.0]),
                rotation_deg: None,
            },
            Some("Pin".into()),
        );
        p2.rebuild().unwrap();

        state.parts.insert(p1.id.clone(), p1);
        state.parts.insert(p2.id.clone(), p2);

        let out_3mf = temp_out_path("assembly.3mf");
        let res = export_3mf(
            &json!({
                "part_ids": ["base_plate", "pin_1"],
                "filepath": out_3mf.to_string_lossy()
            }),
            &state,
        )
        .expect("export_3mf must succeed");

        assert_eq!(res["status"], "exported");
        assert_eq!(res["format"], "3MF");
        assert_eq!(res["parts_exported"], 2);
        assert_eq!(res["unit"], "mm");
        assert!(res["triangles_count"].as_u64().unwrap() > 10);

        let bytes = std::fs::read(&out_3mf).unwrap();
        let _ = std::fs::remove_file(&out_3mf);

        // Parse PKZIP Local File Headers and extract entries
        let mut cursor = 0usize;
        let mut entries: HashMap<String, Vec<u8>> = HashMap::new();
        while cursor + 4 <= bytes.len() {
            let sig = u32::from_le_bytes(bytes[cursor..cursor + 4].try_into().unwrap());
            if sig != 0x0403_4B50 {
                break;
            }
            let method = u16::from_le_bytes(bytes[cursor + 8..cursor + 10].try_into().unwrap());
            let expected_crc =
                u32::from_le_bytes(bytes[cursor + 14..cursor + 18].try_into().unwrap());
            let comp_size =
                u32::from_le_bytes(bytes[cursor + 18..cursor + 22].try_into().unwrap()) as usize;
            let uncomp_size =
                u32::from_le_bytes(bytes[cursor + 22..cursor + 26].try_into().unwrap()) as usize;
            let name_len =
                u16::from_le_bytes(bytes[cursor + 26..cursor + 28].try_into().unwrap()) as usize;
            let extra_len =
                u16::from_le_bytes(bytes[cursor + 28..cursor + 30].try_into().unwrap()) as usize;
            let name_start = cursor + 30;
            let data_start = name_start + name_len + extra_len;
            let name = String::from_utf8(bytes[name_start..name_start + name_len].to_vec()).unwrap();
            let payload = &bytes[data_start..data_start + comp_size];

            let data = if method == 8 {
                let mut dec = DeflateDecoder::new(payload);
                let mut out = Vec::with_capacity(uncomp_size);
                dec.read_to_end(&mut out).unwrap();
                out
            } else {
                assert_eq!(method, 0);
                payload.to_vec()
            };
            assert_eq!(data.len(), uncomp_size);
            let mut hasher = Crc32Hasher::new();
            hasher.update(&data);
            assert_eq!(hasher.finalize(), expected_crc);

            entries.insert(name, data);
            cursor = data_start + comp_size;
        }
        // Verify Central Directory signature follows local entries
        assert_eq!(
            u32::from_le_bytes(bytes[cursor..cursor + 4].try_into().unwrap()),
            0x0201_4B50
        );

        assert!(entries.contains_key("[Content_Types].xml"));
        assert!(entries.contains_key("_rels/.rels"));
        let model_xml = std::str::from_utf8(&entries["3D/3dmodel.model"]).unwrap();
        assert!(model_xml.contains("unit=\"millimeter\""));
        assert!(model_xml.contains("name=\"Base Plate\""));
        assert!(model_xml.contains("name=\"Dowel Pin\""));
        // Verify SI meters * 1000.0 -> mm (0.02 m -> 20 mm; 0.05 m -> 50 mm)
        assert!(model_xml.contains("x=\"20\"") || model_xml.contains("x=\"-20\""));
        assert!(model_xml.contains("x=\"50\""));
    }

    #[test]
    fn test_opt16_export_glb_valid_binary_header_and_aligned_chunks() {
        let mut state = EngineState::new().unwrap();
        let part = make_box_with_hole_part("bracket_1", "Bracket", "brass_c360");
        state.parts.insert(part.id.clone(), part);

        let out_glb = temp_out_path("bracket.glb");
        let res = export_glb(
            &json!({
                "filepath": out_glb.to_string_lossy()
            }),
            &state,
        )
        .expect("export_glb must succeed");

        assert_eq!(res["status"], "exported");
        assert_eq!(res["format"], "GLB");
        assert_eq!(res["parts_exported"], 1);
        assert_eq!(res["glb_unit"], "m");

        let glb = std::fs::read(&out_glb).unwrap();
        let _ = std::fs::remove_file(&out_glb);

        assert!(glb.len() >= 28);
        assert_eq!(&glb[0..4], b"glTF");
        assert_eq!(u32::from_le_bytes(glb[4..8].try_into().unwrap()), 2);
        let total_len = u32::from_le_bytes(glb[8..12].try_into().unwrap()) as usize;
        assert_eq!(total_len, glb.len());

        // Chunk 0: JSON
        let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        assert_eq!(json_len % 4, 0);
        assert_eq!(&glb[16..20], b"JSON");
        let json_slice = &glb[20..20 + json_len];
        let parsed: Value = serde_json::from_slice(json_slice).expect("valid glTF JSON chunk");
        assert_eq!(parsed["asset"]["version"], "2.0");
        assert_eq!(parsed["nodes"][0]["name"], "Bracket");
        assert!(parsed["accessors"][0]["min"].is_array());
        assert!(parsed["accessors"][0]["max"].is_array());
        assert!(parsed["materials"][0]["pbrMetallicRoughness"]["metallicFactor"].is_number());

        // Chunk 1: BIN
        let bin_hdr = 20 + json_len;
        let bin_len = u32::from_le_bytes(glb[bin_hdr..bin_hdr + 4].try_into().unwrap()) as usize;
        assert_eq!(bin_len % 4, 0);
        assert_eq!(&glb[bin_hdr + 4..bin_hdr + 8], b"BIN\0");
        assert_eq!(bin_hdr + 8 + bin_len, glb.len());
    }

    #[test]
    fn test_opt16_rejects_sandbox_escape_and_invalid_args() {
        let mut state = EngineState::new().unwrap();
        let part = make_box_with_hole_part("p1", "Box", "aluminum_6061_t6");
        state.parts.insert(part.id.clone(), part);

        let err_3mf = export_3mf(
            &json!({
                "part_id": "p1",
                "filepath": "../../escape.3mf"
            }),
            &state,
        )
        .expect_err("sandbox traversal must be rejected");
        assert!(err_3mf.to_string().contains("Invalid"));

        let err_glb_unit = export_glb(
            &json!({
                "part_id": "p1",
                "filepath": temp_out_path("bad_unit.glb").to_string_lossy(),
                "glb_unit": "inches"
            }),
            &state,
        )
        .expect_err("invalid glb_unit must be rejected");
        assert!(err_glb_unit.to_string().contains("glb_unit"));
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_export_step_tangent_coplanar_cylinder_box_chain_and_cut_hole() {
        let mut state = EngineState::new().unwrap();
        let mat = state
            .materials
            .get("steel_structural_aisi1020")
            .unwrap()
            .clone();
        let mut part = Part::new("zf_tangent", "ZF Tangent Bracket", mat);
        part.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.025,
                height: 0.028,
                segments: 64,
                position: Some([0.0, 0.0, 0.014]),
                rotation_deg: None,
            },
            Some("Cyl1".into()),
        );
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.066,
                height: 0.050,
                depth: 0.028,
                position: Some([0.033, 0.0, 0.014]),
                rotation_deg: None,
            },
            Some("Box1".into()),
        );
        part.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.025,
                height: 0.076,
                segments: 64,
                position: Some([0.066, 0.0, 0.038]),
                rotation_deg: None,
            },
            Some("Cyl2".into()),
        );
        part.dag.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![
                    [-0.020, -0.020],
                    [0.020, -0.020],
                    [0.020, 0.020],
                    [-0.020, 0.020],
                ],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.010,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.004,
                vertex_fillets: vec![],
                centered: false,
                position: Some([0.0, 0.0, 0.025]),
                rotation_deg: None,
                operation: mcp_cad_core::SketchBooleanOp::Add,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
            },
            Some("Flange".into()),
        );
        part.dag.add_feature(
            FeatureOp::CutHole {
                center: [0.0, 0.0, 0.014],
                normal: [0.0, 0.0, 1.0],
                radius: 0.010,
                depth: 0.060,
                keyway_width: None,
                keyway_depth: None,
            },
            Some("Bore1".into()),
        );
        part.dag.add_feature(
            FeatureOp::CutHole {
                center: [0.066, 0.0, 0.038],
                normal: [0.0, 0.0, 1.0],
                radius: 0.012,
                depth: 0.090,
                keyway_width: None,
                keyway_depth: None,
            },
            Some("Bore2".into()),
        );
        part.rebuild().expect("rebuild tangent bracket");
        state.parts.insert(part.id.clone(), part);

        let step_path = temp_out_path("zf_tangent.step");
        let res = export_step(
            &json!({
                "part_id": "zf_tangent",
                "filepath": step_path.to_string_lossy()
            }),
            &state,
        )
        .expect("export_step must succeed on tangent/coplanar cylinder+box+extrude+cut_hole chain");
        assert_eq!(res["status"], "exported");
        assert_eq!(res["format"], "STEP");
        assert!(res["step_entities_count"].as_u64().unwrap() > 100);
        let contents = std::fs::read_to_string(&step_path).unwrap();
        assert!(contents.starts_with("ISO-10303-21;"));
        assert!(contents.trim_end().ends_with("END-ISO-10303-21;"));
        let _ = std::fs::remove_file(&step_path);
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_export_step_disjoint_boolean_returns_structured_brep_boolean_error() {
        let mut state = EngineState::new().unwrap();
        let mat = state.materials.get("aluminum_6061_t6").unwrap().clone();
        let mut part = Part::new("disjoint_1", "Disjoint", mat);
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.02,
                height: 0.02,
                depth: 0.02,
                position: Some([0.0, 0.0, 0.0]),
                rotation_deg: None,
            },
            Some("BoxA".into()),
        );
        let feat_b_id = part.dag.add_feature(
            FeatureOp::CutHole {
                center: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                radius: 0.05,
                depth: 0.05,
                keyway_width: None,
                keyway_depth: None,
            },
            Some("OversizedCut".into()),
        );
        state.parts.insert(part.id.clone(), part);

        let err = export_step(
            &json!({
                "part_id": "disjoint_1",
                "filepath": temp_out_path("disjoint.step").to_string_lossy()
            }),
            &state,
        )
        .expect_err("full-subtraction CutHole must fail with structured BREP_BOOLEAN_ERROR");

        let body = err.to_error_body();
        assert_eq!(body.code, "BREP_BOOLEAN_ERROR");
        assert_eq!(body.details["part_id"], "disjoint_1");
        assert_eq!(body.details["feature_id"], feat_b_id.to_string());
        assert_eq!(body.details["feature_type"], "CutHole");
        assert!(body.hint.is_some());
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_export_step_primitive_boolean_cut_box_exact_brep() {
        let mut state = EngineState::new().unwrap();
        let mat = state.materials.get("aluminum_6061_t6").unwrap().clone();
        let mut part = Part::new("prim_cut_box", "PrimCutBox", mat);
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.04,
                height: 0.04,
                depth: 0.02,
                position: None,
                rotation_deg: None,
            },
            Some("BaseBox".into()),
        );
        part.dag.add_feature(
            FeatureOp::PrimitiveBoolean {
                inner: Box::new(FeatureOp::AddBox {
                    width: 0.015,
                    height: 0.015,
                    depth: 0.03,
                    position: None,
                    rotation_deg: None,
                }),
                operation: mcp_cad_core::SketchBooleanOp::Cut,
            },
            Some("CenterSlot".into()),
        );
        part.rebuild().expect("rebuild primitive boolean cut box");
        state.parts.insert(part.id.clone(), part);

        let step_path = temp_out_path("prim_cut_box.step");
        let res = export_step(
            &json!({
                "part_id": "prim_cut_box",
                "filepath": step_path.to_string_lossy()
            }),
            &state,
        )
        .expect("export_step must succeed on PrimitiveBoolean(Cut, AddBox)");

        assert_eq!(res["status"], "exported");
        assert_eq!(res["export_mode"], "exact_brep");
        assert_eq!(res["warnings"], json!([]));
        let contents = std::fs::read_to_string(&step_path).expect("read STEP file");
        assert!(contents.starts_with("ISO-10303-21;"));
        assert!(contents.trim_end().ends_with("END-ISO-10303-21;"));
        let _ = std::fs::remove_file(&step_path);
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_export_step_extrude_sketch_cut_exact_brep() {
        let mut state = EngineState::new().unwrap();
        let mat = state.materials.get("aluminum_6061_t6").unwrap().clone();
        let mut part = Part::new("sketch_cut_1", "SketchCutBox", mat);
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.04,
                height: 0.04,
                depth: 0.02,
                position: None,
                rotation_deg: None,
            },
            Some("BaseBox".into()),
        );
        part.dag.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![
                    [-0.008, -0.008],
                    [0.008, -0.008],
                    [0.008, 0.008],
                    [-0.008, 0.008],
                ],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.03,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: true,
                position: None,
                rotation_deg: None,
                operation: mcp_cad_core::SketchBooleanOp::Cut,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
            },
            Some("PocketCut".into()),
        );
        part.rebuild().expect("rebuild sketch cut");
        state.parts.insert(part.id.clone(), part);

        let step_path = temp_out_path("sketch_cut.step");
        let res = export_step(
            &json!({
                "part_id": "sketch_cut_1",
                "filepath": step_path.to_string_lossy()
            }),
            &state,
        )
        .expect("export_step must succeed on ExtrudeSketch(Cut)");

        assert_eq!(res["status"], "exported");
        assert_eq!(res["export_mode"], "exact_brep");
        assert_eq!(res["warnings"], json!([]));
        let contents = std::fs::read_to_string(&step_path).expect("read STEP file");
        assert!(contents.starts_with("ISO-10303-21;"));
        assert!(contents.trim_end().ends_with("END-ISO-10303-21;"));
        let _ = std::fs::remove_file(&step_path);
    }

    #[cfg(feature = "step-export")]
    #[test]
    fn test_export_step_twisted_extrude_requires_fallback_flag_and_succeeds_with_it() {
        let mut state = EngineState::new().unwrap();
        let mat = state.materials.get("nylon_pa12").unwrap().clone();
        let mut part = Part::new("twisted_1", "Twisted Prism", mat);
        part.dag.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![
                    [-0.015, -0.015],
                    [0.015, -0.015],
                    [0.015, 0.015],
                    [-0.015, 0.015],
                ],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.04,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: false,
                position: None,
                rotation_deg: None,
                operation: mcp_cad_core::SketchBooleanOp::Add,
                draft_angle_deg: 0.0,
                twist_deg: 30.0,
                through_all: false,
            },
            Some("TwistedExtrude".into()),
        );
        part.rebuild().expect("rebuild twisted extrude");
        state.parts.insert(part.id.clone(), part);

        let step_path = temp_out_path("twisted.step");

        // Omitted allow_faceted_fallback must fail
        let err_omitted = export_step(
            &json!({
                "part_id": "twisted_1",
                "filepath": step_path.to_string_lossy()
            }),
            &state,
        )
        .expect_err("export_step must reject twisted extrude when allow_faceted_fallback is omitted");
        assert_eq!(err_omitted.to_error_body().code, "INVALID_ARGUMENT");

        // Explicit allow_faceted_fallback: false must also fail
        let err_false = export_step(
            &json!({
                "part_id": "twisted_1",
                "filepath": step_path.to_string_lossy(),
                "allow_faceted_fallback": false
            }),
            &state,
        )
        .expect_err("export_step must reject twisted extrude when allow_faceted_fallback is false");
        assert_eq!(err_false.to_error_body().code, "INVALID_ARGUMENT");

        // Non-bool allow_faceted_fallback must fail strictly
        let err_bad_type = export_step(
            &json!({
                "part_id": "twisted_1",
                "filepath": step_path.to_string_lossy(),
                "allow_faceted_fallback": "yes"
            }),
            &state,
        )
        .expect_err("non-bool allow_faceted_fallback must fail");
        assert_eq!(err_bad_type.to_error_body().code, "INVALID_ARGUMENT");

        // allow_faceted_fallback: true must succeed with faceted B-Rep STEP
        let res = export_step(
            &json!({
                "part_id": "twisted_1",
                "filepath": step_path.to_string_lossy(),
                "allow_faceted_fallback": true
            }),
            &state,
        )
        .expect("export_step must succeed on twisted extrude with allow_faceted_fallback=true");

        assert_eq!(res["status"], "exported");
        assert_eq!(res["format"], "STEP");
        assert_eq!(res["export_mode"], "faceted_brep_fallback");
        let warnings = res["warnings"].as_array().expect("warnings array");
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].as_str().unwrap().contains("twisted_1"));

        let contents = std::fs::read_to_string(&step_path).expect("read faceted STEP file");
        assert!(contents.starts_with("ISO-10303-21;"));
        assert!(contents.trim_end().ends_with("END-ISO-10303-21;"));
        assert!(contents.contains("SI_UNIT(.MILLI.,.METRE.)"));
        let _ = std::fs::remove_file(&step_path);
    }
}
