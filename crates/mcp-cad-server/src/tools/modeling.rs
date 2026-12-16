//! Sketch extrusion, linear/circular patterning, and part mirroring MCP tools.

use serde_json::{json, Value};
use uuid::Uuid;

use mcp_cad_core::dag::FeatureOp;
use mcp_cad_core::sketch::resolve_single_face_on_mesh;
use mcp_cad_core::{
    DatumAxis, DatumPlane, LoftInterpolation, LoftParams, LoftSection, PrincipalPlane,
    SeamAlignment, SketchBooleanOp, SketchPlane, SketchSegment, SplitKeepMode, SweepOrientation,
    SweepParams, SweepPath, VertexFillet,
};

use crate::error::ServerError;
use crate::state::{EngineState, LengthUnit};

#[inline]
fn scale_vec3(v: [f64; 3], factor: f64) -> [f64; 3] {
    [v[0] * factor, v[1] * factor, v[2] * factor]
}

fn require_nonempty_str(args: &Value, field: &str) -> Result<String, ServerError> {
    let raw = args
        .get(field)
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument(format!("Missing required argument '{field}'")))?;
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Argument '{field}' cannot be empty"
        )));
    }
    Ok(trimmed.to_string())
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

fn parse_opt_u64_strict(args: &Value, field: &str) -> Result<Option<u64>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    v.as_u64().map(Some).ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Invalid '{field}': must be a non-negative integer"
        ))
    })
}

fn parse_opt_vec3_strict(args: &Value, field: &str) -> Result<Option<[f64; 3]>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let arr = v.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(format!("Invalid '{field}': must be an array [x, y, z]"))
    })?;
    if arr.len() != 3 {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{field}': must contain 3 elements [x, y, z]"
        )));
    }
    let mut out = [0.0_f64; 3];
    for (idx, item) in arr.iter().enumerate() {
        out[idx] = item.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid '{field}': element [{idx}] must be a finite number"
            ))
        })?;
    }
    Ok(Some(out))
}

fn parse_2d_loop(arr: &[Value], label: &str, k_to_m: f64) -> Result<Vec<[f64; 2]>, ServerError> {
    let mut pts = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let pair = item.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(format!("{label}[{idx}] must be an array [u, v]"))
        })?;
        if pair.len() != 2 {
            return Err(ServerError::InvalidArgument(format!(
                "{label}[{idx}] must contain exactly 2 coordinates [u, v]"
            )));
        }
        let u = pair[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
            ServerError::InvalidArgument(format!("{label}[{idx}][0] must be a finite number"))
        })?;
        let v = pair[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
            ServerError::InvalidArgument(format!("{label}[{idx}][1] must be a finite number"))
        })?;
        pts.push([u * k_to_m, v * k_to_m]);
    }
    Ok(pts)
}

fn parse_opt_feature_uuid(params: &Value, args: &Value) -> Result<Option<Uuid>, ServerError> {
    let raw = parse_opt_str_strict(params, "feature_id")?
        .or(parse_opt_str_strict(args, "feature_id")?);
    let Some(s) = raw else {
        return Ok(None);
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Argument 'feature_id' cannot be empty".to_string(),
        ));
    }
    Uuid::parse_str(trimmed)
        .map(Some)
        .map_err(|e| ServerError::InvalidArgument(format!("Invalid UUID 'feature_id': {e}")))
}

fn parse_opt_feature_name(params: &Value, args: &Value) -> Result<Option<String>, ServerError> {
    let raw = parse_opt_str_strict(params, "name")?.or(parse_opt_str_strict(args, "name")?);
    let Some(s) = raw else {
        return Ok(None);
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Argument 'name' cannot be empty".to_string(),
        ));
    }
    Ok(Some(trimmed.to_string()))
}

fn validate_nonzero_vec3(v: [f64; 3], field: &str) -> Result<(), ServerError> {
    let len_sq = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if !len_sq.is_finite() || len_sq <= 1e-18 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument '{field}' must be a non-zero 3D vector"
        )));
    }
    Ok(())
}

/// Pushes `op` to `part_id`'s DAG, rebuilds with transactional rollback on error,
/// syncs `physics_world` and GUI, and returns summary metadata.
fn push_feature_and_rebuild(
    state: &mut EngineState,
    part_id: &str,
    op: FeatureOp,
    feature_name: Option<String>,
    extra_dims_m: &[f64],
    unit: LengthUnit,
) -> Result<(Uuid, Value), ServerError> {
    let k_from_m = unit.from_meters_factor();
    let (feature_id, aabb, volume_m3, mesh_clone, part_rev, tri_count, vert_count) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;

        part.ensure_imported_mesh_in_dag();
        let feature_id = part.dag.add_feature(op, feature_name);
        if let Err(e) = part.rebuild() {
            part.dag = prev_dag;
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            part.revision = prev_revision;
            return Err(ServerError::Cad(e));
        }

        (
            feature_id,
            part.bounding_box(),
            part.volume(),
            part.mesh.clone(),
            part.revision,
            part.mesh.triangle_count(),
            part.mesh.vertex_count(),
        )
    };

    let warnings = if let Some(part) = state.parts.get(part_id) {
        state.check_scale_sanity(part, extra_dims_m, None, unit)
    } else {
        Vec::new()
    };

    if !mesh_clone.vertices.is_empty() {
        state.send_gui_mesh(&mesh_clone);
    }

    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let summary = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "triangle_count": tri_count,
        "vertex_count": vert_count,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });

    Ok((feature_id, summary))
}

fn parse_2d_pt(val: &Value, label: &str, k_to_m: f64) -> Result<[f64; 2], ServerError> {
    let pair = val
        .as_array()
        .ok_or_else(|| ServerError::InvalidArgument(format!("{label} must be [u, v]")))?;
    if pair.len() != 2 {
        return Err(ServerError::InvalidArgument(format!(
            "{label} must contain exactly 2 coordinates [u, v]"
        )));
    }
    let u = pair[0]
        .as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| ServerError::InvalidArgument(format!("{label}[0] must be a finite number")))?;
    let v = pair[1]
        .as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| ServerError::InvalidArgument(format!("{label}[1] must be a finite number")))?;
    Ok([u * k_to_m, v * k_to_m])
}

fn parse_3d_pt(val: &Value, label: &str, k_to_m: f64) -> Result<[f64; 3], ServerError> {
    let arr = val
        .as_array()
        .ok_or_else(|| ServerError::InvalidArgument(format!("{label} must be [x, y, z]")))?;
    if arr.len() != 3 {
        return Err(ServerError::InvalidArgument(format!(
            "{label} must contain 3 elements [x, y, z]"
        )));
    }
    let mut out = [0.0; 3];
    for (idx, item) in arr.iter().enumerate() {
        out[idx] = item
            .as_f64()
            .filter(|x| x.is_finite())
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!("{label}[{idx}] must be a finite number"))
            })?
            * k_to_m;
    }
    Ok(out)
}

pub(crate) fn parse_sketch_plane_value(
    val: &Value,
    k_to_m: f64,
) -> Result<SketchPlane, ServerError> {
    if let Some(s) = val.as_str() {
        return SketchPlane::from_str_ignore_case(s).map_err(ServerError::Cad);
    }
    let obj = val.as_object().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'plane': must be 'xy'|'xz'|'yz' or plane descriptor object".to_string(),
        )
    })?;
    if let Some(datum_val) = obj.get("datum").or_else(|| obj.get("datum_name")) {
        let name = datum_val
            .as_str()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'plane.datum': must be non-empty string".into())
            })?;
        let offset = match obj.get("offset") {
            None | Some(Value::Null) => 0.0,
            Some(v) => v
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| ServerError::InvalidArgument("Invalid 'plane.offset'".into()))?
                * k_to_m,
        };
        return Ok(SketchPlane::DatumRef {
            name: name.to_string(),
            offset,
        });
    }
    if let Some(face_val) = obj.get("face").or_else(|| obj.get("face_selector")) {
        let sel = face_val
            .as_str()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'plane.face': must be non-empty string".into())
            })?;
        let offset = match obj.get("offset") {
            None | Some(Value::Null) => 0.0,
            Some(v) => v
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| ServerError::InvalidArgument("Invalid 'plane.offset'".into()))?
                * k_to_m,
        };
        return Ok(SketchPlane::FaceRef {
            face_selector: sel.to_string(),
            offset,
        });
    }
    if let Some(base_val) = obj.get("base") {
        let base_str = base_val.as_str().ok_or_else(|| {
            ServerError::InvalidArgument("Invalid 'plane.base': must be 'xy'|'xz'|'yz'".into())
        })?;
        let base = PrincipalPlane::from_str_ignore_case(base_str).map_err(ServerError::Cad)?;
        let offset = match obj.get("offset") {
            None | Some(Value::Null) => 0.0,
            Some(v) => v
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| ServerError::InvalidArgument("Invalid 'plane.offset'".into()))?
                * k_to_m,
        };
        return Ok(SketchPlane::OffsetPrincipal { base, offset });
    }
    if let (Some(orig_v), Some(norm_v)) = (obj.get("origin"), obj.get("normal")) {
        let origin = parse_3d_pt(orig_v, "plane.origin", k_to_m)?;
        let normal = parse_3d_pt(norm_v, "plane.normal", 1.0)?;
        let u_axis = match obj.get("u_axis") {
            None | Some(Value::Null) => None,
            Some(v) => Some(parse_3d_pt(v, "plane.u_axis", 1.0)?),
        };
        // Validate normal & u_axis eagerly
        let _ = DatumPlane::from_origin_normal(origin, normal, u_axis).map_err(ServerError::Cad)?;
        return Ok(SketchPlane::Custom {
            origin,
            normal,
            u_axis,
        });
    }
    Err(ServerError::InvalidArgument(
        "Invalid 'plane' object: expected {datum}, {face}, {base, offset}, or {origin, normal}".into(),
    ))
}

pub(crate) fn parse_sketch_segments_value(
    val: &Value,
    label: &str,
    k_to_m: f64,
) -> Result<Vec<SketchSegment>, ServerError> {
    let arr = val.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(format!("Invalid '{label}': must be an array of segment objects"))
    })?;
    if arr.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{label}': segment array cannot be empty"
        )));
    }
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let mut seg: SketchSegment = serde_json::from_value(item.clone()).map_err(|e| {
            ServerError::InvalidArgument(format!("Invalid '{label}[{idx}]': {e}"))
        })?;
        seg = seg.scaled(k_to_m);
        out.push(seg);
    }
    Ok(out)
}

pub(crate) fn parse_vertex_fillets_value(
    val: &Value,
    k_to_m: f64,
) -> Result<Vec<VertexFillet>, ServerError> {
    let arr = val.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'vertex_fillets': must be an array of {vertex_index, radius}".to_string(),
        )
    })?;
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let obj = item.as_object().ok_or_else(|| {
            ServerError::InvalidArgument(format!("Invalid 'vertex_fillets[{idx}]': must be object"))
        })?;
        let vi = obj
            .get("vertex_index")
            .or_else(|| obj.get("index"))
            .and_then(|v| v.as_u64())
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'vertex_fillets[{idx}].vertex_index': must be non-negative integer"
                ))
            })? as usize;
        let r = obj
            .get("radius")
            .and_then(|v| v.as_f64())
            .filter(|x| x.is_finite() && *x >= 0.0)
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'vertex_fillets[{idx}].radius': must be finite >= 0"
                ))
            })?;
        out.push(VertexFillet {
            vertex_index: vi,
            radius: r * k_to_m,
        });
    }
    Ok(out)
}

/// `extrude_sketch`: Extrudes (adds, cuts, or intersects) a closed 2D polygon or curve profile
/// (with optional holes, per-vertex corner fillets, draft, and twist) on a principal, datum, or face plane.
pub fn extrude_sketch(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let segments = if let Some(seg_val) = params
        .get("segments")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("segments").filter(|v| !v.is_null()))
    {
        parse_sketch_segments_value(seg_val, "segments", k_to_m)?
    } else {
        Vec::new()
    };

    let profile = if let Some(profile_val) = params
        .get("profile")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("profile").filter(|v| !v.is_null()))
    {
        let profile_arr = profile_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'profile': must be an array of 2D [u, v] points".to_string(),
            )
        })?;
        let pts = parse_2d_loop(profile_arr, "profile", k_to_m)?;
        if segments.is_empty() && pts.len() < 3 {
            return Err(ServerError::InvalidArgument(
                "Invalid 'profile': must contain at least 3 [u, v] points".to_string(),
            ));
        }
        pts
    } else if !segments.is_empty() {
        Vec::new()
    } else {
        return Err(ServerError::InvalidArgument(
            "Missing required argument 'profile' (or 'segments')".to_string(),
        ));
    };

    let holes = if let Some(holes_val) = params
        .get("holes")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("holes").filter(|v| !v.is_null()))
    {
        let holes_arr = holes_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'holes': must be an array of 2D polygon loops".to_string(),
            )
        })?;
        let mut parsed_holes = Vec::with_capacity(holes_arr.len());
        for (h_idx, h_item) in holes_arr.iter().enumerate() {
            let loop_arr = h_item.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'holes[{h_idx}]': must be an array of [u, v] points"
                ))
            })?;
            let loop_pts = parse_2d_loop(loop_arr, &format!("holes[{h_idx}]"), k_to_m)?;
            if loop_pts.len() < 3 {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'holes[{h_idx}]': must contain at least 3 [u, v] points"
                )));
            }
            parsed_holes.push(loop_pts);
        }
        parsed_holes
    } else {
        Vec::new()
    };

    let hole_segments = if let Some(hs_val) = params
        .get("hole_segments")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("hole_segments").filter(|v| !v.is_null()))
    {
        let arr = hs_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'hole_segments': must be an array of segment arrays".to_string(),
            )
        })?;
        let mut parsed = Vec::with_capacity(arr.len());
        for (h_idx, h_item) in arr.iter().enumerate() {
            parsed.push(parse_sketch_segments_value(
                h_item,
                &format!("hole_segments[{h_idx}]"),
                k_to_m,
            )?);
        }
        parsed
    } else {
        Vec::new()
    };

    let operation = match parse_opt_str_strict(params, "operation")?
        .or(parse_opt_str_strict(args, "operation")?)
    {
        Some(op_str) => SketchBooleanOp::from_str_ignore_case(op_str).map_err(ServerError::Cad)?,
        None => SketchBooleanOp::Add,
    };

    let through_all = parse_opt_bool_strict(params, "through_all")?
        .or(parse_opt_bool_strict(args, "through_all")?)
        .unwrap_or(false);

    let depth_opt = parse_opt_f64_strict(params, "depth")?.or(parse_opt_f64_strict(args, "depth")?);
    let depth = match depth_opt {
        Some(d) if d > 0.0 => d * k_to_m,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'depth' must be finite and > 0".to_string(),
            ));
        }
        None if operation == SketchBooleanOp::Cut && through_all => 0.01,
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'depth'".to_string(),
            ));
        }
    };

    let plane = match params
        .get("plane")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("plane").filter(|v| !v.is_null()))
    {
        Some(p_val) => parse_sketch_plane_value(p_val, k_to_m)?,
        None => SketchPlane::Xy,
    };

    let fillet_raw = parse_opt_f64_strict(params, "corner_fillet_radius")?
        .or(parse_opt_f64_strict(args, "corner_fillet_radius")?)
        .or(parse_opt_f64_strict(params, "fillet_radius")?)
        .or(parse_opt_f64_strict(args, "fillet_radius")?)
        .unwrap_or(0.0);
    if fillet_raw < 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'corner_fillet_radius' must be >= 0".to_string(),
        ));
    }
    let corner_fillet_radius = fillet_raw * k_to_m;

    let vertex_fillets = if let Some(vf_val) = params
        .get("vertex_fillets")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("vertex_fillets").filter(|v| !v.is_null()))
    {
        parse_vertex_fillets_value(vf_val, k_to_m)?
    } else {
        Vec::new()
    };

    let draft_angle_deg = parse_opt_f64_strict(params, "draft_angle_deg")?
        .or(parse_opt_f64_strict(args, "draft_angle_deg")?)
        .unwrap_or(0.0);
    if draft_angle_deg.abs() >= 85.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'draft_angle_deg' must be in (-85, 85) degrees".to_string(),
        ));
    }

    let twist_deg = parse_opt_f64_strict(params, "twist_deg")?
        .or(parse_opt_f64_strict(args, "twist_deg")?)
        .unwrap_or(0.0);
    if twist_deg.abs() > 720.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'twist_deg' must be in [-720, 720] degrees".to_string(),
        ));
    }

    let centered = parse_opt_bool_strict(params, "centered")?
        .or(parse_opt_bool_strict(args, "centered")?)
        .unwrap_or(false);

    let position = parse_opt_vec3_strict(params, "position")?
        .or(parse_opt_vec3_strict(args, "position")?)
        .map(|p| scale_vec3(p, k_to_m));
    let rotation_deg = parse_opt_vec3_strict(params, "rotation_deg")?
        .or(parse_opt_vec3_strict(params, "rotation_rpy_deg")?)
        .or(parse_opt_vec3_strict(args, "rotation_deg")?)
        .or(parse_opt_vec3_strict(args, "rotation_rpy_deg")?);
    let feature_name = parse_opt_feature_name(params, args)?;

    let holes_count = holes.len() + hole_segments.len();
    let plane_label = plane.as_str();
    let op = FeatureOp::ExtrudeSketch {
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
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[depth], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("plane".to_string(), json!(plane_label));
        obj.insert("operation".to_string(), json!(operation.as_str()));
        obj.insert("depth".to_string(), json!(depth * k_from_m));
        obj.insert("depth_m".to_string(), json!(depth));
        obj.insert(
            "corner_fillet_radius".to_string(),
            json!(corner_fillet_radius * k_from_m),
        );
        obj.insert("draft_angle_deg".to_string(), json!(draft_angle_deg));
        obj.insert("twist_deg".to_string(), json!(twist_deg));
        obj.insert("through_all".to_string(), json!(through_all));
        obj.insert("centered".to_string(), json!(centered));
        obj.insert("holes_count".to_string(), json!(holes_count));
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `define_datum`: Creates or updates a named 3D datum plane or datum axis on `part_id` (`CAD-02`).
pub fn define_datum(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let name = require_nonempty_str(args, "name")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let kind = parse_opt_str_strict(params, "kind")?
        .or(parse_opt_str_strict(args, "kind")?)
        .unwrap_or("plane")
        .trim()
        .to_ascii_lowercase();

    if kind == "axis" {
        let origin = parse_opt_vec3_strict(params, "origin")?
            .or(parse_opt_vec3_strict(args, "origin")?)
            .map(|p| scale_vec3(p, k_to_m))
            .unwrap_or([0.0, 0.0, 0.0]);
        let direction = parse_opt_vec3_strict(params, "direction")?
            .or(parse_opt_vec3_strict(params, "axis_direction")?)
            .or(parse_opt_vec3_strict(args, "direction")?)
            .ok_or_else(|| {
                ServerError::InvalidArgument("Datum axis requires 'direction' [dx, dy, dz]".into())
            })?;
        let axis = DatumAxis::new(origin, direction).map_err(ServerError::Cad)?;
        let part = state
            .parts
            .get_mut(&part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;
        part.datum_axes.insert(name.clone(), axis);
        return Ok(json!({
            "status": "defined",
            "part_id": part_id,
            "kind": "axis",
            "name": name,
            "origin": scale_vec3(axis.origin, k_from_m),
            "direction": axis.direction,
            "datum_axes_count": part.datum_axes.len(),
            "length_unit": unit.as_str(),
            "units": unit.units_metadata(),
        }));
    }

    if kind != "plane" {
        return Err(ServerError::InvalidArgument(format!(
            "Unsupported datum kind '{kind}'. Expected 'plane' or 'axis'."
        )));
    }

    let method = parse_opt_str_strict(params, "method")?
        .or(parse_opt_str_strict(args, "method")?)
        .unwrap_or("auto")
        .trim()
        .to_ascii_lowercase();

    let datum_plane = match method.as_str() {
        "offset_principal" => {
            let base_str = parse_opt_str_strict(params, "base")?
                .or(parse_opt_str_strict(args, "base")?)
                .unwrap_or("xy");
            let base = PrincipalPlane::from_str_ignore_case(base_str).map_err(ServerError::Cad)?;
            let offset = parse_opt_f64_strict(params, "offset")?
                .or(parse_opt_f64_strict(args, "offset")?)
                .unwrap_or(0.0)
                * k_to_m;
            DatumPlane::from_principal(base, offset)
        }
        "three_points" => {
            let pts_val = params
                .get("points")
                .or_else(|| args.get("points"))
                .ok_or_else(|| {
                    ServerError::InvalidArgument("three_points method requires 'points' [p0, p1, p2]".into())
                })?;
            let arr = pts_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'points': must be array of 3 [x, y, z] points".into())
            })?;
            if arr.len() != 3 {
                return Err(ServerError::InvalidArgument(
                    "three_points method requires exactly 3 points".into(),
                ));
            }
            let p0 = parse_3d_pt(&arr[0], "points[0]", k_to_m)?;
            let p1 = parse_3d_pt(&arr[1], "points[1]", k_to_m)?;
            let p2 = parse_3d_pt(&arr[2], "points[2]", k_to_m)?;
            DatumPlane::from_three_points(p0, p1, p2).map_err(ServerError::Cad)?
        }
        "from_face" => {
            let face_sel = parse_opt_str_strict(params, "face")?
                .or(parse_opt_str_strict(args, "face")?)
                .ok_or_else(|| {
                    ServerError::InvalidArgument("from_face method requires 'face' selector".into())
                })?;
            let offset = parse_opt_f64_strict(params, "offset")?
                .or(parse_opt_f64_strict(args, "offset")?)
                .unwrap_or(0.0)
                * k_to_m;
            let part = state
                .parts
                .get(&part_id)
                .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;
            let face = resolve_single_face_on_mesh(part.mesh(), face_sel).map_err(ServerError::Cad)?;
            let base = DatumPlane::from_origin_normal(face.sample_point, face.normal_or_axis, None)
                .map_err(ServerError::Cad)?;
            base.offset(offset)
        }
        "from_datum" | "angled" => {
            let part = state
                .parts
                .get(&part_id)
                .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;
            let base_plane = if let Some(src_name) = parse_opt_str_strict(params, "source_datum")?
                .or(parse_opt_str_strict(args, "source_datum")?)
            {
                *part.datum_planes.get(src_name.trim()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Source datum plane '{src_name}' not found"))
                })?
            } else if let Some(base_str) =
                parse_opt_str_strict(params, "base")?.or(parse_opt_str_strict(args, "base")?)
            {
                let pp = PrincipalPlane::from_str_ignore_case(base_str).map_err(ServerError::Cad)?;
                DatumPlane::from_principal(pp, 0.0)
            } else if let Some(face_sel) =
                parse_opt_str_strict(params, "face")?.or(parse_opt_str_strict(args, "face")?)
            {
                let face =
                    resolve_single_face_on_mesh(part.mesh(), face_sel).map_err(ServerError::Cad)?;
                DatumPlane::from_origin_normal(face.sample_point, face.normal_or_axis, None)
                    .map_err(ServerError::Cad)?
            } else {
                DatumPlane::from_principal(PrincipalPlane::Xy, 0.0)
            };

            let offset = parse_opt_f64_strict(params, "offset")?
                .or(parse_opt_f64_strict(args, "offset")?)
                .unwrap_or(0.0)
                * k_to_m;
            let shifted = base_plane.offset(offset);

            if let Some(angle_deg) = parse_opt_f64_strict(params, "angle_deg")?
                .or(parse_opt_f64_strict(args, "angle_deg")?)
            {
                let (ax_orig, ax_dir) = if let Some(ax_name) = parse_opt_str_strict(params, "datum_axis")?
                    .or(parse_opt_str_strict(args, "datum_axis")?)
                {
                    let ax = part.datum_axes.get(ax_name.trim()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!("Datum axis '{ax_name}' not found"))
                    })?;
                    (ax.origin, ax.direction)
                } else {
                    let ao = parse_opt_vec3_strict(params, "axis_origin")?
                        .or(parse_opt_vec3_strict(args, "axis_origin")?)
                        .map(|p| scale_vec3(p, k_to_m))
                        .unwrap_or(shifted.origin);
                    let ad = parse_opt_vec3_strict(params, "axis_direction")?
                        .or(parse_opt_vec3_strict(args, "axis_direction")?)
                        .unwrap_or(shifted.u_axis);
                    (ao, ad)
                };
                shifted
                    .angled_around_axis(ax_orig, ax_dir, angle_deg)
                    .map_err(ServerError::Cad)?
            } else {
                shifted
            }
        }
        "origin_normal" | "auto" => {
            if let (Some(orig), Some(norm)) = (
                parse_opt_vec3_strict(params, "origin")?.or(parse_opt_vec3_strict(args, "origin")?),
                parse_opt_vec3_strict(params, "normal")?.or(parse_opt_vec3_strict(args, "normal")?),
            ) {
                let u_axis = parse_opt_vec3_strict(params, "u_axis")?
                    .or(parse_opt_vec3_strict(args, "u_axis")?);
                DatumPlane::from_origin_normal(scale_vec3(orig, k_to_m), norm, u_axis)
                    .map_err(ServerError::Cad)?
            } else if let Some(pts_val) = params.get("points").or_else(|| args.get("points")) {
                let arr = pts_val.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'points': must be 3 [x,y,z] points".into())
                })?;
                if arr.len() != 3 {
                    return Err(ServerError::InvalidArgument(
                        "Invalid 'points': expected 3 points".into(),
                    ));
                }
                DatumPlane::from_three_points(
                    parse_3d_pt(&arr[0], "points[0]", k_to_m)?,
                    parse_3d_pt(&arr[1], "points[1]", k_to_m)?,
                    parse_3d_pt(&arr[2], "points[2]", k_to_m)?,
                )
                .map_err(ServerError::Cad)?
            } else if let Some(face_sel) =
                parse_opt_str_strict(params, "face")?.or(parse_opt_str_strict(args, "face")?)
            {
                let offset = parse_opt_f64_strict(params, "offset")?
                    .or(parse_opt_f64_strict(args, "offset")?)
                    .unwrap_or(0.0)
                    * k_to_m;
                let part = state
                    .parts
                    .get(&part_id)
                    .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;
                let face =
                    resolve_single_face_on_mesh(part.mesh(), face_sel).map_err(ServerError::Cad)?;
                DatumPlane::from_origin_normal(face.sample_point, face.normal_or_axis, None)
                    .map_err(ServerError::Cad)?
                    .offset(offset)
            } else if let Some(base_str) =
                parse_opt_str_strict(params, "base")?.or(parse_opt_str_strict(args, "base")?)
            {
                let pp = PrincipalPlane::from_str_ignore_case(base_str).map_err(ServerError::Cad)?;
                let offset = parse_opt_f64_strict(params, "offset")?
                    .or(parse_opt_f64_strict(args, "offset")?)
                    .unwrap_or(0.0)
                    * k_to_m;
                DatumPlane::from_principal(pp, offset)
            } else {
                return Err(ServerError::InvalidArgument(
                    "define_datum plane requires origin+normal, points, face, or base+offset".into(),
                ));
            }
        }
        other => {
            return Err(ServerError::InvalidArgument(format!(
                "Unsupported datum plane method '{other}'"
            )));
        }
    };

    let part = state
        .parts
        .get_mut(&part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;
    part.datum_planes.insert(name.clone(), datum_plane);

    Ok(json!({
        "status": "defined",
        "part_id": part_id,
        "kind": "plane",
        "name": name,
        "origin": scale_vec3(datum_plane.origin, k_from_m),
        "normal": datum_plane.normal,
        "u_axis": datum_plane.u_axis,
        "v_axis": datum_plane.v_axis(),
        "datum_planes_count": part.datum_planes.len(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// `linear_pattern`: Patterns the entire solid (or a specific preceding feature via `feature_id`)
/// along 1 or 2 linear directions.
pub fn linear_pattern(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let direction = parse_opt_vec3_strict(params, "direction")?
        .or(parse_opt_vec3_strict(args, "direction")?)
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Missing required argument 'direction' [dx, dy, dz]".to_string(),
            )
        })?;
    validate_nonzero_vec3(direction, "direction")?;

    let count_u64 = parse_opt_u64_strict(params, "count")?
        .or(parse_opt_u64_strict(args, "count")?)
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'count'".to_string()))?;
    if count_u64 < 2 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'count' must be >= 2, got {count_u64}"
        )));
    }
    let count = usize::try_from(count_u64)
        .map_err(|_| ServerError::InvalidArgument("Argument 'count' is out of range".to_string()))?;

    let spacing_raw = parse_opt_f64_strict(params, "spacing")?
        .or(parse_opt_f64_strict(args, "spacing")?)
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'spacing'".to_string()))?;
    if spacing_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'spacing' must be finite and > 0".to_string(),
        ));
    }
    let spacing = spacing_raw * k_to_m;

    let direction_2 = parse_opt_vec3_strict(params, "direction_2")?
        .or(parse_opt_vec3_strict(args, "direction_2")?);
    if let Some(d2) = direction_2 {
        validate_nonzero_vec3(d2, "direction_2")?;
    }

    let count_2 = match parse_opt_u64_strict(params, "count_2")?.or(parse_opt_u64_strict(args, "count_2")?) {
        Some(c2) if c2 < 2 => {
            return Err(ServerError::InvalidArgument(format!(
                "Argument 'count_2' must be >= 2, got {c2}"
            )));
        }
        Some(c2) => Some(usize::try_from(c2).map_err(|_| {
            ServerError::InvalidArgument("Argument 'count_2' is out of range".to_string())
        })?),
        None => None,
    };

    let spacing_2 = match parse_opt_f64_strict(params, "spacing_2")?
        .or(parse_opt_f64_strict(args, "spacing_2")?)
    {
        Some(sp2) if sp2 <= 0.0 => {
            return Err(ServerError::InvalidArgument(
                "Argument 'spacing_2' must be finite and > 0".to_string(),
            ));
        }
        Some(sp2) => Some(sp2 * k_to_m),
        None => None,
    };

    match (direction_2, count_2, spacing_2) {
        (None, None, None) | (Some(_), Some(_), Some(_)) => {}
        _ => {
            return Err(ServerError::InvalidArgument(
                "2D linear pattern requires all three of 'direction_2', 'count_2', and 'spacing_2'"
                    .to_string(),
            ));
        }
    }

    let feature_id = parse_opt_feature_uuid(params, args)?;
    let feature_name = parse_opt_feature_name(params, args)?;

    let mut extra_dims_m = vec![spacing];
    if let Some(sp2) = spacing_2 {
        extra_dims_m.push(sp2);
    }

    let op = FeatureOp::LinearPattern {
        direction,
        count,
        spacing,
        direction_2,
        count_2,
        spacing_2,
        feature_id,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &extra_dims_m, unit)?;

    let total_instances = count * count_2.unwrap_or(1);
    if let Some(obj) = resp.as_object_mut() {
        obj.insert("count".to_string(), json!(count));
        obj.insert("count_2".to_string(), json!(count_2));
        obj.insert("total_instances".to_string(), json!(total_instances));
        obj.insert("spacing".to_string(), json!(spacing * k_from_m));
        obj.insert(
            "spacing_2".to_string(),
            json!(spacing_2.map(|s| s * k_from_m)),
        );
        obj.insert(
            "target_feature_id".to_string(),
            json!(feature_id.map(|u| u.to_string())),
        );
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `circular_pattern`: Patterns the entire solid (or a specific preceding feature via `feature_id`)
/// around a 3D axis `(axis_origin, axis_direction)`.
pub fn circular_pattern(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let axis_origin = parse_opt_vec3_strict(params, "axis_origin")?
        .or(parse_opt_vec3_strict(args, "axis_origin")?)
        .map(|p| scale_vec3(p, k_to_m))
        .unwrap_or([0.0, 0.0, 0.0]);

    let axis_direction = parse_opt_vec3_strict(params, "axis_direction")?
        .or(parse_opt_vec3_strict(params, "axis")?)
        .or(parse_opt_vec3_strict(args, "axis_direction")?)
        .or(parse_opt_vec3_strict(args, "axis")?)
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Missing required argument 'axis_direction' [dx, dy, dz]".to_string(),
            )
        })?;
    validate_nonzero_vec3(axis_direction, "axis_direction")?;

    let count_u64 = parse_opt_u64_strict(params, "count")?
        .or(parse_opt_u64_strict(args, "count")?)
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'count'".to_string()))?;
    if count_u64 < 2 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'count' must be >= 2, got {count_u64}"
        )));
    }
    let count = usize::try_from(count_u64)
        .map_err(|_| ServerError::InvalidArgument("Argument 'count' is out of range".to_string()))?;

    let total_angle_deg = parse_opt_f64_strict(params, "total_angle_deg")?
        .or(parse_opt_f64_strict(params, "angle_deg")?)
        .or(parse_opt_f64_strict(args, "total_angle_deg")?)
        .or(parse_opt_f64_strict(args, "angle_deg")?)
        .unwrap_or(360.0);
    if total_angle_deg.abs() <= 1e-9 || total_angle_deg.abs() > 360.0 + 1e-9 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'total_angle_deg' must be in (0, 360] degrees (or [-360, 0)), got {total_angle_deg}"
        )));
    }

    let feature_id = parse_opt_feature_uuid(params, args)?;
    let feature_name = parse_opt_feature_name(params, args)?;

    let op = FeatureOp::CircularPattern {
        axis_origin,
        axis_direction,
        count,
        total_angle_deg,
        feature_id,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("count".to_string(), json!(count));
        obj.insert("total_angle_deg".to_string(), json!(total_angle_deg));
        obj.insert(
            "axis_origin".to_string(),
            json!(scale_vec3(axis_origin, k_from_m)),
        );
        obj.insert("axis_direction".to_string(), json!(axis_direction));
        obj.insert(
            "target_feature_id".to_string(),
            json!(feature_id.map(|u| u.to_string())),
        );
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `mirror_part`: Mirrors a CAD part across a 3D plane (`plane_origin`, `plane_normal`),
/// either in place (optionally unioning with the original via `keep_original`) or into `new_part_id`.
pub fn mirror_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let source_part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let plane_origin = parse_opt_vec3_strict(params, "plane_origin")?
        .or(parse_opt_vec3_strict(args, "plane_origin")?)
        .map(|p| scale_vec3(p, k_to_m))
        .unwrap_or([0.0, 0.0, 0.0]);

    let plane_normal = if let Some(n) = parse_opt_vec3_strict(params, "plane_normal")?
        .or(parse_opt_vec3_strict(args, "plane_normal")?)
    {
        n
    } else if let Some(plane_str) = parse_opt_str_strict(params, "plane")?
        .or(parse_opt_str_strict(args, "plane")?)
    {
        match PrincipalPlane::from_str_ignore_case(plane_str).map_err(ServerError::Cad)? {
            PrincipalPlane::Xy => [0.0, 0.0, 1.0],
            PrincipalPlane::Xz => [0.0, 1.0, 0.0],
            PrincipalPlane::Yz => [1.0, 0.0, 0.0],
        }
    } else {
        return Err(ServerError::InvalidArgument(
            "Missing required argument 'plane_normal' [nx, ny, nz] (or 'plane': 'xy'|'xz'|'yz')"
                .to_string(),
        ));
    };
    validate_nonzero_vec3(plane_normal, "plane_normal")?;

    let keep_original = parse_opt_bool_strict(params, "keep_original")?
        .or(parse_opt_bool_strict(args, "keep_original")?)
        .unwrap_or(false);

    let new_part_id = match parse_opt_str_strict(params, "new_part_id")?
        .or(parse_opt_str_strict(args, "new_part_id")?)
    {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'new_part_id' cannot be empty".to_string(),
                ));
            }
            if trimmed.eq_ignore_ascii_case("ground") || trimmed.eq_ignore_ascii_case("world") {
                return Err(ServerError::InvalidArgument(format!(
                    "Part id '{trimmed}' is reserved ('ground' and 'world' are reserved static physics anchors)"
                )));
            }
            if state.parts.contains_key(trimmed) {
                return Err(ServerError::InvalidArgument(format!(
                    "Part with id '{trimmed}' already exists"
                )));
            }
            Some(trimmed.to_string())
        }
        None => None,
    };

    let opt_name = parse_opt_feature_name(params, args)?;
    let op = FeatureOp::Mirror {
        plane_origin,
        plane_normal,
        keep_original,
    };

    if let Some(target_part_id) = new_part_id {
        let source_part = state
            .parts
            .get(&source_part_id)
            .ok_or_else(|| ServerError::PartNotFound(source_part_id.clone()))?;

        let mut mirrored = source_part.clone();
        mirrored.id = target_part_id.clone();
        mirrored.name = opt_name.unwrap_or_else(|| format!("{} (Mirrored)", source_part.name));
        mirrored.ensure_imported_mesh_in_dag();
        let feature_id = mirrored.dag.add_feature(op, Some("Mirror".to_string()));
        mirrored.rebuild().map_err(ServerError::Cad)?;
        mirrored.revision = 1;

        if !mirrored.mesh.vertices.is_empty() {
            state
                .physics_world
                .add_part(&mirrored, !mirrored.is_fixed)
                .map_err(ServerError::Physics)?;
        }

        let aabb = mirrored.bounding_box();
        let volume_m3 = mirrored.volume();
        let tri_count = mirrored.mesh.triangle_count();
        let vert_count = mirrored.mesh.vertex_count();
        let mesh_clone = mirrored.mesh.clone();
        let warnings = state.check_scale_sanity(&mirrored, &[], None, unit);

        state.parts.insert(target_part_id.clone(), mirrored);
        if !mesh_clone.vertices.is_empty() {
            state.send_gui_mesh(&mesh_clone);
        }

        let mut resp = json!({
            "part_id": target_part_id,
            "source_part_id": source_part_id,
            "feature_id": feature_id.to_string(),
            "revision": 1,
            "created_new_part": true,
            "keep_original": keep_original,
            "plane_origin": scale_vec3(plane_origin, k_from_m),
            "plane_normal": plane_normal,
            "bounding_box": {
                "min": scale_vec3(aabb.min, k_from_m),
                "max": scale_vec3(aabb.max, k_from_m),
                "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
            },
            "volume": volume_m3 * k_from_m.powi(3),
            "volume_m3": volume_m3,
            "triangle_count": tri_count,
            "vertex_count": vert_count,
            "length_unit": unit.as_str(),
            "units": unit.units_metadata(),
            "warnings": warnings,
        });
        super::requirements::attach_auto_check_if_enabled(state, Some(&target_part_id), &mut resp);
        return Ok(resp);
    }

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &source_part_id, op, opt_name, &[], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("source_part_id".to_string(), json!(source_part_id));
        obj.insert("created_new_part".to_string(), json!(false));
        obj.insert("keep_original".to_string(), json!(keep_original));
        obj.insert(
            "plane_origin".to_string(),
            json!(scale_vec3(plane_origin, k_from_m)),
        );
        obj.insert("plane_normal".to_string(), json!(plane_normal));
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&source_part_id), &mut resp);
    Ok(resp)
}

fn parse_opt_nonempty_face_arg(
    params: &Value,
    args: &Value,
    field: &str,
) -> Result<Option<String>, ServerError> {
    let raw = parse_opt_str_strict(params, field)?.or(parse_opt_str_strict(args, field)?);
    let Some(s) = raw else {
        return Ok(None);
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Argument '{field}' cannot be an empty string"
        )));
    }
    Ok(Some(trimmed.to_string()))
}

/// `fillet_edges`: Rounds (fillets) sharp or face-pair-selected edges of a CAD part with
/// constant circular arc radius (handling both convex outside edges and concave inner corners).
pub fn fillet_edges(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let radius_raw = parse_opt_f64_strict(params, "radius")?
        .or(parse_opt_f64_strict(args, "radius")?)
        .or(parse_opt_f64_strict(params, "radius_start")?)
        .or(parse_opt_f64_strict(args, "radius_start")?)
        .or(parse_opt_f64_strict(params, "fillet_radius")?)
        .or(parse_opt_f64_strict(args, "fillet_radius")?)
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'radius'".to_string()))?;
    if radius_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'radius' must be finite and > 0".to_string(),
        ));
    }
    let radius = radius_raw * k_to_m;

    let radius_end = parse_opt_f64_strict(params, "radius_end")?
        .or(parse_opt_f64_strict(args, "radius_end")?)
        .map(|r| r * k_to_m);
    if let Some(re) = radius_end {
        if !re.is_finite() || re <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "Argument 'radius_end' must be finite and > 0".to_string(),
            ));
        }
    }

    let radius_points = if let Some(rp_val) = params
        .get("radius_points")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("radius_points").filter(|v| !v.is_null()))
    {
        let arr = rp_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument("Invalid 'radius_points': expected array of [s, radius]".into())
        })?;
        let mut pts = Vec::with_capacity(arr.len());
        for (i, item) in arr.iter().enumerate() {
            let p = item.as_array().filter(|a| a.len() == 2).ok_or_else(|| {
                ServerError::InvalidArgument(format!("Invalid 'radius_points[{i}]': expected [s, r]"))
            })?;
            let s = p[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                ServerError::InvalidArgument(format!("Invalid 'radius_points[{i}][0]'"))
            })?;
            let r = p[1].as_f64().filter(|x| x.is_finite() && *x > 0.0).ok_or_else(|| {
                ServerError::InvalidArgument(format!("Invalid 'radius_points[{i}][1]': must be > 0"))
            })?;
            pts.push([s, r * k_to_m]);
        }
        pts
    } else {
        Vec::new()
    };

    let segments = match parse_opt_u64_strict(params, "segments")?.or(parse_opt_u64_strict(args, "segments")?) {
        Some(s) if s < 2 => {
            return Err(ServerError::InvalidArgument(format!(
                "Argument 'segments' must be >= 2, got {s}"
            )));
        }
        Some(s) => usize::try_from(s).map_err(|_| {
            ServerError::InvalidArgument("Argument 'segments' is out of range".to_string())
        })?,
        None => 8,
    };

    let face_a = parse_opt_nonempty_face_arg(params, args, "face_a")?;
    let face_b = parse_opt_nonempty_face_arg(params, args, "face_b")?;
    let feature_name = parse_opt_feature_name(params, args)?;

    let op = FeatureOp::FilletEdges {
        face_a: face_a.clone(),
        face_b: face_b.clone(),
        radius,
        radius_end,
        radius_points: radius_points.clone(),
        segments,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[radius], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("radius".to_string(), json!(radius * k_from_m));
        obj.insert("radius_m".to_string(), json!(radius));
        if let Some(re) = radius_end {
            obj.insert("radius_end".to_string(), json!(re * k_from_m));
        }
        obj.insert("segments".to_string(), json!(segments));
        obj.insert("face_a".to_string(), json!(face_a));
        obj.insert("face_b".to_string(), json!(face_b));
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `chamfer_edges`: Bevels (chamfers) sharp or face-pair-selected edges of a CAD part with
/// symmetric setback `distance` (handling both convex outside edges and concave inner corners).
pub fn chamfer_edges(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let distance_raw = parse_opt_f64_strict(params, "distance")?
        .or(parse_opt_f64_strict(args, "distance")?)
        .or(parse_opt_f64_strict(params, "chamfer_distance")?)
        .or(parse_opt_f64_strict(args, "chamfer_distance")?)
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'distance'".to_string())
        })?;
    if distance_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'distance' must be finite and > 0".to_string(),
        ));
    }
    let distance = distance_raw * k_to_m;

    let face_a = parse_opt_nonempty_face_arg(params, args, "face_a")?;
    let face_b = parse_opt_nonempty_face_arg(params, args, "face_b")?;
    let feature_name = parse_opt_feature_name(params, args)?;

    let op = FeatureOp::ChamferEdges {
        face_a: face_a.clone(),
        face_b: face_b.clone(),
        distance,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[distance], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("distance".to_string(), json!(distance * k_from_m));
        obj.insert("distance_m".to_string(), json!(distance));
        obj.insert("face_a".to_string(), json!(face_a));
        obj.insert("face_b".to_string(), json!(face_b));
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `shell_part`: Hollows out a solid CAD part leaving uniform `wall_thickness` with
/// specified `open_faces` cleanly opened.
pub fn shell_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let wall_raw = parse_opt_f64_strict(params, "wall_thickness")?
        .or(parse_opt_f64_strict(args, "wall_thickness")?)
        .or(parse_opt_f64_strict(params, "thickness")?)
        .or(parse_opt_f64_strict(args, "thickness")?)
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'wall_thickness'".to_string())
        })?;
    if wall_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'wall_thickness' must be finite and > 0".to_string(),
        ));
    }
    let wall_thickness = wall_raw * k_to_m;

    let open_faces = if let Some(val) = params
        .get("open_faces")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("open_faces").filter(|v| !v.is_null()))
    {
        let arr = val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'open_faces': must be an array of face name strings".to_string(),
            )
        })?;
        let mut parsed = Vec::with_capacity(arr.len());
        for (idx, item) in arr.iter().enumerate() {
            let s = item
                .as_str()
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'open_faces[{idx}]': must be a non-empty string"
                    ))
                })?;
            parsed.push(s.to_string());
        }
        parsed
    } else if let Some(single) = parse_opt_nonempty_face_arg(params, args, "open_face")? {
        vec![single]
    } else {
        Vec::new()
    };

    let feature_name = parse_opt_feature_name(params, args)?;

    let op = FeatureOp::ShellPart {
        open_faces: open_faces.clone(),
        wall_thickness,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[wall_thickness], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert(
            "wall_thickness".to_string(),
            json!(wall_thickness * k_from_m),
        );
        obj.insert("wall_thickness_m".to_string(), json!(wall_thickness));
        obj.insert("open_faces".to_string(), json!(open_faces));
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

struct ParsedSketchLoops {
    profile: Vec<[f64; 2]>,
    segments: Vec<SketchSegment>,
    holes: Vec<Vec<[f64; 2]>>,
    hole_segments: Vec<Vec<SketchSegment>>,
    corner_fillet_radius: f64,
    vertex_fillets: Vec<VertexFillet>,
}

fn parse_sketch_loops_from_obj(
    primary: &Value,
    fallback: &Value,
    label: &str,
    k_to_m: f64,
) -> Result<ParsedSketchLoops, ServerError> {
    let get_val = |key: &str| {
        primary
            .get(key)
            .filter(|v| !v.is_null())
            .or_else(|| fallback.get(key).filter(|v| !v.is_null()))
    };

    let segments = if let Some(seg_val) = get_val("segments") {
        parse_sketch_segments_value(seg_val, &format!("{label}.segments"), k_to_m)?
    } else {
        Vec::new()
    };

    let profile = if let Some(profile_val) = get_val("profile") {
        let arr = profile_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid '{label}.profile': must be array of 2D [u, v] points"
            ))
        })?;
        let pts = parse_2d_loop(arr, &format!("{label}.profile"), k_to_m)?;
        if segments.is_empty() && pts.len() < 3 {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid '{label}.profile': requires at least 3 [u, v] points"
            )));
        }
        pts
    } else if !segments.is_empty() {
        Vec::new()
    } else {
        return Err(ServerError::InvalidArgument(format!(
            "Missing required '{label}.profile' (or '{label}.segments')"
        )));
    };

    let holes = if let Some(holes_val) = get_val("holes") {
        let arr = holes_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(format!("Invalid '{label}.holes': must be array of loops"))
        })?;
        let mut parsed = Vec::with_capacity(arr.len());
        for (h_idx, h_item) in arr.iter().enumerate() {
            let larr = h_item.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid '{label}.holes[{h_idx}]': must be array of [u, v] points"
                ))
            })?;
            let pts = parse_2d_loop(larr, &format!("{label}.holes[{h_idx}]"), k_to_m)?;
            if pts.len() < 3 {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid '{label}.holes[{h_idx}]': requires at least 3 points"
                )));
            }
            parsed.push(pts);
        }
        parsed
    } else {
        Vec::new()
    };

    let hole_segments = if let Some(hs_val) = get_val("hole_segments") {
        let arr = hs_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid '{label}.hole_segments': must be array of segment arrays"
            ))
        })?;
        let mut parsed = Vec::with_capacity(arr.len());
        for (h_idx, item) in arr.iter().enumerate() {
            parsed.push(parse_sketch_segments_value(
                item,
                &format!("{label}.hole_segments[{h_idx}]"),
                k_to_m,
            )?);
        }
        parsed
    } else {
        Vec::new()
    };

    let fillet_raw = parse_opt_f64_strict(primary, "corner_fillet_radius")?
        .or(parse_opt_f64_strict(fallback, "corner_fillet_radius")?)
        .or(parse_opt_f64_strict(primary, "fillet_radius")?)
        .or(parse_opt_f64_strict(fallback, "fillet_radius")?)
        .unwrap_or(0.0);
    if fillet_raw < 0.0 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument '{label}.corner_fillet_radius' must be >= 0"
        )));
    }
    let vertex_fillets = if let Some(vf_val) = get_val("vertex_fillets") {
        parse_vertex_fillets_value(vf_val, k_to_m)?
    } else {
        Vec::new()
    };

    Ok(ParsedSketchLoops {
        profile,
        segments,
        holes,
        hole_segments,
        corner_fillet_radius: fillet_raw * k_to_m,
        vertex_fillets,
    })
}

/// `loft_profiles`: Multi-section 3D loft with optional guide curves, smooth spline interpolation, and wall thickness (`CAD-04`).
pub fn loft_profiles(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let sec_val = params
        .get("sections")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("sections").filter(|v| !v.is_null()))
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'sections'".into()))?;
    let sec_arr = sec_val.as_array().ok_or_else(|| {
        ServerError::InvalidArgument("Invalid 'sections': must be an array of section objects".into())
    })?;
    if sec_arr.len() < 2 {
        return Err(ServerError::InvalidArgument(
            "Loft requires at least 2 sections".into(),
        ));
    }

    let empty = Value::Null;
    let mut sections = Vec::with_capacity(sec_arr.len());
    const ALLOWED_LOFT_SECTION_KEYS: &[&str] = &[
        "profile",
        "segments",
        "holes",
        "hole_segments",
        "corner_fillet_radius",
        "fillet_radius",
        "vertex_fillets",
        "plane",
        "z_offset",
        "offset",
        "base",
        "datum",
        "datum_name",
        "face",
        "face_selector",
        "origin",
        "center",
        "normal",
        "u_axis",
        "position",
        "twist_deg",
        "scale",
        "pivot",
    ];
    for (idx, item) in sec_arr.iter().enumerate() {
        let sec_obj = item.as_object().ok_or_else(|| {
            ServerError::InvalidArgument(format!("Invalid 'sections[{idx}]': must be a JSON object"))
        })?;
        for key in sec_obj.keys() {
            if !ALLOWED_LOFT_SECTION_KEYS.contains(&key.as_str()) {
                return Err(ServerError::InvalidArgument(format!(
                    "Unknown field '{key}' in sections[{idx}]. Supported section fields: profile/segments, holes/hole_segments, plane (or shorthand base+offset / origin+normal / z_offset / datum / face / position), scale, twist_deg, pivot, corner_fillet_radius, vertex_fillets"
                )));
            }
        }

        let origin_val = sec_obj
            .get("origin")
            .filter(|v| !v.is_null())
            .or_else(|| sec_obj.get("center").filter(|v| !v.is_null()));
        let normal_val = sec_obj.get("normal").filter(|v| !v.is_null());
        if origin_val.is_some() ^ normal_val.is_some() {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid 'sections[{idx}]': 'origin'/'center' and 'normal' must both be provided together"
            )));
        }
        if sec_obj.get("u_axis").filter(|v| !v.is_null()).is_some()
            && (sec_obj.get("plane").filter(|v| !v.is_null()).is_some() || origin_val.is_none())
        {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid 'sections[{idx}]': 'u_axis' can only be used with shorthand 'origin'/'center' + 'normal'"
            )));
        }
        let section_pos = if let Some(pos_v) = sec_obj.get("position").filter(|v| !v.is_null()) {
            Some(parse_3d_pt(pos_v, &format!("sections[{idx}].position"), k_to_m)?)
        } else {
            None
        };

        let loops = parse_sketch_loops_from_obj(item, &empty, &format!("sections[{idx}]"), k_to_m)?;
        let plane = if let Some(pv) = sec_obj.get("plane").filter(|v| !v.is_null()) {
            let parsed = parse_sketch_plane_value(pv, k_to_m)?;
            match parsed {
                SketchPlane::Xy | SketchPlane::Xz | SketchPlane::Yz => {
                    if let Some(origin) = section_pos {
                        let principal = match parsed {
                            SketchPlane::Xy => PrincipalPlane::Xy,
                            SketchPlane::Xz => PrincipalPlane::Xz,
                            SketchPlane::Yz => PrincipalPlane::Yz,
                            _ => unreachable!(),
                        };
                        let datum = DatumPlane::from_principal(principal, 0.0);
                        SketchPlane::Custom {
                            origin,
                            normal: datum.normal,
                            u_axis: Some(datum.u_axis),
                        }
                    } else {
                        parsed
                    }
                }
                other => {
                    if section_pos.is_some() {
                        return Err(ServerError::InvalidArgument(format!(
                            "Invalid 'sections[{idx}]': 'position' cannot be combined with a non-principal 'plane' that already defines origin, offset, datum, or face"
                        )));
                    }
                    other
                }
            }
        } else if let (Some(orig_v), Some(norm_v)) = (origin_val, normal_val) {
            let origin = parse_3d_pt(orig_v, &format!("sections[{idx}].origin"), k_to_m)?;
            let normal = parse_3d_pt(norm_v, &format!("sections[{idx}].normal"), 1.0)?;
            let u_axis = match sec_obj.get("u_axis").filter(|v| !v.is_null()) {
                None => None,
                Some(v) => Some(parse_3d_pt(v, &format!("sections[{idx}].u_axis"), 1.0)?),
            };
            let _ = DatumPlane::from_origin_normal(origin, normal, u_axis).map_err(ServerError::Cad)?;
            SketchPlane::Custom {
                origin,
                normal,
                u_axis,
            }
        } else if sec_obj.get("datum").filter(|v| !v.is_null()).is_some()
            || sec_obj.get("datum_name").filter(|v| !v.is_null()).is_some()
            || sec_obj.get("face").filter(|v| !v.is_null()).is_some()
            || sec_obj.get("face_selector").filter(|v| !v.is_null()).is_some()
            || sec_obj.get("base").filter(|v| !v.is_null()).is_some()
        {
            parse_sketch_plane_value(item, k_to_m)?
        } else if let Some(offset_raw) = parse_opt_f64_strict(item, "z_offset")?
            .or(parse_opt_f64_strict(item, "offset")?)
        {
            SketchPlane::OffsetPrincipal {
                base: PrincipalPlane::Xy,
                offset: offset_raw * k_to_m,
            }
        } else if let Some(origin) = section_pos {
            SketchPlane::Custom {
                origin,
                normal: [0.0, 0.0, 1.0],
                u_axis: None,
            }
        } else {
            SketchPlane::Xy
        };
        let twist_deg = parse_opt_f64_strict(item, "twist_deg")?.unwrap_or(0.0);
        let scale = parse_opt_f64_strict(item, "scale")?.unwrap_or(1.0);
        let pivot = if let Some(pv) = item.get("pivot").filter(|v| !v.is_null()) {
            Some(parse_2d_pt(pv, &format!("sections[{idx}].pivot"), k_to_m)?)
        } else {
            None
        };
        sections.push(LoftSection {
            profile: loops.profile,
            segments: loops.segments,
            holes: loops.holes,
            hole_segments: loops.hole_segments,
            plane,
            corner_fillet_radius: loops.corner_fillet_radius,
            vertex_fillets: loops.vertex_fillets,
            twist_deg,
            scale,
            pivot,
        });
    }

    let guide_curves = if let Some(gc_val) = params
        .get("guide_curves")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("guide_curves").filter(|v| !v.is_null()))
    {
        let arr = gc_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument("Invalid 'guide_curves': must be array of 3D polylines".into())
        })?;
        let mut parsed = Vec::with_capacity(arr.len());
        for (g_idx, c_val) in arr.iter().enumerate() {
            let pts_arr = c_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(format!("Invalid 'guide_curves[{g_idx}]': expected array"))
            })?;
            let mut pts = Vec::with_capacity(pts_arr.len());
            for (p_idx, p_val) in pts_arr.iter().enumerate() {
                pts.push(parse_3d_pt(p_val, &format!("guide_curves[{g_idx}][{p_idx}]"), k_to_m)?);
            }
            parsed.push(pts);
        }
        parsed
    } else {
        Vec::new()
    };

    let interpolation = match parse_opt_str_strict(params, "interpolation")?
        .or(parse_opt_str_strict(args, "interpolation")?)
    {
        Some(s) => LoftInterpolation::from_str_ignore_case(s).map_err(ServerError::Cad)?,
        None => LoftInterpolation::Linear,
    };
    let seam_alignment = match parse_opt_str_strict(params, "seam_alignment")?
        .or(parse_opt_str_strict(args, "seam_alignment")?)
    {
        Some(s) => SeamAlignment::from_str_ignore_case(s).map_err(ServerError::Cad)?,
        None => SeamAlignment::AutoMinTwist,
    };
    let wall_thickness = parse_opt_f64_strict(params, "wall_thickness")?
        .or(parse_opt_f64_strict(args, "wall_thickness")?)
        .unwrap_or(0.0)
        * k_to_m;
    let u_samples = params
        .get("u_samples")
        .or_else(|| args.get("u_samples"))
        .and_then(|v| v.as_u64())
        .map(|n| n as usize);
    let v_substeps = params
        .get("v_substeps")
        .or_else(|| args.get("v_substeps"))
        .and_then(|v| v.as_u64())
        .map(|n| n as usize);
    let closed_caps = parse_opt_bool_strict(params, "closed_caps")?
        .or(parse_opt_bool_strict(args, "closed_caps")?)
        .unwrap_or(true);
    let operation = match parse_opt_str_strict(params, "operation")?
        .or(parse_opt_str_strict(args, "operation")?)
    {
        Some(s) => SketchBooleanOp::from_str_ignore_case(s).map_err(ServerError::Cad)?,
        None => SketchBooleanOp::Add,
    };
    let position = parse_opt_vec3_strict(params, "position")?
        .or(parse_opt_vec3_strict(args, "position")?)
        .map(|p| scale_vec3(p, k_to_m));
    let rotation_deg = parse_opt_vec3_strict(params, "rotation_deg")?
        .or(parse_opt_vec3_strict(args, "rotation_deg")?);
    let feature_name = parse_opt_feature_name(params, args)?;

    let sections_count = sections.len();
    let op = FeatureOp::Loft {
        params: LoftParams {
            sections,
            guide_curves,
            interpolation,
            seam_alignment,
            wall_thickness,
            u_samples,
            v_substeps,
            closed_caps,
        },
        operation,
        position,
        rotation_deg,
    };
    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[wall_thickness], unit)?;
    if let Some(obj) = resp.as_object_mut() {
        obj.insert("sections_count".into(), json!(sections_count));
        obj.insert("operation".into(), json!(operation.as_str()));
        obj.insert("wall_thickness".into(), json!(wall_thickness * k_from_m));
    }
    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `sweep_profile`: Sweeps a closed 2D profile (+ holes) along a 3D spline, polyline, or helix (`CAD-05`).
pub fn sweep_profile(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();

    let loops = parse_sketch_loops_from_obj(params, args, "sweep", k_to_m)?;

    let path_val = params
        .get("path")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("path").filter(|v| !v.is_null()))
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'path'".into()))?;
    let path_obj = path_val.as_object().ok_or_else(|| {
        ServerError::InvalidArgument("Invalid 'path': must be a JSON object".into())
    })?;
    let path_kind = parse_opt_str_strict(path_val, "kind")?
        .unwrap_or("spline")
        .trim()
        .to_ascii_lowercase();
    let path = match path_kind.as_str() {
        "polyline" => {
            for key in path_obj.keys() {
                if key != "kind" && key != "points" {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unknown field '{key}' in sweep 'path' for kind 'polyline'. Supported fields: kind, points"
                    )));
                }
            }
            let pts_val = path_val
                .get("points")
                .and_then(|v| v.as_array())
                .ok_or_else(|| ServerError::InvalidArgument("Sweep polyline path requires 'points'".into()))?;
            let mut points = Vec::with_capacity(pts_val.len());
            for (i, pv) in pts_val.iter().enumerate() {
                points.push(parse_3d_pt(pv, &format!("path.points[{i}]"), k_to_m)?);
            }
            SweepPath::Polyline { points }
        }
        "spline" => {
            for key in path_obj.keys() {
                if key != "kind" && key != "points" {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unknown field '{key}' in sweep 'path' for kind 'spline'. Supported fields: kind, points"
                    )));
                }
            }
            let pts_val = path_val
                .get("points")
                .and_then(|v| v.as_array())
                .ok_or_else(|| ServerError::InvalidArgument("Sweep spline path requires 'points'".into()))?;
            let mut points = Vec::with_capacity(pts_val.len());
            for (i, pv) in pts_val.iter().enumerate() {
                points.push(parse_3d_pt(pv, &format!("path.points[{i}]"), k_to_m)?);
            }
            SweepPath::Spline { points }
        }
        "helix" => {
            const ALLOWED_HELIX_PATH_KEYS: &[&str] = &[
                "kind",
                "radius",
                "pitch",
                "turns",
                "center",
                "axis",
                "is_right_hand",
            ];
            for key in path_obj.keys() {
                if !ALLOWED_HELIX_PATH_KEYS.contains(&key.as_str()) {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unknown field '{key}' in sweep 'path' for kind 'helix'. Supported fields: kind, radius, pitch, turns, center, axis, is_right_hand"
                    )));
                }
            }
            let radius = parse_opt_f64_strict(path_val, "radius")?.ok_or_else(|| {
                ServerError::InvalidArgument("Sweep helix path requires 'radius'".into())
            })? * k_to_m;
            let pitch = parse_opt_f64_strict(path_val, "pitch")?.ok_or_else(|| {
                ServerError::InvalidArgument("Sweep helix path requires 'pitch'".into())
            })? * k_to_m;
            let turns = parse_opt_f64_strict(path_val, "turns")?.ok_or_else(|| {
                ServerError::InvalidArgument("Sweep helix path requires 'turns'".into())
            })?;
            let center = parse_opt_vec3_strict(path_val, "center")?
                .map(|c| scale_vec3(c, k_to_m))
                .unwrap_or([0.0, 0.0, 0.0]);
            let axis = parse_opt_vec3_strict(path_val, "axis")?.unwrap_or([0.0, 0.0, 1.0]);
            let is_right_hand = parse_opt_bool_strict(path_val, "is_right_hand")?.unwrap_or(true);
            SweepPath::Helix {
                radius,
                pitch,
                turns,
                center,
                axis,
                is_right_hand,
            }
        }
        other => {
            return Err(ServerError::InvalidArgument(format!(
                "Unsupported sweep path kind '{other}'. Expected 'polyline', 'spline', or 'helix'"
            )));
        }
    };

    let orientation = if let Some(ov) = params
        .get("orientation")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("orientation").filter(|v| !v.is_null()))
    {
        if let Some(s) = ov.as_str() {
            match s.trim().to_ascii_lowercase().as_str() {
                "rmf" | "parallel" => SweepOrientation::Rmf,
                "frenet" => SweepOrientation::Frenet,
                "fixed_up" => SweepOrientation::FixedUp { up: [0.0, 0.0, 1.0] },
                other => {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unsupported sweep orientation '{other}'"
                    )));
                }
            }
        } else {
            let kind = ov
                .get("kind")
                .and_then(|v| v.as_str())
                .unwrap_or("rmf")
                .trim()
                .to_ascii_lowercase();
            match kind.as_str() {
                "rmf" => SweepOrientation::Rmf,
                "frenet" => SweepOrientation::Frenet,
                "fixed_up" => {
                    let up = parse_opt_vec3_strict(ov, "up")?.unwrap_or([0.0, 0.0, 1.0]);
                    SweepOrientation::FixedUp { up }
                }
                other => {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unsupported sweep orientation kind '{other}'"
                    )));
                }
            }
        }
    } else {
        SweepOrientation::Rmf
    };

    let twist_deg = parse_opt_f64_strict(params, "twist_deg")?
        .or(parse_opt_f64_strict(args, "twist_deg")?)
        .unwrap_or(0.0);
    let scale_end = parse_opt_f64_strict(params, "scale_end")?
        .or(parse_opt_f64_strict(args, "scale_end")?)
        .unwrap_or(1.0);
    if !scale_end.is_finite() || scale_end <= 1e-6 {
        return Err(ServerError::InvalidArgument(
            "Invalid 'scale_end': must be finite and > 0".into(),
        ));
    }
    let scale_points = if let Some(sp_val) = params
        .get("scale_points")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("scale_points").filter(|v| !v.is_null()))
    {
        let arr = sp_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'scale_points': must be an array of [s, scale] pairs".into(),
            )
        })?;
        let mut parsed = Vec::with_capacity(arr.len());
        for (idx, item) in arr.iter().enumerate() {
            let pair = item.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'scale_points[{idx}]': must be a 2-element array [s, scale]"
                ))
            })?;
            if pair.len() != 2 {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'scale_points[{idx}]': must contain exactly 2 elements [s, scale]"
                )));
            }
            let s = pair[0]
                .as_f64()
                .filter(|x| x.is_finite() && (0.0..=1.0).contains(x))
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'scale_points[{idx}][0]': position s must be finite and in [0.0, 1.0]"
                    ))
                })?;
            let sc = pair[1]
                .as_f64()
                .filter(|x| x.is_finite() && *x > 1e-6)
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'scale_points[{idx}][1]': scale must be finite and > 1e-6"
                    ))
                })?;
            parsed.push([s, sc]);
        }
        parsed
    } else {
        Vec::new()
    };
    let path_segments = parse_opt_u64_strict(params, "path_segments")?
        .or(parse_opt_u64_strict(args, "path_segments")?)
        .map(|n| n as usize)
        .unwrap_or(48);
    if path_segments < 4 {
        return Err(ServerError::InvalidArgument(
            "Invalid 'path_segments': must be >= 4".into(),
        ));
    }
    let operation = match parse_opt_str_strict(params, "operation")?
        .or(parse_opt_str_strict(args, "operation")?)
    {
        Some(s) => SketchBooleanOp::from_str_ignore_case(s).map_err(ServerError::Cad)?,
        None => SketchBooleanOp::Add,
    };
    let position = parse_opt_vec3_strict(params, "position")?
        .or(parse_opt_vec3_strict(args, "position")?)
        .map(|p| scale_vec3(p, k_to_m));
    let rotation_deg = parse_opt_vec3_strict(params, "rotation_deg")?
        .or(parse_opt_vec3_strict(args, "rotation_deg")?);
    let feature_name = parse_opt_feature_name(params, args)?;

    let scale_points_count = scale_points.len();
    let op = FeatureOp::Sweep {
        params: SweepParams {
            profile: loops.profile,
            segments: loops.segments,
            holes: loops.holes,
            hole_segments: loops.hole_segments,
            corner_fillet_radius: loops.corner_fillet_radius,
            vertex_fillets: loops.vertex_fillets,
            path,
            orientation,
            twist_deg,
            scale_end,
            scale_points,
            path_segments,
        },
        operation,
        position,
        rotation_deg,
    };
    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[], unit)?;
    if let Some(obj) = resp.as_object_mut() {
        obj.insert("operation".into(), json!(operation.as_str()));
        obj.insert("twist_deg".into(), json!(twist_deg));
        obj.insert("scale_end".into(), json!(scale_end));
        if scale_points_count > 0 {
            obj.insert("scale_points_count".into(), json!(scale_points_count));
        }
        obj.insert("path_segments".into(), json!(path_segments));
    }
    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// `modify_body_shape`: Grouped body-shaping operations (`draft`, `rib`, `thicken`, `split_body`) (`CAD-06`).
pub fn modify_body_shape(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let action = require_nonempty_str(args, "action")?.to_ascii_lowercase();
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();
    let feature_name = parse_opt_feature_name(params, args)?;

    match action.as_str() {
        "draft" => {
            let faces_val = params
                .get("faces")
                .or_else(|| args.get("faces"))
                .or_else(|| params.get("face_selectors"))
                .or_else(|| args.get("face_selectors"))
                .ok_or_else(|| {
                    ServerError::InvalidArgument("draft action requires 'faces' array".into())
                })?;
            let arr = faces_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'faces': must be array of face names".into())
            })?;
            let mut face_selectors = Vec::with_capacity(arr.len());
            for (i, v) in arr.iter().enumerate() {
                let s = v.as_str().map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid 'faces[{i}]': expected non-empty string"))
                })?;
                face_selectors.push(s.to_string());
            }
            let angle_deg = parse_opt_f64_strict(params, "angle_deg")?
                .or(parse_opt_f64_strict(args, "angle_deg")?)
                .ok_or_else(|| {
                    ServerError::InvalidArgument("draft action requires 'angle_deg'".into())
                })?;
            let neutral_origin = parse_opt_vec3_strict(params, "neutral_origin")?
                .or(parse_opt_vec3_strict(args, "neutral_origin")?)
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or([0.0, 0.0, 0.0]);
            let pull_direction = parse_opt_vec3_strict(params, "pull_direction")?
                .or(parse_opt_vec3_strict(args, "pull_direction")?)
                .unwrap_or([0.0, 0.0, 1.0]);

            let op = FeatureOp::DraftFaces {
                face_selectors,
                angle_deg,
                neutral_origin,
                pull_direction,
            };
            let (_fid, mut resp) = push_feature_and_rebuild(state, &part_id, op, feature_name, &[], unit)?;
            if let Some(obj) = resp.as_object_mut() {
                obj.insert("action".into(), json!("draft"));
                obj.insert("angle_deg".into(), json!(angle_deg));
            }
            super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
            Ok(resp)
        }
        "rib" => {
            let path_val = params
                .get("path_2d")
                .or_else(|| args.get("path_2d"))
                .ok_or_else(|| {
                    ServerError::InvalidArgument("rib action requires 'path_2d' [[u, v], ...]".into())
                })?;
            let arr = path_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'path_2d': expected array of [u, v] points".into())
            })?;
            let mut path_2d = Vec::with_capacity(arr.len());
            for (i, pv) in arr.iter().enumerate() {
                path_2d.push(parse_2d_pt(pv, &format!("path_2d[{i}]"), k_to_m)?);
            }
            let plane = match params
                .get("plane")
                .filter(|v| !v.is_null())
                .or_else(|| args.get("plane").filter(|v| !v.is_null()))
            {
                Some(pv) => parse_sketch_plane_value(pv, k_to_m)?,
                None => SketchPlane::Xy,
            };
            let thickness = parse_opt_f64_strict(params, "thickness")?
                .or(parse_opt_f64_strict(args, "thickness")?)
                .ok_or_else(|| ServerError::InvalidArgument("rib requires 'thickness'".into()))?
                * k_to_m;
            let depth = parse_opt_f64_strict(params, "depth")?
                .or(parse_opt_f64_strict(args, "depth")?)
                .ok_or_else(|| ServerError::InvalidArgument("rib requires 'depth'".into()))?
                * k_to_m;
            let draft_angle_deg = parse_opt_f64_strict(params, "draft_angle_deg")?
                .or(parse_opt_f64_strict(args, "draft_angle_deg")?)
                .unwrap_or(0.0);
            let centered = parse_opt_bool_strict(params, "centered")?
                .or(parse_opt_bool_strict(args, "centered")?)
                .unwrap_or(false);

            let op = FeatureOp::AddRib {
                path_2d,
                plane,
                thickness,
                depth,
                draft_angle_deg,
                centered,
            };
            let (_fid, mut resp) =
                push_feature_and_rebuild(state, &part_id, op, feature_name, &[thickness, depth], unit)?;
            if let Some(obj) = resp.as_object_mut() {
                obj.insert("action".into(), json!("rib"));
                obj.insert("thickness".into(), json!(thickness * k_from_m));
                obj.insert("depth".into(), json!(depth * k_from_m));
            }
            super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
            Ok(resp)
        }
        "thicken" => {
            let grid_val = params
                .get("points_grid")
                .or_else(|| args.get("points_grid"))
                .ok_or_else(|| {
                    ServerError::InvalidArgument("thicken action requires 'points_grid' 2D array of [x,y,z]".into())
                })?;
            let rows_arr = grid_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'points_grid': expected array of rows".into())
            })?;
            let mut points_grid = Vec::with_capacity(rows_arr.len());
            for (r, rv) in rows_arr.iter().enumerate() {
                let cols_arr = rv.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid 'points_grid[{r}]': expected row array"))
                })?;
                let mut row = Vec::with_capacity(cols_arr.len());
                for (c, cv) in cols_arr.iter().enumerate() {
                    row.push(parse_3d_pt(cv, &format!("points_grid[{r}][{c}]"), k_to_m)?);
                }
                points_grid.push(row);
            }
            let thickness_grid = if let Some(tg_val) = params
                .get("thickness_grid")
                .filter(|v| !v.is_null())
                .or_else(|| args.get("thickness_grid").filter(|v| !v.is_null()))
            {
                let r_arr = tg_val.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'thickness_grid'".into())
                })?;
                let mut tg = Vec::with_capacity(r_arr.len());
                for (r, rv) in r_arr.iter().enumerate() {
                    let c_arr = rv.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(format!("Invalid 'thickness_grid[{r}]'"))
                    })?;
                    let mut trow = Vec::with_capacity(c_arr.len());
                    for (c, cv) in c_arr.iter().enumerate() {
                        let v = cv.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                            ServerError::InvalidArgument(format!("Invalid 'thickness_grid[{r}][{c}]'"))
                        })?;
                        trow.push(v * k_to_m);
                    }
                    tg.push(trow);
                }
                Some(tg)
            } else {
                None
            };
            let thickness = parse_opt_f64_strict(params, "thickness")?
                .or(parse_opt_f64_strict(args, "thickness")?)
                .unwrap_or(0.0)
                * k_to_m;
            if thickness_grid.is_none() && thickness <= 0.0 {
                return Err(ServerError::InvalidArgument(
                    "thicken requires positive 'thickness' (or 'thickness_grid')".into(),
                ));
            }
            let symmetric = parse_opt_bool_strict(params, "symmetric")?
                .or(parse_opt_bool_strict(args, "symmetric")?)
                .unwrap_or(true);
            let operation = match parse_opt_str_strict(params, "operation")?
                .or(parse_opt_str_strict(args, "operation")?)
            {
                Some(s) => SketchBooleanOp::from_str_ignore_case(s).map_err(ServerError::Cad)?,
                None => SketchBooleanOp::Add,
            };
            let position = parse_opt_vec3_strict(params, "position")?
                .or(parse_opt_vec3_strict(args, "position")?)
                .map(|p| scale_vec3(p, k_to_m));
            let rotation_deg = parse_opt_vec3_strict(params, "rotation_deg")?
                .or(parse_opt_vec3_strict(args, "rotation_deg")?);

            let op = FeatureOp::ThickenSurface {
                points_grid,
                thickness,
                thickness_grid,
                symmetric,
                operation,
                position,
                rotation_deg,
            };
            let (_fid, mut resp) =
                push_feature_and_rebuild(state, &part_id, op, feature_name, &[], unit)?;
            if let Some(obj) = resp.as_object_mut() {
                obj.insert("action".into(), json!("thicken"));
                obj.insert("thickness".into(), json!(thickness * k_from_m));
                obj.insert("symmetric".into(), json!(symmetric));
            }
            super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
            Ok(resp)
        }
        "split_body" => {
            let plane_origin = parse_opt_vec3_strict(params, "plane_origin")?
                .or(parse_opt_vec3_strict(args, "plane_origin")?)
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or([0.0, 0.0, 0.0]);
            let plane_normal = parse_opt_vec3_strict(params, "plane_normal")?
                .or(parse_opt_vec3_strict(args, "plane_normal")?)
                .unwrap_or([0.0, 0.0, 1.0]);
            let keep = match parse_opt_str_strict(params, "keep")?
                .or(parse_opt_str_strict(args, "keep")?)
            {
                Some(s) => SplitKeepMode::from_str_ignore_case(s).map_err(ServerError::Cad)?,
                None => SplitKeepMode::Negative,
            };
            let op = FeatureOp::SplitBody {
                plane_origin,
                plane_normal,
                keep,
            };
            let (_fid, mut resp) = push_feature_and_rebuild(state, &part_id, op, feature_name, &[], unit)?;
            if let Some(obj) = resp.as_object_mut() {
                obj.insert("action".into(), json!("split_body"));
            }
            super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
            Ok(resp)
        }
        other => Err(ServerError::InvalidArgument(format!(
            "Unsupported modify_body_shape action '{other}'. Expected 'draft', 'rib', 'thicken', or 'split_body'"
        ))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::cad::{add_feature_primitive, create_part, cut_hole};
    use mcp_cad_core::diagnostics::validate_mesh;

    fn test_state() -> EngineState {
        EngineState::new().expect("EngineState init")
    }

    #[test]
    fn test_extrude_sketch_l_bracket_with_holes_and_fillet() {
        let mut state = test_state();
        create_part(
            &json!({ "part_id": "plate", "name": "Plate", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();

        let res = extrude_sketch(
            &json!({
                "part_id": "plate",
                "plane": "xy",
                "depth": 10.0,
                "corner_fillet_radius": 2.0,
                "centered": false,
                "profile": [
                    [0.0, 0.0],
                    [60.0, 0.0],
                    [60.0, 20.0],
                    [20.0, 20.0],
                    [20.0, 60.0],
                    [0.0, 60.0]
                ],
                "holes": [
                    [[6.0, 6.0], [14.0, 6.0], [14.0, 14.0], [6.0, 14.0]]
                ]
            }),
            &mut state,
        )
        .expect("extrude_sketch should succeed");

        assert_eq!(res["part_id"], "plate");
        assert_eq!(res["plane"], "xy");
        assert_eq!(res["depth"], 10.0);
        assert_eq!(res["holes_count"], 1);
        assert_eq!(res["revision"], 1);

        let part = state.parts.get("plate").unwrap();
        let rep = validate_mesh(part.mesh(), None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert_eq!(rep.topology.genus.round() as i32, 1);
    }

    #[test]
    fn test_extrude_sketch_validation_and_rollback() {
        let mut state = test_state();
        create_part(
            &json!({ "part_id": "p1", "name": "P1", "material": "steel_1020" }),
            &mut state,
        )
        .unwrap();

        // Missing profile
        let err_missing = extrude_sketch(&json!({ "part_id": "p1", "depth": 5.0 }), &mut state)
            .expect_err("Missing profile must fail");
        assert_eq!(err_missing.to_error_body().code, "INVALID_ARGUMENT");

        // Self-intersecting bowtie must fail without leaving partial feature in DAG
        let err_bowtie = extrude_sketch(
            &json!({
                "part_id": "p1",
                "depth": 5.0,
                "profile": [[0.0, 0.0], [10.0, 10.0], [10.0, 0.0], [0.0, 10.0]]
            }),
            &mut state,
        )
        .expect_err("Self-intersecting profile must fail");
        assert_eq!(err_bowtie.to_error_body().code, "INVALID_PARAMETER");
        assert_eq!(state.parts.get("p1").unwrap().dag.nodes.len(), 0);
    }

    #[test]
    fn test_linear_and_circular_pattern_whole_and_targeted_hole() {
        let mut state = test_state();
        create_part(
            &json!({ "part_id": "flange", "name": "Flange", "material": "steel_1020" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "flange",
                "primitive_type": "cylinder",
                "params": { "radius": 50.0, "height": 10.0, "segments": 32 }
            }),
            &mut state,
        )
        .unwrap();
        let hole_res = cut_hole(
            &json!({
                "part_id": "flange",
                "position": [35.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 5.0,
                "through": true
            }),
            &mut state,
        )
        .unwrap();
        let hole_id = hole_res["feature_id"].as_str().unwrap().to_string();

        let circ_res = circular_pattern(
            &json!({
                "part_id": "flange",
                "axis_origin": [0.0, 0.0, 0.0],
                "axis_direction": [0.0, 0.0, 1.0],
                "count": 4,
                "total_angle_deg": 360.0,
                "feature_id": hole_id
            }),
            &mut state,
        )
        .expect("Targeted circular_pattern on CutHole should succeed");
        assert_eq!(circ_res["count"], 4);

        let part = state.parts.get("flange").unwrap();
        let rep = validate_mesh(part.mesh(), None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert_eq!(rep.topology.genus.round() as i32, 4);

        // 2D linear pattern on whole solid (box array)
        create_part(
            &json!({ "part_id": "grid", "name": "Grid", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "grid",
                "primitive_type": "box",
                "params": { "width": 10.0, "height": 10.0, "depth": 5.0 }
            }),
            &mut state,
        )
        .unwrap();
        let lin_res = linear_pattern(
            &json!({
                "part_id": "grid",
                "direction": [1.0, 0.0, 0.0],
                "count": 3,
                "spacing": 20.0,
                "direction_2": [0.0, 1.0, 0.0],
                "count_2": 2,
                "spacing_2": 20.0
            }),
            &mut state,
        )
        .expect("2D linear_pattern should succeed");
        assert_eq!(lin_res["total_instances"], 6);
        let grid_part = state.parts.get("grid").unwrap();
        let grid_rep = validate_mesh(grid_part.mesh(), None);
        assert_eq!(grid_rep.status, "PASS", "issues: {:?}", grid_rep.issues);
        assert_eq!(grid_rep.topology.connected_components, 6);
    }

    #[test]
    fn test_mirror_part_in_place_and_new_part() {
        let mut state = test_state();
        create_part(
            &json!({ "part_id": "left", "name": "Left Bracket", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "left",
                "primitive_type": "box",
                "params": { "width": 20.0, "height": 10.0, "depth": 10.0, "position": [30.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        // Mirror into a new part across YZ plane (x = 0)
        let mirror_new = mirror_part(
            &json!({
                "part_id": "left",
                "new_part_id": "right",
                "name": "Right Bracket",
                "plane": "yz",
                "plane_origin": [0.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .expect("mirror_part into new_part_id should succeed");

        assert_eq!(mirror_new["part_id"], "right");
        assert_eq!(mirror_new["created_new_part"], true);
        let right_part = state.parts.get("right").unwrap();
        let rep = validate_mesh(right_part.mesh(), None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.geometry.is_positive_volume);
        assert_eq!(rep.geometry.normals_vs_winding_mismatches, 0);
        let aabb = right_part.bounding_box();
        assert!((aabb.min[0] - (-0.04)).abs() < 1e-6);
        assert!((aabb.max[0] - (-0.02)).abs() < 1e-6);

        // Mirror in-place with keep_original: true across x = 0 -> 2 symmetric halves
        let mirror_keep = mirror_part(
            &json!({
                "part_id": "left",
                "plane_normal": [1.0, 0.0, 0.0],
                "plane_origin": [0.0, 0.0, 0.0],
                "keep_original": true
            }),
            &mut state,
        )
        .expect("mirror_part keep_original should succeed");
        assert_eq!(mirror_keep["created_new_part"], false);
        let left_part = state.parts.get("left").unwrap();
        let rep_keep = validate_mesh(left_part.mesh(), None);
        assert_eq!(rep_keep.status, "PASS", "issues: {:?}", rep_keep.issues);
        assert_eq!(rep_keep.topology.connected_components, 2);
    }

    #[test]
    fn test_fillet_chamfer_and_shell_handlers_with_rollback() {
        let mut state = test_state();
        create_part(
            &json!({ "part_id": "block", "name": "Block", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "block",
                "primitive_type": "box",
                "params": { "width": 40.0, "height": 30.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        let chamfer_res = chamfer_edges(
            &json!({
                "part_id": "block",
                "face_a": "top",
                "distance": 2.0
            }),
            &mut state,
        )
        .expect("chamfer_edges should succeed");
        assert_eq!(chamfer_res["distance"], 2.0);
        assert_eq!(chamfer_res["revision"], 2);
        let rep_c = validate_mesh(state.parts.get("block").unwrap().mesh(), Some(0));
        assert_eq!(rep_c.status, "PASS", "issues: {:?}", rep_c.issues);

        // Invalid face name must fail cleanly with transactional rollback
        let prev_rev = state.parts.get("block").unwrap().revision;
        let prev_dag_len = state.parts.get("block").unwrap().dag.nodes.len();
        let err_bad_face = fillet_edges(
            &json!({
                "part_id": "block",
                "face_a": "missing_face",
                "radius": 2.0
            }),
            &mut state,
        )
        .expect_err("fillet_edges with missing face must fail");
        assert_eq!(err_bad_face.to_error_body().code, "INVALID_PARAMETER");
        assert_eq!(state.parts.get("block").unwrap().revision, prev_rev);
        assert_eq!(state.parts.get("block").unwrap().dag.nodes.len(), prev_dag_len);

        // L-bracket concave fillet via extrude_sketch + fillet_edges
        create_part(
            &json!({ "part_id": "bracket", "name": "L-Bracket", "material": "steel_1020" }),
            &mut state,
        )
        .unwrap();
        extrude_sketch(
            &json!({
                "part_id": "bracket",
                "plane": "xy",
                "depth": 25.0,
                "profile": [
                    [0.0, 0.0],
                    [60.0, 0.0],
                    [60.0, 20.0],
                    [20.0, 20.0],
                    [20.0, 60.0],
                    [0.0, 60.0]
                ]
            }),
            &mut state,
        )
        .unwrap();
        let v_before = state.parts.get("bracket").unwrap().volume();
        let fillet_res = fillet_edges(
            &json!({
                "part_id": "bracket",
                "face_a": "side_2",
                "face_b": "side_3",
                "radius": 5.0,
                "segments": 12
            }),
            &mut state,
        )
        .expect("concave fillet_edges should succeed");
        assert_eq!(fillet_res["radius"], 5.0);
        assert_eq!(fillet_res["segments"], 12);
        let bracket = state.parts.get("bracket").unwrap();
        assert!(bracket.volume() > v_before);
        let rep_f = validate_mesh(bracket.mesh(), Some(0));
        assert_eq!(rep_f.status, "PASS", "issues: {:?}", rep_f.issues);

        // Shell box with open top
        create_part(
            &json!({ "part_id": "enclosure", "name": "Enclosure", "material": "nylon_pa12" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "enclosure",
                "primitive_type": "box",
                "params": { "width": 50.0, "height": 40.0, "depth": 30.0 }
            }),
            &mut state,
        )
        .unwrap();
        let shell_res = shell_part(
            &json!({
                "part_id": "enclosure",
                "open_faces": ["top"],
                "wall_thickness": 2.0
            }),
            &mut state,
        )
        .expect("shell_part should succeed");
        assert_eq!(shell_res["wall_thickness"], 2.0);
        let enc = state.parts.get("enclosure").unwrap();
        let rep_s = validate_mesh(enc.mesh(), Some(0));
        assert_eq!(rep_s.status, "PASS", "issues: {:?}", rep_s.issues);
        assert!(enc.mesh().faces.iter().any(|f| f.name == "shell_inner"));
    }

    #[test]
    fn test_loft_profiles_shorthand_planes_and_unknown_key_rejection() {
        let mut state = test_state();
        let rect = json!([[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]]);

        // 1) {origin, normal, profile} + {center, normal, profile}
        create_part(
            &json!({ "part_id": "loft_origin_center", "name": "LoftOriginCenter", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        let res1 = loft_profiles(
            &json!({
                "part_id": "loft_origin_center",
                "sections": [
                    { "origin": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0], "profile": rect },
                    { "center": [0.0, 0.0, 25.0], "normal": [0.0, 0.0, 1.0], "profile": rect, "scale": 0.7 }
                ]
            }),
            &mut state,
        )
        .expect("loft_profiles with origin+normal and center+normal should succeed");
        assert_eq!(res1["sections_count"], 2);
        let rep1 = validate_mesh(state.parts.get("loft_origin_center").unwrap().mesh(), Some(0));
        assert_eq!(rep1.status, "PASS", "issues: {:?}", rep1.issues);

        // 2) {plane: "xy", position: [0,0,20], profile} and {offset: 20, profile}
        create_part(
            &json!({ "part_id": "loft_plane_pos", "name": "LoftPlanePos", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        let res2 = loft_profiles(
            &json!({
                "part_id": "loft_plane_pos",
                "sections": [
                    { "plane": "xy", "profile": rect },
                    { "plane": "xy", "position": [0.0, 0.0, 20.0], "profile": rect },
                    { "offset": 40.0, "profile": rect, "scale": 0.8 }
                ]
            }),
            &mut state,
        )
        .expect("loft_profiles with plane+position and offset should succeed");
        assert_eq!(res2["sections_count"], 3);
        let part2 = state.parts.get("loft_plane_pos").unwrap();
        let rep2 = validate_mesh(part2.mesh(), Some(0));
        assert_eq!(rep2.status, "PASS", "issues: {:?}", rep2.issues);
        assert!((part2.bounding_box().max[2] - 0.04).abs() < 1e-6);

        // 3) Unknown section key must return INVALID_ARGUMENT
        let err_unknown = loft_profiles(
            &json!({
                "part_id": "loft_plane_pos",
                "sections": [
                    { "profile": rect, "bogus_key": 123 },
                    { "z_offset": 20.0, "profile": rect }
                ]
            }),
            &mut state,
        )
        .expect_err("unknown section key must fail");
        assert_eq!(err_unknown.to_error_body().code, "INVALID_ARGUMENT");

        // 4) origin without normal / normal without origin / position with non-principal plane must fail
        let err_no_norm = loft_profiles(
            &json!({
                "part_id": "loft_plane_pos",
                "sections": [
                    { "origin": [0.0, 0.0, 0.0], "profile": rect },
                    { "z_offset": 20.0, "profile": rect }
                ]
            }),
            &mut state,
        )
        .expect_err("origin without normal must fail");
        assert_eq!(err_no_norm.to_error_body().code, "INVALID_ARGUMENT");

        let err_no_orig = loft_profiles(
            &json!({
                "part_id": "loft_plane_pos",
                "sections": [
                    { "normal": [0.0, 0.0, 1.0], "profile": rect },
                    { "z_offset": 20.0, "profile": rect }
                ]
            }),
            &mut state,
        )
        .expect_err("normal without origin must fail");
        assert_eq!(err_no_orig.to_error_body().code, "INVALID_ARGUMENT");

        let err_pos_non_principal = loft_profiles(
            &json!({
                "part_id": "loft_plane_pos",
                "sections": [
                    { "plane": { "base": "xy", "offset": 5.0 }, "position": [0.0, 0.0, 20.0], "profile": rect },
                    { "z_offset": 40.0, "profile": rect }
                ]
            }),
            &mut state,
        )
        .expect_err("position with non-principal plane must fail");
        assert_eq!(err_pos_non_principal.to_error_body().code, "INVALID_ARGUMENT");
    }

    #[test]
    fn test_sweep_profile_variable_scale_points_d_profile() {
        let mut state = test_state();
        create_part(
            &json!({ "part_id": "d_sweep", "name": "DSweep", "material": "nylon_pa12" }),
            &mut state,
        )
        .unwrap();

        let res = sweep_profile(
            &json!({
                "part_id": "d_sweep",
                "segments": [
                    { "type": "move_to", "to": [0.0, -8.0] },
                    { "type": "arc", "to": [0.0, 8.0], "center": [0.0, 0.0], "ccw": true },
                    { "type": "line", "to": [0.0, -8.0] }
                ],
                "path": {
                    "kind": "spline",
                    "points": [
                        [0.0, 0.0, 0.0],
                        [35.0, 15.0, 30.0],
                        [70.0, -12.0, 65.0],
                        [105.0, 4.0, 100.0]
                    ]
                },
                "twist_deg": 20.0,
                "scale_points": [[0.9, 0.7], [0.1, 0.6], [0.45, 1.5], [0.7, 0.9]],
                "path_segments": 40
            }),
            &mut state,
        )
        .expect("sweep_profile with variable scale_points should succeed");
        assert_eq!(res["scale_points_count"], 4);
        assert_eq!(res["path_segments"], 40);

        let rep = validate_mesh(state.parts.get("d_sweep").unwrap().mesh(), Some(0));
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);

        // Strict validation checks on sweep_profile
        let err_bad_path_key = sweep_profile(
            &json!({
                "part_id": "d_sweep",
                "profile": [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]],
                "path": { "kind": "spline", "points": [[0.0, 0.0, 0.0], [0.0, 0.0, 20.0]], "bogus": 1 }
            }),
            &mut state,
        )
        .expect_err("unknown path key must fail");
        assert_eq!(err_bad_path_key.to_error_body().code, "INVALID_ARGUMENT");

        let err_bad_sp = sweep_profile(
            &json!({
                "part_id": "d_sweep",
                "profile": [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]],
                "path": { "kind": "polyline", "points": [[0.0, 0.0, 0.0], [0.0, 0.0, 20.0]] },
                "scale_points": [[1.2, 1.0]]
            }),
            &mut state,
        )
        .expect_err("out-of-range scale_points s must fail");
        assert_eq!(err_bad_sp.to_error_body().code, "INVALID_ARGUMENT");
    }
}
