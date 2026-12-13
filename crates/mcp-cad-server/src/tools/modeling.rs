//! Sketch extrusion, linear/circular patterning, and part mirroring MCP tools.

use serde_json::{json, Value};
use uuid::Uuid;

use mcp_cad_core::dag::FeatureOp;
use mcp_cad_core::SketchPlane;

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

/// `extrude_sketch`: Extrudes a closed 2D polygon profile (with optional inner holes and 2D corner fillets)
/// on a principal plane (`"xy"`, `"xz"`, or `"yz"`) into a watertight 3D solid feature.
pub fn extrude_sketch(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_str(args, "part_id")?;
    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let profile_val = params
        .get("profile")
        .or_else(|| args.get("profile"))
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Missing required argument 'profile' (array of 2D [u, v] points)".to_string(),
            )
        })?;
    let profile_arr = profile_val.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'profile': must be an array of 2D [u, v] points".to_string(),
        )
    })?;
    let profile = parse_2d_loop(profile_arr, "profile", k_to_m)?;
    if profile.len() < 3 {
        return Err(ServerError::InvalidArgument(
            "Invalid 'profile': must contain at least 3 [u, v] points".to_string(),
        ));
    }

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

    let depth_raw = parse_opt_f64_strict(params, "depth")?
        .or(parse_opt_f64_strict(args, "depth")?)
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'depth'".to_string()))?;
    if depth_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'depth' must be finite and > 0".to_string(),
        ));
    }
    let depth = depth_raw * k_to_m;

    let plane = match parse_opt_str_strict(params, "plane")?.or(parse_opt_str_strict(args, "plane")?) {
        Some(p_str) => SketchPlane::from_str_ignore_case(p_str).map_err(ServerError::Cad)?,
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

    let holes_count = holes.len();
    let op = FeatureOp::ExtrudeSketch {
        profile,
        holes,
        depth,
        plane,
        corner_fillet_radius,
        centered,
        position,
        rotation_deg,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[depth], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("plane".to_string(), json!(plane.as_str()));
        obj.insert("depth".to_string(), json!(depth * k_from_m));
        obj.insert("depth_m".to_string(), json!(depth));
        obj.insert(
            "corner_fillet_radius".to_string(),
            json!(corner_fillet_radius * k_from_m),
        );
        obj.insert("centered".to_string(), json!(centered));
        obj.insert("holes_count".to_string(), json!(holes_count));
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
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
        match SketchPlane::from_str_ignore_case(plane_str).map_err(ServerError::Cad)? {
            SketchPlane::Xy => [0.0, 0.0, 1.0],
            SketchPlane::Xz => [0.0, 1.0, 0.0],
            SketchPlane::Yz => [1.0, 0.0, 0.0],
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
        .or(parse_opt_f64_strict(params, "fillet_radius")?)
        .or(parse_opt_f64_strict(args, "fillet_radius")?)
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'radius'".to_string()))?;
    if radius_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'radius' must be finite and > 0".to_string(),
        ));
    }
    let radius = radius_raw * k_to_m;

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
        segments,
    };

    let (_feat_id, mut resp) =
        push_feature_and_rebuild(state, &part_id, op, feature_name, &[radius], unit)?;

    if let Some(obj) = resp.as_object_mut() {
        obj.insert("radius".to_string(), json!(radius * k_from_m));
        obj.insert("radius_m".to_string(), json!(radius));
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
}
