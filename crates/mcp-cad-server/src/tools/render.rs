//! Viewport capture and rendering tools.

use serde_json::{json, Value};

use mcp_cad_core::primitives::create_box;
use mcp_cad_core::topology::TriangleMesh;
use mcp_cad_physics::CadJointType;
use mcp_cad_viewer::camera::CameraPreset;
use mcp_cad_viewer::offscreen::{
    ClipPlane, ClipPlaneInput, ClipPlanePreset, ColoredMeshPart, ViewportAnnotation,
    ViewportCameraSpec, ViewportLayoutMode, ViewportRenderOptions,
};

use crate::error::ServerError;
use crate::state::EngineState;
use crate::tools::fea::parse_camera_preset_strict;

/// Strictly parses an optional `part_id` (`None` or `Value::Null` => `Ok(None)`).
fn parse_optional_part_id_strict(args: &Value) -> Result<Option<&str>, ServerError> {
    let Some(val) = args.get("part_id") else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(None);
    }
    let raw = val.as_str().ok_or_else(|| {
        ServerError::InvalidArgument("Invalid 'part_id': must be a non-empty string".to_string())
    })?;
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Invalid 'part_id': must be a non-empty string".to_string(),
        ));
    }
    Ok(Some(trimmed))
}

/// Strictly parses an optional `debug_mode` string (`None` or `Value::Null` => `DebugRenderMode::None`).
fn parse_debug_mode_strict(val: Option<&Value>) -> Result<mcp_cad_viewer::DebugRenderMode, ServerError> {
    let Some(v) = val else {
        return Ok(mcp_cad_viewer::DebugRenderMode::None);
    };
    if v.is_null() {
        return Ok(mcp_cad_viewer::DebugRenderMode::None);
    }
    let s = v.as_str().ok_or_else(|| {
        ServerError::InvalidArgument("Invalid 'debug_mode': must be a string".to_string())
    })?;
    match s.trim().to_ascii_lowercase().as_str() {
        "none" | "solid" | "shaded" => Ok(mcp_cad_viewer::DebugRenderMode::None),
        "wireframe" | "shaded_wireframe" => Ok(mcp_cad_viewer::DebugRenderMode::Wireframe),
        "normals" => Ok(mcp_cad_viewer::DebugRenderMode::Normals),
        "backfaces" => Ok(mcp_cad_viewer::DebugRenderMode::Backfaces),
        "boundary_edges" | "boundary" => Ok(mcp_cad_viewer::DebugRenderMode::BoundaryEdges),
        "flat_shading" | "flat" => Ok(mcp_cad_viewer::DebugRenderMode::FlatShading),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'debug_mode' value '{other}': expected 'none', 'solid', 'shaded', 'wireframe', 'shaded_wireframe', 'normals', 'backfaces', 'boundary_edges', or 'flat_shading'"
        ))),
    }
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

/// Strictly parses a 3-element array of finite `f64` numbers from a JSON value.
fn parse_vec3_value_strict(v: &Value, field: &str) -> Result<[f64; 3], ServerError> {
    let arr = v.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Invalid '{field}': expected a 3-element array [x, y, z] of finite numbers"
        ))
    })?;
    if arr.len() != 3 {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{field}': expected a 3-element array [x, y, z] of finite numbers"
        )));
    }
    let mut out = [0.0; 3];
    for (i, item) in arr.iter().enumerate() {
        out[i] = item.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid '{field}': element at index {i} must be a finite number"
            ))
        })?;
    }
    Ok(out)
}

/// Strictly parses an optional `[x, y, z]` vector field from `args` (`None` or `Value::Null` => `Ok(None)`).
fn parse_opt_vec3_strict(args: &Value, field: &str) -> Result<Option<[f64; 3]>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    parse_vec3_value_strict(v, field).map(Some)
}

/// Strictly parses optional `layout` (`"single"` | `"multiview_2x2"`).
pub(crate) fn parse_layout_strict(val: Option<&Value>) -> Result<ViewportLayoutMode, ServerError> {
    let Some(v) = val else {
        return Ok(ViewportLayoutMode::Single);
    };
    if v.is_null() {
        return Ok(ViewportLayoutMode::Single);
    }
    let s = v.as_str().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'layout': expected 'single' or 'multiview_2x2'".to_string(),
        )
    })?;
    match s.trim().to_ascii_lowercase().as_str() {
        "single" => Ok(ViewportLayoutMode::Single),
        "multiview_2x2" => Ok(ViewportLayoutMode::Multiview2x2),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'layout' value '{other}': expected 'single' or 'multiview_2x2'"
        ))),
    }
}

/// Strictly parses optional `clip_plane` (`"mid_x" | "mid_y" | "mid_z"` or `{ origin, normal }`).
pub(crate) fn parse_clip_plane_strict(
    val: Option<&Value>,
    k_to_m: f64,
) -> Result<Option<ClipPlaneInput>, ServerError> {
    let Some(v) = val else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    if let Some(s) = v.as_str() {
        return match s.trim().to_ascii_lowercase().as_str() {
            "mid_x" => Ok(Some(ClipPlaneInput::Preset(ClipPlanePreset::MidX))),
            "mid_y" => Ok(Some(ClipPlaneInput::Preset(ClipPlanePreset::MidY))),
            "mid_z" => Ok(Some(ClipPlaneInput::Preset(ClipPlanePreset::MidZ))),
            other => Err(ServerError::InvalidArgument(format!(
                "Invalid 'clip_plane' value '{other}': expected 'mid_x', 'mid_y', 'mid_z', or {{ origin, normal }}"
            ))),
        };
    }
    if let Some(obj) = v.as_object() {
        let origin_val = obj.get("origin").ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'clip_plane': object requires 'origin' [x, y, z]".to_string(),
            )
        })?;
        let normal_val = obj.get("normal").ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'clip_plane': object requires 'normal' [nx, ny, nz]".to_string(),
            )
        })?;
        let origin_raw = parse_vec3_value_strict(origin_val, "clip_plane")?;
        let normal = parse_vec3_value_strict(normal_val, "clip_plane")?;
        let origin_m = [
            origin_raw[0] * k_to_m,
            origin_raw[1] * k_to_m,
            origin_raw[2] * k_to_m,
        ];
        let plane = ClipPlane::new(origin_m, normal).map_err(|e| {
            ServerError::InvalidArgument(format!("Invalid 'clip_plane': {e}"))
        })?;
        return Ok(Some(ClipPlaneInput::Plane(plane)));
    }
    Err(ServerError::InvalidArgument(
        "Invalid 'clip_plane': expected 'mid_x', 'mid_y', 'mid_z', or { origin, normal }"
            .to_string(),
    ))
}

/// Strictly parses optional `camera_orbit` (`{ azimuth_deg, elevation_deg, zoom? }`).
fn parse_camera_orbit_strict(val: Option<&Value>) -> Result<Option<ViewportCameraSpec>, ServerError> {
    let Some(v) = val else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let obj = v.as_object().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'camera_orbit': expected an object { azimuth_deg, elevation_deg, zoom? }"
                .to_string(),
        )
    })?;
    let az = obj
        .get("azimuth_deg")
        .and_then(|x| x.as_f64())
        .filter(|x| x.is_finite())
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'camera_orbit': 'azimuth_deg' must be a finite number".to_string(),
            )
        })?;
    let el = obj
        .get("elevation_deg")
        .and_then(|x| x.as_f64())
        .filter(|x| x.is_finite())
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'camera_orbit': 'elevation_deg' must be a finite number".to_string(),
            )
        })?;
    let zoom = match obj.get("zoom") {
        None | Some(Value::Null) => 1.0,
        Some(zv) => zv
            .as_f64()
            .filter(|z| z.is_finite() && *z > 0.0)
            .ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'camera_orbit': 'zoom' must be a positive finite number".to_string(),
                )
            })?,
    };
    Ok(Some(ViewportCameraSpec::Orbit {
        azimuth_deg: az as f32,
        elevation_deg: el as f32,
        zoom: zoom as f32,
    }))
}

/// Parses shared OPT-10 viewport rendering parameters (`camera_preset`, `camera_orbit`,
/// `camera_eye`, `camera_target`, `layout`, `clip_plane`, `show_annotations`).
pub(crate) fn parse_viewport_render_options(
    args: &Value,
    debug_mode: mcp_cad_viewer::DebugRenderMode,
    k_to_m: f64,
) -> Result<(ViewportRenderOptions, CameraPreset), ServerError> {
    let preset = parse_camera_preset_strict(args.get("camera_preset"))?;
    let orbit_opt = parse_camera_orbit_strict(args.get("camera_orbit"))?;
    let eye_opt = parse_opt_vec3_strict(args, "camera_eye")?;
    let target_opt = parse_opt_vec3_strict(args, "camera_target")?;

    if target_opt.is_some() && eye_opt.is_none() {
        return Err(ServerError::InvalidArgument(
            "Invalid 'camera_target': requires 'camera_eye' to also be specified".to_string(),
        ));
    }
    if orbit_opt.is_some() && eye_opt.is_some() {
        return Err(ServerError::InvalidArgument(
            "Invalid 'camera_orbit': cannot specify both 'camera_orbit' and 'camera_eye'"
                .to_string(),
        ));
    }

    let camera = if let Some(orbit) = orbit_opt {
        orbit
    } else if let Some(eye_raw) = eye_opt {
        let eye = [
            (eye_raw[0] * k_to_m) as f32,
            (eye_raw[1] * k_to_m) as f32,
            (eye_raw[2] * k_to_m) as f32,
        ];
        let target = target_opt.map(|t| {
            [
                (t[0] * k_to_m) as f32,
                (t[1] * k_to_m) as f32,
                (t[2] * k_to_m) as f32,
            ]
        });
        ViewportCameraSpec::EyeTarget { eye, target }
    } else {
        ViewportCameraSpec::Preset(preset)
    };

    let layout = parse_layout_strict(args.get("layout"))?;
    let clip_plane = parse_clip_plane_strict(args.get("clip_plane"), k_to_m)?;
    let show_annotations = parse_opt_bool_strict(args, "show_annotations")?.unwrap_or(false);
    let _ = parse_opt_bool_strict(args, "include_base64")?;

    Ok((
        ViewportRenderOptions {
            camera,
            debug_mode,
            layout,
            clip_plane,
            annotations: Vec::new(),
            show_annotations,
            fea_legend: None,
        },
        preset,
    ))
}

fn rotate_by_quat_xyzw(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let (qx, qy, qz, qw) = (q[0], q[1], q[2], q[3]);
    let tx = 2.0 * (qy * v[2] - qz * v[1]);
    let ty = 2.0 * (qz * v[0] - qx * v[2]);
    let tz = 2.0 * (qx * v[1] - qy * v[0]);
    [
        v[0] + qw * tx + (qy * tz - qz * ty),
        v[1] + qw * ty + (qz * tx - qx * tz),
        v[2] + qw * tz + (qx * ty - qy * tx),
    ]
}

fn transform_local_point_and_dir(
    state: &EngineState,
    part_id: &str,
    local_pt: [f64; 3],
    local_dir: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let pos = state.physics_world.part_position(part_id).unwrap_or([0.0, 0.0, 0.0]);
    let quat = state
        .physics_world
        .part_orientation(part_id)
        .unwrap_or([0.0, 0.0, 0.0, 1.0]);
    let rp = rotate_by_quat_xyzw(quat, local_pt);
    let wp = [rp[0] + pos[0], rp[1] + pos[1], rp[2] + pos[2]];
    let wd = rotate_by_quat_xyzw(quat, local_dir);
    (wp, wd)
}

/// Collects kinematic joint axis annotations from `state.physics_world`.
pub(crate) fn collect_physics_annotations(
    state: &EngineState,
    part_id: Option<&str>,
) -> Vec<ViewportAnnotation> {
    let mut anns = Vec::new();
    let mut keys: Vec<&String> = state.physics_world.joints().keys().collect();
    keys.sort();
    for key in keys {
        let rec = &state.physics_world.joints()[key];
        if let Some(pid) = part_id {
            if rec.part_a != pid && rec.part_b != pid {
                continue;
            }
        }
        let (local_pt, local_dir, kind) = match &rec.joint_type {
            CadJointType::Revolute { anchor_a, axis, .. } => (*anchor_a, *axis, "REV"),
            CadJointType::Prismatic { anchor_a, axis, .. } => (*anchor_a, *axis, "PRIS"),
            CadJointType::Spherical { anchor_a, .. } => (*anchor_a, [0.0, 1.0, 0.0], "SPH"),
            CadJointType::Fixed { anchor_a, .. } => (*anchor_a, [0.0, 1.0, 0.0], "FIX"),
            CadJointType::Gear { axis_a, .. } => ([0.0, 0.0, 0.0], *axis_a, "GEAR"),
        };
        let (origin, axis) = transform_local_point_and_dir(state, &rec.part_a, local_pt, local_dir);
        anns.push(ViewportAnnotation::JointAxis {
            origin,
            axis,
            kind: kind.to_string(),
        });
    }
    anns
}

/// Collects FEA support and load annotations for `part_id` from cached FEA report & tet mesh.
pub(crate) fn collect_fea_annotations(state: &EngineState, part_id: &str) -> Vec<ViewportAnnotation> {
    let mut anns = Vec::new();
    let (Some(report), Some(tet_mesh)) = (state.fea.reports.get(part_id), state.fea.meshes.get(part_id))
    else {
        return anns;
    };

    if let Some(ref src) = report.source {
        for j in &src.joints {
            let f_mag = (j.force[0] * j.force[0] + j.force[1] * j.force[1] + j.force[2] * j.force[2])
                .sqrt();
            if f_mag > 1e-9 {
                anns.push(ViewportAnnotation::ForceVector {
                    origin: j.anchor_local,
                    direction: j.force,
                    label: Some(format!("{f_mag:.0}N")),
                });
            }
        }
        if let Some([n1, n2, n3]) = src.support_nodes_321 {
            for idx in [n1, n2, n3] {
                if let Some(node) = tet_mesh.nodes.get(idx) {
                    anns.push(ViewportAnnotation::FixedConstraint {
                        position: node.position,
                        normal: [0.0, 1.0, 0.0],
                    });
                }
            }
        }
        return anns;
    }

    // Standard FEA solve: infer constrained support centroid & representative applied force vector
    let mut fixed_sum = [0.0f64; 3];
    let mut fixed_count = 0usize;
    if report.max_displacement_m > 0.0 {
        for (idx, disp) in report.nodal_displacements.iter().enumerate() {
            if disp[0] == 0.0 && disp[1] == 0.0 && disp[2] == 0.0 {
                if let Some(node) = tet_mesh.nodes.get(idx) {
                    fixed_sum[0] += node.position[0];
                    fixed_sum[1] += node.position[1];
                    fixed_sum[2] += node.position[2];
                    fixed_count += 1;
                }
            }
        }
    }
    if fixed_count > 0 {
        let inv = (fixed_count as f64).recip();
        anns.push(ViewportAnnotation::FixedConstraint {
            position: [fixed_sum[0] * inv, fixed_sum[1] * inv, fixed_sum[2] * inv],
            normal: [0.0, 1.0, 0.0],
        });
    }

    let app = report.diagnostics.applied_total;
    let app_mag = (app[0] * app[0] + app[1] * app[1] + app[2] * app[2]).sqrt();
    if app_mag > 1e-9 {
        if let Some(node) = tet_mesh.nodes.get(report.critical_node_displacement) {
            anns.push(ViewportAnnotation::ForceVector {
                origin: node.position,
                direction: app,
                label: Some(format!("{app_mag:.0}N")),
            });
        }
    }

    anns
}

/// Serializes FEA support and load annotations for `part_id` into JSON for Web Studio Live Sync.
pub(crate) fn collect_fea_annotations_json(state: &EngineState, part_id: &str) -> Vec<Value> {
    collect_fea_annotations(state, part_id)
        .into_iter()
        .map(|ann| match ann {
            ViewportAnnotation::FixedConstraint { position, normal } => json!({
                "kind": "fixed_constraint",
                "position": position,
                "normal": normal,
            }),
            ViewportAnnotation::ForceVector {
                origin,
                direction,
                label,
            } => json!({
                "kind": "force_vector",
                "origin": origin,
                "direction": direction,
                "label": label,
            }),
            ViewportAnnotation::JointAxis { origin, axis, kind } => json!({
                "kind": "joint_axis",
                "origin": origin,
                "axis": axis,
                "joint_kind": kind,
            }),
        })
        .collect()
}

/// 13. `capture_viewport`: Renders the CAD scene to PNG and returns Base64 and/or saves to `output_path`.
pub fn capture_viewport(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    use base64::Engine as _;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let (width, height) = crate::path_safety::validate_render_dimensions(args, 800, 600)?;
    let debug_mode = parse_debug_mode_strict(args.get("debug_mode"))?;
    let (mut options, preset) = parse_viewport_render_options(args, debug_mode, k_to_m)?;
    let part_id_opt = parse_optional_part_id_strict(args)?;

    let mut output_path_raw: Option<(&str, &str)> = None;
    for field in ["output_path", "filepath", "file_path"] {
        if let Some(val) = args.get(field) {
            if !val.is_null() {
                let s = val.as_str().ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid '{field}': must be a non-empty string"))
                })?;
                let trimmed = s.trim();
                if trimmed.is_empty() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Invalid '{field}': cannot be empty"
                    )));
                }
                if output_path_raw.is_none() {
                    output_path_raw = Some((field, trimmed));
                }
            }
        }
    }
    let resolved_output_path = match output_path_raw {
        Some((param, raw)) => Some(crate::path_safety::resolve_workspace_path(raw, param)?),
        None => None,
    };
    let include_base64 = parse_opt_bool_strict(args, "include_base64")?
        .unwrap_or(resolved_output_path.is_none());

    let fallback_mesh = create_box(0.1, 0.1, 0.1);
    let mut colored_entries: Vec<(&TriangleMesh, [f32; 4], bool, &str)> = Vec::new();
    if let Some(part_id) = part_id_opt {
        let part = state
            .parts
            .get(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;
        let rgba = super::export_ops::part_effective_rgba(part);
        if part.mesh.vertices.is_empty() || part.mesh.indices.is_empty() {
            colored_entries.push((&fallback_mesh, rgba, rgba[3] < 0.999, part.id.as_str()));
        } else {
            colored_entries.push((&part.mesh, rgba, rgba[3] < 0.999, part.id.as_str()));
        }
    } else {
        for part in state.parts.values() {
            if !part.mesh.vertices.is_empty() && !part.mesh.indices.is_empty() {
                let rgba = super::export_ops::part_effective_rgba(part);
                colored_entries.push((&part.mesh, rgba, rgba[3] < 0.999, part.id.as_str()));
            }
        }
        if colored_entries.is_empty() {
            colored_entries.push((&fallback_mesh, [0.72, 0.77, 0.84, 1.0], false, "__empty__"));
        } else {
            // Render opaque parts before translucent parts for clean alpha blending
            colored_entries.sort_by(|a, b| a.2.cmp(&b.2).then_with(|| a.3.cmp(b.3)));
        }
    }

    let colored_parts: Vec<ColoredMeshPart<'_>> = colored_entries
        .iter()
        .map(|(mesh, rgba, _, _)| ColoredMeshPart { mesh, color: *rgba })
        .collect();

    if options.show_annotations {
        options.annotations = collect_physics_annotations(state, part_id_opt);
        if let Some(pid) = part_id_opt {
            options.annotations.extend(collect_fea_annotations(state, pid));
        } else {
            let mut fea_ids: Vec<&String> = state.parts.keys().collect();
            fea_ids.sort();
            for pid in fea_ids {
                options.annotations.extend(collect_fea_annotations(state, pid));
            }
        }
    }

    let png_bytes = state
        .offscreen_renderer
        .render_colored_meshes_png_with_options(&colored_parts, &options, width, height)?;

    if let Some(ref out_path) = resolved_output_path {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        std::fs::write(out_path, &png_bytes)?;
    }

    let layout_str = match options.layout {
        ViewportLayoutMode::Single => "single",
        ViewportLayoutMode::Multiview2x2 => "multiview_2x2",
    };

    let mut resp = json!({
        "format": "image/png",
        "camera_preset": format!("{preset:?}"),
        "debug_mode": format!("{debug_mode:?}"),
        "layout": layout_str,
        "clip_plane_applied": options.clip_plane.is_some(),
        "show_annotations": options.show_annotations,
        "annotations_count": options.annotations.len(),
        "width": width,
        "height": height
    });
    if include_base64 {
        let image_base64 = base64::engine::general_purpose::STANDARD.encode(&png_bytes);
        resp["image_base64"] = json!(image_base64);
    }
    if let Some(ref out_path) = resolved_output_path {
        resp["file_path"] = json!(crate::path_safety::format_display_path(out_path));
    }
    Ok(resp)
}

/// 16. `open_preview_window`: Opens or focuses the interactive native 3D CAD preview window on Windows.
pub fn open_preview_window(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let part_id_opt = parse_optional_part_id_strict(args)?;
    let force_native = parse_opt_bool_strict(args, "force_native")?.unwrap_or(false);
    if let Some(part_id) = part_id_opt {
        if !state.parts.contains_key(part_id) {
            return Err(ServerError::PartNotFound(part_id.to_string()));
        }
    }

    if let Some(proxy) = &state.gui_proxy {
        if let Some(part_id) = part_id_opt {
            let part = state
                .parts
                .get(part_id)
                .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;
            if let (Some((report, fea_rev)), Some(tet_mesh)) = (
                state.fea.report_with_revision(part_id),
                state.fea.meshes.get(part_id),
            ) {
                if fea_rev == part.revision && !tet_mesh.nodes.is_empty() {
                    let (fea_surf, fea_scalars, _) =
                        crate::tools::fea::build_fea_surface_mesh_and_scalars(
                            tet_mesh,
                            &report.normalized_stresses,
                            None,
                        );
                    state.send_gui_fea(&fea_surf, &fea_scalars);
                    return Ok(json!({
                        "status": "opened",
                        "part_id": part_id,
                        "mode": "fea_heatmap",
                        "message": format!("Preview window opened showing FEA heatmap for part '{}'", part.name)
                    }));
                }
            }
            state.send_gui_colored_meshes(vec![(
                part.mesh.clone(),
                super::export_ops::part_effective_rgba(part),
            )]);
            Ok(json!({
                "status": "opened",
                "part_id": part_id,
                "message": format!("Preview window opened showing part '{}'", part.name)
            }))
        } else if let Some(sim) = &state.last_simulation {
            let frames = crate::tools::physics::generate_animation_frames(&state.parts, &sim.trajectories, 120);
            if !frames.is_empty() {
                state.send_gui_animation(frames, 30.0);
                Ok(json!({
                    "status": "opened",
                    "mode": "animation_playback",
                    "message": "Preview window opened playing mechanism simulation animation"
                }))
            } else {
                let _ = proxy.send_event(mcp_cad_viewer::window::GuiEvent::Show);
                Ok(json!({
                    "status": "opened",
                    "message": "Preview window opened"
                }))
            }
        } else {
            let mut keys: Vec<&String> = state.parts.keys().collect();
            keys.sort();
            let colored_parts: Vec<(TriangleMesh, [f32; 4])> = keys
                .into_iter()
                .filter_map(|k| state.parts.get(k))
                .filter(|p| !p.mesh.vertices.is_empty() && !p.mesh.indices.is_empty())
                .map(|p| (p.mesh.clone(), super::export_ops::part_effective_rgba(p)))
                .collect();

            if !colored_parts.is_empty() {
                state.send_gui_colored_meshes(colored_parts);
            } else {
                let _ = proxy.send_event(mcp_cad_viewer::window::GuiEvent::Show);
            }

            Ok(json!({
                "status": "opened",
                "message": "Preview window opened"
            }))
        }
    } else {
        let mut color_slices: Vec<Value> = Vec::new();
        let target_mesh = if let Some(part_id) = part_id_opt {
            let part = state
                .parts
                .get(part_id)
                .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;
            if !part.mesh.indices.is_empty() {
                color_slices.push(json!({
                    "tris": part.mesh.indices.len(),
                    "rgba": super::export_ops::part_effective_rgba(part),
                }));
            }
            part.mesh.clone()
        } else {
            let mut keys: Vec<&String> = state.parts.keys().collect();
            keys.sort();
            let mut combined_verts = Vec::new();
            let mut combined_indices = Vec::new();
            for key in keys {
                let Some(part) = state.parts.get(key) else {
                    continue;
                };
                if !part.mesh.vertices.is_empty() && !part.mesh.indices.is_empty() {
                    let offset = combined_verts.len() as u32;
                    combined_verts.extend_from_slice(&part.mesh.vertices);
                    for tri in &part.mesh.indices {
                        combined_indices.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
                    }
                    color_slices.push(json!({
                        "tris": part.mesh.indices.len(),
                        "rgba": super::export_ops::part_effective_rgba(part),
                    }));
                }
            }
            TriangleMesh::new(combined_verts, combined_indices)
        };

        if target_mesh.vertices.is_empty() {
            return Ok(json!({
                "status": "empty",
                "message": "No geometry in scene to preview. Create parts or add features first."
            }));
        }

        let running_in_test_binary = cfg!(test)
            || std::env::current_exe()
                .ok()
                .and_then(|exe| {
                    exe.parent()
                        .and_then(|p| p.file_name())
                        .map(|n| n == std::ffi::OsStr::new("deps"))
                })
                .unwrap_or(false);

        let disable_spawn = match std::env::var("MCP_CAD_DISABLE_GUI_SPAWN") {
            Ok(v) => v == "1" || v.eq_ignore_ascii_case("true"),
            Err(_) => running_in_test_binary,
        };

        // Export target mesh to temporary binary STL (isolated temp file under tests/headless
        // so parallel tests never race on `./output`).
        let preview_stl_path = if running_in_test_binary {
            std::env::temp_dir().join(format!(
                "mcp_cad_preview_live_{}.stl",
                uuid::Uuid::new_v4().simple()
            ))
        } else {
            let out_dir = std::path::Path::new("./output");
            if out_dir.exists() || std::fs::create_dir_all(out_dir).is_ok() {
                out_dir.join("_mcp_preview_live.stl")
            } else {
                std::env::temp_dir().join("mcp_cad_preview_live.stl")
            }
        };

        if let Ok(mut f) = std::fs::File::create(&preview_stl_path) {
            let _ = mcp_cad_core::export_stl::export_stl_binary(&target_mesh, &mut f);
        }
        let colors_sidecar = preview_stl_path.with_extension("colors.json");
        if !color_slices.is_empty() {
            if let Ok(bytes) = serde_json::to_vec(&json!({ "parts": color_slices })) {
                let _ = std::fs::write(&colors_sidecar, bytes);
            }
        } else {
            let _ = std::fs::remove_file(&colors_sidecar);
        }

        // Export compact animation sidecar (`<stl>.anim.json`) when a full-assembly physics
        // simulation exists so the spawned native `--stl` viewer plays back motion immediately.
        let anim_sidecar = preview_stl_path.with_extension("anim.json");
        let mut has_anim_sidecar = false;
        if part_id_opt.is_none() {
            if let Some(sim) = &state.last_simulation {
                if let Some(anim_payload) =
                    build_preview_animation_sidecar(&state.parts, &sim.trajectories, 120)
                {
                    if let Ok(bytes) = serde_json::to_vec(&anim_payload) {
                        if std::fs::write(&anim_sidecar, bytes).is_ok() {
                            has_anim_sidecar = true;
                        }
                    }
                }
            }
        }
        if !has_anim_sidecar {
            let _ = std::fs::remove_file(&anim_sidecar);
        }

        // Also export a companion FEA surface + normalized scalar payload when fresh FEA exists
        let mut preview_fea_path: Option<std::path::PathBuf> = None;
        if !running_in_test_binary {
            let fea_part_id = part_id_opt.or_else(|| {
                if state.parts.len() == 1 {
                    state.parts.keys().next().map(|s| s.as_str())
                } else {
                    None
                }
            });
            if let Some(pid) = fea_part_id {
                if let (Some(part), Some((report, fea_rev)), Some(tet_mesh)) = (
                    state.parts.get(pid),
                    state.fea.report_with_revision(pid),
                    state.fea.meshes.get(pid),
                ) {
                    if fea_rev == part.revision && !tet_mesh.nodes.is_empty() {
                        let (fea_surf, fea_scalars, _) =
                            crate::tools::fea::build_fea_surface_mesh_and_scalars(
                                tet_mesh,
                                &report.normalized_stresses,
                                None,
                            );
                        if !fea_surf.vertices.is_empty() && !fea_surf.indices.is_empty() {
                            let fea_sidecar = preview_stl_path.with_extension("fea.json");
                            let positions: Vec<[f64; 3]> =
                                fea_surf.vertices.iter().map(|v| v.position).collect();
                            let normals: Vec<[f64; 3]> =
                                fea_surf.vertices.iter().map(|v| v.normal).collect();
                            let payload = json!({
                                "positions": positions,
                                "normals": normals,
                                "indices": fea_surf.indices,
                                "scalars": fea_scalars,
                            });
                            if let Ok(bytes) = serde_json::to_vec(&payload) {
                                if std::fs::write(&fea_sidecar, bytes).is_ok() {
                                    preview_fea_path = Some(fea_sidecar);
                                }
                            }
                        }
                    }
                }
            }
        }

        if disable_spawn {
            return Ok(json!({
                "status": "headless",
                "stl_path": preview_stl_path.to_string_lossy(),
                "message": "Server is in headless mode (MCP_CAD_DISABLE_GUI_SPAWN=1). Preview STL exported; use capture_viewport for headless perception."
            }));
        }

        if !force_native && crate::live_sync::is_web_studio_active() {
            return Ok(json!({
                "status": "opened",
                "mode": "web_studio_live",
                "stl_path": preview_stl_path.to_string_lossy(),
                "part_id": part_id_opt,
                "message": "Scene synced directly to active MCP-CAD Web Studio (http://localhost:3000) via Live Sync."
            }));
        }

        let exe_path = match std::env::current_exe() {
            Ok(p) => p,
            Err(e) => {
                return Ok(json!({
                    "status": "headless",
                    "stl_path": preview_stl_path.to_string_lossy(),
                    "message": format!("Could not resolve current executable ({e}). Preview STL exported.")
                }));
            }
        };

        let mut cmd = std::process::Command::new(exe_path);
        cmd.arg("--stl").arg(&preview_stl_path);
        if let Some(ref fea_path) = preview_fea_path {
            cmd.arg("--fea").arg(fea_path);
        }
        match cmd
            .stdin(std::process::Stdio::null())
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .spawn()
        {
            Ok(child) => Ok(json!({
                "status": "opened",
                "mode": if has_anim_sidecar { "spawned_gui_animation" } else { "spawned_gui_process" },
                "pid": child.id(),
                "stl_path": preview_stl_path.to_string_lossy(),
                "part_id": part_id_opt,
                "has_animation": has_anim_sidecar,
                "message": if has_anim_sidecar {
                    "Interactive 3D preview window spawned playing mechanism simulation animation"
                } else {
                    "Interactive 3D preview window spawned in background"
                }
            })),
            Err(err) => Ok(json!({
                "status": "headless",
                "stl_path": preview_stl_path.to_string_lossy(),
                "message": format!("Server failed to spawn GUI process: {err}. Preview STL exported.")
            })),
        }
    }
}

/// Builds a compact JSON sidecar (`<stl>.anim.json`) containing per-part triangle counts and
/// sampled `[px, py, pz, qx, qy, qz, qw]` rigid-body poses for spawned native GUI playback.
pub(crate) fn build_preview_animation_sidecar(
    parts: &std::collections::HashMap<String, mcp_cad_core::part::Part>,
    trajectories: &std::collections::HashMap<String, mcp_cad_physics::telemetry::BodyTelemetry>,
    max_frames: usize,
) -> Option<Value> {
    let min_samples = trajectories
        .values()
        .map(|t| t.samples.len())
        .min()
        .unwrap_or(0);
    if min_samples < 2 || max_frames == 0 {
        return None;
    }

    let mut keys: Vec<&String> = parts.keys().collect();
    keys.sort();

    let mut part_entries = Vec::new();
    let mut part_ids = Vec::new();
    for key in keys {
        let Some(part) = parts.get(key) else {
            continue;
        };
        if !part.mesh.vertices.is_empty() && !part.mesh.indices.is_empty() {
            part_entries.push(json!({
                "part_id": part.id,
                "tris": part.mesh.indices.len(),
            }));
            part_ids.push(part.id.as_str());
        }
    }
    if part_ids.is_empty() {
        return None;
    }

    let stride = (min_samples / max_frames).max(1);
    let mut frames = Vec::new();
    for idx in (0..min_samples).step_by(stride) {
        let mut frame_poses = Vec::with_capacity(part_ids.len());
        for pid in &part_ids {
            let (pos, rot) = trajectories
                .get(*pid)
                .and_then(|t| t.samples.get(idx))
                .map(|s| (s.position, s.orientation_quat))
                .unwrap_or(([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]));
            frame_poses.push(json!([
                pos[0], pos[1], pos[2], rot[0], rot[1], rot[2], rot[3]
            ]));
        }
        frames.push(Value::Array(frame_poses));
    }

    if frames.len() < 2 {
        return None;
    }

    Some(json!({
        "fps": 30.0,
        "parts": part_entries,
        "frames": frames,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_p5_t138_capture_viewport_strict_validation() {
        let state = EngineState::new().expect("EngineState init");

        // Invalid part_id (non-string, empty, whitespace)
        for bad_part in [json!(123), json!(true), json!(""), json!("   ")] {
            let err = capture_viewport(&json!({ "part_id": bad_part }), &state)
                .expect_err("capture_viewport must reject invalid part_id");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("part_id"));
        }

        // Invalid camera_preset (non-string, empty, unknown)
        for bad_preset in [json!(42), json!(false), json!(""), json!("   "), json!("diagonal")] {
            let err = capture_viewport(&json!({ "camera_preset": bad_preset }), &state)
                .expect_err("capture_viewport must reject invalid camera_preset");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("camera_preset"));
        }

        // Valid extended camera_presets (back, left, bottom)
        for (input, expected) in [
            ("back", "Back"),
            ("left", "Left"),
            ("bottom", "Bottom"),
        ] {
            let ok = capture_viewport(
                &json!({ "camera_preset": input, "width": 64, "height": 48 }),
                &state,
            )
            .expect("Extended camera_preset must succeed");
            assert_eq!(ok["camera_preset"], expected);
        }

        // Invalid debug_mode (non-string, empty, unknown)
        for bad_mode in [json!(true), json!(7), json!(""), json!("   "), json!("xray")] {
            let err = capture_viewport(&json!({ "debug_mode": bad_mode }), &state)
                .expect_err("capture_viewport must reject invalid debug_mode");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("debug_mode"));
        }

        // Valid debug_mode aliases & null/omitted
        for (input, expected) in [
            (None, mcp_cad_viewer::DebugRenderMode::None),
            (Some(Value::Null), mcp_cad_viewer::DebugRenderMode::None),
            (Some(json!("none")), mcp_cad_viewer::DebugRenderMode::None),
            (Some(json!("solid")), mcp_cad_viewer::DebugRenderMode::None),
            (Some(json!("SHADED")), mcp_cad_viewer::DebugRenderMode::None),
            (Some(json!("wireframe")), mcp_cad_viewer::DebugRenderMode::Wireframe),
            (Some(json!("shaded_wireframe")), mcp_cad_viewer::DebugRenderMode::Wireframe),
            (Some(json!("normals")), mcp_cad_viewer::DebugRenderMode::Normals),
            (Some(json!("backfaces")), mcp_cad_viewer::DebugRenderMode::Backfaces),
            (Some(json!("boundary_edges")), mcp_cad_viewer::DebugRenderMode::BoundaryEdges),
            (Some(json!("boundary")), mcp_cad_viewer::DebugRenderMode::BoundaryEdges),
            (Some(json!("flat_shading")), mcp_cad_viewer::DebugRenderMode::FlatShading),
            (Some(json!("flat")), mcp_cad_viewer::DebugRenderMode::FlatShading),
        ] {
            assert_eq!(parse_debug_mode_strict(input.as_ref()).unwrap(), expected);
        }

        // Valid capture_viewport smoke test with null optional params
        let ok = capture_viewport(
            &json!({
                "part_id": null,
                "camera_preset": "iso",
                "debug_mode": "solid",
                "width": 160,
                "height": 120
            }),
            &state,
        )
        .expect("Valid capture_viewport call must succeed");
        assert_eq!(ok["camera_preset"], "Isometric");
        assert_eq!(ok["debug_mode"], "None");

        let out_png = std::env::temp_dir().join(format!(
            "mcp_cad_capture_test_{}.png",
            uuid::Uuid::new_v4()
        ));
        let out_res = capture_viewport(
            &json!({
                "camera_preset": "front",
                "debug_mode": "shaded_wireframe",
                "width": 120,
                "height": 90,
                "output_path": out_png.to_string_lossy()
            }),
            &state,
        )
        .expect("capture_viewport with output_path must succeed");
        assert_eq!(out_res["debug_mode"], "Wireframe");
        assert!(out_res.get("image_base64").is_none(), "base64 must be omitted by default when output_path is set");
        assert!(out_png.exists(), "PNG output file must exist on disk");
        let _ = std::fs::remove_file(&out_png);
    }

    #[test]
    fn test_p5_t138_open_preview_window_strict_validation() {
        let state = EngineState::new().expect("EngineState init");

        // Invalid part_id (non-string, empty, whitespace)
        for bad_part in [json!(99), json!([]), json!(""), json!("   ")] {
            let err = open_preview_window(&json!({ "part_id": bad_part }), &state)
                .expect_err("open_preview_window must reject invalid part_id");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("part_id"));
        }

        // Invalid force_native (non-boolean)
        for bad_flag in [json!("true"), json!(1), json!(0), json!([])] {
            let err = open_preview_window(&json!({ "force_native": bad_flag }), &state)
                .expect_err("open_preview_window must reject non-bool force_native");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("force_native"));
        }

        // Valid force_native (omitted, null, true, false) on empty scene succeeds
        for valid_args in [
            json!({}),
            json!({ "part_id": null, "force_native": null }),
            json!({ "force_native": true }),
            json!({ "force_native": false }),
        ] {
            let ok = open_preview_window(&valid_args, &state)
                .expect("open_preview_window with valid args must succeed");
            assert_eq!(ok["status"], "empty");
        }
    }

    #[test]
    fn test_opt10_capture_viewport_orbit_eye_layout_clip_annotations_and_validation() {
        use base64::Engine;
        let mut state = EngineState::new().expect("EngineState init");
        crate::tools::cad::create_part(
            &json!({
                "part_id": "box_v",
                "name": "BoxV",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::add_feature_primitive(
            &json!({
                "part_id": "box_v",
                "primitive_type": "box",
                "width": 100.0,
                "height": 40.0,
                "depth": 30.0
            }),
            &mut state,
        )
        .unwrap();

        // 1. camera_orbit
        let orbit_ok = capture_viewport(
            &json!({
                "part_id": "box_v",
                "camera_orbit": { "azimuth_deg": 35.0, "elevation_deg": 20.0, "zoom": 1.2 },
                "width": 120,
                "height": 90
            }),
            &state,
        )
        .expect("camera_orbit must succeed");
        assert_eq!(orbit_ok["layout"], "single");

        // 2. camera_eye + camera_target
        let eye_ok = capture_viewport(
            &json!({
                "part_id": "box_v",
                "camera_eye": [150.0, 80.0, 150.0],
                "camera_target": [0.0, 0.0, 0.0],
                "width": 120,
                "height": 90
            }),
            &state,
        )
        .expect("camera_eye + camera_target must succeed");
        assert!(eye_ok["image_base64"].as_str().unwrap().len() > 50);

        // 3. multiview_2x2 layout + mid_x clip_plane + show_annotations
        let mv_ok = capture_viewport(
            &json!({
                "part_id": "box_v",
                "layout": "multiview_2x2",
                "clip_plane": "mid_x",
                "show_annotations": true,
                "width": 200,
                "height": 150
            }),
            &state,
        )
        .expect("multiview_2x2 + clip_plane + show_annotations must succeed");
        assert_eq!(mv_ok["layout"], "multiview_2x2");
        assert_eq!(mv_ok["clip_plane_applied"], true);
        assert_eq!(mv_ok["show_annotations"], true);
        let bytes = base64::prelude::BASE64_STANDARD
            .decode(mv_ok["image_base64"].as_str().unwrap())
            .unwrap();
        assert_eq!(&bytes[0..8], &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        let png_w = u32::from_be_bytes(bytes[16..20].try_into().unwrap());
        let png_h = u32::from_be_bytes(bytes[20..24].try_into().unwrap());
        assert_eq!((png_w, png_h), (200, 150));

        // 4. Custom clip_plane { origin, normal }
        let custom_clip = capture_viewport(
            &json!({
                "part_id": "box_v",
                "clip_plane": { "origin": [0.0, 0.0, 0.0], "normal": [1.0, 1.0, 0.0] },
                "width": 120,
                "height": 90
            }),
            &state,
        )
        .expect("Custom clip_plane must succeed");
        assert_eq!(custom_clip["clip_plane_applied"], true);

        // 5. Strict validation errors
        let bad_cases = [
            (json!({ "camera_orbit": "invalid" }), "camera_orbit"),
            (json!({ "camera_orbit": { "azimuth_deg": 45.0 } }), "camera_orbit"),
            (json!({ "camera_orbit": { "azimuth_deg": 45.0, "elevation_deg": 20.0, "zoom": 0.0 } }), "camera_orbit"),
            (json!({ "camera_orbit": { "azimuth_deg": 45.0, "elevation_deg": 20.0 }, "camera_eye": [100.0, 0.0, 0.0] }), "camera_orbit"),
            (json!({ "camera_eye": [100.0, 0.0] }), "camera_eye"),
            (json!({ "camera_target": [0.0, 0.0, 0.0] }), "camera_target"),
            (json!({ "layout": "3x3" }), "layout"),
            (json!({ "layout": 123 }), "layout"),
            (json!({ "clip_plane": "mid_w" }), "clip_plane"),
            (json!({ "clip_plane": { "origin": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 0.0] } }), "clip_plane"),
            (json!({ "show_annotations": "yes" }), "show_annotations"),
        ];
        for (bad_args, expected_param) in bad_cases {
            let err = capture_viewport(&bad_args, &state)
                .expect_err("Invalid OPT-10 viewport argument must be rejected");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "bad_args={bad_args:?}");
            assert_eq!(body.param.as_deref(), Some(expected_param), "bad_args={bad_args:?}");
        }
    }

    #[test]
    fn test_build_preview_animation_sidecar_for_multi_part_simulation() {
        let mut state = EngineState::new().unwrap();
        crate::tools::cad::create_part(
            &json!({ "part_id": "p_rotor", "name": "Rotor", "material": "steel_structural_aisi1020" }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::add_feature_primitive(
            &json!({
                "part_id": "p_rotor",
                "primitive_type": "box",
                "params": { "width": 20.0, "height": 10.0, "depth": 10.0 }
            }),
            &mut state,
        )
        .unwrap();
        crate::tools::physics::create_joint(
            &json!({
                "joint_id": "j_rot",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "p_rotor",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        crate::tools::physics::set_joint_motor(
            &json!({ "joint_id": "j_rot", "target_velocity": 5.0, "max_force": 10.0 }),
            &mut state,
        )
        .unwrap();
        crate::tools::physics::run_physics_simulation(
            &json!({ "duration_seconds": 0.2, "step_size_ms": 20.0 }),
            &mut state,
        )
        .unwrap();

        let sim = state.last_simulation.as_ref().unwrap();
        let sidecar = build_preview_animation_sidecar(&state.parts, &sim.trajectories, 120)
            .expect("Sidecar must be generated for multi-sample trajectory");
        assert_eq!(sidecar["fps"], 30.0);
        assert_eq!(sidecar["parts"].as_array().unwrap().len(), 1);
        assert!(sidecar["frames"].as_array().unwrap().len() >= 2);
        let last_pose = sidecar["frames"]
            .as_array()
            .unwrap()
            .last()
            .unwrap()
            .as_array()
            .unwrap()[0]
            .as_array()
            .unwrap();
        assert_eq!(last_pose.len(), 7);
        // Quaternion z component must be non-zero after rotating around Z
        assert!(last_pose[5].as_f64().unwrap().abs() > 1e-3);
    }
}
