//! Kinematics, joints, and physics simulation tools powered by the native `f64` DAE multi-body solver.

use std::collections::HashMap;
use serde_json::{json, Value};
use uuid::Uuid;

use mcp_cad_core::part::Part;
use mcp_cad_core::topology::{TriangleMesh, Vertex};
use mcp_cad_physics::joint::{CadJointType, MotorConfig};
use mcp_cad_physics::simulator::InterferenceOptions;
use mcp_cad_physics::telemetry::{BodyTelemetry, LoadCaseSelector};
use mcp_cad_physics::PhysicsError;

use crate::error::ServerError;
use crate::state::EngineState;

/// Transforms a 3D vertex position by an orientation quaternion [x, y, z, w] and translation offset.
fn transform_vertex(pos: [f64; 3], p_offset: [f64; 3], quat: [f64; 4]) -> [f64; 3] {
    let (qx, qy, qz, qw) = (quat[0], quat[1], quat[2], quat[3]);
    let rx = qy * pos[2] - qz * pos[1] + qw * pos[0];
    let ry = qz * pos[0] - qx * pos[2] + qw * pos[1];
    let rz = qx * pos[1] - qy * pos[0] + qw * pos[2];

    let cx = qy * rz - qz * ry;
    let cy = qz * rx - qx * rz;
    let cz = qx * ry - qy * rx;

    [
        pos[0] + 2.0 * cx + p_offset[0],
        pos[1] + 2.0 * cy + p_offset[1],
        pos[2] + 2.0 * cz + p_offset[2],
    ]
}

/// Rotates a 3D normal vector by an orientation quaternion [x, y, z, w].
fn rotate_normal(norm: [f64; 3], quat: [f64; 4]) -> [f64; 3] {
    let (qx, qy, qz, qw) = (quat[0], quat[1], quat[2], quat[3]);
    let rx = qy * norm[2] - qz * norm[1] + qw * norm[0];
    let ry = qz * norm[0] - qx * norm[2] + qw * norm[1];
    let rz = qx * norm[1] - qy * norm[0] + qw * norm[2];

    let cx = qy * rz - qz * ry;
    let cy = qz * rx - qx * rz;
    let cz = qx * ry - qy * rx;

    [
        norm[0] + 2.0 * cx,
        norm[1] + 2.0 * cy,
        norm[2] + 2.0 * cz,
    ]
}

/// Generates composite TriangleMesh animation frames from multi-body simulation trajectories.
pub fn generate_animation_frames(
    parts: &HashMap<String, Part>,
    trajectories: &HashMap<String, BodyTelemetry>,
    max_frames: usize,
) -> Vec<TriangleMesh> {
    let min_samples = trajectories
        .values()
        .map(|t| t.samples.len())
        .min()
        .unwrap_or(0);
    if min_samples == 0 {
        return Vec::new();
    }

    let stride = (min_samples / max_frames).max(1);
    let mut frames = Vec::new();

    let mut sorted_parts: Vec<_> = parts.iter().collect();
    sorted_parts.sort_by_key(|(id, _)| (*id).clone());

    for idx in (0..min_samples).step_by(stride) {
        let mut combined_verts = Vec::new();
        let mut combined_indices = Vec::new();

        for (part_id, part) in &sorted_parts {
            if part.mesh.vertices.is_empty() {
                continue;
            }

            let (pos, rot) = if let Some(traj) = trajectories.get(*part_id) {
                if let Some(sample) = traj.samples.get(idx) {
                    (sample.position, sample.orientation_quat)
                } else {
                    ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
                }
            } else {
                ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
            };

            let offset = combined_verts.len() as u32;
            for v in &part.mesh.vertices {
                let p = transform_vertex(v.position, pos, rot);
                let n = rotate_normal(v.normal, rot);
                combined_verts.push(Vertex {
                    position: p,
                    normal: n,
                });
            }

            for tri in &part.mesh.indices {
                combined_indices.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
            }
        }

        if !combined_verts.is_empty() {
            frames.push(TriangleMesh::new(combined_verts, combined_indices));
        }
    }

    frames
}

/// 8. `create_joint`: Creates a kinematic or dynamic constraint between two parts.
pub fn create_joint(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let joint_type_str = args
        .get("joint_type")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'joint_type'".to_string()))?;

    let raw_part_a = args
        .get("part_a")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_a'".to_string()))?;

    let raw_part_b = args
        .get("part_b")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_b'".to_string()))?;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();

    let is_world_or_ground = |id: &str| id.eq_ignore_ascii_case("ground") || id.eq_ignore_ascii_case("world");
    let norm_part_id = |id: &str| -> String {
        if id.eq_ignore_ascii_case("ground") {
            "ground".to_string()
        } else if id.eq_ignore_ascii_case("world") {
            "world".to_string()
        } else {
            id.to_string()
        }
    };
    let part_a = norm_part_id(raw_part_a);
    let part_b = norm_part_id(raw_part_b);

    if part_a.eq_ignore_ascii_case(&part_b) || (is_world_or_ground(&part_a) && is_world_or_ground(&part_b)) {
        return Err(ServerError::InvalidArgument(
            "Cannot create a joint connecting a part or ground to itself".to_string(),
        ));
    }

    // Verify parts exist
    if !is_world_or_ground(&part_a) && !state.parts.contains_key(&part_a) {
        return Err(ServerError::PartNotFound(raw_part_a.to_string()));
    }
    if !is_world_or_ground(&part_b) && !state.parts.contains_key(&part_b) {
        return Err(ServerError::PartNotFound(raw_part_b.to_string()));
    }

    // Ensure non-ground parts have non-empty geometry before validating joint arguments
    for p_id in [&part_a, &part_b] {
        if !is_world_or_ground(p_id) {
            let part = &state.parts[p_id.as_str()];
            if part.mesh.vertices.is_empty() {
                return Err(ServerError::InvalidArgument(format!(
                    "Part '{p_id}' has no geometry (empty mesh). Add geometric features or primitives to the part before creating joints."
                )));
            }
        }
    }

    let parse_opt_vec3 = |key: &str, default: [f64; 3]| -> Result<[f64; 3], ServerError> {
        let Some(val) = args.get(key) else {
            return Ok(default);
        };
        if val.is_null() {
            return Ok(default);
        }
        let arr = val
            .as_array()
            .ok_or_else(|| ServerError::InvalidArgument(format!("'{key}' must be an array [x, y, z]")))?;
        if arr.len() != 3 {
            return Err(ServerError::InvalidArgument(format!("'{key}' must contain 3 elements")));
        }
        let x = arr[0].as_f64().ok_or_else(|| ServerError::InvalidArgument(format!("'{key}[0]' must be a finite number")))?;
        let y = arr[1].as_f64().ok_or_else(|| ServerError::InvalidArgument(format!("'{key}[1]' must be a finite number")))?;
        let z = arr[2].as_f64().ok_or_else(|| ServerError::InvalidArgument(format!("'{key}[2]' must be a finite number")))?;
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(ServerError::InvalidArgument(format!("'{key}' components must be finite numbers")));
        }
        Ok([x, y, z])
    };

    let scale_anchor = |v: [f64; 3]| -> [f64; 3] {
        [v[0] * k_to_m, v[1] * k_to_m, v[2] * k_to_m]
    };

    let raw_limits: Option<[f64; 2]> = match args.get("limits") {
        None => None,
        Some(v) if v.is_null() => None,
        Some(v) => {
            let arr = v.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("'limits' must be an array [min, max]".into())
            })?;
            if arr.len() != 2 {
                return Err(ServerError::InvalidArgument(
                    "'limits' must contain 2 elements [min, max]".into(),
                ));
            }
            let l0 = arr[0].as_f64().ok_or_else(|| {
                ServerError::InvalidArgument("'limits[0]' must be a finite number".into())
            })?;
            let l1 = arr[1].as_f64().ok_or_else(|| {
                ServerError::InvalidArgument("'limits[1]' must be a finite number".into())
            })?;
            if !l0.is_finite() || !l1.is_finite() {
                return Err(ServerError::InvalidArgument(
                    "'limits' components must be finite numbers".into(),
                ));
            }
            Some([l0, l1])
        }
    };
    let limits_unit: &'static str = match args.get("limits_unit") {
        None | Some(Value::Null) => "deg",
        Some(v) => {
            let raw = v.as_str().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Argument 'limits_unit' must be a string ('deg' or 'rad')".to_string(),
                )
            })?;
            match raw.to_ascii_lowercase().as_str() {
                "deg" => "deg",
                "rad" => "rad",
                _ => {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unsupported limits_unit '{raw}'. Supported values for 'limits_unit' are 'deg' and 'rad'."
                    )));
                }
            }
        }
    };

    let cad_joint = match joint_type_str.to_lowercase().as_str() {
        "revolute" => {
            let anchor_a = scale_anchor(parse_opt_vec3("anchor_a", [0.0, 0.0, 0.0])?);
            let anchor_b = scale_anchor(parse_opt_vec3("anchor_b", [0.0, 0.0, 0.0])?);
            let axis = parse_opt_vec3("axis", [0.0, 0.0, 1.0])?;
            let limits = raw_limits.map(|[l0, l1]| {
                if limits_unit == "rad" {
                    [l0, l1]
                } else {
                    [l0.to_radians(), l1.to_radians()]
                }
            });
            CadJointType::Revolute {
                anchor_a,
                anchor_b,
                axis,
                limits,
            }
        }
        "prismatic" => {
            let anchor_a = scale_anchor(parse_opt_vec3("anchor_a", [0.0, 0.0, 0.0])?);
            let anchor_b = scale_anchor(parse_opt_vec3("anchor_b", [0.0, 0.0, 0.0])?);
            let axis = parse_opt_vec3("axis", [1.0, 0.0, 0.0])?;
            let limits = raw_limits.map(|[l0, l1]| [l0 * k_to_m, l1 * k_to_m]);
            CadJointType::Prismatic {
                anchor_a,
                anchor_b,
                axis,
                limits,
            }
        }
        "spherical" => {
            let anchor_a = scale_anchor(parse_opt_vec3("anchor_a", [0.0, 0.0, 0.0])?);
            let anchor_b = scale_anchor(parse_opt_vec3("anchor_b", [0.0, 0.0, 0.0])?);
            CadJointType::Spherical { anchor_a, anchor_b }
        }
        "fixed" => {
            let anchor_a = scale_anchor(parse_opt_vec3("anchor_a", [0.0, 0.0, 0.0])?);
            let anchor_b = scale_anchor(parse_opt_vec3("anchor_b", [0.0, 0.0, 0.0])?);
            CadJointType::Fixed { anchor_a, anchor_b }
        }
        "gear" => {
            let ratio_arg = args.get("ratio").filter(|v| !v.is_null());
            let teeth_a_arg = args.get("teeth_a").filter(|v| !v.is_null());
            let teeth_b_arg = args.get("teeth_b").filter(|v| !v.is_null());

            let ratio = if let Some(r_val) = ratio_arg {
                let r = r_val.as_f64().ok_or_else(|| {
                    ServerError::InvalidArgument("Argument 'ratio' must be a finite number".into())
                })?;
                if !r.is_finite() || r.abs() < 1e-9 {
                    return Err(ServerError::InvalidArgument(
                        "Gear 'ratio' must be a non-zero finite number".into(),
                    ));
                }
                r
            } else if teeth_a_arg.is_some() || teeth_b_arg.is_some() {
                let ta = teeth_a_arg
                    .and_then(|v| v.as_f64())
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Argument 'teeth_a' must be a positive finite number (> 0)".into(),
                        )
                    })?;
                if !ta.is_finite() || ta <= 0.0 {
                    return Err(ServerError::InvalidArgument(
                        "Argument 'teeth_a' must be a positive finite number (> 0)".into(),
                    ));
                }

                let tb = teeth_b_arg
                    .and_then(|v| v.as_f64())
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Argument 'teeth_b' must be a positive finite number (> 0)".into(),
                        )
                    })?;
                if !tb.is_finite() || tb <= 0.0 {
                    return Err(ServerError::InvalidArgument(
                        "Argument 'teeth_b' must be a positive finite number (> 0)".into(),
                    ));
                }

                let r = ta / tb;
                if !r.is_finite() || r.abs() < 1e-9 {
                    return Err(ServerError::InvalidArgument(
                        "Calculated gear ratio (teeth_a / teeth_b) must be a non-zero finite number".into(),
                    ));
                }
                r
            } else {
                1.0
            };

            let default_axis = parse_opt_vec3("axis", [0.0, 0.0, 1.0])?;
            let axis_a = parse_opt_vec3("axis_a", default_axis)?;
            let axis_b = parse_opt_vec3("axis_b", default_axis)?;

            let norm_a = (axis_a[0] * axis_a[0] + axis_a[1] * axis_a[1] + axis_a[2] * axis_a[2]).sqrt();
            if norm_a < 1e-7 || !norm_a.is_finite() {
                return Err(ServerError::InvalidArgument(
                    "Gear joint 'axis_a' cannot be a zero vector".into(),
                ));
            }

            let norm_b = (axis_b[0] * axis_b[0] + axis_b[1] * axis_b[1] + axis_b[2] * axis_b[2]).sqrt();
            if norm_b < 1e-7 || !norm_b.is_finite() {
                return Err(ServerError::InvalidArgument(
                    "Gear joint 'axis_b' cannot be a zero vector".into(),
                ));
            }

            CadJointType::Gear {
                ratio,
                axis_a,
                axis_b,
            }
        }
        other => {
            return Err(ServerError::InvalidArgument(format!(
                "Unknown joint_type '{other}'. Supported: revolute, prismatic, spherical, fixed, gear"
            )));
        }
    };

    let joint_id = match args.get("joint_id").or_else(|| args.get("id")) {
        None | Some(Value::Null) => format!("joint-{}", Uuid::new_v4().simple()),
        Some(val) => {
            let s = val.as_str().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Argument 'joint_id' must be a non-empty string".to_string(),
                )
            })?;
            let trimmed = s.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'joint_id' must be a non-empty string".to_string(),
                ));
            }
            trimmed.to_string()
        }
    };

    let enabled = match args.get("enabled") {
        None | Some(Value::Null) => true,
        Some(v) => v.as_bool().ok_or_else(|| {
            ServerError::InvalidArgument("Argument 'enabled' must be a boolean".to_string())
        })?,
    };

    let contacts_enabled = match args.get("contacts_enabled") {
        None | Some(Value::Null) => false,
        Some(v) => v.as_bool().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Argument 'contacts_enabled' must be a boolean".to_string(),
            )
        })?,
    };

    let contact_exclusion_radius_raw = match parse_opt_f64_strict(args, "contact_exclusion_radius")? {
        None => 0.0,
        Some(r) if r >= 0.0 => r,
        Some(r) => {
            return Err(ServerError::InvalidArgument(format!(
                "Argument 'contact_exclusion_radius' must be a non-negative finite number (>= 0), got {r}"
            )));
        }
    };
    let contact_exclusion_radius_m = contact_exclusion_radius_raw * k_to_m;

    if state.physics_world.joints().contains_key(&joint_id) {
        return Err(ServerError::Physics(PhysicsError::JointAlreadyExists(joint_id)));
    }
    cad_joint.build_generic_joint(None)?;

    // Lazily register non-ground parts into the f64 physics world only after all arguments and joint config are valid
    let mut newly_added_parts: Vec<&str> = Vec::with_capacity(2);
    for p_id in [&part_a, &part_b] {
        if !is_world_or_ground(p_id) && !state.physics_world.has_part(p_id) {
            let part = &state.parts[p_id.as_str()];
            if let Err(err) = state.physics_world.add_part(part, !part.is_fixed) {
                for added_id in newly_added_parts {
                    let _ = state.physics_world.remove_part(added_id);
                }
                return Err(ServerError::Physics(err));
            }
            newly_added_parts.push(p_id.as_str());
        }
    }

    if let Err(err) = state
        .physics_world
        .add_joint(joint_id.clone(), &part_a, &part_b, cad_joint, None)
    {
        for added_id in newly_added_parts {
            let _ = state.physics_world.remove_part(added_id);
        }
        return Err(ServerError::Physics(err));
    }
    if !enabled {
        let _ = state.physics_world.set_joint_enabled(&joint_id, false);
    }
    if contacts_enabled {
        let _ = state
            .physics_world
            .set_joint_contacts_enabled(&joint_id, true);
    }
    if contact_exclusion_radius_m > 0.0 {
        let _ = state
            .physics_world
            .set_joint_contact_exclusion_radius(&joint_id, contact_exclusion_radius_m);
    }

    let mut resp = json!({
        "joint_id": joint_id,
        "enabled": enabled,
        "contacts_enabled": contacts_enabled,
        "contact_exclusion_radius": contact_exclusion_radius_raw,
        "contact_exclusion_radius_m": contact_exclusion_radius_m,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    super::requirements::attach_auto_check_if_enabled(state, None, &mut resp);

    Ok(resp)
}

/// 9. `set_joint_motor`: Configures and activates a velocity or position-servo motor on a joint.
pub fn set_joint_motor(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let joint_id = args
        .get("joint_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'joint_id'".to_string()))?;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let pos_unit = parse_limits_unit_nested(args, args)?;

    let raw_target_position = parse_opt_f64_strict(args, "target_position")?;
    let position_gain = parse_opt_f64_strict(args, "position_gain")?;

    let target_velocity = match args.get("target_velocity") {
        None | Some(Value::Null) => {
            if raw_target_position.is_some() {
                0.0
            } else {
                return Err(ServerError::InvalidArgument(
                    "Missing required argument 'target_velocity'".to_string(),
                ));
            }
        }
        Some(v) => v.as_f64().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Argument 'target_velocity' must be a finite number".to_string(),
            )
        })?,
    };

    /// Maximum safe motor velocity (rad/s or m/s) and force/torque (N or N*m) in the `f64` DAE
    /// solver before quadratic/quartic KKT and SVD matrix norms risk `f64` overflow.
    const MAX_MOTOR_PARAM_F64: f64 = 1.0e30;

    if !target_velocity.is_finite() || target_velocity.abs() > MAX_MOTOR_PARAM_F64 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'target_velocity' must be a finite number, got {target_velocity}"
        )));
    }

    let max_force = match args.get("max_force") {
        None | Some(Value::Null) => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'max_force'".to_string(),
            ));
        }
        Some(v) => v.as_f64().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Argument 'max_force' must be a finite non-negative number (>= 0.0)".to_string(),
            )
        })?,
    };

    if !max_force.is_finite() || max_force.abs() > MAX_MOTOR_PARAM_F64 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'max_force' must be a finite number, got {max_force}"
        )));
    }

    if max_force < 0.0 {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'max_force' must be non-negative (>= 0.0), got {max_force}"
        )));
    }

    if let Some(kp) = position_gain {
        if kp <= 0.0 {
            return Err(ServerError::InvalidArgument(format!(
                "Argument 'position_gain' must be positive (> 0.0), got {kp}"
            )));
        }
    }

    let motor_cfg = if let Some(raw_pos) = raw_target_position {
        let jrec = state
            .physics_world
            .joints()
            .get(joint_id)
            .ok_or_else(|| ServerError::JointNotFound(joint_id.to_string()))?;
        let target_pos_si = match &jrec.joint_type {
            CadJointType::Prismatic { .. } => raw_pos * k_to_m,
            CadJointType::Revolute { .. } => {
                if pos_unit == "rad" {
                    raw_pos
                } else {
                    raw_pos.to_radians()
                }
            }
            _ => raw_pos,
        };
        MotorConfig::with_target_position(target_pos_si, target_velocity, max_force, position_gain)
    } else {
        MotorConfig::new(target_velocity, max_force)
    };

    state.physics_world.set_joint_motor(joint_id, motor_cfg)?;

    let mut resp = json!({
        "status": "motor_active",
        "mode": if raw_target_position.is_some() { "position_servo" } else { "velocity" },
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    if let Some(raw_pos) = raw_target_position {
        resp["target_position"] = json!(raw_pos);
    }
    if let Some(kp) = position_gain {
        resp["position_gain"] = json!(kp);
    }
    super::requirements::attach_auto_check_if_enabled(state, None, &mut resp);

    Ok(resp)
}

/// Converts a `BodyTelemetry` map's sample positions from internal SI meters to `k_from_m`.
pub(crate) fn scale_trajectories_from_meters(
    trajectories: &HashMap<String, BodyTelemetry>,
    k_from_m: f64,
) -> HashMap<String, BodyTelemetry> {
    trajectories
        .iter()
        .map(|(part_id, bt)| {
            let mut scaled = bt.clone();
            for s in &mut scaled.samples {
                s.position = [
                    s.position[0] * k_from_m,
                    s.position[1] * k_from_m,
                    s.position[2] * k_from_m,
                ];
            }
            (part_id.clone(), scaled)
        })
        .collect()
}

/// 10. `run_physics_simulation`: Runs dynamic physics stepping with collision and joint force capture.
pub fn run_physics_simulation(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let duration_seconds = args
        .get("duration_seconds")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'duration_seconds'".to_string()))?;

    if !duration_seconds.is_finite() || duration_seconds <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "duration_seconds must be a positive finite number (> 0)".to_string(),
        ));
    }

    let step_size_ms = match args.get("step_size_ms") {
        None | Some(Value::Null) => 16.6667,
        Some(v) => {
            let s = v.as_f64().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Argument 'step_size_ms' must be a positive finite number (> 0)".to_string(),
                )
            })?;
            if !s.is_finite() || s <= 0.0 {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'step_size_ms' must be a positive finite number (> 0), got {s}"
                )));
            }
            s
        }
    };

    let step_size_s = (step_size_ms / 1000.0).max(0.0001);
    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();
    let u_str = unit.as_str();

    if let Some(g) = parse_opt_vec3_strict(args, "gravity")? {
        state.physics_world.set_gravity(g);
    }

    let prev_contacts_enabled = state.physics_world.contacts_enabled();
    let contacts_enabled_override = match args.get("contacts_enabled") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_bool().ok_or_else(|| {
            ServerError::InvalidArgument("Argument 'contacts_enabled' must be a boolean".to_string())
        })?),
    };

    let joint_contacts_mode = match parse_opt_str_strict(args, "joint_contacts_mode")? {
        None => "per_joint",
        Some(raw) => match raw.trim().to_ascii_lowercase().as_str() {
            "per_joint" | "default" => "per_joint",
            "non_gear" => "non_gear",
            "all" => "all",
            "none" => "none",
            other => {
                return Err(ServerError::InvalidArgument(format!(
                    "Unknown 'joint_contacts_mode' '{other}'. Supported values: per_joint, non_gear, all, none"
                )));
            }
        },
    };

    let joint_excl_override_m =
        match parse_opt_f64_strict(args, "joint_contact_exclusion_radius")? {
            None => None,
            Some(r) if r >= 0.0 => Some(r * k_to_m),
            Some(r) => {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'joint_contact_exclusion_radius' must be a non-negative finite number (>= 0), got {r}"
                )));
            }
        };

    let prev_audit_tol_m = state.physics_world.adjacent_penetration_audit_tolerance_m();
    let audit_tol_override_m =
        match parse_opt_f64_strict(args, "adjacent_penetration_tolerance")? {
            None => None,
            Some(t) if t >= 0.0 => Some(t * k_to_m),
            Some(t) => {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'adjacent_penetration_tolerance' must be a non-negative finite number (>= 0), got {t}"
                )));
            }
        };

    if let Some(ce) = contacts_enabled_override {
        state.physics_world.set_contacts_enabled(ce);
    }
    if let Some(tol_m) = audit_tol_override_m {
        state
            .physics_world
            .set_adjacent_penetration_audit_tolerance_m(tol_m);
    }

    // Snapshot and apply optional per-run joint_contacts_mode / joint_contact_exclusion_radius overrides
    let saved_joint_contact_cfg: Vec<(String, bool, f64)> =
        if joint_contacts_mode != "per_joint" || joint_excl_override_m.is_some() {
            let mut snapshot: Vec<(String, bool, f64, bool)> = state
                .physics_world
                .joints()
                .values()
                .map(|j| {
                    let is_gear_or_fixed = matches!(
                        j.joint_type,
                        CadJointType::Gear { .. } | CadJointType::Fixed { .. }
                    );
                    (
                        j.id.clone(),
                        j.contacts_enabled,
                        j.contact_exclusion_radius_m,
                        is_gear_or_fixed,
                    )
                })
                .collect();
            snapshot.sort_by(|a, b| a.0.cmp(&b.0));

            for (jid, orig_ce, orig_excl, is_gear_or_fixed) in &snapshot {
                let target_ce = match joint_contacts_mode {
                    "all" => true,
                    "non_gear" => !*is_gear_or_fixed,
                    "none" => false,
                    _ => *orig_ce,
                };
                if target_ce != *orig_ce {
                    let _ = state.physics_world.set_joint_contacts_enabled(jid, target_ce);
                }
                if let Some(excl_m) = joint_excl_override_m {
                    if target_ce && (excl_m - *orig_excl).abs() > 1e-15 {
                        let _ = state
                            .physics_world
                            .set_joint_contact_exclusion_radius(jid, excl_m);
                    }
                }
            }
            snapshot
                .into_iter()
                .map(|(id, ce, ex, _)| (id, ce, ex))
                .collect()
        } else {
            Vec::new()
        };

    if let Some(raw_pairs) = args.get("contact_ignore_pairs").filter(|v| !v.is_null()) {
        let arr = raw_pairs.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Argument 'contact_ignore_pairs' must be an array of [part_a, part_b] pairs".to_string(),
            )
        })?;
        let mut ignore_pairs = Vec::with_capacity(arr.len());
        for (idx, item) in arr.iter().enumerate() {
            let pair = item.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'contact_ignore_pairs[{idx}]': must be a 2-element array [part_a, part_b]"
                ))
            })?;
            if pair.len() != 2 {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'contact_ignore_pairs[{idx}]': must contain exactly 2 part IDs"
                )));
            }
            let pa = pair[0].as_str().map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'contact_ignore_pairs[{idx}][0]': must be a non-empty string"
                ))
            })?;
            let pb = pair[1].as_str().map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'contact_ignore_pairs[{idx}][1]': must be a non-empty string"
                ))
            })?;
            ignore_pairs.push((pa.to_string(), pb.to_string()));
        }
        state.physics_world.set_contact_ignore_pairs(ignore_pairs);
    }

    let collider_mode_override = match parse_opt_str_strict(args, "collider_mode")? {
        None => None,
        Some(raw) => {
            let norm = raw.trim().to_ascii_lowercase();
            if norm == "auto" {
                Some(None)
            } else if let Some(ct) = mcp_cad_physics::rigid_body::ColliderType::from_name(&norm) {
                Some(Some(ct))
            } else {
                return Err(ServerError::InvalidArgument(format!(
                    "Unknown 'collider_mode' '{raw}'. Supported values: auto, trimesh, convex_hull, compound, cube, sphere, cylinder"
                )));
            }
        }
    };

    // Synchronize any parts with valid mesh not yet in physics world (and apply collider_mode override if requested)
    for part in state.parts.values() {
        if !part.mesh.vertices.is_empty() {
            match collider_mode_override {
                Some(Some(explicit_ct)) => {
                    let _ = state.physics_world.set_part_collider_type(part, explicit_ct);
                }
                Some(None) => {
                    let _ = state.physics_world.update_part_collider(part);
                }
                None => {
                    let _ = state.physics_world.add_part(part, !part.is_fixed);
                }
            }
        }
    }

    let summary = state.physics_world.simulate(duration_seconds, step_size_s);
    if contacts_enabled_override.is_some() {
        state.physics_world.set_contacts_enabled(prev_contacts_enabled);
    }
    if audit_tol_override_m.is_some() {
        state
            .physics_world
            .set_adjacent_penetration_audit_tolerance_m(prev_audit_tol_m);
    }
    for (jid, orig_ce, orig_excl) in saved_joint_contact_cfg {
        let _ = state.physics_world.set_joint_contacts_enabled(&jid, orig_ce);
        let _ = state
            .physics_world
            .set_joint_contact_exclusion_radius(&jid, orig_excl);
    }
    state.last_simulation = Some(summary.clone());

    let mut active_colliders: HashMap<String, &'static str> = HashMap::new();
    for part_id in state.parts.keys() {
        if let Some(ct) = state.physics_world.part_collider_type(part_id) {
            active_colliders.insert(part_id.clone(), ct.as_str());
        }
    }

    // Generate animation frames in internal SI meters and send to interactive preview window
    let animation_frames = generate_animation_frames(&state.parts, &summary.trajectories, 120);
    if !animation_frames.is_empty() {
        state.send_gui_animation(animation_frames, 30.0);
    }

    let scaled_trajectories = scale_trajectories_from_meters(&summary.trajectories, k_from_m);

    let mut adjacent_penetrations_json = Vec::with_capacity(summary.adjacent_penetrations.len());
    let mut warnings: Vec<String> = Vec::new();
    for ap in &summary.adjacent_penetrations {
        let depth_u = ap.max_penetration_depth * k_from_m;
        let dist_u = ap.distance_from_joint_anchor * k_from_m;
        let pt_u = [
            ap.peak_contact_point[0] * k_from_m,
            ap.peak_contact_point[1] * k_from_m,
            ap.peak_contact_point[2] * k_from_m,
        ];
        adjacent_penetrations_json.push(json!({
            "part_a": ap.part_a,
            "part_b": ap.part_b,
            "joint_id": ap.joint_id,
            "joint_type": ap.joint_type,
            "first_time_s": ap.first_time_s,
            "peak_time_s": ap.peak_time_s,
            "max_penetration_depth": depth_u,
            "max_penetration_depth_m": ap.max_penetration_depth,
            "peak_contact_point": pt_u,
            "peak_contact_point_m": ap.peak_contact_point,
            "distance_from_joint_anchor": dist_u,
            "distance_from_joint_anchor_m": ap.distance_from_joint_anchor,
            "step_count": ap.step_count,
        }));
        warnings.push(format!(
            "Adjacent joint-connected pair '{}' <-> '{}' (joint '{}' [{}], contacts_enabled=false) penetrated during simulation (max depth {:.3} {u_str} at t={:.3} s, {:.2} {u_str} from joint anchor across {} sampled step(s)). Because joint contacts are disabled, no collision impulse was generated. Set contacts_enabled=true on the joint (optionally with contact_exclusion_radius) or joint_contacts_mode='non_gear', or fix part geometry / joint limits.",
            ap.part_a,
            ap.part_b,
            ap.joint_id,
            ap.joint_type,
            depth_u,
            ap.peak_time_s,
            dist_u,
            ap.step_count,
        ));
    }

    Ok(json!({
        "success": true,
        "trajectory_summary": scaled_trajectories,
        "peak_joint_forces": summary.peak_joint_forces,
        "collisions": summary.collisions,
        "adjacent_penetrations": adjacent_penetrations_json,
        "adjacent_penetrations_count": summary.adjacent_penetrations.len(),
        "warnings": warnings,
        "joint_contacts_mode": joint_contacts_mode,
        "active_colliders": active_colliders,
        "steps_simulated": summary.step_count,
        "gravity_m_s2": state.physics_world.gravity(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

fn parse_opt_vec3_strict(val: &Value, key: &str) -> Result<Option<[f64; 3]>, ServerError> {
    let Some(raw) = val.get(key) else {
        return Ok(None);
    };
    if raw.is_null() {
        return Ok(None);
    }
    let arr = raw
        .as_array()
        .ok_or_else(|| ServerError::InvalidArgument(format!("'{key}' must be an array [x, y, z]")))?;
    if arr.len() != 3 {
        return Err(ServerError::InvalidArgument(format!(
            "'{key}' must contain 3 elements"
        )));
    }
    let mut out = [0.0_f64; 3];
    for (idx, item) in arr.iter().enumerate() {
        let v = item.as_f64().ok_or_else(|| {
            ServerError::InvalidArgument(format!("'{key}[{idx}]' must be a finite number"))
        })?;
        if !v.is_finite() {
            return Err(ServerError::InvalidArgument(format!(
                "'{key}' components must be finite numbers"
            )));
        }
        out[idx] = v;
    }
    Ok(Some(out))
}

fn parse_opt_str_strict<'a>(val: &'a Value, key: &str) -> Result<Option<&'a str>, ServerError> {
    let Some(v) = val.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    v.as_str()
        .map(Some)
        .ok_or_else(|| ServerError::InvalidArgument(format!("Invalid '{key}': must be a string")))
}

fn parse_opt_f64_strict(val: &Value, key: &str) -> Result<Option<f64>, ServerError> {
    let Some(v) = val.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    v.as_f64()
        .filter(|x| x.is_finite())
        .map(Some)
        .ok_or_else(|| {
            ServerError::InvalidArgument(format!("Invalid '{key}': must be a finite number"))
        })
}

fn parse_limits_override(val: &Value, key: &str) -> Result<Option<Option<[f64; 2]>>, ServerError> {
    let Some(v) = val.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(Some(None));
    }
    let arr = v
        .as_array()
        .ok_or_else(|| ServerError::InvalidArgument("'limits' must be an array [min, max]".into()))?;
    if arr.len() != 2 {
        return Err(ServerError::InvalidArgument(
            "'limits' must contain 2 elements [min, max]".into(),
        ));
    }
    let l0 = arr[0]
        .as_f64()
        .ok_or_else(|| ServerError::InvalidArgument("'limits[0]' must be a finite number".into()))?;
    let l1 = arr[1]
        .as_f64()
        .ok_or_else(|| ServerError::InvalidArgument("'limits[1]' must be a finite number".into()))?;
    if !l0.is_finite() || !l1.is_finite() {
        return Err(ServerError::InvalidArgument(
            "'limits' components must be finite numbers".into(),
        ));
    }
    Ok(Some(Some([l0, l1])))
}

fn parse_limits_unit_nested(params: &Value, args: &Value) -> Result<&'static str, ServerError> {
    let raw_val = params
        .get("limits_unit")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("limits_unit").filter(|v| !v.is_null()));
    let Some(v) = raw_val else {
        return Ok("deg");
    };
    let raw = v.as_str().ok_or_else(|| {
        ServerError::InvalidArgument("Argument 'limits_unit' must be a string ('deg' or 'rad')".to_string())
    })?;
    match raw.trim().to_ascii_lowercase().as_str() {
        "deg" => Ok("deg"),
        "rad" => Ok("rad"),
        _ => Err(ServerError::InvalidArgument(format!(
            "Unsupported limits_unit '{raw}'. Supported values for 'limits_unit' are 'deg' and 'rad'."
        ))),
    }
}

/// Deletes or modifies an existing kinematic/dynamic joint while preserving motors and rolling back on error.
pub fn manage_joint(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let joint_id = match parse_opt_str_strict(args, "joint_id")? {
        Some(s) => {
            let trimmed = s.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'joint_id' cannot be empty".to_string(),
                ));
            }
            trimmed
        }
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'joint_id'".to_string(),
            ));
        }
    };

    let action = match parse_opt_str_strict(args, "action")? {
        Some(s) => {
            let lower = s.trim().to_ascii_lowercase();
            if lower.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'action' cannot be empty".to_string(),
                ));
            }
            lower
        }
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'action'".to_string(),
            ));
        }
    };

    match action.as_str() {
        "delete" => {
            state.physics_world.remove_joint(joint_id)?;
            state.last_simulation = None;
            let unit = state.length_unit;
            let mut resp = json!({
                "status": "joint_deleted",
                "joint_id": joint_id,
                "length_unit": unit.as_str(),
                "units": unit.units_metadata(),
            });
            super::requirements::attach_auto_check_if_enabled(state, None, &mut resp);
            Ok(resp)
        }
        "enable" | "disable" => {
            let enabled = action == "enable";
            state.physics_world.set_joint_enabled(joint_id, enabled)?;
            state.last_simulation = None;
            let unit = state.length_unit;
            let mut resp = json!({
                "status": if enabled { "joint_enabled" } else { "joint_disabled" },
                "joint_id": joint_id,
                "enabled": enabled,
                "length_unit": unit.as_str(),
                "units": unit.units_metadata(),
            });
            super::requirements::attach_auto_check_if_enabled(state, None, &mut resp);
            Ok(resp)
        }
        "modify" => {
            let params = match args.get("params") {
                None | Some(Value::Null) => args,
                Some(v) if v.is_object() => v,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "Invalid 'params': must be an object".to_string(),
                    ));
                }
            };

            let unit = state.resolve_nested_length_unit(params, args)?;
            let k_to_m = unit.to_meters_factor();

            let existing = state
                .physics_world
                .joints()
                .get(joint_id)
                .cloned()
                .ok_or_else(|| ServerError::JointNotFound(joint_id.to_string()))?;

            for unsupported in ["stiffness", "damping", "rest_length"] {
                if parse_opt_f64_strict(params, unsupported)?.is_some() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Parameter '{unsupported}' is not supported on joint '{joint_id}'"
                    )));
                }
            }

            let scale_opt = |v: Option<[f64; 3]>| v.map(|a| [a[0] * k_to_m, a[1] * k_to_m, a[2] * k_to_m]);
            let opt_anchor_a = scale_opt(parse_opt_vec3_strict(params, "anchor_a")?);
            let opt_anchor_b = scale_opt(parse_opt_vec3_strict(params, "anchor_b")?);
            let opt_axis = parse_opt_vec3_strict(params, "axis")?;
            let opt_axis_a = parse_opt_vec3_strict(params, "axis_a")?;
            let opt_axis_b = parse_opt_vec3_strict(params, "axis_b")?;
            let opt_limits = parse_limits_override(params, "limits")?;
            let limits_unit = parse_limits_unit_nested(params, args)?;
            let opt_ratio = parse_opt_f64_strict(params, "ratio")?;
            let opt_teeth_a = parse_opt_f64_strict(params, "teeth_a")?;
            let opt_teeth_b = parse_opt_f64_strict(params, "teeth_b")?;

            let updated_joint_type = match &existing.joint_type {
                CadJointType::Revolute {
                    anchor_a,
                    anchor_b,
                    axis,
                    limits,
                } => {
                    let new_limits = match opt_limits {
                        None => *limits,
                        Some(None) => None,
                        Some(Some([l0, l1])) => Some(if limits_unit == "rad" {
                            [l0, l1]
                        } else {
                            [l0.to_radians(), l1.to_radians()]
                        }),
                    };
                    CadJointType::Revolute {
                        anchor_a: opt_anchor_a.unwrap_or(*anchor_a),
                        anchor_b: opt_anchor_b.unwrap_or(*anchor_b),
                        axis: opt_axis.unwrap_or(*axis),
                        limits: new_limits,
                    }
                }
                CadJointType::Prismatic {
                    anchor_a,
                    anchor_b,
                    axis,
                    limits,
                } => {
                    let new_limits = match opt_limits {
                        None => *limits,
                        Some(None) => None,
                        Some(Some([l0, l1])) => Some([l0 * k_to_m, l1 * k_to_m]),
                    };
                    CadJointType::Prismatic {
                        anchor_a: opt_anchor_a.unwrap_or(*anchor_a),
                        anchor_b: opt_anchor_b.unwrap_or(*anchor_b),
                        axis: opt_axis.unwrap_or(*axis),
                        limits: new_limits,
                    }
                }
                CadJointType::Spherical { anchor_a, anchor_b } => CadJointType::Spherical {
                    anchor_a: opt_anchor_a.unwrap_or(*anchor_a),
                    anchor_b: opt_anchor_b.unwrap_or(*anchor_b),
                },
                CadJointType::Fixed { anchor_a, anchor_b } => CadJointType::Fixed {
                    anchor_a: opt_anchor_a.unwrap_or(*anchor_a),
                    anchor_b: opt_anchor_b.unwrap_or(*anchor_b),
                },
                CadJointType::Gear {
                    ratio,
                    axis_a,
                    axis_b,
                } => {
                    let new_ratio = if let Some(r) = opt_ratio {
                        if !r.is_finite() || r.abs() < 1e-9 {
                            return Err(ServerError::InvalidArgument(
                                "Gear 'ratio' must be a non-zero finite number".into(),
                            ));
                        }
                        r
                    } else if opt_teeth_a.is_some() || opt_teeth_b.is_some() {
                        let ta = opt_teeth_a.ok_or_else(|| {
                            ServerError::InvalidArgument(
                                "Argument 'teeth_a' must be a positive finite number (> 0)".into(),
                            )
                        })?;
                        let tb = opt_teeth_b.ok_or_else(|| {
                            ServerError::InvalidArgument(
                                "Argument 'teeth_b' must be a positive finite number (> 0)".into(),
                            )
                        })?;
                        if ta <= 0.0 {
                            return Err(ServerError::InvalidArgument(
                                "Argument 'teeth_a' must be a positive finite number (> 0)".into(),
                            ));
                        }
                        if tb <= 0.0 {
                            return Err(ServerError::InvalidArgument(
                                "Argument 'teeth_b' must be a positive finite number (> 0)".into(),
                            ));
                        }
                        let r = ta / tb;
                        if !r.is_finite() || r.abs() < 1e-9 {
                            return Err(ServerError::InvalidArgument(
                                "Calculated gear ratio (teeth_a / teeth_b) must be a non-zero finite number"
                                    .into(),
                            ));
                        }
                        r
                    } else {
                        *ratio
                    };

                    let new_axis_a = opt_axis_a.or(opt_axis).unwrap_or(*axis_a);
                    let new_axis_b = opt_axis_b.or(opt_axis).unwrap_or(*axis_b);
                    let norm_a = (new_axis_a[0] * new_axis_a[0]
                        + new_axis_a[1] * new_axis_a[1]
                        + new_axis_a[2] * new_axis_a[2])
                        .sqrt();
                    if norm_a < 1e-7 || !norm_a.is_finite() {
                        return Err(ServerError::InvalidArgument(
                            "Gear joint 'axis_a' cannot be a zero vector".into(),
                        ));
                    }
                    let norm_b = (new_axis_b[0] * new_axis_b[0]
                        + new_axis_b[1] * new_axis_b[1]
                        + new_axis_b[2] * new_axis_b[2])
                        .sqrt();
                    if norm_b < 1e-7 || !norm_b.is_finite() {
                        return Err(ServerError::InvalidArgument(
                            "Gear joint 'axis_b' cannot be a zero vector".into(),
                        ));
                    }

                    CadJointType::Gear {
                        ratio: new_ratio,
                        axis_a: new_axis_a,
                        axis_b: new_axis_b,
                    }
                }
            };

            let opt_enabled = match params.get("enabled") {
                None | Some(Value::Null) => None,
                Some(v) => Some(v.as_bool().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'enabled': must be a boolean".to_string())
                })?),
            };
            let target_enabled = opt_enabled.unwrap_or(existing.enabled);

            let opt_contacts_enabled = match params.get("contacts_enabled") {
                None | Some(Value::Null) => None,
                Some(v) => Some(v.as_bool().ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Invalid 'contacts_enabled': must be a boolean".to_string(),
                    )
                })?),
            };
            let target_contacts_enabled = opt_contacts_enabled.unwrap_or(existing.contacts_enabled);

            let opt_excl_radius_m =
                match parse_opt_f64_strict(params, "contact_exclusion_radius")? {
                    None => None,
                    Some(r) if r >= 0.0 => Some(r * k_to_m),
                    Some(r) => {
                        return Err(ServerError::InvalidArgument(format!(
                            "Invalid 'contact_exclusion_radius': must be a non-negative finite number (>= 0), got {r}"
                        )));
                    }
                };
            let target_excl_radius_m =
                opt_excl_radius_m.unwrap_or(existing.contact_exclusion_radius_m);

            updated_joint_type.build_generic_joint(existing.motor)?;

            state.physics_world.remove_joint(joint_id)?;
            if let Err(err) = state.physics_world.add_joint(
                joint_id.to_string(),
                &existing.part_a,
                &existing.part_b,
                updated_joint_type.clone(),
                existing.motor,
            ) {
                let _ = state.physics_world.add_joint(
                    existing.id,
                    &existing.part_a,
                    &existing.part_b,
                    existing.joint_type,
                    existing.motor,
                );
                if !existing.enabled {
                    let _ = state.physics_world.set_joint_enabled(joint_id, false);
                }
                if existing.contacts_enabled {
                    let _ = state
                        .physics_world
                        .set_joint_contacts_enabled(joint_id, true);
                }
                if existing.contact_exclusion_radius_m > 0.0 {
                    let _ = state.physics_world.set_joint_contact_exclusion_radius(
                        joint_id,
                        existing.contact_exclusion_radius_m,
                    );
                }
                return Err(ServerError::Physics(err));
            }
            if !target_enabled {
                let _ = state.physics_world.set_joint_enabled(joint_id, false);
            }
            if target_contacts_enabled {
                let _ = state
                    .physics_world
                    .set_joint_contacts_enabled(joint_id, true);
            }
            if target_excl_radius_m > 0.0 {
                let _ = state
                    .physics_world
                    .set_joint_contact_exclusion_radius(joint_id, target_excl_radius_m);
            }
            state.last_simulation = None;

            let k_from_m = unit.from_meters_factor();
            let mut resp = json!({
                "status": "joint_modified",
                "joint_id": joint_id,
                "part_a": existing.part_a,
                "part_b": existing.part_b,
                "enabled": target_enabled,
                "contacts_enabled": target_contacts_enabled,
                "contact_exclusion_radius": target_excl_radius_m * k_from_m,
                "contact_exclusion_radius_m": target_excl_radius_m,
                "has_motor": existing.motor.is_some(),
                "length_unit": unit.as_str(),
                "units": unit.units_metadata(),
            });
            super::requirements::attach_auto_check_if_enabled(state, None, &mut resp);
            Ok(resp)
        }
        other => Err(ServerError::InvalidArgument(format!(
            "Unsupported 'action' '{other}'. Supported actions: delete, modify, enable, disable"
        ))),
    }
}

/// Resets rigid-body poses, velocities, forces, joint accumulators, and simulation time to $t = 0$
/// while preserving all parts, joints, motors, and gravity.
pub fn reset_physics_state(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let unit = state.resolve_length_unit(args)?;
    state.physics_world.reset_to_initial(&state.parts);
    state.last_simulation = None;

    let bodies_count = state.physics_world.body_registry().len().saturating_sub(1);
    let joints_count = state.physics_world.joints().len();
    let time_s = state.physics_world.current_time();

    Ok(json!({
        "status": "reset",
        "bodies_count": bodies_count,
        "joints_count": joints_count,
        "time_s": time_s,
        "gravity_m_s2": state.physics_world.gravity(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// 11. `get_part_load_cases`: Extracts dynamic/quasi-static joint reaction forces, torques,
///     and inertial accelerations acting ON a part in its local coordinate system (`P3-T6`).
pub fn get_part_load_cases(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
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

    let is_ground = part_id.eq_ignore_ascii_case("ground") || part_id.eq_ignore_ascii_case("world");
    if !is_ground && !state.parts.contains_key(part_id) {
        return Err(ServerError::PartNotFound(part_id.to_string()));
    }

    let selector = match args.get("select") {
        None | Some(Value::Null) => LoadCaseSelector::PeakForce,
        Some(Value::String(s)) => match s.trim().to_ascii_lowercase().as_str() {
            "peak_force" => LoadCaseSelector::PeakForce,
            "peak_torque" => LoadCaseSelector::PeakTorque,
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
                    LoadCaseSelector::AtTime(t)
                } else if let Ok(t) = other.parse::<f64>() {
                    if !t.is_finite() || t < 0.0 {
                        return Err(ServerError::InvalidArgument(format!(
                            "Argument 'select' timestamp must be a finite non-negative number (>= 0.0), got {t}"
                        )));
                    }
                    LoadCaseSelector::AtTime(t)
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
            LoadCaseSelector::AtTime(t)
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
            LoadCaseSelector::AtTime(t)
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'select' must be 'peak_force', 'peak_torque', or a finite non-negative number (seconds)"
                    .to_string(),
            ));
        }
    };

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let summary = state.last_simulation.as_ref().ok_or_else(|| {
        ServerError::InvalidArgument(
            "No physics simulation has been run yet; execute run_physics_simulation before calling get_part_load_cases"
                .to_string(),
        )
    })?;

    let load_case = state
        .physics_world
        .extract_part_load_case(summary, part_id, selector)?;

    let scale_vec3 = |v: [f64; 3]| -> [f64; 3] { [v[0] * k_from_m, v[1] * k_from_m, v[2] * k_from_m] };

    let joints_json: Vec<Value> = load_case
        .joints
        .iter()
        .map(|j| {
            json!({
                "joint_id": j.joint_id,
                "joint_type": j.joint_type,
                "connected_part_id": j.connected_part_id,
                "role": j.role,
                "anchor_local": scale_vec3(j.anchor_local),
                "force": j.force,
                "torque": j.torque,
                "force_world": j.force_world,
                "torque_world": j.torque_world,
                "force_magnitude": j.force_magnitude,
                "torque_magnitude": j.torque_magnitude,
            })
        })
        .collect();

    let com_scaled = scale_vec3(load_case.inertia.center_of_mass_local);
    let pos_scaled = scale_vec3(load_case.position_world);

    Ok(json!({
        "part_id": load_case.part_id,
        "select": load_case.select,
        "time_s": load_case.time_s,
        "step_index": load_case.step_index,
        "position_world": pos_scaled,
        "orientation_quat": load_case.orientation_quat,
        "joints": joints_json,
        "net_joint_force": load_case.net_joint_force,
        "net_joint_torque_about_com": load_case.net_joint_torque_about_com,
        "net_joint_couple": load_case.net_joint_couple,
        "net_joint_force_magnitude": load_case.net_joint_force_magnitude,
        "net_joint_torque_about_com_magnitude": load_case.net_joint_torque_about_com_magnitude,
        "mass": load_case.inertia.mass_kg,
        "linear_acceleration": load_case.inertia.linear_acceleration,
        "angular_acceleration": load_case.inertia.angular_acceleration,
        "inertia": {
            "mass": load_case.inertia.mass_kg,
            "mass_kg": load_case.inertia.mass_kg,
            "is_fixed": load_case.inertia.is_fixed,
            "center_of_mass_local": com_scaled,
            "linear_acceleration": load_case.inertia.linear_acceleration,
            "angular_acceleration": load_case.inertia.angular_acceleration,
            "linear_acceleration_world": load_case.inertia.linear_acceleration_world,
            "angular_acceleration_world": load_case.inertia.angular_acceleration_world,
            "linear_velocity": load_case.inertia.linear_velocity,
            "angular_velocity": load_case.inertia.angular_velocity,
            "gravity_local": load_case.inertia.gravity_local,
        },
        "equilibrium_residual": {
            "force": load_case.equilibrium_residual_force,
            "force_norm": load_case.equilibrium_residual_force_norm,
            "torque": load_case.equilibrium_residual_torque,
            "torque_norm": load_case.equilibrium_residual_torque_norm,
        },
        "equilibrium_residual_force": load_case.equilibrium_residual_force,
        "equilibrium_residual_force_norm": load_case.equilibrium_residual_force_norm,
        "equilibrium_residual_torque": load_case.equilibrium_residual_torque,
        "equilibrium_residual_torque_norm": load_case.equilibrium_residual_torque_norm,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// Tool 12 (`analyze_mechanism`): Analyzes mechanism degrees of freedom, mobility, redundant constraints,
/// and floating/unconnected parts using both Chebychev-Grübler-Kutzbach and SVD rank of the
/// constraint Jacobian (`P3-T9`).
pub fn analyze_mechanism(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let unit = state.resolve_length_unit(args)?;

    let part_ids: Option<Vec<String>> = match args.get("part_ids") {
        None | Some(Value::Null) => None,
        Some(Value::Array(arr)) => {
            let mut ids = Vec::with_capacity(arr.len());
            for (idx, item) in arr.iter().enumerate() {
                let s = item.as_str().ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Argument 'part_ids[{idx}]' must be a non-empty string"
                    ))
                })?;
                let trimmed = s.trim();
                if trimmed.is_empty() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'part_ids[{idx}]' must not be empty"
                    )));
                }
                ids.push(trimmed.to_string());
            }
            Some(ids)
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'part_ids' must be an array of part ID strings".to_string(),
            ));
        }
    };

    let rank_tolerance: Option<f64> = match args.get("rank_tolerance") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let tol = v.as_f64().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Argument 'rank_tolerance' must be a positive number".to_string(),
                )
            })?;
            if !tol.is_finite() || tol <= 0.0 {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'rank_tolerance' must be finite and > 0.0, got {tol}"
                )));
            }
            Some(tol)
        }
    };

    // Synchronize any parts with valid mesh not yet in physics world
    for part in state.parts.values() {
        if !part.mesh.vertices.is_empty() {
            let _ = state.physics_world.add_part(part, !part.is_fixed);
        }
    }

    let scene_parts: Vec<(String, bool)> = state
        .parts
        .iter()
        .map(|(id, part)| (id.clone(), part.is_fixed))
        .collect();

    let report = state.physics_world.analyze_mechanism_with_scene_parts(
        part_ids.as_deref(),
        rank_tolerance,
        Some(&scene_parts),
    )?;

    let k_from_m = unit.from_meters_factor();
    let joints_at_limits_json: Vec<Value> = report
        .joints_at_limits
        .iter()
        .map(|jl| {
            let (curr, lim, u_str) = if jl.joint_type == "revolute" {
                (
                    jl.current_value.to_degrees(),
                    [jl.limits[0].to_degrees(), jl.limits[1].to_degrees()],
                    "deg",
                )
            } else {
                (
                    jl.current_value * k_from_m,
                    [jl.limits[0] * k_from_m, jl.limits[1] * k_from_m],
                    unit.as_str(),
                )
            };
            json!({
                "joint_id": jl.joint_id,
                "joint_type": jl.joint_type,
                "boundary": jl.boundary,
                "current_value": curr,
                "limits": lim,
                "unit": u_str,
                "motor_blocked": jl.motor_blocked,
            })
        })
        .collect();

    let status = if report.warnings.is_empty() {
        "PASS"
    } else {
        "WARN"
    };

    Ok(json!({
        "status": status,
        "dof_numeric": report.dof_numeric,
        "dof_grubler": report.dof_grubler,
        "redundant_constraints": report.redundant_constraints,
        "redundant_joint_ids": report.redundant_joint_ids,
        "joints_at_limits": joints_at_limits_json,
        "grounded_parts": report.grounded_parts,
        "moving_parts": report.moving_parts,
        "floating_parts": report.floating_parts,
        "unconnected_parts": report.unconnected_parts,
        "joint_constraints_count": report.joint_constraints_count,
        "jacobian_rows": report.jacobian_rows,
        "jacobian_cols": report.jacobian_cols,
        "jacobian_rank": report.jacobian_rank,
        "singular_values": report.singular_values,
        "rank_tolerance": report.rank_tolerance,
        "warnings": report.warnings,
        "notes": report.notes,
        "joints_count": state.physics_world.joints().len(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// Parses shared interference filtering & tolerance arguments for `check_interference` and `sweep_joint`.
fn parse_interference_options(
    args: &Value,
    k_to_m: f64,
    state: &EngineState,
) -> Result<InterferenceOptions, ServerError> {
    let ignore_adjacent = match args.get("ignore_adjacent") {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'ignore_adjacent' must be a boolean".to_string(),
            ));
        }
    };

    let ignore_joint_types: Vec<String> = match args.get("ignore_joint_types") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(arr)) => {
            let mut types = Vec::with_capacity(arr.len());
            for (idx, item) in arr.iter().enumerate() {
                let raw = item.as_str().ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Argument 'ignore_joint_types[{idx}]' must be a string ('revolute', 'prismatic', 'spherical', 'fixed', or 'gear')"
                    ))
                })?;
                let norm = raw.trim().to_ascii_lowercase();
                match norm.as_str() {
                    "revolute" | "prismatic" | "spherical" | "fixed" | "gear" => {
                        types.push(norm);
                    }
                    _ => {
                        return Err(ServerError::InvalidArgument(format!(
                            "Invalid 'ignore_joint_types[{idx}]' '{raw}'. Supported joint types: revolute, prismatic, spherical, fixed, gear"
                        )));
                    }
                }
            }
            types
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'ignore_joint_types' must be an array of joint type strings (e.g. ['gear'])"
                    .to_string(),
            ));
        }
    };

    let ignore_pairs: Vec<(String, String)> = match args.get("ignore_pairs") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(arr)) => {
            let mut list = Vec::with_capacity(arr.len());
            for (idx, pair_val) in arr.iter().enumerate() {
                let pair_arr = pair_val.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Argument 'ignore_pairs[{idx}]' must be a 2-element array [part_a, part_b]"
                    ))
                })?;
                if pair_arr.len() != 2 {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'ignore_pairs[{idx}]' must contain exactly 2 part IDs"
                    )));
                }
                let a = pair_arr[0]
                    .as_str()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Argument 'ignore_pairs[{idx}][0]' must be a non-empty string"
                        ))
                    })?;
                let b = pair_arr[1]
                    .as_str()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Argument 'ignore_pairs[{idx}][1]' must be a non-empty string"
                        ))
                    })?;
                if a == b {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'ignore_pairs[{idx}]' cannot pair part '{a}' with itself"
                    )));
                }
                if !state.parts.contains_key(a) {
                    return Err(ServerError::PartNotFound(a.to_string()));
                }
                if !state.parts.contains_key(b) {
                    return Err(ServerError::PartNotFound(b.to_string()));
                }
                list.push((a.to_string(), b.to_string()));
            }
            list
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'ignore_pairs' must be an array of [part_a, part_b] pairs".to_string(),
            ));
        }
    };

    let penetration_tolerance_raw = match parse_opt_f64_strict(args, "penetration_tolerance")? {
        None => 0.0,
        Some(t) if t >= 0.0 => t,
        Some(t) => {
            return Err(ServerError::InvalidArgument(format!(
                "Argument 'penetration_tolerance' must be a non-negative finite number (>= 0), got {t}"
            )));
        }
    };

    Ok(InterferenceOptions {
        ignore_adjacent,
        ignore_joint_types,
        ignore_pairs,
        penetration_tolerance_m: penetration_tolerance_raw * k_to_m,
        audit_skipped_adjacent: ignore_adjacent,
    })
}

/// Tool 13 (`check_interference`): Performs static multi-body interference and clearance analysis
/// across all or selected part pairs using broad-phase AABB filtering and narrow-phase CSG Boolean
/// intersection (`P3-T10`).
pub fn check_interference(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();
    let k_vol = k_from_m.powi(3);

    let options = parse_interference_options(args, k_to_m, state)?;

    let part_ids: Option<Vec<String>> = match args.get("part_ids") {
        None | Some(Value::Null) => None,
        Some(Value::Array(arr)) => {
            let mut ids = Vec::with_capacity(arr.len());
            for (idx, item) in arr.iter().enumerate() {
                let s = item.as_str().ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Argument 'part_ids[{idx}]' must be a non-empty string"
                    ))
                })?;
                let trimmed = s.trim();
                if trimmed.is_empty() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'part_ids[{idx}]' must not be empty"
                    )));
                }
                if !trimmed.eq_ignore_ascii_case("ground")
                    && !trimmed.eq_ignore_ascii_case("world")
                    && !state.parts.contains_key(trimmed)
                {
                    return Err(ServerError::PartNotFound(trimmed.to_string()));
                }
                ids.push(trimmed.to_string());
            }
            Some(ids)
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'part_ids' must be an array of part ID strings".to_string(),
            ));
        }
    };

    let explicit_pairs: Option<Vec<(String, String)>> = match args.get("pairs") {
        None | Some(Value::Null) => None,
        Some(Value::Array(arr)) => {
            let mut list = Vec::with_capacity(arr.len());
            for (idx, pair_val) in arr.iter().enumerate() {
                let pair_arr = pair_val.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Argument 'pairs[{idx}]' must be a 2-element array [part_a, part_b]"
                    ))
                })?;
                if pair_arr.len() != 2 {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'pairs[{idx}]' must contain exactly 2 part IDs"
                    )));
                }
                let a = pair_arr[0]
                    .as_str()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Argument 'pairs[{idx}][0]' must be a non-empty string"
                        ))
                    })?;
                let b = pair_arr[1]
                    .as_str()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Argument 'pairs[{idx}][1]' must be a non-empty string"
                        ))
                    })?;
                if a == b {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'pairs[{idx}]' cannot pair part '{a}' with itself"
                    )));
                }
                if !state.parts.contains_key(a) {
                    return Err(ServerError::PartNotFound(a.to_string()));
                }
                if !state.parts.contains_key(b) {
                    return Err(ServerError::PartNotFound(b.to_string()));
                }
                list.push((a.to_string(), b.to_string()));
            }
            Some(list)
        }
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'pairs' must be an array of [part_a, part_b] pairs".to_string(),
            ));
        }
    };

    // Synchronize any parts with valid mesh into the physics world
    for part in state.parts.values() {
        if !part.mesh.vertices.is_empty() {
            let _ = state.physics_world.add_part(part, !part.is_fixed);
        }
    }

    let report = state.physics_world.check_interference_with_options(
        part_ids.as_deref(),
        &options,
        explicit_pairs.as_deref(),
        Some(&state.parts),
    )?;

    let format_pair = |p: &mcp_cad_physics::telemetry::PairInterferenceResult| -> Value {
        let pen_u = p.penetration_depth.map(|d| d * k_from_m);
        let vol_u = p.intersection_volume.map(|v| v * k_vol);
        let clr_u = p.clearance.map(|c| c * k_from_m);
        json!({
            "a": p.a,
            "b": p.b,
            "intersects": p.intersects,
            "adjacent_by_joint": p.adjacent_by_joint,
            "adjacent_joint_ids": p.adjacent_joint_ids,
            "adjacent_joint_types": p.adjacent_joint_types,
            "within_tolerance": p.within_tolerance,
            "aabb_overlap": p.aabb_overlap,
            "penetration_depth": pen_u,
            "penetration_depth_m": p.penetration_depth,
            "intersection_volume": vol_u,
            "intersection_volume_m3": p.intersection_volume,
            "clearance": clr_u,
            "clearance_m": p.clearance,
        })
    };

    let mut pairs_json = Vec::with_capacity(report.pairs.len());
    let mut interfering_pairs_json = Vec::new();

    for p in &report.pairs {
        let item = format_pair(p);
        if p.intersects {
            interfering_pairs_json.push(item.clone());
        }
        pairs_json.push(item);
    }

    let skipped_adjacent_interferences_json: Vec<Value> = report
        .skipped_adjacent_interferences
        .iter()
        .map(format_pair)
        .collect();

    Ok(json!({
        "status": report.status,
        "intersects": report.interfering_pairs_count > 0,
        "candidate_pairs_count": report.candidate_pairs_count,
        "skipped_adjacent_pairs_count": report.skipped_adjacent_pairs_count,
        "skipped_ignored_pairs_count": report.skipped_ignored_pairs_count,
        "broadphase_overlap_pairs_count": report.broadphase_overlap_pairs_count,
        "evaluated_pairs_count": report.evaluated_pairs_count,
        "interfering_pairs_count": report.interfering_pairs_count,
        "within_tolerance_pairs_count": report.within_tolerance_pairs_count,
        "min_clearance": report.min_clearance.map(|c| c * k_from_m),
        "min_clearance_m": report.min_clearance,
        "max_intersection_volume": report.max_intersection_volume * k_vol,
        "max_intersection_volume_m3": report.max_intersection_volume,
        "max_penetration_depth": report.max_penetration_depth * k_from_m,
        "max_penetration_depth_m": report.max_penetration_depth,
        "ignore_adjacent": report.ignore_adjacent,
        "ignore_joint_types": report.ignore_joint_types,
        "penetration_tolerance": report.penetration_tolerance_m * k_from_m,
        "penetration_tolerance_m": report.penetration_tolerance_m,
        "pairs": pairs_json,
        "interfering_pairs": interfering_pairs_json,
        "skipped_adjacent_interferences": skipped_adjacent_interferences_json,
        "warnings": report.warnings,
        "elapsed_ms": report.elapsed_ms,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// Tool 14 (`sweep_joint`): Sweeps a revolute or prismatic joint across `[from, to]` in `steps`
/// discrete intervals, evaluating interference and minimum clearance along the trajectory (`P3-T10`).
pub fn sweep_joint(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();
    let k_vol = k_from_m.powi(3);

    let raw_joint_id = args
        .get("joint_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'joint_id'".to_string())
        })?;
    let joint_id = raw_joint_id.trim();
    if joint_id.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Argument 'joint_id' must be a non-empty string".to_string(),
        ));
    }

    let from_raw = match args.get("from") {
        None | Some(Value::Null) => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'from'".to_string(),
            ));
        }
        Some(v) => v.as_f64().ok_or_else(|| {
            ServerError::InvalidArgument("Argument 'from' must be a finite number".to_string())
        })?,
    };
    if !from_raw.is_finite() {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'from' must be a finite number, got {from_raw}"
        )));
    }

    let to_raw = match args.get("to") {
        None | Some(Value::Null) => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'to'".to_string(),
            ));
        }
        Some(v) => v.as_f64().ok_or_else(|| {
            ServerError::InvalidArgument("Argument 'to' must be a finite number".to_string())
        })?,
    };
    if !to_raw.is_finite() {
        return Err(ServerError::InvalidArgument(format!(
            "Argument 'to' must be a finite number, got {to_raw}"
        )));
    }

    let steps: usize = match args.get("steps") {
        None | Some(Value::Null) => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'steps'".to_string(),
            ));
        }
        Some(v) => {
            let n = v.as_i64().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Argument 'steps' must be a positive integer (>= 1)".to_string(),
                )
            })?;
            if !(1..=10_000).contains(&n) {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'steps' must be between 1 and 10000, got {n}"
                )));
            }
            n as usize
        }
    };

    let options = parse_interference_options(args, k_to_m, state)?;

    let angle_unit = match args.get("angle_unit") {
        None | Some(Value::Null) => "deg",
        Some(Value::String(s)) => match s.trim().to_ascii_lowercase().as_str() {
            "deg" | "degree" | "degrees" => "deg",
            "rad" | "radian" | "radians" => "rad",
            other => {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument 'angle_unit' must be 'deg' or 'rad', got '{other}'"
                )));
            }
        },
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Argument 'angle_unit' must be 'deg' or 'rad'".to_string(),
            ));
        }
    };

    // Synchronize any parts with valid mesh into the physics world
    for part in state.parts.values() {
        if !part.mesh.vertices.is_empty() {
            let _ = state.physics_world.add_part(part, !part.is_fixed);
        }
    }

    let joint_rec = state
        .physics_world
        .joints()
        .get(joint_id)
        .ok_or_else(|| ServerError::Physics(PhysicsError::JointNotFound(joint_id.to_string())))?;

    let (is_revolute, k_coord_to_si, k_coord_from_si, sweep_unit) = match &joint_rec.joint_type {
        CadJointType::Revolute { .. } => {
            if angle_unit == "rad" {
                (true, 1.0, 1.0, "rad".to_string())
            } else {
                (
                    true,
                    std::f64::consts::PI / 180.0,
                    180.0 / std::f64::consts::PI,
                    "deg".to_string(),
                )
            }
        }
        CadJointType::Prismatic { .. } => (false, k_to_m, k_from_m, unit.as_str().to_string()),
        other => {
            return Err(ServerError::Physics(
                PhysicsError::InvalidJointConfiguration(format!(
                    "sweep_joint is only supported on 'revolute' and 'prismatic' joints, but joint '{joint_id}' has type '{}'",
                    other.type_name()
                )),
            ));
        }
    };

    let from_si = from_raw * k_coord_to_si;
    let to_si = to_raw * k_coord_to_si;

    let report = state.physics_world.sweep_joint_with_options(
        joint_id,
        from_si,
        to_si,
        steps,
        &options,
        Some(&state.parts),
    )?;

    let format_pair = |p: &mcp_cad_physics::telemetry::PairInterferenceResult| -> Value {
        json!({
            "a": p.a,
            "b": p.b,
            "intersects": p.intersects,
            "adjacent_by_joint": p.adjacent_by_joint,
            "adjacent_joint_ids": p.adjacent_joint_ids,
            "adjacent_joint_types": p.adjacent_joint_types,
            "within_tolerance": p.within_tolerance,
            "aabb_overlap": p.aabb_overlap,
            "penetration_depth": p.penetration_depth.map(|d| d * k_from_m),
            "penetration_depth_m": p.penetration_depth,
            "intersection_volume": p.intersection_volume.map(|v| v * k_vol),
            "intersection_volume_m3": p.intersection_volume,
            "clearance": p.clearance.map(|c| c * k_from_m),
            "clearance_m": p.clearance,
        })
    };

    let first_collision_pairs_json: Vec<Value> = report
        .first_collision_pairs
        .iter()
        .map(format_pair)
        .collect();
    let skipped_adjacent_interferences_json: Vec<Value> = report
        .skipped_adjacent_interferences
        .iter()
        .map(format_pair)
        .collect();

    let samples_json: Vec<Value> = report
        .samples
        .iter()
        .map(|s| {
            let pairs_s: Vec<Value> = s.interfering_pairs.iter().map(format_pair).collect();
            json!({
                "step_index": s.step_index,
                "value": s.value * k_coord_from_si,
                "intersects": s.intersects,
                "interfering_pairs_count": s.interfering_pairs_count,
                "min_clearance": s.min_clearance.map(|c| c * k_from_m),
                "min_clearance_m": s.min_clearance,
                "max_penetration_depth": s.max_penetration_depth * k_from_m,
                "max_intersection_volume": s.max_intersection_volume * k_vol,
                "interfering_pairs": pairs_s,
                "closure_residual": s.closure_residual,
                "locked_up": s.locked_up,
            })
        })
        .collect();

    let first_col_val_u = report.first_collision_value.map(|v| v * k_coord_from_si);
    let lockup_val_u = report.lockup_value.map(|v| v * k_coord_from_si);
    let min_clr_u = report.min_clearance.map(|c| c * k_from_m);
    let min_clr_val_u = report.min_clearance_value.map(|v| v * k_coord_from_si);
    let safe_range_u = report.safe_travel_range * k_coord_from_si;
    let margin_u = if report.collision_detected {
        Some(safe_range_u)
    } else {
        min_clr_u
    };

    let mut resp = json!({
        "status": report.status,
        "joint_id": report.joint_id,
        "joint_type": report.joint_type,
        "driven_part_id": report.driven_part_id,
        "reference_part_id": report.reference_part_id,
        "from": from_raw,
        "to": to_raw,
        "steps": report.steps,
        "sweep_unit": sweep_unit,
        "collision_detected": report.collision_detected,
        "first_collision_step": report.first_collision_step,
        "first_collision_value": first_col_val_u,
        "first_collision_pairs": first_collision_pairs_json,
        "closed_loop_detected": report.closed_loop_detected,
        "lockup_detected": report.lockup_detected,
        "lockup_step": report.lockup_step,
        "lockup_value": lockup_val_u,
        "max_closure_residual": report.max_closure_residual,
        "min_clearance": min_clr_u,
        "min_clearance_m": report.min_clearance,
        "min_clearance_step": report.min_clearance_step,
        "min_clearance_value": min_clr_val_u,
        "safe_travel_range": safe_range_u,
        "margin_to_collision": margin_u,
        "ignore_adjacent": report.ignore_adjacent,
        "ignore_joint_types": report.ignore_joint_types,
        "penetration_tolerance": report.penetration_tolerance_m * k_from_m,
        "penetration_tolerance_m": report.penetration_tolerance_m,
        "skipped_adjacent_interferences": skipped_adjacent_interferences_json,
        "warnings": report.warnings,
        "samples": samples_json,
        "elapsed_ms": report.elapsed_ms,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });

    if is_revolute {
        if let Some(obj) = resp.as_object_mut() {
            obj.insert(
                "first_collision_angle_deg".to_string(),
                json!(report.first_collision_value.map(|v| v.to_degrees())),
            );
            obj.insert(
                "first_collision_angle_rad".to_string(),
                json!(report.first_collision_value),
            );
            obj.insert(
                "lockup_angle_deg".to_string(),
                json!(report.lockup_value.map(|v| v.to_degrees())),
            );
            obj.insert(
                "lockup_angle_rad".to_string(),
                json!(report.lockup_value),
            );
        }
    }

    Ok(resp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::cad;

    fn setup_state_with_revolute_joint() -> (EngineState, String) {
        let mut state = EngineState::new().expect("EngineState init");
        cad::create_part(
            &json!({ "name": "Rotor", "part_id": "rotor_1", "material": "steel_structural_aisi1020" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "rotor_1",
                "primitive_type": "cylinder",
                "params": { "radius": 10.0, "height": 30.0 }
            }),
            &mut state,
        )
        .unwrap();

        let j_res = create_joint(
            &json!({
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "rotor_1",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        let joint_id = j_res["joint_id"].as_str().unwrap().to_string();
        (state, joint_id)
    }

    #[test]
    fn test_set_joint_motor_rejects_negative_and_non_finite_parameters() {
        let (mut state, joint_id) = setup_state_with_revolute_joint();

        // 1. Negative max_force -> rejected with InvalidArgument on param 'max_force'
        let err_neg = set_joint_motor(
            &json!({
                "joint_id": joint_id,
                "target_velocity": 10.0,
                "max_force": -5.0
            }),
            &mut state,
        )
        .unwrap_err();
        let body_neg = err_neg.to_error_body();
        assert_eq!(body_neg.code, "INVALID_ARGUMENT");
        assert_eq!(body_neg.param.as_deref(), Some("max_force"));
        assert!(body_neg.message.contains("non-negative"));

        // 2. Astronomical f64 values exceeding safe DAE solver range (> 1e30) -> rejected
        let err_inf_vel = set_joint_motor(
            &json!({
                "joint_id": joint_id,
                "target_velocity": 1.0e100,
                "max_force": 50.0
            }),
            &mut state,
        )
        .unwrap_err();
        let body_inf_vel = err_inf_vel.to_error_body();
        assert_eq!(body_inf_vel.code, "INVALID_ARGUMENT");
        assert_eq!(body_inf_vel.param.as_deref(), Some("target_velocity"));

        let err_inf_force = set_joint_motor(
            &json!({
                "joint_id": joint_id,
                "target_velocity": 10.0,
                "max_force": 1.0e100
            }),
            &mut state,
        )
        .unwrap_err();
        let body_inf_force = err_inf_force.to_error_body();
        assert_eq!(body_inf_force.code, "INVALID_ARGUMENT");
        assert_eq!(body_inf_force.param.as_deref(), Some("max_force"));

        // 3. String "NaN" or non-numeric type -> rejected with param 'target_velocity' / 'max_force'
        let err_str_vel = set_joint_motor(
            &json!({
                "joint_id": joint_id,
                "target_velocity": "NaN",
                "max_force": 50.0
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(err_str_vel.to_error_body().param.as_deref(), Some("target_velocity"));

        // 4. Boundary case max_force == 0.0 (free-wheeling motor) and negative target_velocity (reverse) -> allowed
        let ok_zero = set_joint_motor(
            &json!({
                "joint_id": joint_id,
                "target_velocity": -15.0,
                "max_force": 0.0
            }),
            &mut state,
        )
        .expect("max_force = 0.0 and negative target_velocity must be valid");
        assert_eq!(ok_zero["status"], "motor_active");
    }

    #[test]
    fn test_create_joint_custom_joint_id_and_duplicate_rejection() {
        let mut state = EngineState::new().expect("EngineState init");
        cad::create_part(
            &json!({ "name": "Rotor", "part_id": "rotor_custom", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "rotor_custom",
                "primitive_type": "cylinder",
                "params": { "radius": 10.0, "height": 30.0 }
            }),
            &mut state,
        )
        .unwrap();

        // 1. Custom joint_id is preserved and usable in set_joint_motor
        let j_res = create_joint(
            &json!({
                "joint_id": "j_driver_custom",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "rotor_custom",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .expect("create_joint with custom joint_id should succeed");
        assert_eq!(j_res["joint_id"], "j_driver_custom");

        let m_res = set_joint_motor(
            &json!({
                "joint_id": "j_driver_custom",
                "target_velocity": std::f64::consts::TAU,
                "max_force": 100.0
            }),
            &mut state,
        )
        .expect("set_joint_motor with custom joint_id should succeed");
        assert_eq!(m_res["status"], "motor_active");

        // 2. Duplicate custom joint_id is rejected with JOINT_ALREADY_EXISTS
        let dup_err = create_joint(
            &json!({
                "joint_id": "j_driver_custom",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "rotor_custom",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap_err();
        let dup_body = dup_err.to_error_body();
        assert_eq!(dup_body.code, "JOINT_ALREADY_EXISTS");
        assert_eq!(dup_body.param.as_deref(), Some("joint_id"));

        // 3. Empty string joint_id is rejected with INVALID_ARGUMENT on 'joint_id'
        let empty_err = create_joint(
            &json!({
                "joint_id": "   ",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "rotor_custom",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap_err();
        let empty_body = empty_err.to_error_body();
        assert_eq!(empty_body.code, "INVALID_ARGUMENT");
        assert_eq!(empty_body.param.as_deref(), Some("joint_id"));
    }

    #[test]
    fn test_p2_t17_set_joint_motor_on_unsupported_joints_preserves_state_and_save_load() {
        let mut state = EngineState::new().expect("EngineState init");
        cad::create_part(
            &json!({ "name": "GearA", "part_id": "gear_a", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "gear_a",
                "primitive_type": "cylinder",
                "params": { "radius": 10.0, "height": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        cad::create_part(
            &json!({ "name": "GearB", "part_id": "gear_b", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "gear_b",
                "primitive_type": "cylinder",
                "params": { "radius": 20.0, "height": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        for (j_id, j_type) in [
            ("j_spherical", "spherical"),
            ("j_fixed", "fixed"),
            ("j_gear", "gear"),
        ] {
            create_joint(
                &json!({
                    "joint_id": j_id,
                    "joint_type": j_type,
                    "part_a": "gear_a",
                    "part_b": "gear_b",
                    "ratio": 0.5
                }),
                &mut state,
            )
            .expect("create_joint should succeed");

            let err = set_joint_motor(
                &json!({
                    "joint_id": j_id,
                    "target_velocity": 10.0,
                    "max_force": 50.0
                }),
                &mut state,
            )
            .expect_err("set_joint_motor must fail on spherical/fixed/gear");

            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_JOINT_CONFIGURATION");
            assert_eq!(body.param.as_deref(), Some("joint_id"));
            assert_eq!(
                state.physics_world.joints()[j_id].motor,
                None,
                "record.motor must remain None after failed set_joint_motor on {j_id}"
            );
        }

        // Verify get_scene_summary reports has_motor == false for all three joints
        let summary = crate::tools::metrics::get_scene_summary(&json!({}), &state).unwrap();
        for j_val in summary["joints"].as_array().unwrap() {
            assert_eq!(j_val["has_motor"], false);
            assert!(j_val["motor"].is_null());
        }

        // Verify save_project + load_project roundtrip succeeds cleanly
        let temp_dir = std::env::temp_dir().join(format!("mcpcad_p2t17_{}", Uuid::new_v4()));
        let proj_path = temp_dir.join("p2t17_test.json");
        let path_str = proj_path.to_str().unwrap();

        crate::tools::project::save_project(&json!({ "path": path_str }), &mut state)
            .expect("save_project must succeed");
        let mut loaded_state = EngineState::new().expect("EngineState init");
        let load_res = crate::tools::project::load_project(&json!({ "path": path_str }), &mut loaded_state)
            .expect("load_project must succeed when failed motor was not persisted");
        assert_eq!(load_res["joints_count"], 3);

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_p2_t22_gear_validation_and_step_size() {
        let mut state = EngineState::new().expect("EngineState init");
        cad::create_part(
            &json!({ "name": "Gear1", "part_id": "gear_1", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "gear_1",
                "primitive_type": "cylinder",
                "params": { "radius": 0.05, "height": 0.02 }
            }),
            &mut state,
        )
        .unwrap();

        cad::create_part(
            &json!({ "name": "Gear2", "part_id": "gear_2", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "gear_2",
                "primitive_type": "cylinder",
                "params": { "radius": 0.1, "height": 0.02 }
            }),
            &mut state,
        )
        .unwrap();

        // 1. Ratio = 0.0
        let err = create_joint(
            &json!({
                "joint_id": "j_g_zero",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "ratio": 0.0
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("ratio"));

        // 2. teeth_a <= 0
        let err = create_joint(
            &json!({
                "joint_id": "j_g_teeth_zero_a",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "teeth_a": 0,
                "teeth_b": 40
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("teeth_a"));

        // 3. teeth_b <= 0
        let err = create_joint(
            &json!({
                "joint_id": "j_g_teeth_zero_b",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "teeth_a": 20,
                "teeth_b": -5
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("teeth_b"));

        // 4. Non-numeric teeth
        let err = create_joint(
            &json!({
                "joint_id": "j_g_teeth_nan",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "teeth_a": "twenty",
                "teeth_b": 40
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("teeth_a"));

        // 5. Zero vector axis_a
        let err = create_joint(
            &json!({
                "joint_id": "j_g_axis_a_zero",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "ratio": 2.0,
                "axis_a": [0.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("axis_a"));

        // 6. Zero vector axis_b
        let err = create_joint(
            &json!({
                "joint_id": "j_g_axis_b_zero",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "ratio": 2.0,
                "axis_b": [0.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("axis_b"));

        // 7. Valid teeth_a / teeth_b -> creates gear successfully
        let res_teeth = create_joint(
            &json!({
                "joint_id": "j_g_teeth_ok",
                "joint_type": "gear",
                "part_a": "gear_1",
                "part_b": "gear_2",
                "teeth_a": 20,
                "teeth_b": 40
            }),
            &mut state,
        )
        .expect("valid teeth should create gear joint");
        assert_eq!(res_teeth["joint_id"], "j_g_teeth_ok");

        // 8. step_size_ms validation in run_physics_simulation
        let err_step_neg = run_physics_simulation(
            &json!({
                "duration_seconds": 0.1,
                "step_size_ms": -1.0
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err_step_neg.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("step_size_ms"));

        let err_step_zero = run_physics_simulation(
            &json!({
                "duration_seconds": 0.1,
                "step_size_ms": 0.0
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err_step_zero.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("step_size_ms"));

        let err_step_str = run_physics_simulation(
            &json!({
                "duration_seconds": 0.1,
                "step_size_ms": "fast"
            }),
            &mut state,
        )
        .unwrap_err();
        let body = err_step_str.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("step_size_ms"));

        // 9. Valid run_physics_simulation with valid step_size_ms
        let sim_res = run_physics_simulation(
            &json!({
                "duration_seconds": 0.05,
                "step_size_ms": 10.0
            }),
            &mut state,
        )
        .expect("valid simulation should succeed");
        assert!(sim_res["steps_simulated"].as_u64().unwrap() > 0);
    }

    #[test]
    fn test_p3_t6_get_part_load_cases_unit() {
        let mut state = EngineState::new().expect("EngineState initialization failed");
        cad::create_part(
            &json!({ "name": "Wall", "part_id": "wall_u", "material": "steel_1045", "is_fixed": true }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "wall_u",
                "primitive_type": "box",
                "params": { "width": 20.0, "height": 60.0, "depth": 60.0 },
                "position": [-20.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();

        cad::create_part(
            &json!({ "name": "Beam", "part_id": "beam_u", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({
                "part_id": "beam_u",
                "primitive_type": "box",
                "params": { "width": 200.0, "height": 20.0, "depth": 20.0 },
                "position": [100.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();

        // Before simulation -> INVALID_ARGUMENT
        let pre_err = get_part_load_cases(&json!({ "part_id": "beam_u" }), &mut state).unwrap_err();
        assert_eq!(pre_err.to_error_body().code, "INVALID_ARGUMENT");

        create_joint(
            &json!({
                "joint_id": "j_fixed_u",
                "joint_type": "fixed",
                "part_a": "wall_u",
                "part_b": "beam_u",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .expect("create fixed joint should succeed");

        run_physics_simulation(
            &json!({
                "duration_seconds": 0.2,
                "step_size_ms": 5.0
            }),
            &mut state,
        )
        .expect("simulation should succeed");

        let lc = get_part_load_cases(
            &json!({
                "part_id": "beam_u",
                "select": "peak_force"
            }),
            &mut state,
        )
        .expect("get_part_load_cases should succeed");
        assert_eq!(lc["part_id"], "beam_u");
        assert_eq!(lc["joints"][0]["joint_id"], "j_fixed_u");
        assert!(lc["joints"][0]["force_magnitude"].as_f64().unwrap() > 0.0);
        assert!(lc["joints"][0]["torque_magnitude"].as_f64().unwrap() > 0.0);
    }

    #[test]
    fn test_p3_t9_analyze_mechanism_unit() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create a fixed base and a free moving arm (no joints yet)
        cad::create_part(
            &json!({ "name": "Base", "part_id": "base_u", "material": "steel_structural_aisi1020", "is_fixed": true }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({ "part_id": "base_u", "primitive_type": "box", "params": { "width": 100.0, "height": 20.0, "depth": 20.0 } }),
            &mut state,
        )
        .unwrap();

        cad::create_part(
            &json!({ "name": "Arm", "part_id": "arm_u", "material": "aluminum_6061_t6", "is_fixed": false }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({ "part_id": "arm_u", "primitive_type": "box", "params": { "width": 20.0, "height": 100.0, "depth": 20.0 } }),
            &mut state,
        )
        .unwrap();

        let free_rep = analyze_mechanism(&json!({}), &mut state).expect("analyze free");
        assert_eq!(free_rep["dof_numeric"], 6);
        assert_eq!(free_rep["dof_grubler"], 6);
        assert_eq!(free_rep["unconnected_parts"], json!(["arm_u"]));
        assert_eq!(free_rep["floating_parts"], json!(["arm_u"]));
        assert_eq!(free_rep["status"], "WARN");

        // 2. Connect with a Revolute joint -> DOF = 1
        create_joint(
            &json!({
                "joint_id": "j_rev_u",
                "joint_type": "revolute",
                "part_a": "base_u",
                "part_b": "arm_u",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, -50.0, 0.0],
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();

        let rev_rep = analyze_mechanism(&json!({}), &mut state).expect("analyze revolute");
        assert_eq!(rev_rep["dof_numeric"], 1);
        assert_eq!(rev_rep["dof_grubler"], 1);
        assert_eq!(rev_rep["redundant_constraints"], 0);
        assert_eq!(rev_rep["floating_parts"], json!([]));
        assert_eq!(rev_rep["unconnected_parts"], json!([]));
        assert_eq!(rev_rep["status"], "PASS");

        // 3. Invalid inputs: unknown part_id and non-positive rank_tolerance
        let err_part = analyze_mechanism(&json!({ "part_ids": ["missing_part"] }), &mut state).unwrap_err();
        assert_eq!(err_part.to_error_body().code, "PART_NOT_FOUND");

        let err_tol = analyze_mechanism(&json!({ "rank_tolerance": 0.0 }), &mut state).unwrap_err();
        assert_eq!(err_tol.to_error_body().code, "INVALID_ARGUMENT");
    }

    #[test]
    fn test_p3_t15_analyze_mechanism_limits_and_redundant_joints_unit() {
        let mut state = EngineState::new().expect("EngineState init");

        cad::create_part(
            &json!({ "name": "Slider", "part_id": "slider_u", "material": "steel_structural_aisi1020", "is_fixed": false }),
            &mut state,
        )
        .unwrap();
        cad::add_feature_primitive(
            &json!({ "part_id": "slider_u", "primitive_type": "box", "params": { "width": 20.0, "height": 20.0, "depth": 20.0 } }),
            &mut state,
        )
        .unwrap();

        // Prismatic joint at x = 0 with limits [0.0, 50.0] mm -> at lower limit boundary (0 mm)
        create_joint(
            &json!({
                "joint_id": "j_slide_lim",
                "joint_type": "prismatic",
                "part_a": "ground",
                "part_b": "slider_u",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0],
                "axis": [1.0, 0.0, 0.0],
                "limits": [0.0, 50.0]
            }),
            &mut state,
        )
        .unwrap();

        let rep_mm = analyze_mechanism(&json!({}), &mut state).expect("analyze mm");
        assert_eq!(rep_mm["status"], "WARN");
        assert_eq!(rep_mm["dof_numeric"], 1);
        assert_eq!(rep_mm["redundant_joint_ids"], json!([]));
        let lims_mm = rep_mm["joints_at_limits"].as_array().unwrap();
        assert_eq!(lims_mm.len(), 1);
        assert_eq!(lims_mm[0]["joint_id"], "j_slide_lim");
        assert_eq!(lims_mm[0]["boundary"], "min");
        assert_eq!(lims_mm[0]["unit"], "mm");
        assert!((lims_mm[0]["limits"][1].as_f64().unwrap() - 50.0).abs() < 1e-6);

        let rep_m = analyze_mechanism(&json!({ "length_unit": "m" }), &mut state).expect("analyze m");
        let lims_m = rep_m["joints_at_limits"].as_array().unwrap();
        assert_eq!(lims_m[0]["unit"], "m");
        assert!((lims_m[0]["limits"][1].as_f64().unwrap() - 0.05).abs() < 1e-9);
    }

    #[test]
    fn test_p5_t75_create_joint_null_gear_params_and_transactional_registration() {
        let mut state = EngineState::new().expect("EngineState init");
        for (pid, name, radius) in [
            ("gear_a_75", "Gear A 75", 20.0),
            ("gear_b_75", "Gear B 75", 40.0),
            ("gear_c_75", "Gear C 75", 30.0),
        ] {
            cad::create_part(
                &json!({ "name": name, "part_id": pid, "material": "steel_1045" }),
                &mut state,
            )
            .unwrap();
            cad::add_feature_primitive(
                &json!({
                    "part_id": pid,
                    "primitive_type": "cylinder",
                    "params": { "radius": radius, "height": 15.0 }
                }),
                &mut state,
            )
            .unwrap();
        }
        cad::create_part(
            &json!({ "name": "Empty 75", "part_id": "empty_75", "material": "steel_1045" }),
            &mut state,
        )
        .unwrap();

        // 1. Failing create_joint calls must NOT register parts into state.physics_world
        let invalid_calls = [
            json!({
                "joint_type": "revolute",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "limits_unit": "grads",
                "limits": [-10.0, 10.0]
            }),
            json!({
                "joint_type": "revolute",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "limits": [45.0, -45.0]
            }),
            json!({
                "joint_type": "revolute",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "axis": [0.0, 0.0, 0.0]
            }),
            json!({
                "joint_type": "prismatic",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "axis": [0.0, 0.0, 0.0]
            }),
            json!({
                "joint_type": "revolute",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "anchor_a": [1.0, 2.0]
            }),
            json!({
                "joint_type": "universal",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75"
            }),
            json!({
                "joint_id": "   ",
                "joint_type": "revolute",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75"
            }),
            json!({
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "ratio": null,
                "teeth_a": 20,
                "teeth_b": null
            }),
            json!({
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "ratio": null,
                "teeth_a": null,
                "teeth_b": 40
            }),
            json!({
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "ratio": null,
                "teeth_a": 20
            }),
            json!({
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "axis_a": [0.0, 0.0, 0.0]
            }),
            json!({
                "joint_type": "revolute",
                "part_a": "gear_a_75",
                "part_b": "empty_75"
            }),
        ];

        for payload in &invalid_calls {
            let err = create_joint(payload, &mut state)
                .expect_err(&format!("Expected create_joint error for {payload}"));
            let _ = err.to_error_body();
            assert!(
                !state.physics_world.has_part("gear_a_75"),
                "gear_a_75 must not be registered in physics_world after failed call: {payload}"
            );
            assert!(
                !state.physics_world.has_part("gear_b_75"),
                "gear_b_75 must not be registered in physics_world after failed call: {payload}"
            );
            assert!(state.physics_world.joints().is_empty());
        }

        // 2. ratio: null with valid teeth_a/teeth_b calculates teeth_a / teeth_b
        let res_teeth = create_joint(
            &json!({
                "joint_id": "j_gear_null_ratio",
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_b_75",
                "ratio": null,
                "teeth_a": 20,
                "teeth_b": 40
            }),
            &mut state,
        )
        .expect("ratio: null with valid teeth_a/teeth_b should succeed");
        assert_eq!(res_teeth["joint_id"], "j_gear_null_ratio");
        match state.physics_world.joints()["j_gear_null_ratio"].joint_type {
            CadJointType::Gear { ratio, .. } => assert!((ratio - 0.5).abs() < 1e-12),
            ref other => panic!("Expected Gear joint, got {other:?}"),
        }

        // 3. Duplicate joint_id when part_a is already in physics_world and part_b is not must not register part_b
        let dup_err = create_joint(
            &json!({
                "joint_id": "j_gear_null_ratio",
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_c_75",
                "ratio": 2.0
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(dup_err.to_error_body().code, "JOINT_ALREADY_EXISTS");
        assert!(
            !state.physics_world.has_part("gear_c_75"),
            "gear_c_75 must not be registered after duplicate joint_id error"
        );

        // 4. ratio: null, teeth_a: null, teeth_b: null falls back to default ratio 1.0
        let res_default = create_joint(
            &json!({
                "joint_id": "j_gear_all_null",
                "joint_type": "gear",
                "part_a": "gear_a_75",
                "part_b": "gear_c_75",
                "ratio": null,
                "teeth_a": null,
                "teeth_b": null
            }),
            &mut state,
        )
        .expect("all null gear ratio/teeth should default to 1.0");
        assert_eq!(res_default["joint_id"], "j_gear_all_null");
        match state.physics_world.joints()["j_gear_all_null"].joint_type {
            CadJointType::Gear { ratio, .. } => assert!((ratio - 1.0).abs() < 1e-12),
            ref other => panic!("Expected Gear joint, got {other:?}"),
        }
    }

    #[test]
    fn test_opt04_opt05_manage_joint_reset_physics_state_and_gravity() {
        let mut state = EngineState::new().unwrap();
        assert_eq!(state.physics_world.gravity(), [0.0, 0.0, -9.81]);

        crate::tools::cad::create_part(
            &json!({ "part_id": "arm_1", "name": "Arm 1", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::add_feature_primitive(
            &json!({
                "part_id": "arm_1",
                "primitive_type": "box",
                "params": { "width": 100.0, "height": 20.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        create_joint(
            &json!({
                "joint_id": "j_arm",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "arm_1",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0],
                "axis": [0.0, 1.0, 0.0],
                "limits": [-30.0, 30.0]
            }),
            &mut state,
        )
        .unwrap();
        set_joint_motor(
            &json!({ "joint_id": "j_arm", "target_velocity": 2.0, "max_force": 50.0 }),
            &mut state,
        )
        .unwrap();

        // Simulate with custom gravity
        let sim_res = run_physics_simulation(
            &json!({
                "duration_seconds": 0.1,
                "step_size_ms": 10.0,
                "gravity": [0.0, -9.81, 0.0]
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(sim_res["gravity_m_s2"], json!([0.0, -9.81, 0.0]));
        assert!(state.physics_world.current_time() > 0.0);
        assert!(state.last_simulation.is_some());

        // Reset physics state preserves bodies, joints, motors, and gravity
        let reset_res = reset_physics_state(&json!({}), &mut state).unwrap();
        assert_eq!(reset_res["status"], "reset");
        assert_eq!(reset_res["bodies_count"], 1);
        assert_eq!(reset_res["joints_count"], 1);
        assert_eq!(reset_res["time_s"], 0.0);
        assert_eq!(reset_res["gravity_m_s2"], json!([0.0, -9.81, 0.0]));
        assert!(state.last_simulation.is_none());
        assert_eq!(state.physics_world.part_position("arm_1").unwrap(), [0.0, 0.0, 0.0]);
        assert!(state.physics_world.joints()["j_arm"].motor.is_some());

        // Modify joint via manage_joint preserving motor
        let mod_res = manage_joint(
            &json!({
                "joint_id": "j_arm",
                "action": "modify",
                "params": {
                    "axis": [0.0, 0.0, 1.0],
                    "limits": [-45.0, 90.0]
                }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(mod_res["status"], "joint_modified");
        assert_eq!(mod_res["has_motor"], true);
        match &state.physics_world.joints()["j_arm"].joint_type {
            CadJointType::Revolute { axis, limits, .. } => {
                assert_eq!(*axis, [0.0, 0.0, 1.0]);
                let lim = limits.unwrap();
                assert!((lim[0] - (-45.0_f64).to_radians()).abs() < 1e-9);
                assert!((lim[1] - 90.0_f64.to_radians()).abs() < 1e-9);
            }
            other => panic!("Expected Revolute, got {other:?}"),
        }

        // Invalid modify (zero axis) rolls back cleanly keeping old joint & motor
        let bad_mod = manage_joint(
            &json!({
                "joint_id": "j_arm",
                "action": "modify",
                "params": { "axis": [0.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad_mod.to_error_body().code, "INVALID_JOINT_CONFIGURATION");
        assert!(state.physics_world.joints().contains_key("j_arm"));

        // Invalid gravity rejected cleanly
        let bad_g = run_physics_simulation(
            &json!({ "duration_seconds": 0.1, "gravity": [0.0, 0.0] }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad_g.to_error_body().code, "INVALID_ARGUMENT");

        // Delete joint
        let del_res = manage_joint(
            &json!({ "joint_id": "j_arm", "action": "DELETE" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(del_res["status"], "joint_deleted");
        assert!(!state.physics_world.joints().contains_key("j_arm"));

        // Deleting again returns JOINT_NOT_FOUND
        let nf = manage_joint(&json!({ "joint_id": "j_arm", "action": "delete" }), &mut state)
            .unwrap_err();
        assert_eq!(nf.to_error_body().code, "JOINT_NOT_FOUND");
    }

    #[test]
    fn test_clutch_enable_disable_and_prismatic_position_servo() {
        let mut state = EngineState::new().unwrap();
        state.physics_world.set_gravity([0.0, 0.0, 0.0]);

        for id in ["gear_in", "gear_out", "sleeve"] {
            crate::tools::cad::create_part(
                &json!({ "part_id": id, "name": id, "material": "steel_structural_aisi1020" }),
                &mut state,
            )
            .unwrap();
            crate::tools::cad::add_feature_primitive(
                &json!({
                    "part_id": id,
                    "primitive_type": "cylinder",
                    "params": { "radius": 20.0, "height": 10.0 }
                }),
                &mut state,
            )
            .unwrap();
        }
        crate::tools::cad::transform_part(
            &json!({ "part_id": "gear_out", "translation": [50.0, 0.0, 0.0] }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::transform_part(
            &json!({ "part_id": "sleeve", "translation": [0.0, 0.0, 30.0] }),
            &mut state,
        )
        .unwrap();

        create_joint(
            &json!({
                "joint_id": "j_in",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "gear_in",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        create_joint(
            &json!({
                "joint_id": "j_out",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "gear_out",
                "anchor_a": [50.0, 0.0, 0.0],
                "anchor_b": [50.0, 0.0, 0.0],
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        // Clutch gear joint initially disabled
        let clutch = create_joint(
            &json!({
                "joint_id": "j_clutch",
                "joint_type": "gear",
                "part_a": "gear_in",
                "part_b": "gear_out",
                "axis": [0.0, 0.0, 1.0],
                "ratio": 0.5,
                "enabled": false
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(clutch["enabled"], false);

        // Prismatic sleeve on X [-12, +12] mm with position servo to +12 mm
        create_joint(
            &json!({
                "joint_id": "j_sleeve",
                "joint_type": "prismatic",
                "part_a": "ground",
                "part_b": "sleeve",
                "anchor_a": [0.0, 0.0, 0.0],
                "anchor_b": [0.0, 0.0, 0.0],
                "axis": [1.0, 0.0, 0.0],
                "limits": [-12.0, 12.0]
            }),
            &mut state,
        )
        .unwrap();

        set_joint_motor(
            &json!({ "joint_id": "j_in", "target_velocity": 10.0, "max_force": 50.0 }),
            &mut state,
        )
        .unwrap();
        let servo_res = set_joint_motor(
            &json!({
                "joint_id": "j_sleeve",
                "target_position": 12.0,
                "target_velocity": 0.1,
                "max_force": 50.0
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(servo_res["mode"], "position_servo");

        // Phase 1: j_clutch disabled -> gear_in spins at 10 rad/s, gear_out stays 0, sleeve moves to +12 mm (0.012 m)
        run_physics_simulation(&json!({ "duration_seconds": 0.4, "step_size_ms": 10.0 }), &mut state)
            .unwrap();
        let w_in_1 = state.physics_world.part_angular_velocity("gear_in").unwrap()[2];
        let w_out_1 = state.physics_world.part_angular_velocity("gear_out").unwrap()[2];
        let sleeve_x = state.physics_world.part_position("sleeve").unwrap()[0];
        assert!((w_in_1 - 10.0).abs() < 1e-6, "expected w_in=10, got {w_in_1}");
        assert!(w_out_1.abs() < 1e-6, "expected disengaged w_out=0, got {w_out_1}");
        assert!(
            (sleeve_x - 0.012).abs() < 1e-3,
            "expected sleeve at +12mm (0.012m), got {sleeve_x}"
        );

        // Phase 2: engage j_clutch without reset -> gear_out smoothly couples to -5.0 rad/s
        let en_res = manage_joint(&json!({ "joint_id": "j_clutch", "action": "enable" }), &mut state)
            .unwrap();
        assert_eq!(en_res["status"], "joint_enabled");
        assert_eq!(en_res["enabled"], true);

        run_physics_simulation(&json!({ "duration_seconds": 0.2, "step_size_ms": 10.0 }), &mut state)
            .unwrap();
        let w_in_2 = state.physics_world.part_angular_velocity("gear_in").unwrap()[2];
        let w_out_2 = state.physics_world.part_angular_velocity("gear_out").unwrap()[2];
        assert!((w_in_2 - 10.0).abs() < 1e-6, "expected w_in=10, got {w_in_2}");
        assert!(
            (w_out_2 - (-5.0)).abs() < 1e-6,
            "expected engaged w_out=-5.0, got {w_out_2}"
        );

        // Phase 3: disengage j_clutch via manage_joint
        let dis_res = manage_joint(&json!({ "joint_id": "j_clutch", "action": "disable" }), &mut state)
            .unwrap();
        assert_eq!(dis_res["status"], "joint_disabled");
        assert_eq!(dis_res["enabled"], false);
    }
}


