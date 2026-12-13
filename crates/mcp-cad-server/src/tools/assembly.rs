//! Assembly mating (`mate_parts`) and precision geometric distance measurement (`measure_distance`).
//!
//! All internal geometric calculations operate strictly in SI meters (`m`) and radians/degrees,
//! converting at the MCP API boundary via `LengthUnit` (`mm` or `m`).

use serde_json::{json, Value};

use mcp_cad_core::dag::FeatureOp;
use mcp_cad_core::{FaceInfo, FaceKind, TriangleMesh};

use crate::error::ServerError;
use crate::state::{EngineState, LengthUnit};

use super::cad::resolve_face_selector;
use super::requirements::attach_auto_check_if_enabled;

// ---------------------------------------------------------------------------
// Strict Argument Parsing & Vector Helpers
// ---------------------------------------------------------------------------

#[inline]
fn scale_vec3(v: [f64; 3], factor: f64) -> [f64; 3] {
    [v[0] * factor, v[1] * factor, v[2] * factor]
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

fn parse_req_nonempty_str<'a>(args: &'a Value, field: &str) -> Result<&'a str, ServerError> {
    let raw = parse_opt_str_strict(args, field)?.ok_or_else(|| {
        ServerError::InvalidArgument(format!("Missing required argument '{field}'"))
    })?;
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Argument '{field}' cannot be empty"
        )));
    }
    Ok(trimmed)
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

// ---------------------------------------------------------------------------
// Pure Rust 3D Vector, Rotation Matrix & Quaternion Math
// ---------------------------------------------------------------------------

#[inline]
fn vec_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn vec_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn vec_neg(a: [f64; 3]) -> [f64; 3] {
    [-a[0], -a[1], -a[2]]
}

#[inline]
fn vec_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn vec_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn vec_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn vec_norm_sq(a: [f64; 3]) -> f64 {
    vec_dot(a, a)
}

#[inline]
fn vec_norm(a: [f64; 3]) -> f64 {
    vec_norm_sq(a).sqrt()
}

#[inline]
fn vec_normalize(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = vec_norm(a);
    if n > 1e-12 && n.is_finite() {
        Some([a[0] / n, a[1] / n, a[2] / n])
    } else {
        None
    }
}

#[inline]
fn clean_zero_vec3(v: [f64; 3]) -> [f64; 3] {
    [
        if v[0].abs() < 1e-12 { 0.0 } else { v[0] },
        if v[1].abs() < 1e-12 { 0.0 } else { v[1] },
        if v[2].abs() < 1e-12 { 0.0 } else { v[2] },
    ]
}

#[inline]
fn mat_mul_vec(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Builds the 3x3 rotation matrix matching `nalgebra::Rotation3::from_euler_angles(roll, pitch, yaw)`
/// used by `TriangleMesh::rotate_rpy_deg` (`Rz(yaw) * Ry(pitch) * Rx(roll)`).
fn rotation_from_rpy_deg(rpy_deg: [f64; 3]) -> [[f64; 3]; 3] {
    let (sr, cr) = rpy_deg[0].to_radians().sin_cos();
    let (sp, cp) = rpy_deg[1].to_radians().sin_cos();
    let (sy, cy) = rpy_deg[2].to_radians().sin_cos();

    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// Extracts `[roll_deg, pitch_deg, yaw_deg]` matching `nalgebra::Rotation3::euler_angles()`,
/// including safe gimbal-lock branches at `pitch = +-90 deg`.
fn rpy_deg_from_rotation(m: &[[f64; 3]; 3]) -> [f64; 3] {
    let m20 = m[2][0];
    let (roll, pitch, yaw) = if m20.abs() < 1.0 - 1e-12 {
        let pitch = -m20.clamp(-1.0, 1.0).asin();
        let cp = pitch.cos();
        let roll = (m[2][1] / cp).atan2(m[2][2] / cp);
        let yaw = (m[1][0] / cp).atan2(m[0][0] / cp);
        (roll, pitch, yaw)
    } else if m20 <= -(1.0 - 1e-12) {
        (m[0][1].atan2(m[0][2]), std::f64::consts::FRAC_PI_2, 0.0)
    } else {
        (
            (-m[0][1]).atan2(-m[0][2]),
            -std::f64::consts::FRAC_PI_2,
            0.0,
        )
    };

    clean_zero_vec3([roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees()])
}

/// Computes the minimum-angle 3x3 rotation matrix mapping unit vector `from` to unit vector `to`,
/// with a deterministic orthogonal-axis 180-degree fallback when `from == -to`.
fn rotation_matrix_aligning(from: [f64; 3], to: [f64; 3]) -> [[f64; 3]; 3] {
    let dot = vec_dot(from, to).clamp(-1.0, 1.0);
    if dot > 1.0 - 1e-12 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    if dot < -1.0 + 1e-12 {
        let abs = [from[0].abs(), from[1].abs(), from[2].abs()];
        let ref_axis = if abs[0] <= abs[1] && abs[0] <= abs[2] {
            [1.0, 0.0, 0.0]
        } else if abs[1] <= abs[2] {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let u = vec_normalize(vec_cross(from, ref_axis)).unwrap_or([1.0, 0.0, 0.0]);
        // 180-degree rotation around unit axis u: R = 2*u*u^T - I
        return [
            [2.0 * u[0] * u[0] - 1.0, 2.0 * u[0] * u[1], 2.0 * u[0] * u[2]],
            [2.0 * u[1] * u[0], 2.0 * u[1] * u[1] - 1.0, 2.0 * u[1] * u[2]],
            [2.0 * u[2] * u[0], 2.0 * u[2] * u[1], 2.0 * u[2] * u[2] - 1.0],
        ];
    }

    let c = vec_cross(from, to);
    let w0 = 1.0 + dot;
    let q_len = (w0 * w0 + vec_norm_sq(c)).sqrt();
    let w = w0 / q_len;
    let x = c[0] / q_len;
    let y = c[1] / q_len;
    let z = c[2] / q_len;

    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

// ---------------------------------------------------------------------------
// Face Selection & Mate Mode Helpers
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MateType {
    Coincident,
    Concentric,
}

impl MateType {
    fn parse(raw: &str) -> Result<Self, ServerError> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "coincident" => Ok(Self::Coincident),
            "concentric" => Ok(Self::Concentric),
            other => Err(ServerError::InvalidArgument(format!(
                "Invalid 'mate_type' '{other}'. Supported values are 'coincident' and 'concentric'."
            ))),
        }
    }

    fn as_str(&self) -> &'static str {
        match self {
            Self::Coincident => "coincident",
            Self::Concentric => "concentric",
        }
    }
}

fn resolve_single_face<'a>(
    mesh: &'a TriangleMesh,
    selector: &Value,
    unit: LengthUnit,
    param_name: &str,
) -> Result<&'a FaceInfo, ServerError> {
    let faces = resolve_face_selector(mesh, selector, unit)?;
    if faces.len() > 1 {
        let candidates: Vec<String> = faces
            .iter()
            .map(|f| format!("id={} ({})", f.id, f.name))
            .collect();
        return Err(ServerError::InvalidArgument(format!(
            "AMBIGUOUS_FACE_SELECTOR: Selector '{param_name}' matched {} faces: [{}]. Narrow the selector (e.g. via 'closest' or exact face name).",
            faces.len(),
            candidates.join(", ")
        )));
    }
    faces.into_iter().next().ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "FACE_NOT_FOUND: Selector '{param_name}' matched no faces."
        ))
    })
}

// ---------------------------------------------------------------------------
// 1. mate_parts
// ---------------------------------------------------------------------------

/// `mate_parts`: Positions and orients `moving_part_id` relative to `target_part_id`
/// using a `coincident` or `concentric` face/axis mate, appending a `FeatureOp::Transform`
/// to `moving_part`'s parametric DAG.
pub fn mate_parts(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let moving_part_id = parse_req_nonempty_str(args, "moving_part_id")?;
    let target_part_id = parse_req_nonempty_str(args, "target_part_id")?;

    if moving_part_id == target_part_id {
        return Err(ServerError::InvalidArgument(format!(
            "Arguments 'moving_part_id' and 'target_part_id' must refer to distinct parts (both are '{moving_part_id}')"
        )));
    }

    let moving_face_sel = args
        .get("moving_face")
        .filter(|v| !v.is_null())
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'moving_face'".to_string())
        })?;
    let target_face_sel = args
        .get("target_face")
        .filter(|v| !v.is_null())
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'target_face'".to_string())
        })?;

    let mate_type = match parse_opt_str_strict(args, "mate_type")? {
        Some(s) => MateType::parse(s)?,
        None => MateType::Coincident,
    };
    let flush_opt = parse_opt_bool_strict(args, "flush")?;
    let offset_opt = parse_opt_f64_strict(args, "offset")?;
    let axial_offset_opt = parse_opt_f64_strict(args, "axial_offset")?;
    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let (moving_centroid, moving_dir, target_centroid, target_dir) = {
        let moving_part = state
            .parts
            .get(moving_part_id)
            .ok_or_else(|| ServerError::PartNotFound(moving_part_id.to_string()))?;
        let target_part = state
            .parts
            .get(target_part_id)
            .ok_or_else(|| ServerError::PartNotFound(target_part_id.to_string()))?;

        let mf = resolve_single_face(moving_part.mesh(), moving_face_sel, unit, "moving_face")?;
        let tf = resolve_single_face(target_part.mesh(), target_face_sel, unit, "target_face")?;

        let n_m = vec_normalize(mf.normal_or_axis).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Face '{}' on part '{}' has degenerate zero normal_or_axis",
                mf.name, moving_part_id
            ))
        })?;
        let n_t = vec_normalize(tf.normal_or_axis).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Face '{}' on part '{}' has degenerate zero normal_or_axis",
                tf.name, target_part_id
            ))
        })?;

        (mf.centroid, n_m, tf.centroid, n_t)
    };

    let desired_dir = match mate_type {
        MateType::Coincident => {
            let flush = flush_opt.unwrap_or(false);
            if flush {
                target_dir
            } else {
                vec_neg(target_dir)
            }
        }
        MateType::Concentric => match flush_opt {
            Some(true) => target_dir,
            Some(false) => vec_neg(target_dir),
            None => {
                if vec_dot(moving_dir, target_dir) >= 0.0 {
                    target_dir
                } else {
                    vec_neg(target_dir)
                }
            }
        },
    };

    let rot_mat = rotation_matrix_aligning(moving_dir, desired_dir);
    let rotation_deg = rpy_deg_from_rotation(&rot_mat);
    let rot_applied = rotation_from_rpy_deg(rotation_deg);

    let rotated_moving_dir = mat_mul_vec(&rot_applied, moving_dir);
    if vec_norm(vec_sub(rotated_moving_dir, desired_dir)) > 1e-6 {
        return Err(ServerError::Internal(
            "Failed numerical rotation verification during mate_parts".to_string(),
        ));
    }

    let c_moving_rot = mat_mul_vec(&rot_applied, moving_centroid);
    let translation = match mate_type {
        MateType::Coincident => {
            let offset_m = offset_opt.unwrap_or(0.0) * k_to_m;
            let target_pt = vec_add(target_centroid, vec_scale(target_dir, offset_m));
            vec_sub(target_pt, c_moving_rot)
        }
        MateType::Concentric => {
            if let Some(ax_off) = axial_offset_opt {
                let ax_off_m = ax_off * k_to_m;
                let target_pt = vec_add(target_centroid, vec_scale(target_dir, ax_off_m));
                vec_sub(target_pt, c_moving_rot)
            } else {
                // Align axes collinearly while preserving current axial coordinate along target_dir.
                let delta = vec_sub(target_centroid, c_moving_rot);
                let axial = vec_dot(delta, target_dir);
                vec_sub(delta, vec_scale(target_dir, axial))
            }
        }
    };

    let translation = clean_zero_vec3(translation);

    let (feature_id, mesh_clone, part_rev) = {
        let part = state
            .parts
            .get_mut(moving_part_id)
            .ok_or_else(|| ServerError::PartNotFound(moving_part_id.to_string()))?;

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;

        part.ensure_imported_mesh_in_dag();
        let feature_id = part.dag.add_feature(
            FeatureOp::Transform {
                translation,
                rotation_deg,
                scale: [1.0, 1.0, 1.0],
            },
            Some(format!("Mate ({})", mate_type.as_str())),
        );
        if let Err(e) = part.rebuild() {
            part.dag = prev_dag;
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            part.revision = prev_revision;
            return Err(ServerError::Cad(e));
        }

        (feature_id, part.mesh().clone(), part.revision)
    };

    state.send_gui_mesh(&mesh_clone);
    if state.physics_world.has_part(moving_part_id) {
        if let Some(part) = state.parts.get(moving_part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "status": "mated",
        "mate_type": mate_type.as_str(),
        "moving_part_id": moving_part_id,
        "target_part_id": target_part_id,
        "feature_id": feature_id.to_string(),
        "applied_translation": scale_vec3(translation, k_from_m),
        "applied_rotation_deg": rotation_deg,
        "revision": part_rev,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    attach_auto_check_if_enabled(state, Some(moving_part_id), &mut resp);
    Ok(resp)
}

// ---------------------------------------------------------------------------
// Exact Triangle-Mesh Distance & Axis Alignment Helpers
// ---------------------------------------------------------------------------

type Tri = [[f64; 3]; 3];

#[derive(Clone, Copy)]
struct TriAabb {
    min: [f64; 3],
    max: [f64; 3],
}

impl TriAabb {
    fn from_tri(tri: &Tri) -> Self {
        let mut min = tri[0];
        let mut max = tri[0];
        for p in &tri[1..] {
            for k in 0..3 {
                if p[k] < min[k] {
                    min[k] = p[k];
                }
                if p[k] > max[k] {
                    max[k] = p[k];
                }
            }
        }
        Self { min, max }
    }

    #[inline]
    fn dist_sq_to(&self, other: &Self) -> f64 {
        let mut d2 = 0.0;
        for k in 0..3 {
            if self.max[k] < other.min[k] {
                let d = other.min[k] - self.max[k];
                d2 += d * d;
            } else if other.max[k] < self.min[k] {
                let d = self.min[k] - other.max[k];
                d2 += d * d;
            }
        }
        d2
    }
}

fn closest_point_on_segment(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let ab = vec_sub(b, a);
    let len_sq = vec_norm_sq(ab);
    if len_sq <= 1e-30 {
        return a;
    }
    let t = (vec_dot(vec_sub(p, a), ab) / len_sq).clamp(0.0, 1.0);
    vec_add(a, vec_scale(ab, t))
}

fn closest_point_on_triangle(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let ab = vec_sub(b, a);
    let ac = vec_sub(c, a);
    let ap = vec_sub(p, a);
    let d1 = vec_dot(ab, ap);
    let d2 = vec_dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = vec_sub(p, b);
    let d3 = vec_dot(ab, bp);
    let d4 = vec_dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denom = d1 - d3;
        if denom.abs() > 1e-30 {
            return vec_add(a, vec_scale(ab, d1 / denom));
        }
    }

    let cp = vec_sub(p, c);
    let d5 = vec_dot(ab, cp);
    let d6 = vec_dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denom = d2 - d6;
        if denom.abs() > 1e-30 {
            return vec_add(a, vec_scale(ac, d2 / denom));
        }
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denom = (d4 - d3) + (d5 - d6);
        if denom.abs() > 1e-30 {
            return vec_add(b, vec_scale(vec_sub(c, b), (d4 - d3) / denom));
        }
    }

    let sum = va + vb + vc;
    if sum.abs() <= 1e-30 {
        let q_ab = closest_point_on_segment(p, a, b);
        let q_bc = closest_point_on_segment(p, b, c);
        let q_ca = closest_point_on_segment(p, c, a);
        let d_ab = vec_norm_sq(vec_sub(p, q_ab));
        let d_bc = vec_norm_sq(vec_sub(p, q_bc));
        let d_ca = vec_norm_sq(vec_sub(p, q_ca));
        if d_ab <= d_bc && d_ab <= d_ca {
            return q_ab;
        }
        return if d_bc <= d_ca { q_bc } else { q_ca };
    }

    let inv = 1.0 / sum;
    let v = vb * inv;
    let w = vc * inv;
    vec_add(a, vec_add(vec_scale(ab, v), vec_scale(ac, w)))
}

fn closest_points_segments(
    p1: [f64; 3],
    q1: [f64; 3],
    p2: [f64; 3],
    q2: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let d1 = vec_sub(q1, p1);
    let d2 = vec_sub(q2, p2);
    let r = vec_sub(p1, p2);
    let a = vec_dot(d1, d1);
    let e = vec_dot(d2, d2);
    let f = vec_dot(d2, r);

    let (s, t) = if a <= 1e-24 && e <= 1e-24 {
        (0.0, 0.0)
    } else if a <= 1e-24 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = vec_dot(d1, r);
        if e <= 1e-24 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = vec_dot(d1, d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-30 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };

    (vec_add(p1, vec_scale(d1, s)), vec_add(p2, vec_scale(d2, t)))
}

fn segment_intersects_triangle(
    p0: [f64; 3],
    p1: [f64; 3],
    v0: [f64; 3],
    v1: [f64; 3],
    v2: [f64; 3],
) -> Option<[f64; 3]> {
    let dir = vec_sub(p1, p0);
    let e1 = vec_sub(v1, v0);
    let e2 = vec_sub(v2, v0);
    let h = vec_cross(dir, e2);
    let a = vec_dot(e1, h);
    if a.abs() < 1e-15 {
        return None;
    }
    let f = 1.0 / a;
    let s = vec_sub(p0, v0);
    let u = f * vec_dot(s, h);
    if !(-1e-10..=1.0 + 1e-10).contains(&u) {
        return None;
    }
    let q = vec_cross(s, e1);
    let v = f * vec_dot(dir, q);
    if v < -1e-10 || u + v > 1.0 + 1e-10 {
        return None;
    }
    let t = f * vec_dot(e2, q);
    if (-1e-10..=1.0 + 1e-10).contains(&t) {
        Some(vec_add(p0, vec_scale(dir, t.clamp(0.0, 1.0))))
    } else {
        None
    }
}

/// Computes exact minimum Euclidean distance squared and closest points `(pt_a, pt_b)`
/// between two triangles in 3D, handling intersections, coplanar overlap, edges, and vertices.
fn triangle_triangle_closest_points(t1: &Tri, t2: &Tri) -> (f64, [f64; 3], [f64; 3]) {
    let edges1 = [(t1[0], t1[1]), (t1[1], t1[2]), (t1[2], t1[0])];
    let edges2 = [(t2[0], t2[1]), (t2[1], t2[2]), (t2[2], t2[0])];

    // Check edge-pierces-triangle intersections first (distance == 0)
    for &(p0, p1) in &edges1 {
        if let Some(hit) = segment_intersects_triangle(p0, p1, t2[0], t2[1], t2[2]) {
            return (0.0, hit, hit);
        }
    }
    for &(p0, p1) in &edges2 {
        if let Some(hit) = segment_intersects_triangle(p0, p1, t1[0], t1[1], t1[2]) {
            return (0.0, hit, hit);
        }
    }

    let mut best_d2 = f64::INFINITY;
    let mut best_a = t1[0];
    let mut best_b = t2[0];

    // 1. Vertices of t1 against t2
    for &p in t1 {
        let q = closest_point_on_triangle(p, t2[0], t2[1], t2[2]);
        let d2 = vec_norm_sq(vec_sub(p, q));
        if d2 < best_d2 {
            best_d2 = d2;
            best_a = p;
            best_b = q;
        }
    }

    // 2. Vertices of t2 against t1
    for &q in t2 {
        let p = closest_point_on_triangle(q, t1[0], t1[1], t1[2]);
        let d2 = vec_norm_sq(vec_sub(p, q));
        if d2 < best_d2 {
            best_d2 = d2;
            best_a = p;
            best_b = q;
        }
    }

    // 3. All 9 edge-edge pairs
    for &(a0, a1) in &edges1 {
        for &(b0, b1) in &edges2 {
            let (p, q) = closest_points_segments(a0, a1, b0, b1);
            let d2 = vec_norm_sq(vec_sub(p, q));
            if d2 < best_d2 {
                best_d2 = d2;
                best_a = p;
                best_b = q;
            }
        }
    }

    (best_d2, best_a, best_b)
}

type MeasurementGeometry = (Vec<Tri>, Option<FaceInfo>, [f64; 3]);

fn extract_measurement_geometry(
    mesh: &TriangleMesh,
    face_sel: Option<&Value>,
    unit: LengthUnit,
    part_id: &str,
) -> Result<MeasurementGeometry, ServerError> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Part '{part_id}' has empty mesh geometry"
        )));
    }

    if let Some(sel) = face_sel {
        let matched = resolve_face_selector(mesh, sel, unit)?;
        let matched_ids: Vec<u32> = matched.iter().map(|f| f.id).collect();
        let mut tris = Vec::new();

        for (t_idx, tri) in mesh.indices.iter().enumerate() {
            let fid = mesh.face_ids.get(t_idx).copied().unwrap_or(0);
            if fid != 0 && matched_ids.contains(&fid) {
                let (Some(v0), Some(v1), Some(v2)) = (
                    mesh.vertices.get(tri[0] as usize),
                    mesh.vertices.get(tri[1] as usize),
                    mesh.vertices.get(tri[2] as usize),
                ) else {
                    continue;
                };
                tris.push([v0.position, v1.position, v2.position]);
            }
        }

        if tris.is_empty() {
            return Err(ServerError::InvalidArgument(format!(
                "FACE_NOT_FOUND: Selected face(s) on part '{part_id}' contain no triangles"
            )));
        }

        let (single_face, centroid) = if matched.len() == 1 {
            (Some(matched[0].clone()), matched[0].centroid)
        } else {
            let mut total_area = 0.0;
            let mut sum_c = [0.0; 3];
            for f in &matched {
                total_area += f.area;
                sum_c = vec_add(sum_c, vec_scale(f.centroid, f.area));
            }
            let c = if total_area > 1e-18 {
                vec_scale(sum_c, 1.0 / total_area)
            } else {
                matched[0].centroid
            };
            (None, c)
        };

        Ok((tris, single_face, centroid))
    } else {
        let mut tris = Vec::with_capacity(mesh.indices.len());
        for tri in &mesh.indices {
            let (Some(v0), Some(v1), Some(v2)) = (
                mesh.vertices.get(tri[0] as usize),
                mesh.vertices.get(tri[1] as usize),
                mesh.vertices.get(tri[2] as usize),
            ) else {
                continue;
            };
            tris.push([v0.position, v1.position, v2.position]);
        }
        if tris.is_empty() {
            return Err(ServerError::InvalidArgument(format!(
                "Part '{part_id}' has empty mesh geometry"
            )));
        }
        Ok((tris, None, mesh.center_of_mass()))
    }
}

fn min_surface_distance_tris(tris_a: &[Tri], tris_b: &[Tri]) -> (f64, [f64; 3], [f64; 3]) {
    let aabbs_a: Vec<TriAabb> = tris_a.iter().map(TriAabb::from_tri).collect();
    let aabbs_b: Vec<TriAabb> = tris_b.iter().map(TriAabb::from_tri).collect();

    let mut best_d2 = f64::INFINITY;
    let mut best_a = tris_a[0][0];
    let mut best_b = tris_b[0][0];

    for (i, ta) in tris_a.iter().enumerate() {
        let ba = &aabbs_a[i];
        for (j, tb) in tris_b.iter().enumerate() {
            if ba.dist_sq_to(&aabbs_b[j]) >= best_d2 {
                continue;
            }
            let (d2, pa, pb) = triangle_triangle_closest_points(ta, tb);
            if d2 < best_d2 {
                best_d2 = d2;
                best_a = pa;
                best_b = pb;
                if best_d2 <= 1e-24 {
                    return (0.0, best_a, best_b);
                }
            }
        }
    }

    (best_d2.max(0.0).sqrt(), best_a, best_b)
}

#[inline]
fn is_axial_face(face: &FaceInfo) -> bool {
    matches!(
        face.kind,
        FaceKind::Cylinder | FaceKind::Cone | FaceKind::Torus | FaceKind::Helical
    ) || (face.kind == FaceKind::Plane && face.radius.is_some())
}

/// Shortest 3D Euclidean distance between two infinite lines `(p_a, dir_a)` and `(p_b, dir_b)`.
fn line_to_line_distance(
    p_a: [f64; 3],
    dir_a: [f64; 3],
    p_b: [f64; 3],
    dir_b: [f64; 3],
) -> f64 {
    let w = vec_sub(p_b, p_a);
    let cross = vec_cross(dir_a, dir_b);
    let cross_norm = vec_norm(cross);
    if cross_norm > 1e-8 {
        vec_dot(w, cross).abs() / cross_norm
    } else {
        vec_norm(vec_cross(w, dir_a))
    }
}

// ---------------------------------------------------------------------------
// 2. measure_distance
// ---------------------------------------------------------------------------

/// `measure_distance`: Measures exact minimum surface-to-surface distance, centroid distance,
/// closest surface points, normal/axis angles, and coaxiality/parallelism between two parts
/// or two selected faces.
pub fn measure_distance(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let part_a_id = parse_req_nonempty_str(args, "part_a")?;
    let part_b_id = parse_req_nonempty_str(args, "part_b")?;
    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let face_a_sel = args.get("face_a").filter(|v| !v.is_null());
    let face_b_sel = args.get("face_b").filter(|v| !v.is_null());

    let part_a = state
        .parts
        .get(part_a_id)
        .ok_or_else(|| ServerError::PartNotFound(part_a_id.to_string()))?;
    let part_b = state
        .parts
        .get(part_b_id)
        .ok_or_else(|| ServerError::PartNotFound(part_b_id.to_string()))?;

    let (tris_a, face_a_info, centroid_a) =
        extract_measurement_geometry(part_a.mesh(), face_a_sel, unit, part_a_id)?;
    let (tris_b, face_b_info, centroid_b) =
        extract_measurement_geometry(part_b.mesh(), face_b_sel, unit, part_b_id)?;

    let (min_dist_m, closest_a_m, closest_b_m) = min_surface_distance_tris(&tris_a, &tris_b);
    let centroid_dist_m = vec_norm(vec_sub(centroid_b, centroid_a));

    let (normal_angle_deg, axes_distance, is_coaxial, is_parallel) =
        match (face_a_info.as_ref(), face_b_info.as_ref()) {
            (Some(fa), Some(fb)) => {
                if let (Some(na), Some(nb)) = (
                    vec_normalize(fa.normal_or_axis),
                    vec_normalize(fb.normal_or_axis),
                ) {
                    let dot = vec_dot(na, nb).clamp(-1.0, 1.0);
                    let angle_deg = dot.acos().to_degrees();
                    let parallel = !(0.5..=179.5).contains(&angle_deg);

                    if is_axial_face(fa) && is_axial_face(fb) {
                        let ax_dist_m = line_to_line_distance(fa.centroid, na, fb.centroid, nb);
                        let coaxial = parallel && ax_dist_m < 1e-4;
                        (
                            Some(angle_deg),
                            Some(ax_dist_m * k_from_m),
                            Some(coaxial),
                            Some(parallel),
                        )
                    } else {
                        (Some(angle_deg), None, None, Some(parallel))
                    }
                } else {
                    (None, None, None, None)
                }
            }
            _ => (None, None, None, None),
        };

    Ok(json!({
        "part_a": part_a_id,
        "part_b": part_b_id,
        "min_surface_distance": min_dist_m * k_from_m,
        "centroid_distance": centroid_dist_m * k_from_m,
        "closest_point_a": scale_vec3(closest_a_m, k_from_m),
        "closest_point_b": scale_vec3(closest_b_m, k_from_m),
        "normal_angle_deg": normal_angle_deg,
        "axes_distance": axes_distance,
        "is_coaxial": is_coaxial,
        "is_parallel": is_parallel,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

// ---------------------------------------------------------------------------
// Unit Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::cad::{add_feature_primitive, create_part, cut_hole};

    fn create_box_part(
        state: &mut EngineState,
        part_id: &str,
        dims: [f64; 3],
        pos: [f64; 3],
        rot_deg: [f64; 3],
    ) {
        create_part(
            &json!({
                "part_id": part_id,
                "name": part_id,
                "material": "steel_structural_aisi1020",
            }),
            state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": part_id,
                "primitive_type": "box",
                "params": {
                    "width": dims[0],
                    "height": dims[1],
                    "depth": dims[2],
                    "position": pos,
                    "rotation_deg": rot_deg,
                }
            }),
            state,
        )
        .unwrap();
    }

    #[test]
    fn test_mate_coincident_boxes_opposite_and_flush_with_offset() {
        let mut state = EngineState::new().expect("EngineState init");
        create_box_part(&mut state, "base", [40.0, 40.0, 20.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        create_box_part(
            &mut state,
            "cap",
            [20.0, 20.0, 10.0],
            [50.0, -30.0, 40.0],
            [35.0, -25.0, 60.0],
        );

        // 1. Opposite (flush: false) mate: cap.bottom onto base.top with offset = 0
        let mate_resp = mate_parts(
            &json!({
                "moving_part_id": "cap",
                "moving_face": "bottom",
                "target_part_id": "base",
                "target_face": "top",
                "mate_type": "coincident",
                "flush": false,
                "offset": 0.0,
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(mate_resp["status"], "mated");
        assert_eq!(mate_resp["mate_type"], "coincident");
        assert_eq!(mate_resp["length_unit"], "mm");

        let dist_zero = measure_distance(
            &json!({
                "part_a": "cap",
                "face_a": "bottom",
                "part_b": "base",
                "face_b": "top",
            }),
            &state,
        )
        .unwrap();
        assert!(
            dist_zero["min_surface_distance"].as_f64().unwrap() < 1e-6,
            "Expected 0 mm surface distance after coincident mate, got {:?}",
            dist_zero
        );
        assert!(
            (dist_zero["normal_angle_deg"].as_f64().unwrap() - 180.0).abs() < 1e-4,
            "Opposite normals must be 180 deg apart, got {:?}",
            dist_zero["normal_angle_deg"]
        );
        assert_eq!(dist_zero["is_parallel"], json!(true));

        // 2. Flush (flush: true) mate with non-zero offset = 7.5 mm -> surface distance == 7.5 mm
        let offset_mm = 7.5;
        mate_parts(
            &json!({
                "moving_part_id": "cap",
                "moving_face": "top",
                "target_part_id": "base",
                "target_face": "top",
                "mate_type": "coincident",
                "flush": true,
                "offset": offset_mm,
            }),
            &mut state,
        )
        .unwrap();

        let dist_offset = measure_distance(
            &json!({
                "part_a": "cap",
                "face_a": "top",
                "part_b": "base",
                "face_b": "top",
            }),
            &state,
        )
        .unwrap();
        let measured = dist_offset["min_surface_distance"].as_f64().unwrap();
        assert!(
            (measured - offset_mm).abs() < 1e-5,
            "Expected surface distance == {offset_mm} mm for flush mate with offset, got {measured}"
        );
        assert!(
            dist_offset["normal_angle_deg"].as_f64().unwrap() < 1e-4,
            "Flush normals must have 0 deg angle, got {:?}",
            dist_offset["normal_angle_deg"]
        );
        assert_eq!(dist_offset["is_parallel"], json!(true));
    }

    #[test]
    fn test_mate_concentric_rotated_shaft_into_bushing_hole() {
        let mut state = EngineState::new().expect("EngineState init");

        // Target bushing block with a central bore hole along Z
        create_box_part(
            &mut state,
            "bushing",
            [40.0, 40.0, 20.0],
            [15.0, -10.0, 5.0],
            [0.0, 0.0, 0.0],
        );
        cut_hole(
            &json!({
                "part_id": "bushing",
                "position": [15.0, -10.0, 15.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 6.0,
                "through": true,
            }),
            &mut state,
        )
        .unwrap();

        // Moving cylindrical shaft rotated 45 deg around X and offset in space
        create_part(
            &json!({
                "part_id": "shaft",
                "name": "Shaft",
                "material": "steel_carbon_aisi1045",
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "shaft",
                "primitive_type": "cylinder",
                "params": {
                    "radius": 5.5,
                    "height": 30.0,
                    "position": [-25.0, 40.0, 12.0],
                    "rotation_deg": [45.0, 0.0, 0.0],
                }
            }),
            &mut state,
        )
        .unwrap();

        let mate_resp = mate_parts(
            &json!({
                "moving_part_id": "shaft",
                "moving_face": "side",
                "target_part_id": "bushing",
                "target_face": { "where": { "kind": "cylinder" } },
                "mate_type": "concentric",
                "axial_offset": 0.0,
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(mate_resp["status"], "mated");
        assert_eq!(mate_resp["mate_type"], "concentric");

        let meas = measure_distance(
            &json!({
                "part_a": "shaft",
                "face_a": "side",
                "part_b": "bushing",
                "face_b": { "where": { "kind": "cylinder" } },
                "length_unit": "m",
            }),
            &state,
        )
        .unwrap();
        assert_eq!(meas["is_coaxial"], json!(true), "Expected coaxial=true, got {meas:?}");
        assert_eq!(meas["is_parallel"], json!(true));
        let ax_dist_m = meas["axes_distance"].as_f64().unwrap();
        assert!(
            ax_dist_m < 1e-4,
            "Expected axes_distance < 1e-4 m, got {ax_dist_m}"
        );
        // Shaft radius 5.5 mm inside 6.0 mm hole -> radial clearance ~ 0.5 mm = 0.0005 m
        let clearance_m = meas["min_surface_distance"].as_f64().unwrap();
        assert!(
            (clearance_m - 0.0005).abs() < 1e-4,
            "Expected ~0.0005 m radial clearance, got {clearance_m}"
        );
    }

    #[test]
    fn test_mate_and_measure_error_handling() {
        let mut state = EngineState::new().expect("EngineState init");
        create_box_part(&mut state, "box_a", [10.0, 10.0, 10.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        create_box_part(&mut state, "box_b", [10.0, 10.0, 10.0], [20.0, 0.0, 0.0], [0.0, 0.0, 0.0]);

        // 1. Unknown moving_part_id / target_part_id
        let err_missing = mate_parts(
            &json!({
                "moving_part_id": "nonexistent",
                "moving_face": "top",
                "target_part_id": "box_b",
                "target_face": "bottom",
            }),
            &mut state,
        )
        .unwrap_err();
        assert!(matches!(err_missing, ServerError::PartNotFound(_)));

        let err_measure_missing = measure_distance(
            &json!({
                "part_a": "box_a",
                "part_b": "missing_part",
            }),
            &state,
        )
        .unwrap_err();
        assert!(matches!(err_measure_missing, ServerError::PartNotFound(_)));

        // 2. Same part ID in mate_parts
        let err_same = mate_parts(
            &json!({
                "moving_part_id": "box_a",
                "moving_face": "top",
                "target_part_id": "box_a",
                "target_face": "bottom",
            }),
            &mut state,
        )
        .unwrap_err();
        assert!(matches!(err_same, ServerError::InvalidArgument(_)));

        // 3. Unknown face selector
        let err_face = mate_parts(
            &json!({
                "moving_part_id": "box_a",
                "moving_face": "does_not_exist",
                "target_part_id": "box_b",
                "target_face": "bottom",
            }),
            &mut state,
        )
        .unwrap_err();
        assert!(matches!(err_face, ServerError::InvalidArgument(_)));
        assert_eq!(err_face.to_error_body().code, "FACE_NOT_FOUND");

        // 4. Non-boolean flush
        let err_flush = mate_parts(
            &json!({
                "moving_part_id": "box_a",
                "moving_face": "top",
                "target_part_id": "box_b",
                "target_face": "bottom",
                "flush": "yes",
            }),
            &mut state,
        )
        .unwrap_err();
        assert!(matches!(err_flush, ServerError::InvalidArgument(_)));
        assert_eq!(err_flush.to_error_body().code, "INVALID_ARGUMENT");
    }
}
