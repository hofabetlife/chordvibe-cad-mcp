//! CAD part and parametric DAG modeling tools.

use rayon::prelude::*;
use serde_json::{json, Value};
use uuid::Uuid;

use mcp_cad_core::dag::{FeatureNode, FeatureOp};
use mcp_cad_core::export_stl::{write_stl_ascii_file_scaled, write_stl_binary_file_scaled};
use mcp_cad_core::material::Material;
use mcp_cad_core::part::Part;
use mcp_cad_core::remesh::MeshBvh;
use mcp_cad_core::sculpt::{
    project_sculpt_points_to_surface, SculptBrushType, SculptDyntopoMode, SculptFalloffType,
    SculptMaskShape, SculptStrokePoint,
};
use mcp_cad_core::tessellation::TessellationSettings;

use crate::error::ServerError;
use crate::state::{EngineState, LengthUnit};

/// Helper function to parse 3D vector coordinates [x, y, z] from a JSON object.
fn parse_vec3(val: &Value, key: &str) -> Option<[f64; 3]> {
    let arr = val.get(key)?.as_array()?;
    if arr.len() == 3 {
        Some([
            arr[0].as_f64()?,
            arr[1].as_f64()?,
            arr[2].as_f64()?,
        ])
    } else {
        None
    }
}

/// Scales a 3D vector by `factor`.
fn scale_vec3(v: [f64; 3], factor: f64) -> [f64; 3] {
    [v[0] * factor, v[1] * factor, v[2] * factor]
}

/// Strictly parses an optional finite `f64` argument by key (`None` or `Value::Null` => `Ok(None)`).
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

/// Strictly parses an optional finite non-negative `f64` argument by key (`None` or `Value::Null` => `Ok(None)`).
fn parse_opt_nonneg_f64_strict(args: &Value, field: &str) -> Result<Option<f64>, ServerError> {
    let Some(val) = parse_opt_f64_strict(args, field)? else {
        return Ok(None);
    };
    if val < 0.0 {
        return Err(ServerError::InvalidArgument(format!(
            "Parameter '{field}' must be non-negative"
        )));
    }
    Ok(Some(val))
}

/// Existing `FeatureOp::AddSpurGear` dimensional defaults used when modifying a gear feature.
struct SpurGearDefaults {
    module: f64,
    teeth: usize,
    pressure_angle_deg: f64,
    face_width: f64,
    bore_radius: Option<f64>,
    keyway_width: Option<f64>,
    keyway_depth: Option<f64>,
    hub_diameter: Option<f64>,
    hub_length: Option<f64>,
}

type ExistingInternalGearParams = (f64, usize, f64, f64, Option<f64>, f64, f64, f64);

/// Strictly parses and validates `internal_gear` / `ring_gear` parameters for `add_feature_primitive` and `modify_feature`.
#[allow(clippy::too_many_arguments)]
fn parse_internal_gear_feature_op(
    params: &Value,
    k_to_m: f64,
    existing: Option<ExistingInternalGearParams>,
    position: Option<[f64; 3]>,
    rotation_deg: Option<[f64; 3]>,
    extra_dims_m: &mut Vec<f64>,
) -> Result<FeatureOp, ServerError> {
    let module = parse_opt_f64_aliases_strict(params, &["module", "m"])?
        .map(|m| m * k_to_m)
        .or_else(|| existing.map(|e| e.0))
        .ok_or_else(|| ServerError::InvalidArgument("Internal gear requires 'module'".to_string()))?;
    if !module.is_finite() || module <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Module 'module' must be positive and non-zero".to_string(),
        ));
    }

    let teeth = parse_opt_u64_aliases_strict(params, &["teeth", "z"])?
        .map(|z| {
            usize::try_from(z).map_err(|_| {
                ServerError::InvalidArgument("Parameter 'teeth' is out of range".to_string())
            })
        })
        .transpose()?
        .or_else(|| existing.map(|e| e.1))
        .ok_or_else(|| ServerError::InvalidArgument("Internal gear requires 'teeth'".to_string()))?;
    if teeth < 6 {
        return Err(ServerError::InvalidArgument(
            "Internal gear 'teeth' must be at least 6".to_string(),
        ));
    }

    let pressure_angle_deg =
        parse_opt_f64_aliases_strict(params, &["pressure_angle_deg", "pressure_angle"])?
            .or_else(|| existing.map(|e| e.2))
            .unwrap_or(20.0);
    if !pressure_angle_deg.is_finite() || pressure_angle_deg <= 0.0 || pressure_angle_deg >= 90.0 {
        return Err(ServerError::InvalidArgument(
            "Parameter 'pressure_angle_deg' must be in range (0.0, 90.0) degrees".to_string(),
        ));
    }

    let face_width = parse_opt_f64_aliases_strict(params, &["face_width", "width", "b"])?
        .map(|w| w * k_to_m)
        .or_else(|| existing.map(|e| e.3))
        .ok_or_else(|| {
            ServerError::InvalidArgument("Internal gear requires 'face_width'".to_string())
        })?;
    if !face_width.is_finite() || face_width <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Face width 'face_width' must be positive and non-zero".to_string(),
        ));
    }

    let profile_shift = parse_opt_f64_strict(params, "profile_shift")?
        .or_else(|| existing.map(|e| e.6))
        .unwrap_or(0.0);
    let r_f = 0.5 * module * (teeth as f64) + (1.25 + profile_shift) * module;

    let outer_radius_opt = parse_opt_nonneg_f64_strict(params, "outer_radius")?
        .or_else(|| parse_opt_nonneg_f64_strict(params, "rim_outer_radius").ok().flatten());
    let outer_diameter_opt = parse_opt_nonneg_f64_strict(params, "outer_diameter")?
        .or_else(|| parse_opt_nonneg_f64_strict(params, "rim_outer_diameter").ok().flatten());
    let rim_thickness_opt = parse_opt_nonneg_f64_strict(params, "rim_thickness")?;
    let outer_radius = outer_radius_opt
        .or_else(|| outer_diameter_opt.map(|d| d * 0.5))
        .map(|r| r * k_to_m)
        .or_else(|| rim_thickness_opt.map(|t| r_f + t * k_to_m))
        .or_else(|| existing.and_then(|e| e.4));
    if let Some(ro) = outer_radius {
        if ro <= r_f + 0.1 * module {
            return Err(ServerError::InvalidArgument(format!(
                "Internal gear 'outer_radius' ({:.3}) must exceed internal root radius ({:.3}) + 0.1*module",
                ro / k_to_m,
                r_f / k_to_m
            )));
        }
    }

    let backlash = parse_opt_f64_aliases_strict(params, &["backlash", "clearance"])?
        .map(|v| {
            if v < 0.0 {
                Err(ServerError::InvalidArgument(
                    "Parameter 'backlash' must be >= 0".to_string(),
                ))
            } else {
                Ok(v * k_to_m)
            }
        })
        .transpose()?
        .or_else(|| existing.map(|e| e.5))
        .unwrap_or(0.0);

    let phase_angle_deg = parse_opt_f64_strict(params, "phase_angle_deg")?
        .or_else(|| existing.map(|e| e.7))
        .unwrap_or(0.0);

    extra_dims_m.extend_from_slice(&[module * (teeth as f64), face_width]);

    Ok(FeatureOp::AddInternalGear {
        module,
        teeth,
        pressure_angle_deg,
        face_width,
        outer_radius,
        backlash,
        profile_shift,
        phase_angle_deg,
        position,
        rotation_deg,
    })
}

/// Strictly parses and validates `spline` parameters for `add_feature_primitive` and `modify_feature`.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn parse_spline_feature_op(
    params: &Value,
    k_to_m: f64,
    existing: Option<(
        usize,
        f64,
        bool,
        String,
        Option<f64>,
        Option<f64>,
        Option<f64>,
        f64,
        Option<f64>,
        Option<f64>,
        Option<f64>,
        f64,
        f64,
    )>,
    position: Option<[f64; 3]>,
    rotation_deg: Option<[f64; 3]>,
    extra_dims_m: &mut Vec<f64>,
) -> Result<FeatureOp, ServerError> {
    let teeth = parse_opt_u64_aliases_strict(params, &["teeth", "splines", "z"])?
        .map(|z| {
            usize::try_from(z).map_err(|_| {
                ServerError::InvalidArgument("Parameter 'teeth' is out of range".to_string())
            })
        })
        .transpose()?
        .or_else(|| existing.as_ref().map(|e| e.0))
        .ok_or_else(|| ServerError::InvalidArgument("Spline requires 'teeth' (or 'splines')".to_string()))?;
    if teeth < 3 {
        return Err(ServerError::InvalidArgument(
            "Spline 'teeth' must be at least 3".to_string(),
        ));
    }

    let length = parse_opt_f64_aliases_strict(params, &["length", "face_width", "height", "b"])?
        .map(|l| l * k_to_m)
        .or_else(|| existing.as_ref().map(|e| e.1))
        .ok_or_else(|| ServerError::InvalidArgument("Spline requires 'length' (or 'face_width')".to_string()))?;
    if !length.is_finite() || length <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Spline 'length' must be positive and non-zero".to_string(),
        ));
    }

    let is_internal = parse_opt_bool_strict(params, "is_internal")?
        .or_else(|| existing.as_ref().map(|e| e.2))
        .unwrap_or(false);

    let profile = match parse_opt_str_strict(params, "profile")? {
        Some(raw) => {
            let norm = raw.trim().to_ascii_lowercase();
            match norm.as_str() {
                "involute" => "involute".to_string(),
                "straight" | "parallel" => "straight".to_string(),
                other => {
                    return Err(ServerError::InvalidArgument(format!(
                        "Unknown spline 'profile' '{other}'. Supported values: 'involute', 'straight'"
                    )));
                }
            }
        }
        None => existing
            .as_ref()
            .map(|e| e.3.clone())
            .unwrap_or_else(|| "involute".to_string()),
    };

    let module = parse_opt_f64_aliases_strict(params, &["module", "m"])?
        .map(|m| m * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.4));
    let major_radius = parse_opt_nonneg_f64_strict(params, "major_radius")?
        .or_else(|| {
            parse_opt_nonneg_f64_strict(params, "major_diameter")
                .ok()
                .flatten()
                .map(|d| d * 0.5)
        })
        .map(|r| r * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.5));
    let minor_radius = parse_opt_nonneg_f64_strict(params, "minor_radius")?
        .or_else(|| {
            parse_opt_nonneg_f64_strict(params, "minor_diameter")
                .ok()
                .flatten()
                .map(|d| d * 0.5)
        })
        .map(|r| r * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.6));

    if module.is_none() && major_radius.is_none() {
        return Err(ServerError::InvalidArgument(
            "Spline requires either 'module' or 'major_radius'/'major_diameter'".to_string(),
        ));
    }

    let pressure_angle_deg =
        parse_opt_f64_aliases_strict(params, &["pressure_angle_deg", "pressure_angle"])?
            .or_else(|| existing.as_ref().map(|e| e.7))
            .unwrap_or(30.0);
    if !pressure_angle_deg.is_finite() || pressure_angle_deg <= 0.0 || pressure_angle_deg >= 60.0 {
        return Err(ServerError::InvalidArgument(
            "Spline 'pressure_angle_deg' must be in (0.0, 60.0) degrees".to_string(),
        ));
    }

    let tooth_width = parse_opt_nonneg_f64_strict(params, "tooth_width")?
        .map(|w| w * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.8));
    let outer_radius = parse_opt_nonneg_f64_strict(params, "outer_radius")?
        .or_else(|| {
            parse_opt_nonneg_f64_strict(params, "outer_diameter")
                .ok()
                .flatten()
                .map(|d| d * 0.5)
        })
        .map(|r| r * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.9));
    let bore_radius = parse_opt_nonneg_f64_strict(params, "bore_radius")?
        .or_else(|| {
            parse_opt_nonneg_f64_strict(params, "bore_diameter")
                .ok()
                .flatten()
                .map(|d| d * 0.5)
        })
        .map(|r| r * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.10));

    let clearance = parse_opt_f64_aliases_strict(params, &["clearance", "backlash"])?
        .map(|c| {
            if c < 0.0 {
                Err(ServerError::InvalidArgument(
                    "Spline 'clearance' must be >= 0".to_string(),
                ))
            } else {
                Ok(c * k_to_m)
            }
        })
        .transpose()?
        .or_else(|| existing.as_ref().map(|e| e.11))
        .unwrap_or(0.0);

    let phase_angle_deg = parse_opt_f64_strict(params, "phase_angle_deg")?
        .or_else(|| existing.as_ref().map(|e| e.12))
        .unwrap_or(0.0);

    extra_dims_m.push(length);
    if let Some(m) = module {
        extra_dims_m.push(m * (teeth as f64));
    } else if let Some(maj) = major_radius {
        extra_dims_m.push(maj * 2.0);
    }

    Ok(FeatureOp::AddSpline {
        teeth,
        length,
        is_internal,
        profile,
        module,
        major_radius,
        minor_radius,
        pressure_angle_deg,
        tooth_width,
        outer_radius,
        bore_radius,
        clearance,
        phase_angle_deg,
        position,
        rotation_deg,
    })
}

/// Strictly parses and validates `spur_gear` parameters for `add_feature_primitive` and `modify_feature`.
fn parse_spur_gear_feature_op(
    params: &Value,
    k_to_m: f64,
    existing: Option<SpurGearDefaults>,
    position: Option<[f64; 3]>,
    rotation_deg: Option<[f64; 3]>,
    extra_dims_m: &mut Vec<f64>,
) -> Result<FeatureOp, ServerError> {
    let module = parse_opt_f64_aliases_strict(params, &["module", "m"])?
        .map(|m| m * k_to_m)
        .or_else(|| existing.as_ref().map(|e| e.module))
        .ok_or_else(|| ServerError::InvalidArgument("Spur gear requires 'module'".to_string()))?;
    if !module.is_finite() || module <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Module 'module' must be positive and non-zero".to_string(),
        ));
    }

    let teeth = parse_opt_u64_aliases_strict(params, &["teeth", "z"])?
        .map(|z| {
            usize::try_from(z).map_err(|_| {
                ServerError::InvalidArgument("Parameter 'teeth' is out of range".to_string())
            })
        })
        .transpose()?
        .or_else(|| existing.as_ref().map(|e| e.teeth))
        .ok_or_else(|| ServerError::InvalidArgument("Spur gear requires 'teeth'".to_string()))?;
    if teeth < 3 {
        return Err(ServerError::InvalidArgument(
            "Teeth count 'teeth' must be at least 3".to_string(),
        ));
    }

    let pressure_angle_deg =
        parse_opt_f64_aliases_strict(params, &["pressure_angle_deg", "pressure_angle"])?
            .or_else(|| existing.as_ref().map(|e| e.pressure_angle_deg))
            .unwrap_or(20.0);
    if !pressure_angle_deg.is_finite() || pressure_angle_deg <= 0.0 || pressure_angle_deg >= 90.0 {
        return Err(ServerError::InvalidArgument(
            "Parameter 'pressure_angle_deg' must be in range (0.0, 90.0) degrees".to_string(),
        ));
    }

    let face_width = parse_opt_f64_aliases_strict(params, &["face_width", "width", "b"])?
        .map(|w| w * k_to_m)
        .or_else(|| existing.as_ref().map(|e| e.face_width))
        .ok_or_else(|| {
            ServerError::InvalidArgument("Spur gear requires 'face_width'".to_string())
        })?;
    if !face_width.is_finite() || face_width <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Face width 'face_width' must be positive and non-zero".to_string(),
        ));
    }

    let bore_radius_opt = parse_opt_nonneg_f64_strict(params, "bore_radius")?;
    let bore_diameter_opt = parse_opt_nonneg_f64_strict(params, "bore_diameter")?;
    let bore_radius = bore_radius_opt
        .or_else(|| bore_diameter_opt.map(|d| d * 0.5))
        .map(|r| r * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.bore_radius));

    let keyway_width = parse_opt_nonneg_f64_strict(params, "keyway_width")?
        .map(|w| w * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.keyway_width));
    let keyway_depth = parse_opt_nonneg_f64_strict(params, "keyway_depth")?
        .map(|d| d * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.keyway_depth));
    let hub_diameter = parse_opt_nonneg_f64_strict(params, "hub_diameter")?
        .map(|d| d * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.hub_diameter));
    let hub_length = parse_opt_nonneg_f64_strict(params, "hub_length")?
        .map(|l| l * k_to_m)
        .or_else(|| existing.as_ref().and_then(|e| e.hub_length));

    extra_dims_m.extend_from_slice(&[module * (teeth as f64), face_width]);

    Ok(FeatureOp::AddSpurGear {
        module,
        teeth,
        pressure_angle_deg,
        face_width,
        bore_radius,
        keyway_width,
        keyway_depth,
        hub_diameter,
        hub_length,
        position,
        rotation_deg,
    })
}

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

/// Strictly parses an optional 3-element finite vector `[x, y, z]` (`None` or `Value::Null` => `Ok(None)`).
fn parse_opt_vec3_strict(args: &Value, field: &str) -> Result<Option<[f64; 3]>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let arr = v
        .as_array()
        .ok_or_else(|| ServerError::InvalidArgument(format!("Invalid '{field}': must be an array [x, y, z]")))?;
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

/// Parses an optional `cap_style` string (`"hemisphere"` or `"flat"`, case-insensitive) for `AddCurveTube`.
fn parse_curve_tube_cap_style(raw: &str) -> Result<mcp_cad_core::CurveTubeCapStyle, ServerError> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "hemisphere" => Ok(mcp_cad_core::CurveTubeCapStyle::Hemisphere),
        "flat" => Ok(mcp_cad_core::CurveTubeCapStyle::Flat),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'cap_style' '{other}': expected 'hemisphere' or 'flat'"
        ))),
    }
}

/// Strictly parses `points` for `AddCurveTube` (`>= 2` finite `[x, y, z]` coordinates scaled by `k_to_m`).
fn parse_curve_tube_points(val: &Value, k_to_m: f64) -> Result<Vec<[f64; 3]>, ServerError> {
    let pts_arr = val.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(
            "curve_tube requires 'points' as an array of at least 2 [x, y, z] coordinates"
                .to_string(),
        )
    })?;
    if pts_arr.len() < 2 {
        return Err(ServerError::InvalidArgument(
            "curve_tube 'points' must contain at least 2 control points".to_string(),
        ));
    }
    let mut ctrl_pts = Vec::with_capacity(pts_arr.len());
    for (idx, item) in pts_arr.iter().enumerate() {
        let arr = item.as_array().filter(|a| a.len() == 3).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "curve_tube points[{idx}] must be a 3-element array [x, y, z]"
            ))
        })?;
        let mut p = [0.0_f64; 3];
        for (ax, comp) in arr.iter().enumerate() {
            p[ax] = comp
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "curve_tube points[{idx}][{ax}] must be a finite number"
                    ))
                })?
                * k_to_m;
        }
        ctrl_pts.push(p);
    }
    Ok(ctrl_pts)
}

/// Strictly parses `radii` for `AddCurveTube`, verifying length matches `expected_len` and all entries > 0.
fn parse_curve_tube_radii(
    val: &Value,
    expected_len: usize,
    k_to_m: f64,
) -> Result<Vec<f64>, ServerError> {
    let arr = val.as_array().ok_or_else(|| {
        ServerError::InvalidArgument(
            "curve_tube 'radii' must be an array of positive numbers".to_string(),
        )
    })?;
    if arr.len() != expected_len {
        return Err(ServerError::InvalidArgument(
            "curve_tube 'radii' length must match 'points' length".to_string(),
        ));
    }
    let mut rs = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let r = item
            .as_f64()
            .filter(|x| x.is_finite() && *x > 0.0)
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "curve_tube radii[{idx}] must be finite and > 0"
                ))
            })?;
        rs.push(r * k_to_m);
    }
    Ok(rs)
}

/// Parses an optional `"color"` argument:
/// - `None` (key omitted) => `Ok(None)` (leave unchanged)
/// - `Some(Null)` or reset keyword (`""`, `"default"`, `"none"`, `"reset"`, `"auto"`, `"material"`) => `Ok(Some(None))`
/// - `Some(String)` => hex (`#RGB`, `#RGBA`, `#RRGGBB`, `#RRGGBBAA`) or named color => `Ok(Some(Some(hex)))`
/// - `Some(Array)` => `[r, g, b]` or `[r, g, b, a]` in `[0.0, 1.0]` => `Ok(Some(Some(hex)))`
fn parse_optional_color_arg(args: &Value) -> Result<Option<Option<String>>, ServerError> {
    let Some(val) = args.get("color") else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(Some(None));
    }
    if let Some(s) = val.as_str() {
        if mcp_cad_core::part::is_reset_color_keyword(s) {
            return Ok(Some(None));
        }
        let hex = mcp_cad_core::part::parse_part_color(s).map_err(|e| {
            ServerError::InvalidArgument(format!("Invalid 'color': {e}"))
        })?;
        return Ok(Some(Some(hex)));
    }
    if let Some(arr) = val.as_array() {
        let mut floats = Vec::with_capacity(arr.len());
        for (idx, item) in arr.iter().enumerate() {
            let f = item.as_f64().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'color': element [{idx}] must be a finite number in [0.0, 1.0]"
                ))
            })?;
            floats.push(f);
        }
        let hex = mcp_cad_core::part::parse_part_color_rgba_array(&floats).map_err(|e| {
            ServerError::InvalidArgument(format!("Invalid 'color': {e}"))
        })?;
        return Ok(Some(Some(hex)));
    }
    Err(ServerError::InvalidArgument(
        "Invalid 'color': expected #RRGGBB/#RRGGBBAA string, named color (e.g. 'red', 'blue'), [r,g,b] array in [0,1], or null to reset"
            .to_string(),
    ))
}

/// Sends all non-empty scene parts with their effective RGBA colors to the active GUI preview window.
fn send_gui_scene_colored(state: &EngineState) {
    if state.gui_proxy.is_none() {
        return;
    }
    let mut keys: Vec<&String> = state.parts.keys().collect();
    keys.sort();
    let colored: Vec<(mcp_cad_core::topology::TriangleMesh, [f32; 4])> = keys
        .into_iter()
        .filter_map(|k| state.parts.get(k))
        .filter(|p| !p.mesh.vertices.is_empty() && !p.mesh.indices.is_empty())
        .map(|p| (p.mesh.clone(), super::export_ops::part_effective_rgba(p)))
        .collect();
    if !colored.is_empty() {
        state.send_gui_colored_meshes(colored);
    }
}

/// Strictly parses optional `part_id` (and alias `id`), validating every supplied non-null alias
/// against non-string, empty/whitespace-only, and reserved `"ground"`/`"world"` values.
fn resolve_optional_part_id(args: &Value) -> Result<String, ServerError> {
    let mut resolved: Option<String> = None;
    for field in ["part_id", "id"] {
        let Some(val) = args.get(field) else {
            continue;
        };
        if val.is_null() {
            continue;
        }
        let raw_id = val.as_str().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Argument 'part_id' must be a non-empty string".to_string(),
            )
        })?;
        let trimmed = raw_id.trim();
        if trimmed.is_empty() {
            return Err(ServerError::InvalidArgument(
                "Argument 'part_id' cannot be empty".to_string(),
            ));
        }
        if trimmed.eq_ignore_ascii_case("ground") || trimmed.eq_ignore_ascii_case("world") {
            return Err(ServerError::InvalidArgument(format!(
                "Part id '{trimmed}' is reserved ('ground' and 'world' are reserved static physics anchors)"
            )));
        }
        if resolved.is_none() {
            resolved = Some(trimmed.to_string());
        }
    }
    Ok(resolved.unwrap_or_else(|| format!("part-{}", Uuid::new_v4().simple())))
}

/// Strictly parses the first present non-null finite `f64` across alias keys,
/// while validating every supplied non-null alias so shadowed invalid values are rejected.
fn parse_opt_f64_aliases_strict(args: &Value, fields: &[&str]) -> Result<Option<f64>, ServerError> {
    let mut resolved = None;
    for &field in fields {
        if let Some(val) = parse_opt_f64_strict(args, field)? {
            if resolved.is_none() {
                resolved = Some(val);
            }
        }
    }
    Ok(resolved)
}

/// Strictly parses an optional non-negative integer (`u64`) argument by key (`None` or `Value::Null` => `Ok(None)`).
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

/// Strictly parses the first present non-null `u64` across alias keys,
/// while validating every supplied non-null alias so shadowed invalid values are rejected.
fn parse_opt_u64_aliases_strict(args: &Value, fields: &[&str]) -> Result<Option<u64>, ServerError> {
    let mut resolved = None;
    for &field in fields {
        if let Some(val) = parse_opt_u64_strict(args, field)? {
            if resolved.is_none() {
                resolved = Some(val);
            }
        }
    }
    Ok(resolved)
}

/// Strictly parses the first present non-null string across alias keys,
/// while validating every supplied non-null alias so shadowed invalid values are rejected.
fn parse_opt_str_aliases_strict<'a>(
    args: &'a Value,
    fields: &[&str],
) -> Result<Option<&'a str>, ServerError> {
    let mut resolved = None;
    for &field in fields {
        if let Some(val) = parse_opt_str_strict(args, field)? {
            if resolved.is_none() {
                resolved = Some(val);
            }
        }
    }
    Ok(resolved)
}

/// Strictly parses a gear manufacturing method string for Barth dynamic factor Kv.
fn parse_gear_manufacturing_method(
    raw: &str,
) -> Result<mcp_cad_core::gear_strength::GearManufacturingMethod, ServerError> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "commercial_cut" | "commercial" | "cut" | "milled" | "shaped" => {
            Ok(mcp_cad_core::gear_strength::GearManufacturingMethod::CommercialCut)
        }
        "precision_ground" | "ground" | "hobbed" | "precision" | "shaved" => {
            Ok(mcp_cad_core::gear_strength::GearManufacturingMethod::PrecisionGround)
        }
        "static" | "quasi_static" => {
            Ok(mcp_cad_core::gear_strength::GearManufacturingMethod::Static)
        }
        other => Err(ServerError::InvalidArgument(format!(
            "Unknown 'manufacturing_method' '{}'. Supported: commercial_cut, precision_ground, static",
            other
        ))),
    }
}

/// Scales a `TriangleMesh` stored in internal SI meters (`m`) to the requested output `LengthUnit` (`k_from_m`).
fn scale_mesh_from_meters(mesh: &mcp_cad_core::TriangleMesh, k_from_m: f64) -> mcp_cad_core::TriangleMesh {
    let mut scaled = mesh.clone();
    if (k_from_m - 1.0).abs() <= 1e-12 {
        return scaled;
    }
    let k_area = k_from_m.powi(2);
    for v in &mut scaled.vertices {
        v.position = scale_vec3(v.position, k_from_m);
    }
    for face in &mut scaled.faces {
        face.area *= k_area;
        face.centroid = scale_vec3(face.centroid, k_from_m);
        face.sample_point = scale_vec3(face.sample_point, k_from_m);
        if let Some(ref mut r) = face.radius {
            *r *= k_from_m;
        }
    }
    scaled
}

/// Converts a `FeatureOp` stored in internal SI meters (`m`) to the requested output `LengthUnit` (`k_from_m`).
fn scale_feature_op_from_meters(op: &FeatureOp, k_from_m: f64) -> FeatureOp {
    match op {
        FeatureOp::AddBox {
            width,
            height,
            depth,
            position,
            rotation_deg,
        } => FeatureOp::AddBox {
            width: width * k_from_m,
            height: height * k_from_m,
            depth: depth * k_from_m,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddCylinder {
            radius,
            height,
            segments,
            position,
            rotation_deg,
        } => FeatureOp::AddCylinder {
            radius: radius * k_from_m,
            height: height * k_from_m,
            segments: *segments,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddSphere {
            radius,
            sectors,
            stacks,
            position,
            rotation_deg,
        } => FeatureOp::AddSphere {
            radius: radius * k_from_m,
            sectors: *sectors,
            stacks: *stacks,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddCone {
            radius_bottom,
            radius_top,
            height,
            segments,
            position,
            rotation_deg,
        } => FeatureOp::AddCone {
            radius_bottom: radius_bottom * k_from_m,
            radius_top: radius_top * k_from_m,
            height: height * k_from_m,
            segments: *segments,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddPolygonPrism {
            sides,
            height,
            width_across_flats,
            radius,
            chamfer,
            position,
            rotation_deg,
        } => FeatureOp::AddPolygonPrism {
            sides: *sides,
            height: height * k_from_m,
            width_across_flats: width_across_flats.map(|w| w * k_from_m),
            radius: radius.map(|r| r * k_from_m),
            chamfer: chamfer.map(|c| c * k_from_m),
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddInternalGear {
            module,
            teeth,
            pressure_angle_deg,
            face_width,
            outer_radius,
            backlash,
            profile_shift,
            phase_angle_deg,
            position,
            rotation_deg,
        } => FeatureOp::AddInternalGear {
            module: module * k_from_m,
            teeth: *teeth,
            pressure_angle_deg: *pressure_angle_deg,
            face_width: face_width * k_from_m,
            outer_radius: outer_radius.map(|r| r * k_from_m),
            backlash: backlash * k_from_m,
            profile_shift: *profile_shift,
            phase_angle_deg: *phase_angle_deg,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddSpline {
            teeth,
            length,
            is_internal,
            profile,
            module,
            major_radius,
            minor_radius,
            pressure_angle_deg,
            tooth_width,
            outer_radius,
            bore_radius,
            clearance,
            phase_angle_deg,
            position,
            rotation_deg,
        } => FeatureOp::AddSpline {
            teeth: *teeth,
            length: length * k_from_m,
            is_internal: *is_internal,
            profile: profile.clone(),
            module: module.map(|m| m * k_from_m),
            major_radius: major_radius.map(|r| r * k_from_m),
            minor_radius: minor_radius.map(|r| r * k_from_m),
            pressure_angle_deg: *pressure_angle_deg,
            tooth_width: tooth_width.map(|w| w * k_from_m),
            outer_radius: outer_radius.map(|r| r * k_from_m),
            bore_radius: bore_radius.map(|r| r * k_from_m),
            clearance: clearance * k_from_m,
            phase_angle_deg: *phase_angle_deg,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddSpurGear {
            module,
            teeth,
            pressure_angle_deg,
            face_width,
            bore_radius,
            keyway_width,
            keyway_depth,
            hub_diameter,
            hub_length,
            position,
            rotation_deg,
        } => FeatureOp::AddSpurGear {
            module: module * k_from_m,
            teeth: *teeth,
            pressure_angle_deg: *pressure_angle_deg,
            face_width: face_width * k_from_m,
            bore_radius: bore_radius.map(|r| r * k_from_m),
            keyway_width: keyway_width.map(|w| w * k_from_m),
            keyway_depth: keyway_depth.map(|d| d * k_from_m),
            hub_diameter: hub_diameter.map(|d| d * k_from_m),
            hub_length: hub_length.map(|l| l * k_from_m),
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddRevolve {
            profile,
            angle_deg,
            segments,
            position,
            rotation_deg,
            operation,
        } => FeatureOp::AddRevolve {
            profile: profile
                .iter()
                .map(|pt| [pt[0] * k_from_m, pt[1] * k_from_m])
                .collect(),
            angle_deg: *angle_deg,
            segments: *segments,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
            operation: *operation,
        },
        FeatureOp::AddWheelRim {
            rim_diameter,
            rim_width,
            flange_diameter,
            hub_diameter,
            hub_bore_diameter,
            pcd_diameter,
            bolt_holes_count,
            bolt_hole_diameter,
            spokes_count,
            spoke_width,
            spoke_thickness,
            offset_et,
            position,
            rotation_deg,
        } => FeatureOp::AddWheelRim {
            rim_diameter: rim_diameter * k_from_m,
            rim_width: rim_width * k_from_m,
            flange_diameter: flange_diameter.map(|v| v * k_from_m),
            hub_diameter: hub_diameter.map(|v| v * k_from_m),
            hub_bore_diameter: hub_bore_diameter.map(|v| v * k_from_m),
            pcd_diameter: pcd_diameter.map(|v| v * k_from_m),
            bolt_holes_count: *bolt_holes_count,
            bolt_hole_diameter: bolt_hole_diameter.map(|v| v * k_from_m),
            spokes_count: *spokes_count,
            spoke_width: spoke_width.map(|v| v * k_from_m),
            spoke_thickness: spoke_thickness.map(|v| v * k_from_m),
            offset_et: offset_et.map(|v| v * k_from_m),
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddHelix {
            helix_radius,
            wire_radius,
            pitch,
            height,
            starts,
            is_right_hand,
            position,
            rotation_deg,
        } => FeatureOp::AddHelix {
            helix_radius: helix_radius * k_from_m,
            wire_radius: wire_radius * k_from_m,
            pitch: pitch * k_from_m,
            height: height * k_from_m,
            starts: *starts,
            is_right_hand: *is_right_hand,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::CutHelicalGroove {
            helix_radius,
            groove_radius,
            pitch,
            height,
            start_z,
            starts,
            is_right_hand,
            profile_type,
        } => FeatureOp::CutHelicalGroove {
            helix_radius: helix_radius * k_from_m,
            groove_radius: groove_radius * k_from_m,
            pitch: pitch * k_from_m,
            height: height * k_from_m,
            start_z: start_z * k_from_m,
            starts: *starts,
            is_right_hand: *is_right_hand,
            profile_type: profile_type.clone(),
        },
        FeatureOp::CutMetricThread {
            nominal_diameter,
            pitch,
            height,
            start_z,
            is_internal,
            is_right_hand,
            clearance,
            lead_in_chamfer,
            lead_out_chamfer,
        } => FeatureOp::CutMetricThread {
            nominal_diameter: nominal_diameter * k_from_m,
            pitch: pitch * k_from_m,
            height: height * k_from_m,
            start_z: start_z * k_from_m,
            is_internal: *is_internal,
            is_right_hand: *is_right_hand,
            clearance: clearance * k_from_m,
            lead_in_chamfer: lead_in_chamfer.map(|c| c * k_from_m),
            lead_out_chamfer: lead_out_chamfer.map(|c| c * k_from_m),
        },
        FeatureOp::BooleanDifferenceMesh { tool_mesh } => FeatureOp::BooleanDifferenceMesh {
            tool_mesh: scale_mesh_from_meters(tool_mesh, k_from_m),
        },
        FeatureOp::BooleanUnionMesh { tool_mesh } => FeatureOp::BooleanUnionMesh {
            tool_mesh: scale_mesh_from_meters(tool_mesh, k_from_m),
        },
        FeatureOp::BooleanIntersectionMesh { tool_mesh } => FeatureOp::BooleanIntersectionMesh {
            tool_mesh: scale_mesh_from_meters(tool_mesh, k_from_m),
        },
        FeatureOp::ImportedMesh { mesh } => FeatureOp::ImportedMesh {
            mesh: scale_mesh_from_meters(mesh, k_from_m),
        },
        FeatureOp::CutHole {
            center,
            normal,
            radius,
            depth,
            keyway_width,
            keyway_depth,
        } => FeatureOp::CutHole {
            center: scale_vec3(*center, k_from_m),
            normal: *normal,
            radius: radius * k_from_m,
            depth: depth * k_from_m,
            keyway_width: keyway_width.map(|w| w * k_from_m),
            keyway_depth: keyway_depth.map(|d| d * k_from_m),
        },
        FeatureOp::AddSculptClaySphere {
            radius,
            subdivisions,
            position,
            rotation_deg,
        } => FeatureOp::AddSculptClaySphere {
            radius: radius * k_from_m,
            subdivisions: *subdivisions,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddSculptBustBlank {
            scale,
            subdivisions,
            include_shoulders,
            position,
            rotation_deg,
        } => FeatureOp::AddSculptBustBlank {
            scale: scale * k_from_m,
            subdivisions: *subdivisions,
            include_shoulders: *include_shoulders,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::AddCurveTube {
            points,
            radii,
            radius,
            radius_end,
            profile_flatten,
            segments,
            cap_style,
            position,
            rotation_deg,
        } => FeatureOp::AddCurveTube {
            points: points.iter().map(|p| scale_vec3(*p, k_from_m)).collect(),
            radii: radii.iter().map(|r| r * k_from_m).collect(),
            radius: radius * k_from_m,
            radius_end: radius_end.map(|r| r * k_from_m),
            profile_flatten: *profile_flatten,
            segments: *segments,
            cap_style: *cap_style,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::SubdivideMesh {
            iterations,
            smooth_factor,
        } => FeatureOp::SubdivideMesh {
            iterations: *iterations,
            smooth_factor: *smooth_factor,
        },
        FeatureOp::RemeshMesh {
            voxel_size,
            smooth_iterations,
            reproject_strength,
        } => FeatureOp::RemeshMesh {
            voxel_size: voxel_size * k_from_m,
            smooth_iterations: *smooth_iterations,
            reproject_strength: *reproject_strength,
        },
        FeatureOp::SculptStroke {
            brush,
            radius,
            strength,
            invert,
            falloff,
            symmetry_x,
            symmetry_y,
            symmetry_z,
            radial_count,
            auto_subdivide,
            dyntopo_enabled,
            dyntopo_mode,
            dyntopo_detail_ratio,
            dyntopo_constant_detail_m,
            dyntopo_split_factor,
            dyntopo_collapse_factor,
            points,
            masks,
        } => FeatureOp::SculptStroke {
            brush: *brush,
            radius: radius * k_from_m,
            strength: *strength,
            invert: *invert,
            falloff: *falloff,
            symmetry_x: *symmetry_x,
            symmetry_y: *symmetry_y,
            symmetry_z: *symmetry_z,
            radial_count: *radial_count,
            auto_subdivide: *auto_subdivide,
            dyntopo_enabled: *dyntopo_enabled,
            dyntopo_mode: *dyntopo_mode,
            dyntopo_detail_ratio: *dyntopo_detail_ratio,
            dyntopo_constant_detail_m: dyntopo_constant_detail_m * k_from_m,
            dyntopo_split_factor: *dyntopo_split_factor,
            dyntopo_collapse_factor: *dyntopo_collapse_factor,
            points: points
                .iter()
                .map(|pt| SculptStrokePoint {
                    position: scale_vec3(pt.position, k_from_m),
                    normal: pt.normal,
                    delta: pt.delta.map(|d| scale_vec3(d, k_from_m)),
                })
                .collect(),
            masks: masks
                .iter()
                .map(|m| match m {
                    SculptMaskShape::Sphere {
                        center,
                        radius,
                        feather,
                        invert,
                    } => SculptMaskShape::Sphere {
                        center: scale_vec3(*center, k_from_m),
                        radius: radius * k_from_m,
                        feather: feather * k_from_m,
                        invert: *invert,
                    },
                    SculptMaskShape::Box {
                        min,
                        max,
                        feather,
                        invert,
                    } => SculptMaskShape::Box {
                        min: scale_vec3(*min, k_from_m),
                        max: scale_vec3(*max, k_from_m),
                        feather: feather * k_from_m,
                        invert: *invert,
                    },
                })
                .collect(),
        },
        FeatureOp::Transform {
            translation,
            rotation_deg,
            scale,
        } => FeatureOp::Transform {
            translation: scale_vec3(*translation, k_from_m),
            rotation_deg: *rotation_deg,
            scale: *scale,
        },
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
        } => FeatureOp::ExtrudeSketch {
            profile: profile
                .iter()
                .map(|pt| [pt[0] * k_from_m, pt[1] * k_from_m])
                .collect(),
            segments: segments.iter().map(|s| s.scaled(k_from_m)).collect(),
            holes: holes
                .iter()
                .map(|loop_pts| {
                    loop_pts
                        .iter()
                        .map(|pt| [pt[0] * k_from_m, pt[1] * k_from_m])
                        .collect()
                })
                .collect(),
            hole_segments: hole_segments
                .iter()
                .map(|seg_loop| seg_loop.iter().map(|s| s.scaled(k_from_m)).collect())
                .collect(),
            depth: depth * k_from_m,
            plane: plane.scaled(k_from_m),
            corner_fillet_radius: corner_fillet_radius * k_from_m,
            vertex_fillets: vertex_fillets
                .iter()
                .map(|vf| mcp_cad_core::VertexFillet {
                    vertex_index: vf.vertex_index,
                    radius: vf.radius * k_from_m,
                })
                .collect(),
            centered: *centered,
            position: position.map(|p| scale_vec3(p, k_from_m)),
            rotation_deg: *rotation_deg,
            operation: *operation,
            draft_angle_deg: *draft_angle_deg,
            twist_deg: *twist_deg,
            through_all: *through_all,
        },
        FeatureOp::LinearPattern {
            direction,
            count,
            spacing,
            direction_2,
            count_2,
            spacing_2,
            feature_id,
        } => FeatureOp::LinearPattern {
            direction: *direction,
            count: *count,
            spacing: spacing * k_from_m,
            direction_2: *direction_2,
            count_2: *count_2,
            spacing_2: spacing_2.map(|s| s * k_from_m),
            feature_id: *feature_id,
        },
        FeatureOp::CircularPattern {
            axis_origin,
            axis_direction,
            count,
            total_angle_deg,
            feature_id,
        } => FeatureOp::CircularPattern {
            axis_origin: scale_vec3(*axis_origin, k_from_m),
            axis_direction: *axis_direction,
            count: *count,
            total_angle_deg: *total_angle_deg,
            feature_id: *feature_id,
        },
        FeatureOp::Mirror {
            plane_origin,
            plane_normal,
            keep_original,
        } => FeatureOp::Mirror {
            plane_origin: scale_vec3(*plane_origin, k_from_m),
            plane_normal: *plane_normal,
            keep_original: *keep_original,
        },
        FeatureOp::FilletEdges {
            face_a,
            face_b,
            radius,
            radius_end,
            radius_points,
            segments,
        } => FeatureOp::FilletEdges {
            face_a: face_a.clone(),
            face_b: face_b.clone(),
            radius: radius * k_from_m,
            radius_end: radius_end.map(|r| r * k_from_m),
            radius_points: radius_points
                .iter()
                .map(|&[s, r]| [s, r * k_from_m])
                .collect(),
            segments: *segments,
        },
        FeatureOp::ChamferEdges {
            face_a,
            face_b,
            distance,
        } => FeatureOp::ChamferEdges {
            face_a: face_a.clone(),
            face_b: face_b.clone(),
            distance: distance * k_from_m,
        },
        FeatureOp::ShellPart {
            open_faces,
            wall_thickness,
        } => FeatureOp::ShellPart {
            open_faces: open_faces.clone(),
            wall_thickness: wall_thickness * k_from_m,
        },
        FeatureOp::Loft {
            params,
            operation,
            position,
            rotation_deg,
        } => {
            let mut p = params.clone();
            p.wall_thickness *= k_from_m;
            for sec in &mut p.sections {
                for pt in &mut sec.profile {
                    *pt = [pt[0] * k_from_m, pt[1] * k_from_m];
                }
                sec.segments = sec.segments.iter().map(|s| s.scaled(k_from_m)).collect();
                for h in &mut sec.holes {
                    for pt in h {
                        *pt = [pt[0] * k_from_m, pt[1] * k_from_m];
                    }
                }
                sec.hole_segments = sec
                    .hole_segments
                    .iter()
                    .map(|hs| hs.iter().map(|s| s.scaled(k_from_m)).collect())
                    .collect();
                sec.plane = sec.plane.scaled(k_from_m);
                sec.corner_fillet_radius *= k_from_m;
                for vf in &mut sec.vertex_fillets {
                    vf.radius *= k_from_m;
                }
                sec.pivot = sec.pivot.map(|pv| [pv[0] * k_from_m, pv[1] * k_from_m]);
            }
            for gc in &mut p.guide_curves {
                for pt in gc {
                    *pt = scale_vec3(*pt, k_from_m);
                }
            }
            FeatureOp::Loft {
                params: p,
                operation: *operation,
                position: position.map(|v| scale_vec3(v, k_from_m)),
                rotation_deg: *rotation_deg,
            }
        }
        FeatureOp::Sweep {
            params,
            operation,
            position,
            rotation_deg,
        } => {
            let mut p = params.clone();
            for pt in &mut p.profile {
                *pt = [pt[0] * k_from_m, pt[1] * k_from_m];
            }
            p.segments = p.segments.iter().map(|s| s.scaled(k_from_m)).collect();
            for h in &mut p.holes {
                for pt in h {
                    *pt = [pt[0] * k_from_m, pt[1] * k_from_m];
                }
            }
            p.hole_segments = p
                .hole_segments
                .iter()
                .map(|hs| hs.iter().map(|s| s.scaled(k_from_m)).collect())
                .collect();
            p.corner_fillet_radius *= k_from_m;
            for vf in &mut p.vertex_fillets {
                vf.radius *= k_from_m;
            }
            match &mut p.path {
                mcp_cad_core::SweepPath::Polyline { points }
                | mcp_cad_core::SweepPath::Spline { points } => {
                    for pt in points {
                        *pt = scale_vec3(*pt, k_from_m);
                    }
                }
                mcp_cad_core::SweepPath::Helix {
                    radius,
                    pitch,
                    center,
                    ..
                } => {
                    *radius *= k_from_m;
                    *pitch *= k_from_m;
                    *center = scale_vec3(*center, k_from_m);
                }
            }
            FeatureOp::Sweep {
                params: p,
                operation: *operation,
                position: position.map(|v| scale_vec3(v, k_from_m)),
                rotation_deg: *rotation_deg,
            }
        }
        FeatureOp::ThickenSurface {
            points_grid,
            thickness,
            thickness_grid,
            symmetric,
            operation,
            position,
            rotation_deg,
        } => FeatureOp::ThickenSurface {
            points_grid: points_grid
                .iter()
                .map(|r| r.iter().map(|&p| scale_vec3(p, k_from_m)).collect())
                .collect(),
            thickness: thickness * k_from_m,
            thickness_grid: thickness_grid.as_ref().map(|g| {
                g.iter()
                    .map(|r| r.iter().map(|&t| t * k_from_m).collect())
                    .collect()
            }),
            symmetric: *symmetric,
            operation: *operation,
            position: position.map(|v| scale_vec3(v, k_from_m)),
            rotation_deg: *rotation_deg,
        },
        FeatureOp::DraftFaces {
            face_selectors,
            angle_deg,
            neutral_origin,
            pull_direction,
        } => FeatureOp::DraftFaces {
            face_selectors: face_selectors.clone(),
            angle_deg: *angle_deg,
            neutral_origin: scale_vec3(*neutral_origin, k_from_m),
            pull_direction: *pull_direction,
        },
        FeatureOp::AddRib {
            path_2d,
            plane,
            thickness,
            depth,
            draft_angle_deg,
            centered,
        } => FeatureOp::AddRib {
            path_2d: path_2d
                .iter()
                .map(|&p| [p[0] * k_from_m, p[1] * k_from_m])
                .collect(),
            plane: plane.scaled(k_from_m),
            thickness: thickness * k_from_m,
            depth: depth * k_from_m,
            draft_angle_deg: *draft_angle_deg,
            centered: *centered,
        },
        FeatureOp::SplitBody {
            plane_origin,
            plane_normal,
            keep,
        } => FeatureOp::SplitBody {
            plane_origin: scale_vec3(*plane_origin, k_from_m),
            plane_normal: *plane_normal,
            keep: *keep,
        },
        FeatureOp::PrimitiveBoolean { inner, operation } => FeatureOp::PrimitiveBoolean {
            inner: Box::new(scale_feature_op_from_meters(inner, k_from_m)),
            operation: *operation,
        },
    }
}

/// Formats a `Part` summary in the active `LengthUnit` while preserving SI `volume_m3` and `mass_kg`.
pub(crate) fn part_summary_in_unit(part: &Part, unit: LengthUnit) -> Value {
    let s = part.summary();
    let aabb = part.bounding_box();
    let k_from_m = unit.from_meters_factor();
    let k_vol = k_from_m.powi(3);
    let effective_color = super::export_ops::part_effective_color_hex(part);
    json!({
        "id": s.id,
        "part_id": s.id,
        "name": s.name,
        "material_name": s.material_name,
        "material": s.material_name,
        "color": part.color,
        "effective_color": effective_color,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
        },
        "bounding_box_dimensions": scale_vec3(s.bounding_box_dimensions, k_from_m),
        "bounding_box_dimensions_m": s.bounding_box_dimensions,
        "volume_m3": s.volume,
        "volume": s.volume * k_vol,
        "mass": s.mass,
        "mass_kg": s.mass,
        "triangle_count": s.triangle_count,
        "triangles_count": s.triangle_count,
        "features_count": part.dag.nodes.len(),
        "is_fixed": s.is_fixed,
        "revision": part.revision,
        "length_unit": unit.as_str(),
    })
}

/// 29. `set_units`: Sets the active session linear unit (`"mm"` or `"m"`).
pub fn set_units(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let raw_unit = args
        .get("length_unit")
        .filter(|v| !v.is_null())
        .or_else(|| args.get("unit").filter(|v| !v.is_null()));
    let unit_str = match raw_unit {
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'length_unit' ('mm' or 'm')".to_string(),
            ));
        }
        Some(Value::String(s)) => s.as_str(),
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Invalid 'length_unit': must be a string ('mm' or 'm')".to_string(),
            ));
        }
    };

    let prev_unit = state.length_unit;
    let unit = LengthUnit::parse(unit_str)?;
    state.length_unit = unit;

    Ok(json!({
        "status": "units_updated",
        "previous_length_unit": prev_unit.as_str(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// 1. `create_part`: Creates a new empty part with assigned material.
pub fn create_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let raw_name = args
        .get("name")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'name'".to_string()))?;

    let name = raw_name.trim();
    if name.is_empty() {
        return Err(ServerError::InvalidArgument(
            "Argument 'name' cannot be empty".to_string(),
        ));
    }

    let material_name = args
        .get("material")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'material'".to_string()))?;

    let material = state
        .materials
        .get(material_name)
        .cloned()
        .ok_or_else(|| {
            let available: Vec<_> = state.materials.list().into_iter().map(|m| m.name.as_str()).collect();
            ServerError::InvalidArgument(format!(
                "Material '{}' not found in registry. Available presets: {}",
                material_name,
                available.join(", ")
            ))
        })?;

    let part_id = resolve_optional_part_id(args)?;

    if state.parts.contains_key(&part_id) {
        return Err(ServerError::InvalidArgument(format!("Part with id '{}' already exists", part_id)));
    }

    let is_fixed = parse_opt_bool_strict(args, "is_fixed")?.unwrap_or(false);
    let color = parse_optional_color_arg(args)?.flatten();
    let collider_type = match parse_opt_str_strict(args, "collider_type")? {
        Some(raw) => mcp_cad_core::part::parse_collider_type_name(raw)
            .map_err(|e| ServerError::InvalidArgument(e.to_string()))?,
        None => None,
    };
    let mut part = Part::new(&part_id, name, material);
    part.is_fixed = is_fixed;
    part.color = color.clone();
    part.collider_type = collider_type.clone();
    let effective_color = super::export_ops::part_effective_color_hex(&part);

    state.parts.insert(part_id.clone(), part);
    let unit = state.length_unit;

    Ok(json!({
        "part_id": part_id,
        "is_fixed": is_fixed,
        "color": color,
        "effective_color": effective_color,
        "collider_type": collider_type.as_deref().unwrap_or("auto"),
        "revision": 0,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// 2. `list_parts`: Returns summary metadata of all active parts in the engine.
pub fn list_parts(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let unit = state.resolve_length_unit(args)?;
    let mut sorted_parts: Vec<&Part> = state.parts.values().collect();
    sorted_parts.sort_by(|a, b| a.id.cmp(&b.id));
    let summaries: Vec<Value> = sorted_parts
        .into_iter()
        .map(|p| part_summary_in_unit(p, unit))
        .collect();
    Ok(json!({
        "parts_count": summaries.len(),
        "parts": summaries,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// 3. `delete_part`: Deletes a part from state, physics world, and analysis caches.
pub fn delete_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    if part_id.eq_ignore_ascii_case("ground") || part_id.eq_ignore_ascii_case("world") {
        return Err(ServerError::InvalidArgument(format!(
            "Cannot delete reserved static anchor '{part_id}'"
        )));
    }

    if state.parts.remove(part_id).is_none() {
        return Err(ServerError::PartNotFound(part_id.to_string()));
    }

    let _ = state.physics_world.remove_part(part_id);
    state.fea.remove_part(part_id);
    state.requirements.part_requirements.remove(part_id);
    state.requirements.part_auto_check.remove(part_id);
    let safe_id = crate::live_sync::sanitize_part_id(part_id);
    state.live_sync.exported_part_revisions.remove(&safe_id);
    state.live_sync.exported_fea_signatures.remove(&safe_id);

    let mut resp = json!({
        "status": "deleted",
        "part_id": part_id,
        "deleted_part_id": part_id
    });
    super::requirements::attach_auto_check_if_enabled(state, None, &mut resp);
    Ok(resp)
}

/// Updates metadata (`name`, `material`, `is_fixed`) of an existing part, bumping revision on material change.
pub fn update_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_part_id(args)?.to_string();

    let new_name = match parse_opt_str_strict(args, "name")? {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'name' cannot be empty".to_string(),
                ));
            }
            Some(trimmed.to_string())
        }
        None => None,
    };

    let new_material = match parse_opt_str_strict(args, "material")? {
        Some(raw_mat) => {
            let mat_name = raw_mat.trim();
            if mat_name.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'material': cannot be empty".to_string(),
                ));
            }
            let mat = state.materials.get(mat_name).cloned().ok_or_else(|| {
                let available: Vec<_> = state
                    .materials
                    .list()
                    .into_iter()
                    .map(|m| m.name.as_str())
                    .collect();
                ServerError::InvalidArgument(format!(
                    "Material '{}' not found in registry. Available presets: {}",
                    mat_name,
                    available.join(", ")
                ))
            })?;
            Some(mat)
        }
        None => None,
    };

    let new_is_fixed = parse_opt_bool_strict(args, "is_fixed")?;
    let new_color = parse_optional_color_arg(args)?;
    let new_collider_type: Option<Option<String>> = match args.get("collider_type") {
        None => None,
        Some(Value::Null) => Some(None),
        Some(v) => {
            let raw = v.as_str().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'collider_type': must be a string".to_string())
            })?;
            let parsed = mcp_cad_core::part::parse_collider_type_name(raw)
                .map_err(|e| ServerError::InvalidArgument(e.to_string()))?;
            Some(parsed)
        }
    };

    if new_name.is_none()
        && new_material.is_none()
        && new_is_fixed.is_none()
        && new_color.is_none()
        && new_collider_type.is_none()
    {
        return Err(ServerError::InvalidArgument(
            "At least one of 'name', 'material', 'is_fixed', 'color', or 'collider_type' must be provided"
                .to_string(),
        ));
    }

    let unit = state.resolve_length_unit(args)?;

    let (
        updated_name,
        updated_material_name,
        updated_is_fixed,
        updated_color,
        updated_collider_type,
        effective_color,
        mass_kg,
        volume_m3,
        part_rev,
        physics_resync,
    ) = {
        let part = state
            .parts
            .get_mut(&part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;

        let material_changed = new_material.as_ref().is_some_and(|m| m != &part.material);
        let is_fixed_changed = new_is_fixed.is_some_and(|f| f != part.is_fixed);
        let collider_changed = new_collider_type
            .as_ref()
            .is_some_and(|c| c != &part.collider_type);

        if let Some(name) = new_name {
            part.name = name;
        }
        if let Some(mat) = new_material {
            if material_changed {
                part.material = mat;
                part.bump_revision();
            }
        }
        if let Some(fixed) = new_is_fixed {
            part.is_fixed = fixed;
        }
        if let Some(col_opt) = new_color {
            part.color = col_opt;
        }
        if let Some(ct_opt) = new_collider_type {
            part.collider_type = ct_opt;
        }

        let summary = part.summary();
        (
            part.name.clone(),
            part.material.name.clone(),
            part.is_fixed,
            part.color.clone(),
            part.collider_type.clone(),
            super::export_ops::part_effective_color_hex(part),
            summary.mass,
            summary.volume,
            part.revision,
            (material_changed || is_fixed_changed || collider_changed)
                && !part.mesh.vertices.is_empty(),
        )
    };

    if physics_resync {
        if let Some(part) = state.parts.get(&part_id) {
            let _ = state.physics_world.update_part_collider(part);
        }
    }
    send_gui_scene_colored(state);

    let fea_status = state
        .fea
        .report_with_revision(&part_id)
        .map(|(_, fea_rev)| if fea_rev == part_rev { "FRESH" } else { "STALE" });

    let mut resp = json!({
        "part_id": part_id,
        "name": updated_name,
        "material": updated_material_name,
        "is_fixed": updated_is_fixed,
        "color": updated_color,
        "effective_color": effective_color,
        "collider_type": updated_collider_type.as_deref().unwrap_or("auto"),
        "mass_kg": mass_kg,
        "volume_m3": volume_m3,
        "revision": part_rev,
        "status": "updated",
        "fea_status": fea_status,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// Deeply clones an existing part with optional new ID, name, spatial transform, fixed flag, and requirements.
pub fn clone_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let source_part_id = match parse_opt_str_strict(args, "source_part_id")? {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'source_part_id' cannot be empty".to_string(),
                ));
            }
            trimmed.to_string()
        }
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'source_part_id'".to_string(),
            ));
        }
    };

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();

    let new_part_id = match parse_opt_str_strict(args, "new_part_id")? {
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
            trimmed.to_string()
        }
        None => {
            let mut idx = 1usize;
            loop {
                let candidate = format!("{source_part_id}_copy_{idx}");
                if !state.parts.contains_key(&candidate) {
                    break candidate;
                }
                idx += 1;
            }
        }
    };

    let opt_name = match parse_opt_str_strict(args, "name")? {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'name' cannot be empty".to_string(),
                ));
            }
            Some(trimmed.to_string())
        }
        None => None,
    };

    let opt_translation_m = parse_opt_vec3_strict(args, "translation")?.map(|t| scale_vec3(t, k_to_m));
    let opt_rotation_deg = parse_opt_vec3_strict(args, "rotation_deg")?;
    let opt_is_fixed = parse_opt_bool_strict(args, "is_fixed")?;
    let opt_color = parse_optional_color_arg(args)?;
    let copy_requirements = parse_opt_bool_strict(args, "copy_requirements")?.unwrap_or(false);

    let source_part = state
        .parts
        .get(&source_part_id)
        .ok_or_else(|| ServerError::PartNotFound(source_part_id.clone()))?;

    let mut cloned = source_part.clone();
    cloned.id = new_part_id.clone();
    cloned.name = opt_name.unwrap_or_else(|| format!("{} (Copy)", source_part.name));
    if let Some(fixed) = opt_is_fixed {
        cloned.is_fixed = fixed;
    }
    if let Some(col_opt) = opt_color {
        cloned.color = col_opt;
    }

    if opt_translation_m.is_some() || opt_rotation_deg.is_some() {
        cloned.ensure_imported_mesh_in_dag();
        cloned.dag.add_feature(
            FeatureOp::Transform {
                translation: opt_translation_m.unwrap_or([0.0, 0.0, 0.0]),
                rotation_deg: opt_rotation_deg.unwrap_or([0.0, 0.0, 0.0]),
                scale: [1.0, 1.0, 1.0],
            },
            None,
        );
        cloned.rebuild().map_err(ServerError::Cad)?;
    }
    cloned.revision = 1;

    if !cloned.mesh.vertices.is_empty() {
        state
            .physics_world
            .add_part(&cloned, !cloned.is_fixed)
            .map_err(ServerError::Physics)?;
    }

    let has_mesh = !cloned.mesh.vertices.is_empty();
    let mut resp = part_summary_in_unit(&cloned, unit);
    if let Some(obj) = resp.as_object_mut() {
        let dims = cloned.bounding_box().dimensions();
        if let Some(bbox_obj) = obj.get_mut("bounding_box").and_then(|v| v.as_object_mut()) {
            bbox_obj.insert(
                "dimensions".to_string(),
                json!(scale_vec3(dims, unit.from_meters_factor())),
            );
        }
        obj.insert("source_part_id".to_string(), json!(source_part_id));
        obj.insert("status".to_string(), json!("cloned"));
        obj.insert("units".to_string(), unit.units_metadata());
    }

    state.parts.insert(new_part_id.clone(), cloned);

    if copy_requirements {
        if let Some(reqs) = state
            .requirements
            .part_requirements
            .get(&source_part_id)
            .cloned()
        {
            let cloned_reqs: Vec<_> = reqs
                .into_iter()
                .map(|mut r| {
                    if r.part_id.is_some() {
                        r.part_id = Some(new_part_id.clone());
                    }
                    r
                })
                .collect();
            state
                .requirements
                .part_requirements
                .insert(new_part_id.clone(), cloned_reqs);
        }
        if let Some(&auto_flag) = state.requirements.part_auto_check.get(&source_part_id) {
            state
                .requirements
                .part_auto_check
                .insert(new_part_id.clone(), auto_flag);
        }
    }

    if has_mesh {
        send_gui_scene_colored(state);
    }

    super::requirements::attach_auto_check_if_enabled(state, Some(&new_part_id), &mut resp);
    Ok(resp)
}

/// 4. `add_feature_primitive`: Adds a 3D solid primitive to a part's DAG.
pub fn add_feature_primitive(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let prim_type = args
        .get("primitive_type")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'primitive_type'".to_string()))?;

    let params = args
        .get("params")
        .or_else(|| args.get("parameters"))
        .unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();

    let position = parse_vec3(params, "position")
        .or_else(|| parse_vec3(args, "position"))
        .map(|p| scale_vec3(p, k_to_m));
    let rotation_deg = parse_vec3(params, "rotation_deg")
        .or_else(|| parse_vec3(params, "rotation_rpy_deg"))
        .or_else(|| parse_vec3(args, "rotation_deg"))
        .or_else(|| parse_vec3(args, "rotation_rpy_deg"));

    let mut extra_dims_m: Vec<f64> = Vec::new();
    let mut wheel_rim_diameter_m: Option<f64> = None;

    let operation = match parse_opt_str_strict(params, "operation")?
        .or(parse_opt_str_strict(args, "operation")?)
    {
        Some(op_str) => mcp_cad_core::SketchBooleanOp::from_str_ignore_case(op_str)
            .map_err(ServerError::Cad)?,
        None => mcp_cad_core::SketchBooleanOp::Add,
    };

    let op = match prim_type.to_lowercase().as_str() {
        "box" => {
            let width = params
                .get("width")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Box requires 'width'".to_string()))?
                * k_to_m;
            let height = params
                .get("height")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Box requires 'height'".to_string()))?
                * k_to_m;
            let depth = params
                .get("depth")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Box requires 'depth'".to_string()))?
                * k_to_m;
            extra_dims_m.extend_from_slice(&[width, height, depth]);
            FeatureOp::AddBox {
                width,
                height,
                depth,
                position,
                rotation_deg,
            }
        }
        "cylinder" => {
            let radius = params
                .get("radius")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Cylinder requires 'radius'".to_string()))?
                * k_to_m;
            let height = params
                .get("height")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Cylinder requires 'height'".to_string()))?
                * k_to_m;
            let segments = params
                .get("segments")
                .and_then(|v| v.as_u64())
                .unwrap_or(32) as usize;
            extra_dims_m.extend_from_slice(&[radius * 2.0, height]);
            FeatureOp::AddCylinder {
                radius,
                height,
                segments,
                position,
                rotation_deg,
            }
        }
        "sphere" => {
            let radius = params
                .get("radius")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Sphere requires 'radius'".to_string()))?
                * k_to_m;
            let sectors = params
                .get("sectors")
                .and_then(|v| v.as_u64())
                .unwrap_or(32) as usize;
            let stacks = params
                .get("stacks")
                .and_then(|v| v.as_u64())
                .unwrap_or(16) as usize;
            extra_dims_m.push(radius * 2.0);
            FeatureOp::AddSphere {
                radius,
                sectors,
                stacks,
                position,
                rotation_deg,
            }
        }
        "cone" => {
            let radius_bottom = params
                .get("radius_bottom")
                .or_else(|| params.get("radius"))
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Cone requires 'radius_bottom'".to_string()))?
                * k_to_m;
            let radius_top = params
                .get("radius_top")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0)
                * k_to_m;
            let height = params
                .get("height")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Cone requires 'height'".to_string()))?
                * k_to_m;
            let segments = params
                .get("segments")
                .and_then(|v| v.as_u64())
                .unwrap_or(32) as usize;
            extra_dims_m.extend_from_slice(&[radius_bottom * 2.0, height]);
            if radius_top > 0.0 {
                extra_dims_m.push(radius_top * 2.0);
            }
            FeatureOp::AddCone {
                radius_bottom,
                radius_top,
                height,
                segments,
                position,
                rotation_deg,
            }
        }
        "polygon_prism" => {
            let height = params
                .get("height")
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Polygon prism requires 'height'".to_string()))?
                * k_to_m;
            let sides = params
                .get("sides")
                .and_then(|v| v.as_u64())
                .unwrap_or(6) as usize;
            let width_across_flats = params
                .get("width_across_flats")
                .or_else(|| params.get("s"))
                .and_then(|v| v.as_f64())
                .map(|w| w * k_to_m);
            let radius = params
                .get("radius")
                .or_else(|| params.get("outer_radius"))
                .or_else(|| params.get("r"))
                .and_then(|v| v.as_f64())
                .map(|r| r * k_to_m);
            if width_across_flats.is_none() && radius.is_none() {
                return Err(ServerError::InvalidArgument(
                    "Polygon prism requires either 'width_across_flats' or 'radius' (or 'outer_radius')".to_string(),
                ));
            }
            let chamfer = params
                .get("chamfer")
                .or_else(|| params.get("chamfer_radius"))
                .and_then(|v| v.as_f64())
                .map(|c| c * k_to_m);
            extra_dims_m.push(height);
            if let Some(w) = width_across_flats {
                extra_dims_m.push(w);
            }
            if let Some(r) = radius {
                extra_dims_m.push(r * 2.0);
            }
            FeatureOp::AddPolygonPrism {
                sides,
                height,
                width_across_flats,
                radius,
                chamfer,
                position,
                rotation_deg,
            }
        }
        "spur_gear" => {
            if parse_opt_bool_strict(params, "is_internal")?.unwrap_or(false) {
                parse_internal_gear_feature_op(
                    params,
                    k_to_m,
                    None,
                    position,
                    rotation_deg,
                    &mut extra_dims_m,
                )?
            } else {
                parse_spur_gear_feature_op(
                    params,
                    k_to_m,
                    None,
                    position,
                    rotation_deg,
                    &mut extra_dims_m,
                )?
            }
        }
        "internal_gear" | "ring_gear" => parse_internal_gear_feature_op(
            params,
            k_to_m,
            None,
            position,
            rotation_deg,
            &mut extra_dims_m,
        )?,
        "spline" => parse_spline_feature_op(
            params,
            k_to_m,
            None,
            position,
            rotation_deg,
            &mut extra_dims_m,
        )?,
        "revolve" => {
            let profile_val = params
                .get("profile")
                .and_then(|v| v.as_array())
                .ok_or_else(|| ServerError::InvalidArgument("Revolve requires 'profile' array of [r, z] points".to_string()))?;

            let inner_radius_opt = params.get("inner_radius").and_then(|v| v.as_f64());

            if profile_val.len() < 3 && !(profile_val.len() == 2 && inner_radius_opt.is_some()) {
                return Err(ServerError::InvalidArgument(
                    "Revolve 'profile' must contain at least 3 [r, z] points (or 2 outer points when 'inner_radius' is specified)".to_string(),
                ));
            }

            let mut parsed_points = Vec::with_capacity(profile_val.len());
            for item in profile_val {
                let arr = item.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Each profile element must be [r, z]".to_string())
                })?;
                if arr.len() != 2 {
                    return Err(ServerError::InvalidArgument("Profile points must have 2 coordinates: [r, z]".to_string()));
                }
                let r = arr[0].as_f64().ok_or_else(|| ServerError::InvalidArgument("Invalid r coordinate in profile".to_string()))?;
                let z = arr[1].as_f64().ok_or_else(|| ServerError::InvalidArgument("Invalid z coordinate in profile".to_string()))?;
                if !r.is_finite() || !z.is_finite() {
                    return Err(ServerError::InvalidArgument("Profile coordinates [r, z] must be finite numbers".to_string()));
                }
                if r < -1e-9 {
                    return Err(ServerError::InvalidArgument(format!(
                        "Profile coordinate r ({r}) cannot be negative (crosses rotation axis)"
                    )));
                }
                parsed_points.push([r.max(0.0), z]);
            }

            let raw_profile = if parsed_points.len() == 2 {
                let inner_r = inner_radius_opt.unwrap();
                if !inner_r.is_finite() || inner_r < 0.0 {
                    return Err(ServerError::InvalidArgument(
                        "Revolve 'inner_radius' must be a finite non-negative number (>= 0)".to_string(),
                    ));
                }
                let [r0, z0] = parsed_points[0];
                let [r1, z1] = parsed_points[1];
                if r0 <= inner_r + 1e-9 || r1 <= inner_r + 1e-9 {
                    return Err(ServerError::InvalidArgument(format!(
                        "Revolve outer profile radii ({r0}, {r1}) must be strictly greater than 'inner_radius' ({inner_r})"
                    )));
                }
                if (z1 - z0).abs() <= 1e-9 {
                    return Err(ServerError::InvalidArgument(
                        "Revolve 2-point profile with 'inner_radius' requires distinct z coordinates (z0 != z1)".to_string(),
                    ));
                }
                vec![
                    [inner_r, z0],
                    [r0, z0],
                    [r1, z1],
                    [inner_r, z1],
                ]
            } else {
                parsed_points
            };

            // Reject self-intersecting 2D contour segments in the unscaled (r, z) plane
            let n_pts = raw_profile.len();
            let segments_intersect_2d = |a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]| -> bool {
                let ccw = |p1: [f64; 2], p2: [f64; 2], p3: [f64; 2]| -> f64 {
                    (p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0])
                };
                let d1 = ccw(a, b, c);
                let d2 = ccw(a, b, d);
                let d3 = ccw(c, d, a);
                let d4 = ccw(c, d, b);
                ((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9))
                    && ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9))
            };
            for i in 0..n_pts {
                let i_next = (i + 1) % n_pts;
                for j in (i + 2)..n_pts {
                    let j_next = (j + 1) % n_pts;
                    if i == 0 && j_next == 0 {
                        continue;
                    }
                    if segments_intersect_2d(raw_profile[i], raw_profile[i_next], raw_profile[j], raw_profile[j_next]) {
                        return Err(ServerError::InvalidArgument(
                            "Revolve 2D profile is self-intersecting in the (r, z) plane".to_string(),
                        ));
                    }
                }
            }

            let profile: Vec<[f64; 2]> = raw_profile
                .into_iter()
                .map(|[r, z]| [r * k_to_m, z * k_to_m])
                .collect();

            if let (Some(max_r), Some(min_z), Some(max_z)) = (
                profile.iter().map(|p| p[0]).reduce(f64::max),
                profile.iter().map(|p| p[1]).reduce(f64::min),
                profile.iter().map(|p| p[1]).reduce(f64::max),
            ) {
                extra_dims_m.push(max_r * 2.0);
                extra_dims_m.push((max_z - min_z).abs());
            }

            let angle_deg = params
                .get("angle_deg")
                .or_else(|| params.get("angle"))
                .and_then(|v| v.as_f64())
                .unwrap_or(360.0);

            if !angle_deg.is_finite() || angle_deg <= 0.0 || angle_deg > 360.0 {
                return Err(ServerError::InvalidArgument(format!(
                    "Revolve 'angle_deg' must be in (0, 360], got {angle_deg}"
                )));
            }

            let segments = params
                .get("segments")
                .and_then(|v| v.as_u64())
                .unwrap_or(32) as usize;

            if segments < 3 {
                return Err(ServerError::InvalidArgument(
                    "Revolve 'segments' must be >= 3".to_string(),
                ));
            }

            FeatureOp::AddRevolve {
                profile,
                angle_deg,
                segments,
                position,
                rotation_deg,
                operation,
            }
        }
        "wheel_rim" => {
            let rim_diameter = params
                .get("rim_diameter")
                .or_else(|| params.get("diameter"))
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Wheel rim requires 'rim_diameter'".to_string()))?
                * k_to_m;

            let rim_width = params
                .get("rim_width")
                .or_else(|| params.get("width"))
                .and_then(|v| v.as_f64())
                .ok_or_else(|| ServerError::InvalidArgument("Wheel rim requires 'rim_width'".to_string()))?
                * k_to_m;

            let flange_diameter = params
                .get("flange_diameter")
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let hub_diameter = params
                .get("hub_diameter")
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let hub_bore_diameter = params
                .get("hub_bore_diameter")
                .or_else(|| params.get("bore_diameter"))
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let pcd_diameter = params
                .get("pcd_diameter")
                .or_else(|| params.get("pcd"))
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let bolt_holes_count = params
                .get("bolt_holes_count")
                .or_else(|| params.get("bolts_count"))
                .or_else(|| params.get("bolts"))
                .and_then(|v| v.as_u64())
                .map(|b| b as usize);

            let bolt_hole_diameter = params
                .get("bolt_hole_diameter")
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let spokes_count = params
                .get("spokes_count")
                .or_else(|| params.get("spokes"))
                .and_then(|v| v.as_u64())
                .map(|s| s as usize);

            let spoke_width = params
                .get("spoke_width")
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let spoke_thickness = params
                .get("spoke_thickness")
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            let offset_et = params
                .get("offset_et")
                .or_else(|| params.get("et"))
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);

            wheel_rim_diameter_m = Some(rim_diameter);
            extra_dims_m.extend_from_slice(&[rim_diameter, rim_width]);

            FeatureOp::AddWheelRim {
                rim_diameter,
                rim_width,
                flange_diameter,
                hub_diameter,
                hub_bore_diameter,
                pcd_diameter,
                bolt_holes_count,
                bolt_hole_diameter,
                spokes_count,
                spoke_width,
                spoke_thickness,
                offset_et,
                position,
                rotation_deg,
            }
        }
        "helix" | "coil_spring" => {
            let helix_radius = params
                .get("helix_radius")
                .or_else(|| params.get("coil_radius"))
                .or_else(|| params.get("mean_radius"))
                .and_then(|v| v.as_f64())
                .or_else(|| {
                    params
                        .get("coil_diameter")
                        .or_else(|| params.get("mean_diameter"))
                        .and_then(|v| v.as_f64())
                        .map(|d| d * 0.5)
                })
                .ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "helix requires 'helix_radius' (or 'coil_radius' / 'mean_diameter' / 'coil_diameter')"
                            .to_string(),
                    )
                })?
                * k_to_m;

            let wire_radius = params
                .get("wire_radius")
                .or_else(|| params.get("tube_radius"))
                .or_else(|| params.get("groove_radius"))
                .or_else(|| params.get("radius"))
                .and_then(|v| v.as_f64())
                .or_else(|| {
                    params
                        .get("wire_diameter")
                        .or_else(|| params.get("tube_diameter"))
                        .and_then(|v| v.as_f64())
                        .map(|d| d * 0.5)
                })
                .ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "helix requires 'wire_radius' (or 'wire_diameter' / 'tube_radius')"
                            .to_string(),
                    )
                })?
                * k_to_m;

            let pitch_opt = params
                .get("pitch")
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);
            let height_opt = params
                .get("height")
                .or_else(|| params.get("free_length"))
                .and_then(|v| v.as_f64())
                .map(|v| v * k_to_m);
            let turns_opt = params
                .get("turns")
                .or_else(|| params.get("active_coils"))
                .and_then(|v| v.as_f64());

            let (pitch, height) = match (pitch_opt, height_opt, turns_opt) {
                (Some(p), Some(h), _) => (p, h),
                (Some(p), None, Some(t)) => {
                    if !t.is_finite() || t <= 0.0 {
                        return Err(ServerError::InvalidArgument(
                            "helix 'turns' must be positive and finite".to_string(),
                        ));
                    }
                    (p, p * t)
                }
                (None, Some(h), Some(t)) => {
                    if !t.is_finite() || t <= 0.0 {
                        return Err(ServerError::InvalidArgument(
                            "helix 'turns' must be positive and finite".to_string(),
                        ));
                    }
                    (h / t, h)
                }
                _ => {
                    return Err(ServerError::InvalidArgument(
                        "helix requires at least two of 'pitch', 'height' (or 'free_length'), and 'turns' (or 'active_coils')"
                            .to_string(),
                    ));
                }
            };

            let starts = params
                .get("starts")
                .and_then(|v| v.as_u64())
                .map(|s| (s as usize).max(1))
                .unwrap_or(1);

            let is_right_hand = params
                .get("is_right_hand")
                .and_then(|v| v.as_bool())
                .unwrap_or(true);

            extra_dims_m.extend_from_slice(&[helix_radius * 2.0, wire_radius * 2.0, pitch, height]);

            FeatureOp::AddHelix {
                helix_radius,
                wire_radius,
                pitch,
                height,
                starts,
                is_right_hand,
                position,
                rotation_deg,
            }
        }
        "sculpt_clay_sphere" => {
            let radius = if let Some(r_val) = params.get("radius") {
                let r = r_val
                    .as_f64()
                    .ok_or_else(|| ServerError::InvalidArgument("sculpt_clay_sphere 'radius' must be a number".to_string()))?;
                if !r.is_finite() || r <= 0.0 {
                    return Err(ServerError::InvalidArgument("sculpt_clay_sphere 'radius' must be positive".to_string()));
                }
                r * k_to_m
            } else if let Some(d_val) = params.get("diameter") {
                let d = d_val
                    .as_f64()
                    .ok_or_else(|| ServerError::InvalidArgument("sculpt_clay_sphere 'diameter' must be a number".to_string()))?;
                if !d.is_finite() || d <= 0.0 {
                    return Err(ServerError::InvalidArgument("sculpt_clay_sphere 'diameter' must be positive".to_string()));
                }
                0.5 * d * k_to_m
            } else {
                0.036
            };
            let subdivisions = params
                .get("subdivisions")
                .and_then(|v| v.as_u64())
                .map(|s| (s as usize).clamp(1, 6))
                .unwrap_or(4);
            extra_dims_m.push(radius * 2.0);
            FeatureOp::AddSculptClaySphere {
                radius,
                subdivisions,
                position,
                rotation_deg,
            }
        }
        "sculpt_bust_blank" => {
            let scale = if let Some(s_val) = params.get("scale").or_else(|| params.get("radius")) {
                let s = s_val
                    .as_f64()
                    .ok_or_else(|| ServerError::InvalidArgument("sculpt_bust_blank 'scale' must be a number".to_string()))?;
                if !s.is_finite() || s <= 0.0 {
                    return Err(ServerError::InvalidArgument("sculpt_bust_blank 'scale' must be positive".to_string()));
                }
                s * k_to_m
            } else {
                0.036
            };
            let subdivisions = params
                .get("subdivisions")
                .and_then(|v| v.as_u64())
                .map(|s| (s as usize).clamp(1, 6))
                .unwrap_or(4);
            let include_shoulders = match params.get("include_shoulders") {
                None | Some(Value::Null) => true,
                Some(v) => v.as_bool().ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "sculpt_bust_blank 'include_shoulders' must be a boolean".to_string(),
                    )
                })?,
            };
            extra_dims_m.push(scale * 2.0);
            FeatureOp::AddSculptBustBlank {
                scale,
                subdivisions,
                include_shoulders,
                position,
                rotation_deg,
            }
        }
        "curve_tube" | "hair_strand" => {
            let pts_val = params.get("points").ok_or_else(|| {
                ServerError::InvalidArgument(
                    "curve_tube requires 'points' as an array of at least 2 [x, y, z] coordinates"
                        .to_string(),
                )
            })?;
            let ctrl_pts = parse_curve_tube_points(pts_val, k_to_m)?;
            let radii: Vec<f64> = match params.get("radii") {
                None | Some(Value::Null) => Vec::new(),
                Some(v) => parse_curve_tube_radii(v, ctrl_pts.len(), k_to_m)?,
            };
            let radius = match parse_opt_f64_strict(params, "radius")? {
                Some(r) if r > 0.0 => r * k_to_m,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'radius' must be finite and > 0".to_string(),
                    ));
                }
                None => radii.first().copied().unwrap_or(0.008),
            };
            let radius_end = match parse_opt_f64_strict(params, "radius_end")? {
                Some(r) if r > 0.0 => Some(r * k_to_m),
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'radius_end' must be finite and > 0".to_string(),
                    ));
                }
                None => None,
            };
            let profile_flatten = match parse_opt_f64_strict(params, "profile_flatten")? {
                Some(f) if (0.15..=2.0).contains(&f) => f,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'profile_flatten' must be in [0.15, 2.0]".to_string(),
                    ));
                }
                None => 1.0,
            };
            let segments = match parse_opt_u64_strict(params, "segments")? {
                Some(s) if (6..=48).contains(&s) => s as usize,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'segments' must be an integer in 6..=48".to_string(),
                    ));
                }
                None => 14,
            };
            let cap_style = match parse_opt_str_strict(params, "cap_style")?
                .or(parse_opt_str_strict(args, "cap_style")?)
            {
                Some(s) => parse_curve_tube_cap_style(s)?,
                None => mcp_cad_core::CurveTubeCapStyle::Hemisphere,
            };
            extra_dims_m.push(radius * 2.0);
            FeatureOp::AddCurveTube {
                points: ctrl_pts,
                radii,
                radius,
                radius_end,
                profile_flatten,
                segments,
                cap_style,
                position,
                rotation_deg,
            }
        }
        other => {
            return Err(ServerError::InvalidArgument(format!(
                "Unknown primitive_type '{}'. Supported: box, cylinder, sphere, cone, polygon_prism, spur_gear, internal_gear (alias: ring_gear), spline, revolve, wheel_rim, helix (alias: coil_spring), sculpt_clay_sphere, sculpt_bust_blank, curve_tube (alias: hair_strand)",
                other
            )));
        }
    };

    let op = if operation != mcp_cad_core::SketchBooleanOp::Add
        && !matches!(op, FeatureOp::AddRevolve { .. })
    {
        FeatureOp::PrimitiveBoolean {
            inner: Box::new(op),
            operation,
        }
    } else {
        op
    };

    let k_from_m = unit.from_meters_factor();
    let (feature_id, aabb, volume_m3, mesh_clone, part_rev) = {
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
        let feature_id = part.dag.add_feature(op, None);
        if let Err(e) = part.rebuild_appended() {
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
        )
    };

    let warnings = if let Some(part) = state.parts.get(part_id) {
        state.check_scale_sanity(part, &extra_dims_m, wheel_rim_diameter_m, unit)
    } else {
        Vec::new()
    };

    state.send_gui_mesh(&mesh_clone);

    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "primitive_type": prim_type,
        "operation": operation.as_str(),
        "revision": part_rev,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

/// Computes the part's span in meters along `normal` (or fallback AABB diagonal) for `through: true` holes.
fn compute_through_hole_depth_m(
    mesh: &mcp_cad_core::TriangleMesh,
    center: [f64; 3],
    normal: [f64; 3],
    explicit_depth_m: Option<f64>,
) -> f64 {
    let norm_len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if mesh.vertices.is_empty() || norm_len <= 1e-12 {
        return explicit_depth_m.unwrap_or(0.1);
    }
    let ux = normal[0] / norm_len;
    let uy = normal[1] / norm_len;
    let uz = normal[2] / norm_len;

    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    for v in &mesh.vertices {
        let t = (v.position[0] - center[0]) * ux
            + (v.position[1] - center[1]) * uy
            + (v.position[2] - center[2]) * uz;
        if t < t_min {
            t_min = t;
        }
        if t > t_max {
            t_max = t;
        }
    }
    let span = (t_max - t_min).max(0.0);
    if span > 1e-9 {
        explicit_depth_m.map_or(span, |d| d.max(span))
    } else {
        explicit_depth_m.unwrap_or(0.1)
    }
}

/// 5. `cut_hole`: Cuts a cylindrical hole through the solid.
pub fn cut_hole(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let pos_val = params
        .get("position")
        .or_else(|| params.get("center"))
        .or_else(|| args.get("position"))
        .or_else(|| args.get("center"))
        .and_then(|v| v.as_array())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'position' [x, y, z]".to_string()))?;

    if pos_val.len() != 3 {
        return Err(ServerError::InvalidArgument("'position' must have 3 elements".to_string()));
    }
    let center = [
        pos_val[0].as_f64().unwrap_or(0.0) * k_to_m,
        pos_val[1].as_f64().unwrap_or(0.0) * k_to_m,
        pos_val[2].as_f64().unwrap_or(0.0) * k_to_m,
    ];

    let norm_val = params
        .get("normal")
        .or_else(|| params.get("direction"))
        .or_else(|| args.get("normal"))
        .or_else(|| args.get("direction"))
        .and_then(|v| v.as_array())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'normal' [nx, ny, nz]".to_string()))?;

    if norm_val.len() != 3 {
        return Err(ServerError::InvalidArgument("'normal' must have 3 elements".to_string()));
    }
    let normal = [
        norm_val[0].as_f64().unwrap_or(0.0),
        norm_val[1].as_f64().unwrap_or(0.0),
        norm_val[2].as_f64().unwrap_or(0.0),
    ];
    let norm_len_sq = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
    if !norm_len_sq.is_finite() || norm_len_sq <= 1e-18 {
        return Err(ServerError::InvalidArgument(
            "Argument 'normal' must be a non-zero 3D vector".to_string(),
        ));
    }

    let radius_raw = params
        .get("radius")
        .or_else(|| args.get("radius"))
        .and_then(|v| v.as_f64())
        .or_else(|| {
            params
                .get("diameter")
                .or_else(|| args.get("diameter"))
                .and_then(|v| v.as_f64())
                .map(|d| d * 0.5)
        })
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'radius'".to_string()))?;

    if !radius_raw.is_finite() || radius_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'radius' must be a positive number (> 0)".to_string(),
        ));
    }
    let radius = radius_raw * k_to_m;

    let through = params
        .get("through")
        .or_else(|| params.get("through_all"))
        .or_else(|| args.get("through"))
        .or_else(|| args.get("through_all"))
        .and_then(|v| v.as_bool())
        .unwrap_or(false);

    let explicit_depth_raw = params
        .get("depth")
        .or_else(|| args.get("depth"))
        .and_then(|v| v.as_f64());

    if let Some(d_raw) = explicit_depth_raw {
        if !d_raw.is_finite() || d_raw <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "Argument 'depth' must be a positive number (> 0)".to_string(),
            ));
        }
    } else if !through {
        return Err(ServerError::InvalidArgument(
            "Missing required argument 'depth' (or set 'through': true)".to_string(),
        ));
    }
    let explicit_depth_m = explicit_depth_raw.map(|d| d * k_to_m);

    let keyway_width = params
        .get("keyway_width")
        .or_else(|| args.get("keyway_width"))
        .and_then(|v| v.as_f64())
        .map(|w| w * k_to_m);
    let keyway_depth = params
        .get("keyway_depth")
        .or_else(|| args.get("keyway_depth"))
        .and_then(|v| v.as_f64())
        .map(|d| d * k_to_m);

    let (feature_id, aabb, volume_m3, mesh_clone, part_rev, depth) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        let depth = if through {
            compute_through_hole_depth_m(&part.mesh, center, normal, explicit_depth_m)
        } else {
            explicit_depth_m.unwrap()
        };

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;
        part.ensure_imported_mesh_in_dag();
        let feature_id = part.dag.add_feature(
            FeatureOp::CutHole {
                center,
                normal,
                radius,
                depth,
                keyway_width,
                keyway_depth,
            },
            None,
        );
        if let Err(e) = part.rebuild_appended() {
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
            depth,
        )
    };

    let warnings = if let Some(part) = state.parts.get(part_id) {
        state.check_scale_sanity(part, &[radius * 2.0, depth], None, unit)
    } else {
        Vec::new()
    };

    state.send_gui_mesh(&mesh_clone);

    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "depth": depth * k_from_m,
        "depth_m": depth,
        "through": through,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

const MODIFY_ENVELOPE_KEYS: &[&str] = &[
    "part_id",
    "feature_id",
    "length_unit",
    "params",
    "new_params",
    "parameters",
    "name",
];

/// Rejects unknown/unsupported keys in `modify_feature` `params` (ignoring envelope/meta keys).
fn reject_unknown_modify_keys(
    params: &Value,
    feat_name: &str,
    allowed: &[&str],
) -> Result<(), ServerError> {
    if let Some(obj) = params.as_object() {
        for key in obj.keys() {
            if MODIFY_ENVELOPE_KEYS.contains(&key.as_str()) || allowed.contains(&key.as_str()) {
                continue;
            }
            return Err(ServerError::InvalidArgument(format!(
                "Parameter '{key}' is not supported by modify_feature on '{feat_name}'. Supported keys: {}",
                allowed.join(", ")
            )));
        }
    }
    Ok(())
}

/// Wraps a primitive `FeatureOp` in `FeatureOp::PrimitiveBoolean` when `operation` is non-`Add`
/// and we are not already inside a `PrimitiveBoolean` delegation.
fn maybe_wrap_primitive_op(
    op: FeatureOp,
    params: &Value,
    from_primitive_boolean: bool,
) -> Result<FeatureOp, ServerError> {
    if from_primitive_boolean {
        return Ok(op);
    }
    let new_op = match parse_opt_str_strict(params, "operation")? {
        Some(op_str) => mcp_cad_core::SketchBooleanOp::from_str_ignore_case(op_str)
            .map_err(ServerError::Cad)?,
        None => mcp_cad_core::SketchBooleanOp::Add,
    };
    if new_op != mcp_cad_core::SketchBooleanOp::Add {
        Ok(FeatureOp::PrimitiveBoolean {
            inner: Box::new(op),
            operation: new_op,
        })
    } else {
        Ok(op)
    }
}

/// Builds an updated `FeatureOp` from `modify_feature` `params`.
fn build_updated_op(
    op: &FeatureOp,
    params: &Value,
    part_mesh: &mcp_cad_core::TriangleMesh,
    k_to_m: f64,
    extra_dims_m: &mut Vec<f64>,
    wheel_rim_diameter_m: &mut Option<f64>,
) -> Result<FeatureOp, ServerError> {
    build_updated_op_inner(
        op,
        params,
        part_mesh,
        k_to_m,
        extra_dims_m,
        wheel_rim_diameter_m,
        false,
    )
}

#[allow(clippy::too_many_arguments)]
fn build_updated_op_inner(
    op: &FeatureOp,
    params: &Value,
    part_mesh: &mcp_cad_core::TriangleMesh,
    k_to_m: f64,
    extra_dims_m: &mut Vec<f64>,
    wheel_rim_diameter_m: &mut Option<f64>,
    from_primitive_boolean: bool,
) -> Result<FeatureOp, ServerError> {
    let parse_pos = |current: Option<[f64; 3]>| -> Result<Option<[f64; 3]>, ServerError> {
        Ok(parse_opt_vec3_strict(params, "position")?
            .map(|p| scale_vec3(p, k_to_m))
            .or(current))
    };
    let parse_rot = |current: Option<[f64; 3]>| -> Result<Option<[f64; 3]>, ServerError> {
        Ok(parse_opt_vec3_strict(params, "rotation_deg")?
            .or(parse_opt_vec3_strict(params, "rotation_rpy_deg")?)
            .or(current))
    };

    let updated = match op {
        FeatureOp::AddBox { width, height, depth, position, rotation_deg } => {
            reject_unknown_modify_keys(
                params,
                "AddBox",
                &["width", "height", "depth", "position", "rotation_deg", "rotation_rpy_deg", "operation"],
            )?;
            let new_w = parse_opt_f64_strict(params, "width")?.map(|w| w * k_to_m).unwrap_or(*width);
            let new_h = parse_opt_f64_strict(params, "height")?.map(|h| h * k_to_m).unwrap_or(*height);
            let new_d = parse_opt_f64_strict(params, "depth")?.map(|d| d * k_to_m).unwrap_or(*depth);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            extra_dims_m.extend_from_slice(&[new_w, new_h, new_d]);
            maybe_wrap_primitive_op(
                FeatureOp::AddBox {
                    width: new_w,
                    height: new_h,
                    depth: new_d,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddCylinder { radius, height, segments, position, rotation_deg } => {
            reject_unknown_modify_keys(
                params,
                "AddCylinder",
                &["radius", "height", "segments", "position", "rotation_deg", "rotation_rpy_deg", "operation"],
            )?;
            let new_r = parse_opt_f64_strict(params, "radius")?.map(|r| r * k_to_m).unwrap_or(*radius);
            let new_h = parse_opt_f64_strict(params, "height")?.map(|h| h * k_to_m).unwrap_or(*height);
            let new_s = parse_opt_u64_strict(params, "segments")?.map(|s| s as usize).unwrap_or(*segments);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            extra_dims_m.extend_from_slice(&[new_r * 2.0, new_h]);
            maybe_wrap_primitive_op(
                FeatureOp::AddCylinder {
                    radius: new_r,
                    height: new_h,
                    segments: new_s,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddSphere { radius, sectors, stacks, position, rotation_deg } => {
            reject_unknown_modify_keys(
                params,
                "AddSphere",
                &["radius", "sectors", "stacks", "position", "rotation_deg", "rotation_rpy_deg", "operation"],
            )?;
            let new_r = parse_opt_f64_strict(params, "radius")?.map(|r| r * k_to_m).unwrap_or(*radius);
            let new_sec = parse_opt_u64_strict(params, "sectors")?.map(|s| s as usize).unwrap_or(*sectors);
            let new_stk = parse_opt_u64_strict(params, "stacks")?.map(|s| s as usize).unwrap_or(*stacks);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            extra_dims_m.push(new_r * 2.0);
            maybe_wrap_primitive_op(
                FeatureOp::AddSphere {
                    radius: new_r,
                    sectors: new_sec,
                    stacks: new_stk,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddCone { radius_bottom, radius_top, height, segments, position, rotation_deg } => {
            reject_unknown_modify_keys(
                params,
                "AddCone",
                &[
                    "radius_bottom",
                    "radius",
                    "radius_top",
                    "height",
                    "segments",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let new_rb = parse_opt_f64_aliases_strict(params, &["radius_bottom", "radius"])?
                .map(|r| r * k_to_m)
                .unwrap_or(*radius_bottom);
            let new_rt = parse_opt_f64_strict(params, "radius_top")?.map(|r| r * k_to_m).unwrap_or(*radius_top);
            let new_h = parse_opt_f64_strict(params, "height")?.map(|h| h * k_to_m).unwrap_or(*height);
            let new_s = parse_opt_u64_strict(params, "segments")?.map(|s| s as usize).unwrap_or(*segments);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            extra_dims_m.extend_from_slice(&[new_rb * 2.0, new_h]);
            if new_rt > 0.0 {
                extra_dims_m.push(new_rt * 2.0);
            }
            maybe_wrap_primitive_op(
                FeatureOp::AddCone {
                    radius_bottom: new_rb,
                    radius_top: new_rt,
                    height: new_h,
                    segments: new_s,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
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
            reject_unknown_modify_keys(
                params,
                "AddPolygonPrism",
                &[
                    "sides",
                    "height",
                    "width_across_flats",
                    "s",
                    "radius",
                    "outer_radius",
                    "r",
                    "chamfer",
                    "chamfer_radius",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let new_sides = parse_opt_u64_strict(params, "sides")?.map(|s| s as usize).unwrap_or(*sides);
            let new_h = parse_opt_f64_strict(params, "height")?.map(|h| h * k_to_m).unwrap_or(*height);
            let new_waf = parse_opt_f64_aliases_strict(params, &["width_across_flats", "s"])?
                .map(|w| w * k_to_m)
                .or(*width_across_flats);
            let new_r = parse_opt_f64_aliases_strict(params, &["radius", "outer_radius", "r"])?
                .map(|r| r * k_to_m)
                .or(*radius);
            let new_chamfer = parse_opt_f64_aliases_strict(params, &["chamfer", "chamfer_radius"])?
                .map(|c| c * k_to_m)
                .or(*chamfer);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            extra_dims_m.push(new_h);
            if let Some(w) = new_waf {
                extra_dims_m.push(w);
            }
            if let Some(r) = new_r {
                extra_dims_m.push(r * 2.0);
            }
            maybe_wrap_primitive_op(
                FeatureOp::AddPolygonPrism {
                    sides: new_sides,
                    height: new_h,
                    width_across_flats: new_waf,
                    radius: new_r,
                    chamfer: new_chamfer,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddInternalGear {
            module,
            teeth,
            pressure_angle_deg,
            face_width,
            outer_radius,
            backlash,
            profile_shift,
            phase_angle_deg,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddInternalGear",
                &[
                    "module",
                    "m",
                    "teeth",
                    "z",
                    "pressure_angle_deg",
                    "pressure_angle",
                    "face_width",
                    "width",
                    "b",
                    "outer_radius",
                    "rim_outer_radius",
                    "outer_diameter",
                    "rim_outer_diameter",
                    "rim_thickness",
                    "backlash",
                    "clearance",
                    "profile_shift",
                    "phase_angle_deg",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            let mut extra = Vec::new();
            parse_internal_gear_feature_op(
                params,
                k_to_m,
                Some((
                    *module,
                    *teeth,
                    *pressure_angle_deg,
                    *face_width,
                    *outer_radius,
                    *backlash,
                    *profile_shift,
                    *phase_angle_deg,
                )),
                pos,
                rot,
                &mut extra,
            )?
        }
        FeatureOp::AddSpline {
            teeth,
            length,
            is_internal,
            profile,
            module,
            major_radius,
            minor_radius,
            pressure_angle_deg,
            tooth_width,
            outer_radius,
            bore_radius,
            clearance,
            phase_angle_deg,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddSpline",
                &[
                    "teeth",
                    "splines",
                    "z",
                    "length",
                    "face_width",
                    "height",
                    "b",
                    "is_internal",
                    "profile",
                    "module",
                    "m",
                    "major_radius",
                    "major_diameter",
                    "minor_radius",
                    "minor_diameter",
                    "pressure_angle_deg",
                    "pressure_angle",
                    "tooth_width",
                    "outer_radius",
                    "outer_diameter",
                    "bore_radius",
                    "bore_diameter",
                    "clearance",
                    "backlash",
                    "phase_angle_deg",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            let mut extra = Vec::new();
            parse_spline_feature_op(
                params,
                k_to_m,
                Some((
                    *teeth,
                    *length,
                    *is_internal,
                    profile.clone(),
                    *module,
                    *major_radius,
                    *minor_radius,
                    *pressure_angle_deg,
                    *tooth_width,
                    *outer_radius,
                    *bore_radius,
                    *clearance,
                    *phase_angle_deg,
                )),
                pos,
                rot,
                &mut extra,
            )?
        }
        FeatureOp::AddSpurGear {
            module,
            teeth,
            pressure_angle_deg,
            face_width,
            bore_radius,
            keyway_width,
            keyway_depth,
            hub_diameter,
            hub_length,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddSpurGear",
                &[
                    "module",
                    "m",
                    "teeth",
                    "z",
                    "pressure_angle_deg",
                    "pressure_angle",
                    "face_width",
                    "width",
                    "b",
                    "bore_radius",
                    "bore_diameter",
                    "keyway_width",
                    "keyway_depth",
                    "hub_diameter",
                    "hub_length",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;

            let gear_op = parse_spur_gear_feature_op(
                params,
                k_to_m,
                Some(SpurGearDefaults {
                    module: *module,
                    teeth: *teeth,
                    pressure_angle_deg: *pressure_angle_deg,
                    face_width: *face_width,
                    bore_radius: *bore_radius,
                    keyway_width: *keyway_width,
                    keyway_depth: *keyway_depth,
                    hub_diameter: *hub_diameter,
                    hub_length: *hub_length,
                }),
                pos,
                rot,
                extra_dims_m,
            )?;
            maybe_wrap_primitive_op(gear_op, params, from_primitive_boolean)?
        }
        FeatureOp::AddRevolve { profile, angle_deg, segments, position, rotation_deg, operation } => {
            reject_unknown_modify_keys(
                params,
                "AddRevolve",
                &[
                    "profile",
                    "inner_radius",
                    "angle_deg",
                    "angle",
                    "segments",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let inner_r_opt = parse_opt_f64_strict(params, "inner_radius")?;
            let new_profile = if let Some(arr) = params.get("profile").and_then(|v| v.as_array()) {
                let mut p = Vec::with_capacity(arr.len());
                for item in arr {
                    let coords = item.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Each profile point must be a [r, z] array".to_string(),
                        )
                    })?;
                    if coords.len() != 2 {
                        return Err(ServerError::InvalidArgument(
                            "Each profile point must have 2 elements [r, z]".to_string(),
                        ));
                    }
                    let r = coords[0].as_f64().ok_or_else(|| {
                        ServerError::InvalidArgument("Profile 'r' must be a number".to_string())
                    })?;
                    let z = coords[1].as_f64().ok_or_else(|| {
                        ServerError::InvalidArgument("Profile 'z' must be a number".to_string())
                    })?;
                    if !r.is_finite() || !z.is_finite() || r < 0.0 {
                        return Err(ServerError::InvalidArgument(
                            "Profile 'r' must be finite and >= 0, and 'z' must be finite".to_string(),
                        ));
                    }
                    p.push([r * k_to_m, z * k_to_m]);
                }
                if p.len() == 2 {
                    if let Some(inner_r) = inner_r_opt {
                        let ir_m = inner_r * k_to_m;
                        if !ir_m.is_finite() || ir_m < 0.0 {
                            return Err(ServerError::InvalidArgument(
                                "Revolve 'inner_radius' must be >= 0".to_string(),
                            ));
                        }
                        if ir_m >= p[0][0] || ir_m >= p[1][0] {
                            return Err(ServerError::InvalidArgument(
                                "Revolve 'inner_radius' must be strictly less than outer profile radius".to_string(),
                            ));
                        }
                        if (p[1][1] - p[0][1]).abs() <= 1e-12 {
                            return Err(ServerError::InvalidArgument(
                                "Revolve 2-point profile with 'inner_radius' must span non-zero axial height".to_string(),
                            ));
                        }
                        vec![
                            [ir_m, p[0][1]],
                            p[0],
                            p[1],
                            [ir_m, p[1][1]],
                        ]
                    } else {
                        return Err(ServerError::InvalidArgument(
                            "Revolve 'profile' must contain at least 3 [r, z] points (or 2 outer points with 'inner_radius')".to_string(),
                        ));
                    }
                } else if p.len() >= 3 {
                    p
                } else {
                    return Err(ServerError::InvalidArgument(
                        "Revolve 'profile' must contain at least 3 [r, z] points".to_string(),
                    ));
                }
            } else if params.get("profile").is_some_and(|v| !v.is_null()) {
                return Err(ServerError::InvalidArgument(
                    "Revolve 'profile' must be an array of [r, z] points".to_string(),
                ));
            } else {
                profile.clone()
            };
            if let (Some(max_r), Some(min_z), Some(max_z)) = (
                new_profile.iter().map(|p| p[0]).reduce(f64::max),
                new_profile.iter().map(|p| p[1]).reduce(f64::min),
                new_profile.iter().map(|p| p[1]).reduce(f64::max),
            ) {
                extra_dims_m.push(max_r * 2.0);
                extra_dims_m.push((max_z - min_z).abs());
            }
            let new_angle = parse_opt_f64_aliases_strict(params, &["angle_deg", "angle"])?
                .unwrap_or(*angle_deg);
            let new_segs = parse_opt_u64_strict(params, "segments")?
                .map(|s| s as usize)
                .unwrap_or(*segments);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;
            let new_op_mode = match parse_opt_str_strict(params, "operation")? {
                Some(op_str) => mcp_cad_core::SketchBooleanOp::from_str_ignore_case(op_str)
                    .map_err(ServerError::Cad)?,
                None => *operation,
            };
            FeatureOp::AddRevolve {
                profile: new_profile,
                angle_deg: new_angle,
                segments: new_segs,
                position: pos,
                rotation_deg: rot,
                operation: new_op_mode,
            }
        }
        FeatureOp::AddWheelRim {
            rim_diameter,
            rim_width,
            flange_diameter,
            hub_diameter,
            hub_bore_diameter,
            pcd_diameter,
            bolt_holes_count,
            bolt_hole_diameter,
            spokes_count,
            spoke_width,
            spoke_thickness,
            offset_et,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddWheelRim",
                &[
                    "rim_diameter",
                    "diameter",
                    "rim_width",
                    "width",
                    "flange_diameter",
                    "hub_diameter",
                    "hub_bore_diameter",
                    "bore_diameter",
                    "pcd_diameter",
                    "pcd",
                    "bolt_holes_count",
                    "bolts_count",
                    "bolts",
                    "bolt_hole_diameter",
                    "spokes_count",
                    "spokes",
                    "spoke_width",
                    "spoke_thickness",
                    "offset_et",
                    "et",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let new_dia = parse_opt_f64_aliases_strict(params, &["rim_diameter", "diameter"])?
                .map(|v| v * k_to_m)
                .unwrap_or(*rim_diameter);
            let new_w = parse_opt_f64_aliases_strict(params, &["rim_width", "width"])?
                .map(|v| v * k_to_m)
                .unwrap_or(*rim_width);
            let new_flange = parse_opt_f64_strict(params, "flange_diameter")?.map(|v| v * k_to_m).or(*flange_diameter);
            let new_hub = parse_opt_f64_strict(params, "hub_diameter")?.map(|v| v * k_to_m).or(*hub_diameter);
            let new_bore = parse_opt_f64_aliases_strict(params, &["hub_bore_diameter", "bore_diameter"])?
                .map(|v| v * k_to_m)
                .or(*hub_bore_diameter);
            let new_pcd = parse_opt_f64_aliases_strict(params, &["pcd_diameter", "pcd"])?
                .map(|v| v * k_to_m)
                .or(*pcd_diameter);
            let new_bolts = parse_opt_u64_aliases_strict(params, &["bolt_holes_count", "bolts_count", "bolts"])?
                .map(|b| b as usize)
                .or(*bolt_holes_count);
            let new_bolt_d = parse_opt_f64_strict(params, "bolt_hole_diameter")?.map(|v| v * k_to_m).or(*bolt_hole_diameter);
            let new_spokes = parse_opt_u64_aliases_strict(params, &["spokes_count", "spokes"])?
                .map(|s| s as usize)
                .or(*spokes_count);
            let new_spoke_w = parse_opt_f64_strict(params, "spoke_width")?.map(|v| v * k_to_m).or(*spoke_width);
            let new_spoke_t = parse_opt_f64_strict(params, "spoke_thickness")?.map(|v| v * k_to_m).or(*spoke_thickness);
            let new_et = parse_opt_f64_aliases_strict(params, &["offset_et", "et"])?
                .map(|v| v * k_to_m)
                .or(*offset_et);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;

            *wheel_rim_diameter_m = Some(new_dia);
            extra_dims_m.extend_from_slice(&[new_dia, new_w]);

            maybe_wrap_primitive_op(
                FeatureOp::AddWheelRim {
                    rim_diameter: new_dia,
                    rim_width: new_w,
                    flange_diameter: new_flange,
                    hub_diameter: new_hub,
                    hub_bore_diameter: new_bore,
                    pcd_diameter: new_pcd,
                    bolt_holes_count: new_bolts,
                    bolt_hole_diameter: new_bolt_d,
                    spokes_count: new_spokes,
                    spoke_width: new_spoke_w,
                    spoke_thickness: new_spoke_t,
                    offset_et: new_et,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddHelix {
            helix_radius,
            wire_radius,
            pitch,
            height,
            starts,
            is_right_hand,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddHelix",
                &[
                    "helix_radius",
                    "coil_radius",
                    "mean_radius",
                    "coil_diameter",
                    "mean_diameter",
                    "wire_radius",
                    "tube_radius",
                    "groove_radius",
                    "radius",
                    "wire_diameter",
                    "tube_diameter",
                    "pitch",
                    "height",
                    "free_length",
                    "turns",
                    "active_coils",
                    "starts",
                    "is_right_hand",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let new_helix_r = parse_opt_f64_aliases_strict(params, &["helix_radius", "coil_radius", "mean_radius"])?
                .or_else(|| {
                    parse_opt_f64_aliases_strict(params, &["coil_diameter", "mean_diameter"])
                        .ok()
                        .flatten()
                        .map(|d| d * 0.5)
                })
                .map(|v| v * k_to_m)
                .unwrap_or(*helix_radius);
            let _ = parse_opt_f64_aliases_strict(params, &["coil_diameter", "mean_diameter"])?;
            let new_wire_r = parse_opt_f64_aliases_strict(params, &["wire_radius", "tube_radius", "groove_radius", "radius"])?
                .or_else(|| {
                    parse_opt_f64_aliases_strict(params, &["wire_diameter", "tube_diameter"])
                        .ok()
                        .flatten()
                        .map(|d| d * 0.5)
                })
                .map(|v| v * k_to_m)
                .unwrap_or(*wire_radius);
            let _ = parse_opt_f64_aliases_strict(params, &["wire_diameter", "tube_diameter"])?;

            let pitch_param = parse_opt_f64_strict(params, "pitch")?.map(|v| v * k_to_m);
            let height_param = parse_opt_f64_aliases_strict(params, &["height", "free_length"])?
                .map(|v| v * k_to_m);
            let turns_param = parse_opt_f64_aliases_strict(params, &["turns", "active_coils"])?;

            let (new_pitch, new_height) = match (pitch_param, height_param, turns_param) {
                (Some(p), Some(h), _) => (p, h),
                (Some(p), None, Some(t)) if t > 0.0 => (p, p * t),
                (None, Some(h), Some(t)) if t > 0.0 => (h / t, h),
                (None, None, Some(t)) if t > 0.0 => (*pitch, *pitch * t),
                (_, _, Some(_)) => {
                    return Err(ServerError::InvalidArgument(
                        "helix 'turns' must be positive and finite".to_string(),
                    ));
                }
                (p_opt, h_opt, None) => (p_opt.unwrap_or(*pitch), h_opt.unwrap_or(*height)),
            };

            let new_starts = parse_opt_u64_strict(params, "starts")?
                .map(|s| (s as usize).max(1))
                .unwrap_or(*starts);
            let new_rh = parse_opt_bool_strict(params, "is_right_hand")?.unwrap_or(*is_right_hand);
            let pos = parse_pos(*position)?;
            let rot = parse_rot(*rotation_deg)?;

            extra_dims_m.extend_from_slice(&[new_helix_r * 2.0, new_wire_r * 2.0, new_pitch, new_height]);

            maybe_wrap_primitive_op(
                FeatureOp::AddHelix {
                    helix_radius: new_helix_r,
                    wire_radius: new_wire_r,
                    pitch: new_pitch,
                    height: new_height,
                    starts: new_starts,
                    is_right_hand: new_rh,
                    position: pos,
                    rotation_deg: rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::CutHelicalGroove { helix_radius, groove_radius, pitch, height, start_z, starts, is_right_hand, profile_type } => {
            reject_unknown_modify_keys(
                params,
                "CutHelicalGroove",
                &[
                    "helix_radius",
                    "groove_radius",
                    "pitch",
                    "height",
                    "start_z",
                    "starts",
                    "is_right_hand",
                    "profile_type",
                ],
            )?;
            let hr = parse_opt_f64_strict(params, "helix_radius")?.map(|v| v * k_to_m).unwrap_or(*helix_radius);
            let gr = parse_opt_f64_strict(params, "groove_radius")?.map(|v| v * k_to_m).unwrap_or(*groove_radius);
            let p = parse_opt_f64_strict(params, "pitch")?.map(|v| v * k_to_m).unwrap_or(*pitch);
            let h = parse_opt_f64_strict(params, "height")?.map(|v| v * k_to_m).unwrap_or(*height);
            let sz = parse_opt_f64_strict(params, "start_z")?.map(|v| v * k_to_m).unwrap_or(*start_z);
            let st = parse_opt_u64_strict(params, "starts")?.map(|s| s as usize).unwrap_or(*starts);
            let rh = parse_opt_bool_strict(params, "is_right_hand")?.unwrap_or(*is_right_hand);
            let pt = parse_opt_str_strict(params, "profile_type")?.map(|s| s.to_string()).unwrap_or_else(|| profile_type.clone());
            extra_dims_m.extend_from_slice(&[hr * 2.0, gr, p, h]);
            FeatureOp::CutHelicalGroove {
                helix_radius: hr,
                groove_radius: gr,
                pitch: p,
                height: h,
                start_z: sz,
                starts: st,
                is_right_hand: rh,
                profile_type: pt,
            }
        }
        FeatureOp::CutMetricThread {
            nominal_diameter,
            pitch,
            height,
            start_z,
            is_internal,
            is_right_hand,
            clearance,
            lead_in_chamfer,
            lead_out_chamfer,
        } => {
            reject_unknown_modify_keys(
                params,
                "CutMetricThread",
                &[
                    "thread_spec",
                    "nominal_diameter",
                    "pitch",
                    "height",
                    "length",
                    "start_z",
                    "is_internal",
                    "is_right_hand",
                    "clearance",
                    "lead_in_chamfer",
                    "lead_out_chamfer",
                ],
            )?;
            let spec_parsed = match parse_opt_str_strict(params, "thread_spec")? {
                Some(spec) => {
                    let (d_mm, p_mm) = mcp_cad_core::parse_iso_metric_thread_spec(spec).ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Invalid 'thread_spec' '{spec}'. Expected e.g. 'M16x2.0', 'M10x1.5', or 'M16'"
                        ))
                    })?;
                    Some((d_mm * 0.001, p_mm * 0.001))
                }
                None => None,
            };
            let nd = parse_opt_f64_strict(params, "nominal_diameter")?
                .map(|v| v * k_to_m)
                .or_else(|| spec_parsed.map(|(d, _)| d))
                .unwrap_or(*nominal_diameter);
            let p = parse_opt_f64_strict(params, "pitch")?
                .map(|v| v * k_to_m)
                .or_else(|| spec_parsed.map(|(_, p)| p))
                .unwrap_or(*pitch);
            let h = parse_opt_f64_aliases_strict(params, &["height", "length"])?
                .map(|v| v * k_to_m)
                .unwrap_or(*height);
            let sz = parse_opt_f64_strict(params, "start_z")?
                .map(|v| v * k_to_m)
                .unwrap_or(*start_z);
            let internal = parse_opt_bool_strict(params, "is_internal")?.unwrap_or(*is_internal);
            let rh = parse_opt_bool_strict(params, "is_right_hand")?.unwrap_or(*is_right_hand);
            let clr = parse_opt_f64_strict(params, "clearance")?
                .map(|v| v * k_to_m)
                .unwrap_or(*clearance);
            let parse_cham = |key: &str, cur: Option<f64>| -> Result<Option<f64>, ServerError> {
                match params.get(key) {
                    None => Ok(cur),
                    Some(Value::Null) => Ok(None),
                    Some(Value::Bool(b)) => Ok(if *b { Some(0.75 * p) } else { None }),
                    Some(v) => {
                        let raw = v.as_f64().filter(|x| x.is_finite() && *x >= 0.0).ok_or_else(|| {
                            ServerError::InvalidArgument(format!(
                                "Invalid '{key}': must be a boolean or non-negative number"
                            ))
                        })?;
                        Ok(if raw > 0.0 { Some(raw * k_to_m) } else { None })
                    }
                }
            };
            let c_in = parse_cham("lead_in_chamfer", *lead_in_chamfer)?;
            let c_out = parse_cham("lead_out_chamfer", *lead_out_chamfer)?;
            extra_dims_m.extend_from_slice(&[nd, p, h]);
            FeatureOp::CutMetricThread {
                nominal_diameter: nd,
                pitch: p,
                height: h,
                start_z: sz,
                is_internal: internal,
                is_right_hand: rh,
                clearance: clr,
                lead_in_chamfer: c_in,
                lead_out_chamfer: c_out,
            }
        }
        FeatureOp::BooleanDifferenceMesh { .. }
        | FeatureOp::BooleanUnionMesh { .. }
        | FeatureOp::BooleanIntersectionMesh { .. }
        | FeatureOp::ImportedMesh { .. } => {
            return Err(ServerError::InvalidArgument(
                "In-place modify_feature is not supported for mesh snapshot features (Boolean*Mesh / ImportedMesh); delete and re-apply the operation instead.".to_string(),
            ));
        }
        FeatureOp::CutHole { center, normal, radius, depth, keyway_width, keyway_depth } => {
            reject_unknown_modify_keys(
                params,
                "CutHole",
                &[
                    "position",
                    "center",
                    "normal",
                    "direction",
                    "radius",
                    "diameter",
                    "depth",
                    "through",
                    "through_all",
                    "keyway_width",
                    "keyway_depth",
                ],
            )?;
            let new_center = parse_opt_vec3_strict(params, "position")?
                .or(parse_opt_vec3_strict(params, "center")?)
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or(*center);
            let new_normal = parse_opt_vec3_strict(params, "normal")?
                .or(parse_opt_vec3_strict(params, "direction")?)
                .unwrap_or(*normal);
            let norm_len_sq = new_normal[0] * new_normal[0]
                + new_normal[1] * new_normal[1]
                + new_normal[2] * new_normal[2];
            if !norm_len_sq.is_finite() || norm_len_sq <= 1e-18 {
                return Err(ServerError::InvalidArgument(
                    "Argument 'normal' must be a non-zero 3D vector".to_string(),
                ));
            }
            let radius_opt = parse_opt_f64_strict(params, "radius")?;
            let diameter_opt = parse_opt_f64_strict(params, "diameter")?;
            if let Some(r) = radius_opt {
                if r <= 0.0 {
                    return Err(ServerError::InvalidArgument(
                        "Argument 'radius' must be a positive number (> 0)".to_string(),
                    ));
                }
            }
            if let Some(d) = diameter_opt {
                if d <= 0.0 {
                    return Err(ServerError::InvalidArgument(
                        "Argument 'diameter' must be a positive number (> 0)".to_string(),
                    ));
                }
            }
            let new_r = radius_opt
                .or_else(|| diameter_opt.map(|d| d * 0.5))
                .map(|v| v * k_to_m)
                .unwrap_or(*radius);
            let through = parse_opt_bool_strict(params, "through")?
                .or(parse_opt_bool_strict(params, "through_all")?)
                .unwrap_or(false);
            let explicit_d = parse_opt_f64_strict(params, "depth")?;
            if let Some(d) = explicit_d {
                if d <= 0.0 {
                    return Err(ServerError::InvalidArgument(
                        "Argument 'depth' must be a positive number (> 0)".to_string(),
                    ));
                }
            }
            let explicit_d_m = explicit_d.map(|v| v * k_to_m);
            let new_d = if through {
                compute_through_hole_depth_m(part_mesh, new_center, new_normal, explicit_d_m.or(Some(*depth)))
            } else {
                explicit_d_m.unwrap_or(*depth)
            };
            let new_kw = parse_opt_nonneg_f64_strict(params, "keyway_width")?
                .map(|v| v * k_to_m)
                .or(*keyway_width);
            let new_kd = parse_opt_nonneg_f64_strict(params, "keyway_depth")?
                .map(|v| v * k_to_m)
                .or(*keyway_depth);
            extra_dims_m.extend_from_slice(&[new_r * 2.0, new_d]);
            FeatureOp::CutHole {
                center: new_center,
                normal: new_normal,
                radius: new_r,
                depth: new_d,
                keyway_width: new_kw,
                keyway_depth: new_kd,
            }
        }
        FeatureOp::Transform { translation, rotation_deg, scale } => {
            reject_unknown_modify_keys(
                params,
                "Transform",
                &["translation", "rotation_deg", "rotation_rpy_deg", "scale"],
            )?;
            let t = parse_opt_vec3_strict(params, "translation")?
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or(*translation);
            let r = parse_rot(Some(*rotation_deg))?.unwrap_or(*rotation_deg);
            let s = parse_opt_vec3_strict(params, "scale")?.unwrap_or(*scale);
            FeatureOp::Transform {
                translation: t,
                rotation_deg: r,
                scale: s,
            }
        }
        FeatureOp::AddSculptClaySphere {
            radius,
            subdivisions,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddSculptClaySphere",
                &["radius", "diameter", "subdivisions", "position", "rotation_deg", "rotation_rpy_deg", "operation"],
            )?;
            let r_opt = parse_opt_f64_strict(params, "radius")?;
            let d_opt = parse_opt_f64_strict(params, "diameter")?;
            let new_r = r_opt
                .or_else(|| d_opt.map(|d| d * 0.5))
                .map(|v| v * k_to_m)
                .unwrap_or(*radius);
            if !new_r.is_finite() || new_r <= 0.0 {
                return Err(ServerError::InvalidArgument("sculpt_clay_sphere radius must be > 0".to_string()));
            }
            let new_sub = parse_opt_u64_strict(params, "subdivisions")?
                .map(|s| (s as usize).clamp(1, 6))
                .unwrap_or(*subdivisions);
            let new_pos = parse_pos(*position)?;
            let new_rot = parse_rot(*rotation_deg)?;
            extra_dims_m.push(new_r * 2.0);
            maybe_wrap_primitive_op(
                FeatureOp::AddSculptClaySphere {
                    radius: new_r,
                    subdivisions: new_sub,
                    position: new_pos,
                    rotation_deg: new_rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddSculptBustBlank {
            scale,
            subdivisions,
            include_shoulders,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddSculptBustBlank",
                &[
                    "scale",
                    "radius",
                    "subdivisions",
                    "include_shoulders",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let new_s = parse_opt_f64_aliases_strict(params, &["scale", "radius"])?
                .map(|v| v * k_to_m)
                .unwrap_or(*scale);
            if !new_s.is_finite() || new_s <= 0.0 {
                return Err(ServerError::InvalidArgument("sculpt_bust_blank scale must be > 0".to_string()));
            }
            let new_sub = parse_opt_u64_strict(params, "subdivisions")?
                .map(|s| (s as usize).clamp(1, 6))
                .unwrap_or(*subdivisions);
            let new_shoulders = parse_opt_bool_strict(params, "include_shoulders")?.unwrap_or(*include_shoulders);
            let new_pos = parse_pos(*position)?;
            let new_rot = parse_rot(*rotation_deg)?;
            extra_dims_m.push(new_s * 2.0);
            maybe_wrap_primitive_op(
                FeatureOp::AddSculptBustBlank {
                    scale: new_s,
                    subdivisions: new_sub,
                    include_shoulders: new_shoulders,
                    position: new_pos,
                    rotation_deg: new_rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::AddCurveTube {
            points,
            radii,
            radius,
            radius_end,
            profile_flatten,
            segments,
            cap_style,
            position,
            rotation_deg,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddCurveTube",
                &[
                    "points",
                    "radii",
                    "radius",
                    "radius_end",
                    "profile_flatten",
                    "segments",
                    "cap_style",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                ],
            )?;
            let new_points = match params.get("points") {
                Some(v) if !v.is_null() => parse_curve_tube_points(v, k_to_m)?,
                _ => points.clone(),
            };
            let new_radii = match params.get("radii") {
                Some(v) if v.is_null() => Vec::new(),
                Some(v) => parse_curve_tube_radii(v, new_points.len(), k_to_m)?,
                None => {
                    if !radii.is_empty() && radii.len() != new_points.len() {
                        return Err(ServerError::InvalidArgument(
                            "curve_tube 'radii' length must match 'points' length".to_string(),
                        ));
                    }
                    radii.clone()
                }
            };
            let new_r = match parse_opt_f64_strict(params, "radius")? {
                Some(r) if r > 0.0 => r * k_to_m,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'radius' must be finite and > 0".to_string(),
                    ));
                }
                None => *radius,
            };
            let new_radius_end = match params.get("radius_end") {
                Some(v) if v.is_null() => None,
                Some(_) => match parse_opt_f64_strict(params, "radius_end")? {
                    Some(r) if r > 0.0 => Some(r * k_to_m),
                    _ => {
                        return Err(ServerError::InvalidArgument(
                            "curve_tube 'radius_end' must be finite and > 0".to_string(),
                        ));
                    }
                },
                None => *radius_end,
            };
            let new_flatten = match parse_opt_f64_strict(params, "profile_flatten")? {
                Some(f) if (0.15..=2.0).contains(&f) => f,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'profile_flatten' must be in [0.15, 2.0]".to_string(),
                    ));
                }
                None => *profile_flatten,
            };
            let new_segments = match parse_opt_u64_strict(params, "segments")? {
                Some(s) if (6..=48).contains(&s) => s as usize,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "curve_tube 'segments' must be an integer in 6..=48".to_string(),
                    ));
                }
                None => *segments,
            };
            let new_cap_style = match parse_opt_str_strict(params, "cap_style")? {
                Some(s) => parse_curve_tube_cap_style(s)?,
                None => *cap_style,
            };
            let new_pos = parse_pos(*position)?;
            let new_rot = parse_rot(*rotation_deg)?;
            extra_dims_m.push(new_r * 2.0);
            maybe_wrap_primitive_op(
                FeatureOp::AddCurveTube {
                    points: new_points,
                    radii: new_radii,
                    radius: new_r,
                    radius_end: new_radius_end,
                    profile_flatten: new_flatten,
                    segments: new_segments,
                    cap_style: new_cap_style,
                    position: new_pos,
                    rotation_deg: new_rot,
                },
                params,
                from_primitive_boolean,
            )?
        }
        FeatureOp::SubdivideMesh {
            iterations,
            smooth_factor,
        } => {
            reject_unknown_modify_keys(params, "SubdivideMesh", &["iterations", "smooth_factor"])?;
            let new_iter = match parse_opt_u64_strict(params, "iterations")? {
                None => *iterations,
                Some(i) if (1..=3).contains(&i) => i as usize,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "Parameter 'iterations' must be an integer in range 1..=3".to_string(),
                    ));
                }
            };
            let new_smooth = match parse_opt_f64_strict(params, "smooth_factor")? {
                None => *smooth_factor,
                Some(s) if (0.0..=1.0).contains(&s) => s,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'smooth_factor' must be in [0.0, 1.0]".to_string(),
                    ));
                }
            };
            FeatureOp::SubdivideMesh {
                iterations: new_iter,
                smooth_factor: new_smooth,
            }
        }
        FeatureOp::RemeshMesh {
            voxel_size,
            smooth_iterations,
            reproject_strength,
        } => {
            reject_unknown_modify_keys(
                params,
                "RemeshMesh",
                &["voxel_size", "smooth_iterations", "reproject_strength"],
            )?;
            let new_v = match parse_opt_f64_strict(params, "voxel_size")? {
                None => *voxel_size,
                Some(v) if v > 0.0 => v * k_to_m,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'voxel_size' must be finite and > 0".to_string(),
                    ));
                }
            };
            let new_s = match parse_opt_u64_strict(params, "smooth_iterations")? {
                None => *smooth_iterations,
                Some(i) if i <= 20 => i as usize,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'smooth_iterations' must be an integer in 0..=20".to_string(),
                    ));
                }
            };
            let new_rep = match parse_opt_f64_strict(params, "reproject_strength")? {
                None => *reproject_strength,
                Some(r) if (0.0..=1.0).contains(&r) => r,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'reproject_strength' must be in [0.0, 1.0]".to_string(),
                    ));
                }
            };
            FeatureOp::RemeshMesh {
                voxel_size: new_v,
                smooth_iterations: new_s,
                reproject_strength: new_rep,
            }
        }
        FeatureOp::SculptStroke {
            brush,
            radius,
            strength,
            invert,
            falloff,
            symmetry_x,
            symmetry_y,
            symmetry_z,
            radial_count,
            auto_subdivide,
            dyntopo_enabled,
            dyntopo_mode,
            dyntopo_detail_ratio,
            dyntopo_constant_detail_m,
            dyntopo_split_factor,
            dyntopo_collapse_factor,
            points,
            masks,
        } => {
            reject_unknown_modify_keys(
                params,
                "SculptStroke",
                &[
                    "brush",
                    "radius",
                    "radius_mm",
                    "strength",
                    "invert",
                    "falloff",
                    "symmetry_x",
                    "symmetry_y",
                    "symmetry_z",
                    "radial_count",
                    "auto_subdivide",
                    "dyntopo_enabled",
                    "dyntopo_mode",
                    "dyntopo_detail_ratio",
                    "dyntopo_constant_detail",
                    "dyntopo_constant_mm",
                    "dyntopo_split_factor",
                    "dyntopo_collapse_factor",
                    "points",
                    "masks",
                    "mask",
                ],
            )?;
            let new_brush = parse_opt_str_strict(params, "brush")?
                .map(parse_sculpt_brush_type)
                .transpose()?
                .unwrap_or(*brush);
            let radius_val = parse_opt_f64_strict(params, "radius")?;
            let radius_mm_val = parse_opt_f64_strict(params, "radius_mm")?;
            if radius_val.is_some_and(|r| r <= 0.0) {
                return Err(ServerError::InvalidArgument(
                    "Sculpt brush 'radius' must be finite and > 0".to_string(),
                ));
            }
            if radius_mm_val.is_some_and(|r| r <= 0.0) {
                return Err(ServerError::InvalidArgument(
                    "Sculpt brush 'radius_mm' must be finite and > 0".to_string(),
                ));
            }
            let new_radius = radius_val
                .map(|r| r * k_to_m)
                .or_else(|| radius_mm_val.map(|r_mm| r_mm * 0.001))
                .unwrap_or(*radius);
            if !new_radius.is_finite() || new_radius <= 0.0 {
                return Err(ServerError::InvalidArgument(
                    "Sculpt brush 'radius' must be finite and > 0".to_string(),
                ));
            }
            let new_strength = match parse_opt_f64_strict(params, "strength")? {
                None => *strength,
                Some(s) if (0.0..=2.0).contains(&s) => s,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "Sculpt brush 'strength' must be in [0.0, 2.0]".to_string(),
                    ));
                }
            };
            let new_invert = parse_opt_bool_strict(params, "invert")?.unwrap_or(*invert);
            let new_falloff = parse_opt_str_strict(params, "falloff")?
                .map(parse_sculpt_falloff_type)
                .transpose()?
                .unwrap_or(*falloff);
            let new_sx = parse_opt_bool_strict(params, "symmetry_x")?.unwrap_or(*symmetry_x);
            let new_sy = parse_opt_bool_strict(params, "symmetry_y")?.unwrap_or(*symmetry_y);
            let new_sz = parse_opt_bool_strict(params, "symmetry_z")?.unwrap_or(*symmetry_z);
            let new_radial = match parse_opt_u64_strict(params, "radial_count")? {
                None => *radial_count,
                Some(c) if (1..=32).contains(&c) => c as usize,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "Parameter 'radial_count' must be an integer in range 1..=32"
                            .to_string(),
                    ));
                }
            };
            let new_auto_sub =
                parse_opt_bool_strict(params, "auto_subdivide")?.unwrap_or(*auto_subdivide);
            let new_dyn_en =
                parse_opt_bool_strict(params, "dyntopo_enabled")?.unwrap_or(*dyntopo_enabled);
            let new_dyn_mode = parse_opt_str_strict(params, "dyntopo_mode")?
                .map(parse_dyntopo_mode)
                .transpose()?
                .unwrap_or(*dyntopo_mode);
            let new_dyn_ratio = match parse_opt_f64_strict(params, "dyntopo_detail_ratio")? {
                None => *dyntopo_detail_ratio,
                Some(v) if v > 0.0 => v,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'dyntopo_detail_ratio' must be finite and > 0".to_string(),
                    ));
                }
            };
            let dyn_const_val = parse_opt_f64_strict(params, "dyntopo_constant_detail")?;
            let dyn_const_mm_val = parse_opt_f64_strict(params, "dyntopo_constant_mm")?;
            if dyn_const_val.is_some_and(|v| v <= 0.0) {
                return Err(ServerError::InvalidArgument(
                    "'dyntopo_constant_detail' must be finite and > 0".to_string(),
                ));
            }
            if dyn_const_mm_val.is_some_and(|v| v <= 0.0) {
                return Err(ServerError::InvalidArgument(
                    "'dyntopo_constant_mm' must be finite and > 0".to_string(),
                ));
            }
            let new_dyn_const = dyn_const_val
                .map(|c| c * k_to_m)
                .or_else(|| dyn_const_mm_val.map(|c_mm| c_mm * 0.001))
                .unwrap_or(*dyntopo_constant_detail_m);
            if !new_dyn_const.is_finite() || new_dyn_const <= 0.0 {
                return Err(ServerError::InvalidArgument(
                    "'dyntopo_constant_detail' must be finite and > 0".to_string(),
                ));
            }
            let new_split_f = match parse_opt_f64_strict(params, "dyntopo_split_factor")? {
                None => *dyntopo_split_factor,
                Some(v) if v > 0.0 => v,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'dyntopo_split_factor' must be finite and > 0".to_string(),
                    ));
                }
            };
            let new_col_f = match parse_opt_f64_strict(params, "dyntopo_collapse_factor")? {
                None => *dyntopo_collapse_factor,
                Some(v) if v > 0.0 => v,
                Some(_) => {
                    return Err(ServerError::InvalidArgument(
                        "'dyntopo_collapse_factor' must be finite and > 0".to_string(),
                    ));
                }
            };
            let new_points = if params.get("points").is_some_and(|v| !v.is_null()) {
                let pts = parse_sculpt_points(params, k_to_m)?;
                if pts.is_empty() {
                    return Err(ServerError::InvalidArgument(
                        "Invalid 'points': must contain at least one stroke sample".to_string(),
                    ));
                }
                pts
            } else {
                points.clone()
            };
            let new_masks = if params.get("masks").is_some() || params.get("mask").is_some() {
                parse_sculpt_masks(params, k_to_m)?
            } else {
                masks.clone()
            };
            FeatureOp::SculptStroke {
                brush: new_brush,
                radius: new_radius,
                strength: new_strength,
                invert: new_invert,
                falloff: new_falloff,
                symmetry_x: new_sx,
                symmetry_y: new_sy,
                symmetry_z: new_sz,
                radial_count: new_radial,
                auto_subdivide: new_auto_sub,
                dyntopo_enabled: new_dyn_en,
                dyntopo_mode: new_dyn_mode,
                dyntopo_detail_ratio: new_dyn_ratio,
                dyntopo_constant_detail_m: new_dyn_const,
                dyntopo_split_factor: new_split_f,
                dyntopo_collapse_factor: new_col_f,
                points: new_points,
                masks: new_masks,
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
            reject_unknown_modify_keys(
                params,
                "ExtrudeSketch",
                &[
                    "profile",
                    "segments",
                    "holes",
                    "hole_segments",
                    "depth",
                    "plane",
                    "corner_fillet_radius",
                    "vertex_fillets",
                    "centered",
                    "position",
                    "rotation_deg",
                    "rotation_rpy_deg",
                    "operation",
                    "draft_angle_deg",
                    "twist_deg",
                    "through_all",
                ],
            )?;
            let parse_2d_loop = |arr: &[Value], label: &str| -> Result<Vec<[f64; 2]>, ServerError> {
                let mut out = Vec::with_capacity(arr.len());
                for (idx, item) in arr.iter().enumerate() {
                    let pair = item.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(format!("{label}[{idx}] must be [u, v]"))
                    })?;
                    if pair.len() != 2 {
                        return Err(ServerError::InvalidArgument(format!(
                            "{label}[{idx}] must have 2 coordinates [u, v]"
                        )));
                    }
                    let u = pair[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!("{label}[{idx}][0] must be a finite number"))
                    })?;
                    let v = pair[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!("{label}[{idx}][1] must be a finite number"))
                    })?;
                    out.push([u * k_to_m, v * k_to_m]);
                }
                Ok(out)
            };
            let new_profile = if let Some(v) = params.get("profile").filter(|v| !v.is_null()) {
                let arr = v.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'profile': must be an array of [u, v] points".to_string())
                })?;
                parse_2d_loop(arr, "profile")?
            } else {
                profile.clone()
            };
            let new_segments = if let Some(v) = params.get("segments").filter(|v| !v.is_null()) {
                super::modeling::parse_sketch_segments_value(v, "segments", k_to_m)?
            } else {
                segments.clone()
            };
            let new_holes = if let Some(v) = params.get("holes").filter(|v| !v.is_null()) {
                let arr = v.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'holes': must be an array of 2D loops".to_string())
                })?;
                let mut out_holes = Vec::with_capacity(arr.len());
                for (h_idx, h_val) in arr.iter().enumerate() {
                    let loop_arr = h_val.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(format!("Invalid 'holes[{h_idx}]': must be an array of [u, v] points"))
                    })?;
                    out_holes.push(parse_2d_loop(loop_arr, &format!("holes[{h_idx}]"))?);
                }
                out_holes
            } else {
                holes.clone()
            };
            let new_hole_segments = if let Some(v) = params.get("hole_segments").filter(|v| !v.is_null()) {
                let arr = v.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'hole_segments': must be an array of segment arrays".to_string())
                })?;
                let mut out_hs = Vec::with_capacity(arr.len());
                for (h_idx, h_val) in arr.iter().enumerate() {
                    out_hs.push(super::modeling::parse_sketch_segments_value(
                        h_val,
                        &format!("hole_segments[{h_idx}]"),
                        k_to_m,
                    )?);
                }
                out_hs
            } else {
                hole_segments.clone()
            };
            let new_depth = parse_opt_f64_strict(params, "depth")?
                .map(|d| d * k_to_m)
                .unwrap_or(*depth);
            let new_plane = match params.get("plane").filter(|v| !v.is_null()) {
                Some(v) => super::modeling::parse_sketch_plane_value(v, k_to_m)?,
                None => plane.clone(),
            };
            let new_fillet = parse_opt_nonneg_f64_strict(params, "corner_fillet_radius")?
                .map(|r| r * k_to_m)
                .unwrap_or(*corner_fillet_radius);
            let new_vertex_fillets = if let Some(v) = params.get("vertex_fillets").filter(|v| !v.is_null()) {
                super::modeling::parse_vertex_fillets_value(v, k_to_m)?
            } else {
                vertex_fillets.clone()
            };
            let new_centered = parse_opt_bool_strict(params, "centered")?.unwrap_or(*centered);
            let new_pos = parse_pos(*position)?;
            let new_rot = parse_rot(*rotation_deg)?;
            let new_op = match parse_opt_str_strict(params, "operation")? {
                Some(op_str) => mcp_cad_core::SketchBooleanOp::from_str_ignore_case(op_str)
                    .map_err(ServerError::Cad)?,
                None => *operation,
            };
            let new_draft = parse_opt_f64_strict(params, "draft_angle_deg")?.unwrap_or(*draft_angle_deg);
            let new_twist = parse_opt_f64_strict(params, "twist_deg")?.unwrap_or(*twist_deg);
            let new_through_all = parse_opt_bool_strict(params, "through_all")?.unwrap_or(*through_all);
            extra_dims_m.push(new_depth);
            FeatureOp::ExtrudeSketch {
                profile: new_profile,
                segments: new_segments,
                holes: new_holes,
                hole_segments: new_hole_segments,
                depth: new_depth,
                plane: new_plane,
                corner_fillet_radius: new_fillet,
                vertex_fillets: new_vertex_fillets,
                centered: new_centered,
                position: new_pos,
                rotation_deg: new_rot,
                operation: new_op,
                draft_angle_deg: new_draft,
                twist_deg: new_twist,
                through_all: new_through_all,
            }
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
            reject_unknown_modify_keys(
                params,
                "LinearPattern",
                &["direction", "count", "spacing", "direction_2", "count_2", "spacing_2"],
            )?;
            let new_dir = parse_opt_vec3_strict(params, "direction")?.unwrap_or(*direction);
            let new_count = parse_opt_u64_strict(params, "count")?
                .map(|c| c as usize)
                .unwrap_or(*count);
            let new_spacing = parse_opt_f64_strict(params, "spacing")?
                .map(|s| s * k_to_m)
                .unwrap_or(*spacing);
            let new_dir2 = parse_opt_vec3_strict(params, "direction_2")?.or(*direction_2);
            let new_count2 = parse_opt_u64_strict(params, "count_2")?
                .map(|c| c as usize)
                .or(*count_2);
            let new_spacing2 = parse_opt_f64_strict(params, "spacing_2")?
                .map(|s| s * k_to_m)
                .or(*spacing_2);
            FeatureOp::LinearPattern {
                direction: new_dir,
                count: new_count,
                spacing: new_spacing,
                direction_2: new_dir2,
                count_2: new_count2,
                spacing_2: new_spacing2,
                feature_id: *feature_id,
            }
        }
        FeatureOp::CircularPattern {
            axis_origin,
            axis_direction,
            count,
            total_angle_deg,
            feature_id,
        } => {
            reject_unknown_modify_keys(
                params,
                "CircularPattern",
                &["axis_origin", "axis_direction", "count", "total_angle_deg"],
            )?;
            let new_origin = parse_opt_vec3_strict(params, "axis_origin")?
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or(*axis_origin);
            let new_dir = parse_opt_vec3_strict(params, "axis_direction")?.unwrap_or(*axis_direction);
            let new_count = parse_opt_u64_strict(params, "count")?
                .map(|c| c as usize)
                .unwrap_or(*count);
            let new_angle = parse_opt_f64_strict(params, "total_angle_deg")?.unwrap_or(*total_angle_deg);
            FeatureOp::CircularPattern {
                axis_origin: new_origin,
                axis_direction: new_dir,
                count: new_count,
                total_angle_deg: new_angle,
                feature_id: *feature_id,
            }
        }
        FeatureOp::Mirror {
            plane_origin,
            plane_normal,
            keep_original,
        } => {
            reject_unknown_modify_keys(
                params,
                "Mirror",
                &["plane_origin", "plane_normal", "keep_original"],
            )?;
            let new_origin = parse_opt_vec3_strict(params, "plane_origin")?
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or(*plane_origin);
            let new_normal = parse_opt_vec3_strict(params, "plane_normal")?.unwrap_or(*plane_normal);
            let new_keep = parse_opt_bool_strict(params, "keep_original")?.unwrap_or(*keep_original);
            FeatureOp::Mirror {
                plane_origin: new_origin,
                plane_normal: new_normal,
                keep_original: new_keep,
            }
        }
        FeatureOp::FilletEdges {
            face_a,
            face_b,
            radius,
            radius_end,
            radius_points,
            segments,
        } => {
            reject_unknown_modify_keys(
                params,
                "FilletEdges",
                &["face_a", "face_b", "radius", "radius_start", "radius_end", "segments"],
            )?;
            let new_radius = parse_opt_f64_strict(params, "radius")?
                .or(parse_opt_f64_strict(params, "radius_start")?)
                .map(|r| r * k_to_m)
                .unwrap_or(*radius);
            if new_radius <= 0.0 {
                return Err(ServerError::InvalidArgument(
                    "Argument 'radius' must be finite and > 0".to_string(),
                ));
            }
            let new_radius_end = match params.get("radius_end") {
                Some(v) if v.is_null() => None,
                Some(_) => parse_opt_f64_strict(params, "radius_end")?.map(|r| r * k_to_m),
                None => *radius_end,
            };
            let new_segments = match parse_opt_u64_strict(params, "segments")? {
                Some(s) if s < 2 => {
                    return Err(ServerError::InvalidArgument(format!(
                        "Argument 'segments' must be >= 2, got {s}"
                    )));
                }
                Some(s) => s as usize,
                None => *segments,
            };
            let new_face_a = match params.get("face_a") {
                Some(v) if v.is_null() => None,
                Some(_) => parse_opt_str_strict(params, "face_a")?.map(|s| s.trim().to_string()),
                None => face_a.clone(),
            };
            let new_face_b = match params.get("face_b") {
                Some(v) if v.is_null() => None,
                Some(_) => parse_opt_str_strict(params, "face_b")?.map(|s| s.trim().to_string()),
                None => face_b.clone(),
            };
            extra_dims_m.push(new_radius);
            FeatureOp::FilletEdges {
                face_a: new_face_a,
                face_b: new_face_b,
                radius: new_radius,
                radius_end: new_radius_end,
                radius_points: radius_points.clone(),
                segments: new_segments,
            }
        }
        FeatureOp::ChamferEdges {
            face_a,
            face_b,
            distance,
        } => {
            reject_unknown_modify_keys(
                params,
                "ChamferEdges",
                &["face_a", "face_b", "distance"],
            )?;
            let new_distance = parse_opt_f64_strict(params, "distance")?
                .map(|d| d * k_to_m)
                .unwrap_or(*distance);
            if new_distance <= 0.0 {
                return Err(ServerError::InvalidArgument(
                    "Argument 'distance' must be finite and > 0".to_string(),
                ));
            }
            let new_face_a = match params.get("face_a") {
                Some(v) if v.is_null() => None,
                Some(_) => parse_opt_str_strict(params, "face_a")?.map(|s| s.trim().to_string()),
                None => face_a.clone(),
            };
            let new_face_b = match params.get("face_b") {
                Some(v) if v.is_null() => None,
                Some(_) => parse_opt_str_strict(params, "face_b")?.map(|s| s.trim().to_string()),
                None => face_b.clone(),
            };
            extra_dims_m.push(new_distance);
            FeatureOp::ChamferEdges {
                face_a: new_face_a,
                face_b: new_face_b,
                distance: new_distance,
            }
        }
        FeatureOp::ShellPart {
            open_faces,
            wall_thickness,
        } => {
            reject_unknown_modify_keys(
                params,
                "ShellPart",
                &["open_faces", "wall_thickness"],
            )?;
            let new_wall = parse_opt_f64_strict(params, "wall_thickness")?
                .map(|t| t * k_to_m)
                .unwrap_or(*wall_thickness);
            if new_wall <= 0.0 {
                return Err(ServerError::InvalidArgument(
                    "Argument 'wall_thickness' must be finite and > 0".to_string(),
                ));
            }
            let new_open_faces = if let Some(v) = params.get("open_faces") {
                if v.is_null() {
                    Vec::new()
                } else {
                    let arr = v.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Invalid 'open_faces': must be an array of face name strings"
                                .to_string(),
                        )
                    })?;
                    let mut out = Vec::with_capacity(arr.len());
                    for (idx, item) in arr.iter().enumerate() {
                        let s = item.as_str().map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| {
                            ServerError::InvalidArgument(format!(
                                "Invalid 'open_faces[{idx}]': must be a non-empty string"
                            ))
                        })?;
                        out.push(s.to_string());
                    }
                    out
                }
            } else {
                open_faces.clone()
            };
            extra_dims_m.push(new_wall);
            FeatureOp::ShellPart {
                open_faces: new_open_faces,
                wall_thickness: new_wall,
            }
        }
        FeatureOp::DraftFaces {
            face_selectors,
            angle_deg,
            neutral_origin,
            pull_direction,
        } => {
            reject_unknown_modify_keys(
                params,
                "DraftFaces",
                &["faces", "face_selectors", "angle_deg", "neutral_origin", "pull_direction"],
            )?;
            let new_face_selectors = if let Some(v) = params
                .get("faces")
                .filter(|v| !v.is_null())
                .or_else(|| params.get("face_selectors").filter(|v| !v.is_null()))
            {
                let arr = v.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'faces': must be array of face names".to_string())
                })?;
                let mut out = Vec::with_capacity(arr.len());
                for (i, item) in arr.iter().enumerate() {
                    let s = item.as_str().map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!("Invalid 'faces[{i}]': expected non-empty string"))
                    })?;
                    out.push(s.to_string());
                }
                out
            } else {
                face_selectors.clone()
            };
            let new_angle = parse_opt_f64_strict(params, "angle_deg")?.unwrap_or(*angle_deg);
            let new_neutral_origin = parse_opt_vec3_strict(params, "neutral_origin")?
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or(*neutral_origin);
            let new_pull_direction = parse_opt_vec3_strict(params, "pull_direction")?.unwrap_or(*pull_direction);
            let pull_len_sq = new_pull_direction[0] * new_pull_direction[0]
                + new_pull_direction[1] * new_pull_direction[1]
                + new_pull_direction[2] * new_pull_direction[2];
            if !pull_len_sq.is_finite() || pull_len_sq <= 1e-18 {
                return Err(ServerError::InvalidArgument(
                    "Argument 'pull_direction' must be a non-zero 3D vector".to_string(),
                ));
            }
            FeatureOp::DraftFaces {
                face_selectors: new_face_selectors,
                angle_deg: new_angle,
                neutral_origin: new_neutral_origin,
                pull_direction: new_pull_direction,
            }
        }
        FeatureOp::AddRib {
            path_2d,
            plane,
            thickness,
            depth,
            draft_angle_deg,
            centered,
        } => {
            reject_unknown_modify_keys(
                params,
                "AddRib",
                &["path_2d", "plane", "thickness", "depth", "draft_angle_deg", "centered"],
            )?;
            let new_path_2d = if let Some(v) = params.get("path_2d").filter(|v| !v.is_null()) {
                let arr = v.as_array().ok_or_else(|| {
                    ServerError::InvalidArgument("Invalid 'path_2d': expected array of [u, v] points".to_string())
                })?;
                if arr.len() < 2 {
                    return Err(ServerError::InvalidArgument(
                        "Invalid 'path_2d': must contain at least 2 [u, v] points".to_string(),
                    ));
                }
                let mut out = Vec::with_capacity(arr.len());
                for (idx, item) in arr.iter().enumerate() {
                    let pair = item.as_array().ok_or_else(|| {
                        ServerError::InvalidArgument(format!("path_2d[{idx}] must be [u, v]"))
                    })?;
                    if pair.len() != 2 {
                        return Err(ServerError::InvalidArgument(format!(
                            "path_2d[{idx}] must have 2 coordinates [u, v]"
                        )));
                    }
                    let u = pair[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!("path_2d[{idx}][0] must be a finite number"))
                    })?;
                    let y = pair[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!("path_2d[{idx}][1] must be a finite number"))
                    })?;
                    out.push([u * k_to_m, y * k_to_m]);
                }
                out
            } else {
                path_2d.clone()
            };
            let new_plane = match params.get("plane").filter(|v| !v.is_null()) {
                Some(v) => super::modeling::parse_sketch_plane_value(v, k_to_m)?,
                None => plane.clone(),
            };
            let new_t = parse_opt_f64_strict(params, "thickness")?
                .map(|v| v * k_to_m)
                .unwrap_or(*thickness);
            let new_d = parse_opt_f64_strict(params, "depth")?
                .map(|v| v * k_to_m)
                .unwrap_or(*depth);
            let new_draft =
                parse_opt_f64_strict(params, "draft_angle_deg")?.unwrap_or(*draft_angle_deg);
            let new_centered = parse_opt_bool_strict(params, "centered")?.unwrap_or(*centered);
            extra_dims_m.push(new_t);
            extra_dims_m.push(new_d);
            FeatureOp::AddRib {
                path_2d: new_path_2d,
                plane: new_plane,
                thickness: new_t,
                depth: new_d,
                draft_angle_deg: new_draft,
                centered: new_centered,
            }
        }
        FeatureOp::SplitBody {
            plane_origin,
            plane_normal,
            keep,
        } => {
            reject_unknown_modify_keys(
                params,
                "SplitBody",
                &["plane_origin", "plane_normal", "keep"],
            )?;
            let new_origin = parse_opt_vec3_strict(params, "plane_origin")?
                .map(|p| scale_vec3(p, k_to_m))
                .unwrap_or(*plane_origin);
            let new_normal = parse_opt_vec3_strict(params, "plane_normal")?.unwrap_or(*plane_normal);
            let norm_len_sq = new_normal[0] * new_normal[0]
                + new_normal[1] * new_normal[1]
                + new_normal[2] * new_normal[2];
            if !norm_len_sq.is_finite() || norm_len_sq <= 1e-18 {
                return Err(ServerError::InvalidArgument(
                    "Argument 'plane_normal' must be a non-zero 3D vector".to_string(),
                ));
            }
            let new_keep = match parse_opt_str_strict(params, "keep")? {
                Some(s) => mcp_cad_core::SplitKeepMode::from_str_ignore_case(s)
                    .map_err(ServerError::Cad)?,
                None => *keep,
            };
            FeatureOp::SplitBody {
                plane_origin: new_origin,
                plane_normal: new_normal,
                keep: new_keep,
            }
        }
        FeatureOp::PrimitiveBoolean { inner, operation } => {
            let updated_inner = build_updated_op_inner(
                inner,
                params,
                part_mesh,
                k_to_m,
                extra_dims_m,
                wheel_rim_diameter_m,
                true,
            )?;
            let new_operation = match parse_opt_str_strict(params, "operation")? {
                Some(op_str) => mcp_cad_core::SketchBooleanOp::from_str_ignore_case(op_str)
                    .map_err(ServerError::Cad)?,
                None => *operation,
            };
            if new_operation == mcp_cad_core::SketchBooleanOp::Add
                && !matches!(updated_inner, FeatureOp::AddRevolve { .. })
            {
                updated_inner
            } else {
                FeatureOp::PrimitiveBoolean {
                    inner: Box::new(updated_inner),
                    operation: new_operation,
                }
            }
        }
        FeatureOp::Loft { .. }
        | FeatureOp::Sweep { .. }
        | FeatureOp::ThickenSurface { .. } => {
            return Err(ServerError::InvalidArgument(
                "In-place modify_feature is not yet supported for Loft/Sweep/ThickenSurface; remove and re-add the feature node instead.".to_string(),
            ));
        }
    };
    Ok(updated)
}

/// 6. `modify_feature`: Edits parameters of an existing step in the history DAG.
pub fn modify_feature(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let feat_str = args
        .get("feature_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'feature_id'".to_string()))?;

    let feature_id = Uuid::parse_str(feat_str)
        .map_err(|e| ServerError::InvalidArgument(format!("Invalid UUID 'feature_id': {e}")))?;

    let params = args
        .get("params")
        .or_else(|| args.get("new_params"))
        .or_else(|| args.get("parameters"))
        .unwrap_or(args);

    let params_empty = params.as_object().is_none_or(|obj| {
        obj.iter()
            .all(|(k, v)| MODIFY_ENVELOPE_KEYS.contains(&k.as_str()) || v.is_null())
    });

    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let mut extra_dims_m: Vec<f64> = Vec::new();
    let mut wheel_rim_diameter_m: Option<f64> = None;

    let (aabb, volume_m3, prev_aabb, prev_volume_m3, mesh_clone, part_rev) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        let current_node = part
            .dag
            .get_feature(feature_id)
            .ok_or_else(|| ServerError::FeatureNotFound(feat_str.to_string()))?;

        let updated_op = build_updated_op(
            &current_node.op,
            params,
            &part.mesh,
            k_to_m,
            &mut extra_dims_m,
            &mut wheel_rim_diameter_m,
        )?;

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;
        if let Err(e) = part.dag.modify_feature(feature_id, updated_op) {
            part.dag = prev_dag;
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            part.revision = prev_revision;
            return Err(ServerError::Cad(e));
        }
        if let Err(e) = part.rebuild() {
            part.dag = prev_dag;
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            part.revision = prev_revision;
            return Err(ServerError::Cad(e));
        }

        // Also check if any node in the updated DAG is an AddWheelRim (so even if a non-wheel-rim node
        // on a wheel-rim part wasn't the target, or if AddWheelRim was modified without changing rim_diameter,
        // wheel_rim_diameter_m is populated when modifying AddWheelRim).
        let prev_volume_m3 = prev_mesh.signed_volume();
        let prev_aabb = prev_mesh.bounding_box();
        let aabb = part.bounding_box();
        let volume_m3 = part.volume();
        let mesh_clone = part.mesh.clone();
        (aabb, volume_m3, prev_aabb, prev_volume_m3, mesh_clone, part.revision)
    };

    let mut warnings = if let Some(part) = state.parts.get(part_id) {
        state.check_scale_sanity(part, &extra_dims_m, wheel_rim_diameter_m, unit)
    } else {
        Vec::new()
    };
    if !params_empty && (volume_m3 - prev_volume_m3).abs() <= 1e-12 && aabb == prev_aabb {
        warnings.push(
            "Feature modification succeeded, but part volume and bounding box did not change (e.g. cut/hole may miss the solid or already span through it)".to_string(),
        );
    }

    state.send_gui_mesh(&mesh_clone);

    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let dims = aabb.dimensions();
    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "status": "updated",
        "revision": part_rev,
        "updated_bounds": [
            aabb.min[0] * k_from_m,
            aabb.min[1] * k_from_m,
            aabb.min[2] * k_from_m,
            aabb.max[0] * k_from_m,
            aabb.max[1] * k_from_m,
            aabb.max[2] * k_from_m
        ],
        "dimensions": scale_vec3(dims, k_from_m),
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(dims, k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

/// Deletes, suppresses, or unsuppresses a feature node in a part's DAG with transactional rollback.
pub fn manage_feature(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_part_id(args)?.to_string();

    let feat_str = match parse_opt_str_strict(args, "feature_id")? {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'feature_id' cannot be empty".to_string(),
                ));
            }
            trimmed.to_string()
        }
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'feature_id'".to_string(),
            ));
        }
    };
    let feature_id = Uuid::parse_str(&feat_str)
        .map_err(|e| ServerError::InvalidArgument(format!("Invalid UUID 'feature_id': {e}")))?;

    let action = match parse_opt_str_strict(args, "action")? {
        Some(raw) => {
            let lower = raw.trim().to_ascii_lowercase();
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

    if !matches!(action.as_str(), "delete" | "suppress" | "unsuppress") {
        return Err(ServerError::InvalidArgument(format!(
            "Unsupported 'action' '{action}'. Supported actions: delete, suppress, unsuppress"
        )));
    }

    let unit = state.resolve_length_unit(args)?;

    let (enabled_after, remaining_features, part_rev, mesh_clone, mesh_is_empty) = {
        let part = state
            .parts
            .get_mut(&part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.clone()))?;

        if part.dag.get_feature(feature_id).is_none() {
            return Err(ServerError::FeatureNotFound(feat_str));
        }

        let snapshot = part.clone();
        let enabled_after = match action.as_str() {
            "delete" => {
                part.dag.remove_feature(feature_id)?;
                false
            }
            "suppress" => {
                part.dag.set_feature_enabled(feature_id, false)?;
                false
            }
            "unsuppress" => {
                part.dag.set_feature_enabled(feature_id, true)?;
                true
            }
            _ => unreachable!(),
        };

        if part.dag.nodes.is_empty() {
            part.mesh = mcp_cad_core::topology::TriangleMesh::empty();
            part.invalidate_cache();
            part.bump_revision();
        } else {
            let any_enabled = part.dag.nodes.iter().any(|n| n.enabled);
            if let Err(e) = part.rebuild() {
                *part = snapshot;
                return Err(ServerError::Cad(e));
            }
            if any_enabled && part.mesh.vertices.is_empty() {
                *part = snapshot;
                return Err(ServerError::InvalidArgument(
                    "Feature operation resulted in an empty mesh while other enabled features depend on it"
                        .to_string(),
                ));
            }
        }

        (
            enabled_after,
            part.dag.nodes.len(),
            part.revision,
            part.mesh.clone(),
            part.mesh.vertices.is_empty(),
        )
    };

    if mesh_is_empty {
        let _ = state.physics_world.remove_part(&part_id);
    } else if let Some(part) = state.parts.get(&part_id) {
        let _ = state.physics_world.update_part_collider(part);
    }

    state.send_gui_mesh(&mesh_clone);

    let fea_status = state
        .fea
        .report_with_revision(&part_id)
        .map(|(_, fea_rev)| if fea_rev == part_rev { "FRESH" } else { "STALE" });

    let status_str = match action.as_str() {
        "delete" => "feature_deleted",
        "suppress" => "feature_suppressed",
        "unsuppress" => "feature_unsuppressed",
        _ => "updated",
    };

    let mut resp = json!({
        "status": status_str,
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "action": action,
        "enabled": enabled_after,
        "remaining_features": remaining_features,
        "revision": part_rev,
        "fea_status": fea_status,
        "vertices_count": mesh_clone.vertices.len(),
        "triangles_count": mesh_clone.triangle_count(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// 7. `get_feature_tree`: Returns the complete DAG history nodes of a part.
pub fn get_feature_tree(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let part = state
        .parts
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let scaled_nodes: Vec<FeatureNode> = part
        .dag
        .nodes
        .iter()
        .map(|node| FeatureNode {
            id: node.id,
            name: node.name.clone(),
            op: scale_feature_op_from_meters(&node.op, k_from_m),
            created_at: node.created_at,
            enabled: node.enabled,
        })
        .collect();

    Ok(json!({
        "part_id": part.id,
        "revision": part.revision,
        "features_count": scaled_nodes.len(),
        "dag": scaled_nodes,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// 8. `cut_helical_groove`: Cuts helical flutes OR real ISO 68-1 metric threads (`thread_spec` / `nominal_diameter`
///    with optional 45° `lead_in_chamfer` / `lead_out_chamfer` and coplanar-safe radial runout) into a solid.
pub fn cut_helical_groove(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let params = args.get("params").unwrap_or(args);
    let unit = state.resolve_nested_length_unit(params, args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let height_raw = params
        .get("height")
        .or_else(|| args.get("height"))
        .or_else(|| params.get("length"))
        .or_else(|| args.get("length"))
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'height'".to_string()))?;
    if !height_raw.is_finite() || height_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'height' must be > 0".to_string(),
        ));
    }
    let height = height_raw * k_to_m;

    let explicit_start_z = params
        .get("start_z")
        .or_else(|| args.get("start_z"))
        .and_then(|v| v.as_f64())
        .map(|z| z * k_to_m);
    if let Some(sz) = explicit_start_z {
        if !sz.is_finite() {
            return Err(ServerError::InvalidArgument(
                "Argument 'start_z' must be a finite number".to_string(),
            ));
        }
    }

    let is_right_hand = params
        .get("is_right_hand")
        .or_else(|| args.get("is_right_hand"))
        .and_then(|v| v.as_bool())
        .unwrap_or(true);

    // Check if native ISO metric thread mode is requested (`thread_spec` or `nominal_diameter`)
    let thread_spec_opt = params
        .get("thread_spec")
        .or_else(|| args.get("thread_spec"))
        .filter(|v| !v.is_null());
    let nominal_dia_opt = params
        .get("nominal_diameter")
        .or_else(|| args.get("nominal_diameter"))
        .filter(|v| !v.is_null());

    if thread_spec_opt.is_some() || nominal_dia_opt.is_some() {
        let spec_parsed = match thread_spec_opt {
            Some(v) => {
                let s = v.as_str().ok_or_else(|| {
                    ServerError::InvalidArgument("Argument 'thread_spec' must be a string (e.g. 'M16x2.0')".to_string())
                })?;
                let (d_mm, p_mm) = mcp_cad_core::parse_iso_metric_thread_spec(s).ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'thread_spec' '{s}'. Expected ISO metric format like 'M16x2.0', 'M10x1.5', or 'M16'."
                    ))
                })?;
                Some((d_mm * 0.001, p_mm * 0.001))
            }
            None => None,
        };

        let nominal_diameter = match nominal_dia_opt {
            Some(v) => {
                let raw = v.as_f64().filter(|x| x.is_finite() && *x > 0.0).ok_or_else(|| {
                    ServerError::InvalidArgument("Argument 'nominal_diameter' must be > 0".to_string())
                })?;
                raw * k_to_m
            }
            None => spec_parsed.unwrap().0,
        };

        let pitch = match params
            .get("pitch")
            .or_else(|| args.get("pitch"))
            .filter(|v| !v.is_null())
        {
            Some(v) => {
                let raw = v.as_f64().filter(|x| x.is_finite() && *x > 0.0).ok_or_else(|| {
                    ServerError::InvalidArgument("Argument 'pitch' must be > 0".to_string())
                })?;
                raw * k_to_m
            }
            None => match spec_parsed {
                Some((_, p)) => p,
                None => mcp_cad_core::iso_metric_coarse_pitch_mm(nominal_diameter * 1000.0)
                    .map(|p_mm| p_mm * 0.001)
                    .ok_or_else(|| {
                        ServerError::InvalidArgument(
                            "Missing 'pitch' for non-standard 'nominal_diameter'".to_string(),
                        )
                    })?,
            },
        };

        let is_internal = params
            .get("is_internal")
            .or_else(|| args.get("is_internal"))
            .and_then(|v| v.as_bool())
            .unwrap_or(false);

        let clearance = match params
            .get("clearance")
            .or_else(|| args.get("clearance"))
            .filter(|v| !v.is_null())
        {
            Some(v) => {
                let raw = v.as_f64().filter(|x| x.is_finite() && *x >= 0.0).ok_or_else(|| {
                    ServerError::InvalidArgument("Argument 'clearance' must be >= 0".to_string())
                })?;
                raw * k_to_m
            }
            None => 0.0,
        };

        let parse_chamfer_opt = |key: &str, default_on: bool| -> Result<Option<f64>, ServerError> {
            match params.get(key).or_else(|| args.get(key)) {
                None => Ok(if default_on { Some(0.75 * pitch) } else { None }),
                Some(Value::Null) => Ok(None),
                Some(Value::Bool(b)) => Ok(if *b { Some(0.75 * pitch) } else { None }),
                Some(v) => {
                    let raw = v.as_f64().filter(|x| x.is_finite() && *x >= 0.0).ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Argument '{key}' must be a boolean or non-negative number"
                        ))
                    })?;
                    Ok(if raw > 0.0 { Some(raw * k_to_m) } else { None })
                }
            }
        };
        let lead_in_chamfer = parse_chamfer_opt("lead_in_chamfer", false)?;
        let lead_out_chamfer = parse_chamfer_opt("lead_out_chamfer", false)?;

        let (feature_id, aabb, volume_m3, mesh_clone, part_rev, start_z) = {
            let part = state
                .parts
                .get_mut(part_id)
                .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

            let start_z = explicit_start_z.unwrap_or_else(|| {
                if !part.mesh().vertices.is_empty() {
                    mcp_cad_core::csg::default_helical_start_z(part.mesh())
                } else {
                    -height * 0.5
                }
            });

            let prev_dag = part.dag.clone();
            let prev_mesh = part.mesh.clone();
            let prev_cached_mesh = part.cached_mesh.clone();
            let prev_cached_settings = part.cached_settings.clone();
            let prev_revision = part.revision;
            part.ensure_imported_mesh_in_dag();
            let feature_id = part.dag.add_feature(
                FeatureOp::CutMetricThread {
                    nominal_diameter,
                    pitch,
                    height,
                    start_z,
                    is_internal,
                    is_right_hand,
                    clearance,
                    lead_in_chamfer,
                    lead_out_chamfer,
                },
                None,
            );
            if let Err(e) = part.rebuild_appended() {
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
                start_z,
            )
        };

        let warnings = if let Some(part) = state.parts.get(part_id) {
            state.check_scale_sanity(part, &[nominal_diameter, pitch, height], None, unit)
        } else {
            Vec::new()
        };

        state.send_gui_mesh(&mesh_clone);
        if state.physics_world.has_part(part_id) {
            if let Some(part) = state.parts.get(part_id) {
                if !part.mesh().vertices.is_empty() {
                    let _ = state.physics_world.update_part_collider(part);
                }
            }
        }

        let mut resp = json!({
            "part_id": part_id,
            "feature_id": feature_id.to_string(),
            "revision": part_rev,
            "status": "metric_thread_cut",
            "nominal_diameter": nominal_diameter * k_from_m,
            "pitch": pitch * k_from_m,
            "is_internal": is_internal,
            "start_z": start_z * k_from_m,
            "lead_in_chamfer": lead_in_chamfer.map(|c| c * k_from_m),
            "lead_out_chamfer": lead_out_chamfer.map(|c| c * k_from_m),
            "bounding_box": {
                "min": scale_vec3(aabb.min, k_from_m),
                "max": scale_vec3(aabb.max, k_from_m),
                "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
            },
            "volume": volume_m3 * k_from_m.powi(3),
            "volume_m3": volume_m3,
            "length_unit": unit.as_str(),
            "units": unit.units_metadata(),
            "warnings": warnings,
        });
        super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
        return Ok(resp);
    }

    let helix_radius_raw = params
        .get("helix_radius")
        .or_else(|| args.get("helix_radius"))
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'helix_radius' (or provide 'thread_spec' / 'nominal_diameter' for ISO metric threads)".to_string()))?;
    if !helix_radius_raw.is_finite() || helix_radius_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'helix_radius' must be > 0".to_string(),
        ));
    }
    let helix_radius = helix_radius_raw * k_to_m;

    let groove_radius_raw = params
        .get("groove_radius")
        .or_else(|| args.get("groove_radius"))
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'groove_radius'".to_string()))?;
    if !groove_radius_raw.is_finite() || groove_radius_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'groove_radius' must be > 0".to_string(),
        ));
    }
    let groove_radius = groove_radius_raw * k_to_m;

    let pitch_raw = params
        .get("pitch")
        .or_else(|| args.get("pitch"))
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'pitch'".to_string()))?;
    if !pitch_raw.is_finite() || pitch_raw <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'pitch' must be > 0".to_string(),
        ));
    }
    let pitch = pitch_raw * k_to_m;

    let profile_type = params
        .get("profile_type")
        .or_else(|| args.get("profile_type"))
        .and_then(|v| v.as_str())
        .unwrap_or("circular")
        .to_string();

    let default_starts = if profile_type == "metric_60" { 1 } else { 2 };
    let starts = params
        .get("starts")
        .or_else(|| args.get("starts"))
        .and_then(|v| v.as_u64())
        .map(|s| s as usize)
        .unwrap_or(default_starts);
    if starts == 0 {
        return Err(ServerError::InvalidArgument(
            "Argument 'starts' must be >= 1".to_string(),
        ));
    }

    let (feature_id, aabb, volume_m3, mesh_clone, part_rev, start_z) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        // When `start_z` is omitted, align the helical sweep start with `bounding_box.min[2]`
        // for upright parts, centered `-0.5 * axial_span` for tilted coaxial workpieces (P3-T17),
        // or `-height / 2` if the part is empty (P2-T19).
        let start_z = explicit_start_z.unwrap_or_else(|| {
            if !part.mesh().vertices.is_empty() {
                mcp_cad_core::csg::default_helical_start_z(part.mesh())
            } else {
                -height * 0.5
            }
        });

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;
        part.ensure_imported_mesh_in_dag();
        let feature_id = part.dag.add_feature(
            FeatureOp::CutHelicalGroove {
                helix_radius,
                groove_radius,
                pitch,
                height,
                start_z,
                starts,
                is_right_hand,
                profile_type,
            },
            None,
        );
        if let Err(e) = part.rebuild_appended() {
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
            start_z,
        )
    };

    let warnings = if let Some(part) = state.parts.get(part_id) {
        state.check_scale_sanity(part, &[helix_radius * 2.0, groove_radius, pitch, height], None, unit)
    } else {
        Vec::new()
    };

    state.send_gui_mesh(&mesh_clone);

    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "start_z": start_z * k_from_m,
        "status": "helical_groove_cut",
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

#[derive(Clone, Copy)]
enum BooleanOpKind {
    Difference,
    Union,
    Intersection,
}

impl BooleanOpKind {
    fn status_str(self) -> &'static str {
        match self {
            Self::Difference => "boolean_difference_applied",
            Self::Union => "union_applied",
            Self::Intersection => "intersection_applied",
        }
    }

    fn make_op(self, tool_mesh: mcp_cad_core::topology::TriangleMesh) -> FeatureOp {
        match self {
            Self::Difference => FeatureOp::BooleanDifferenceMesh { tool_mesh },
            Self::Union => FeatureOp::BooleanUnionMesh { tool_mesh },
            Self::Intersection => FeatureOp::BooleanIntersectionMesh { tool_mesh },
        }
    }
}

fn require_nonempty_str_arg<'a>(args: &'a Value, field: &str) -> Result<&'a str, ServerError> {
    match parse_opt_str_strict(args, field)? {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument '{field}' cannot be empty"
                )));
            }
            Ok(trimmed)
        }
        None => Err(ServerError::InvalidArgument(format!(
            "Missing required argument '{field}'"
        ))),
    }
}

fn execute_boolean_op(
    kind: BooleanOpKind,
    args: &Value,
    state: &mut EngineState,
) -> Result<Value, ServerError> {
    let target_part_id = require_nonempty_str_arg(args, "target_part_id")?.to_string();
    let tool_part_id = require_nonempty_str_arg(args, "tool_part_id")?.to_string();

    if target_part_id == tool_part_id {
        return Err(ServerError::InvalidArgument(
            "target_part_id and tool_part_id must be different parts".to_string(),
        ));
    }

    let keep_tool = parse_opt_bool_strict(args, "keep_tool")?.unwrap_or(true);
    let new_part_id = match parse_opt_str_strict(args, "new_part_id")? {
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

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let tool_mesh = {
        let tool_part = state
            .parts
            .get(&tool_part_id)
            .ok_or_else(|| ServerError::PartNotFound(tool_part_id.clone()))?;
        tool_part.mesh().clone()
    };

    if !state.parts.contains_key(&target_part_id) {
        return Err(ServerError::PartNotFound(target_part_id));
    }

    let (result_part_id, feature_id, vertices_count, triangles_count, aabb, volume_m3, mesh_clone, part_rev) =
        if let Some(ref nid) = new_part_id {
            let mut cloned_target = state.parts[&target_part_id].clone();
            cloned_target.id = nid.clone();
            cloned_target.ensure_imported_mesh_in_dag();
            let feature_id = cloned_target.dag.add_feature(kind.make_op(tool_mesh), None);
            cloned_target.rebuild_appended().map_err(ServerError::Cad)?;
            cloned_target.revision = 1;

            let aabb = cloned_target.bounding_box();
            let volume_m3 = cloned_target.volume();
            let mesh = cloned_target.mesh().clone();
            let part_rev = cloned_target.revision;
            let verts = mesh.vertices.len();
            let tris = mesh.triangle_count();
            state.parts.insert(nid.clone(), cloned_target);
            (
                nid.clone(),
                feature_id,
                verts,
                tris,
                aabb,
                volume_m3,
                mesh,
                part_rev,
            )
        } else {
            let target_part = state
                .parts
                .get_mut(&target_part_id)
                .ok_or_else(|| ServerError::PartNotFound(target_part_id.clone()))?;

            let prev_dag = target_part.dag.clone();
            let prev_mesh = target_part.mesh.clone();
            let prev_cached_mesh = target_part.cached_mesh.clone();
            let prev_cached_settings = target_part.cached_settings.clone();
            let prev_revision = target_part.revision;
            target_part.ensure_imported_mesh_in_dag();
            let feature_id = target_part.dag.add_feature(kind.make_op(tool_mesh), None);
            if let Err(e) = target_part.rebuild_appended() {
                target_part.dag = prev_dag;
                target_part.mesh = prev_mesh;
                target_part.cached_mesh = prev_cached_mesh;
                target_part.cached_settings = prev_cached_settings;
                target_part.revision = prev_revision;
                return Err(ServerError::Cad(e));
            }

            let aabb = target_part.bounding_box();
            let volume_m3 = target_part.volume();
            let mesh = target_part.mesh().clone();
            let part_rev = target_part.revision;
            (
                target_part_id.clone(),
                feature_id,
                mesh.vertices.len(),
                mesh.triangle_count(),
                aabb,
                volume_m3,
                mesh,
                part_rev,
            )
        };

    let deleted_tool = if !keep_tool {
        state.parts.remove(&tool_part_id);
        let _ = state.physics_world.remove_part(&tool_part_id);
        state.fea.remove_part(&tool_part_id);
        state.requirements.part_requirements.remove(&tool_part_id);
        state.requirements.part_auto_check.remove(&tool_part_id);
        true
    } else {
        false
    };

    let warnings = if let Some(result_part) = state.parts.get(&result_part_id) {
        state.check_scale_sanity(result_part, &[], None, unit)
    } else {
        Vec::new()
    };

    state.send_gui_mesh(&mesh_clone);

    if let Some(result_part) = state.parts.get(&result_part_id) {
        if !result_part.mesh().vertices.is_empty() {
            let _ = state.physics_world.update_part_collider(result_part);
        }
    }

    let mut resp = json!({
        "part_id": result_part_id,
        "target_part_id": target_part_id,
        "tool_part_id": tool_part_id,
        "keep_tool": keep_tool,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "status": kind.status_str(),
        "vertices_count": vertices_count,
        "triangles_count": triangles_count,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    if let Some(obj) = resp.as_object_mut() {
        if new_part_id.is_some() {
            obj.insert("new_part_id".to_string(), json!(result_part_id));
        }
        if deleted_tool {
            obj.insert("deleted_tool".to_string(), json!(true));
        }
    }
    super::requirements::attach_auto_check_if_enabled(state, Some(&result_part_id), &mut resp);
    Ok(resp)
}

/// 9. `boolean_difference`: Subtracts tool_part from target_part.
pub fn boolean_difference(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    execute_boolean_op(BooleanOpKind::Difference, args, state)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ImportStlUnit {
    Mm,
    M,
    Auto,
}

/// `import_stl`: Imports an external 3D STL file (ASCII or binary) as a new Part and displays it in the viewport.
pub fn import_stl(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let mut resolved_filepath: Option<&str> = None;
    for field in ["filepath", "file_path"] {
        if let Some(raw_fp) = parse_opt_str_strict(args, field)? {
            let trimmed = raw_fp.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument '{field}' cannot be empty"
                )));
            }
            if resolved_filepath.is_none() {
                resolved_filepath = Some(trimmed);
            }
        }
    }
    let filepath = resolved_filepath.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'filepath'".to_string())
    })?;

    let explicit_name = match parse_opt_str_strict(args, "name")? {
        Some(raw_name) => {
            let trimmed = raw_name.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'name' cannot be empty".to_string(),
                ));
            }
            Some(trimmed.to_string())
        }
        None => None,
    };

    let material_name = match parse_opt_str_strict(args, "material")? {
        Some(raw_mat) => {
            let trimmed = raw_mat.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'material': cannot be empty".to_string(),
                ));
            }
            trimmed
        }
        None => "steel_structural_aisi1020",
    };

    let material = state
        .materials
        .get(material_name)
        .cloned()
        .ok_or_else(|| {
            let available: Vec<_> = state.materials.list().into_iter().map(|m| m.name.as_str()).collect();
            ServerError::InvalidArgument(format!(
                "Material '{}' not found in registry. Available presets: {}",
                material_name,
                available.join(", ")
            ))
        })?;

    let part_id = resolve_optional_part_id(args)?;

    if state.parts.contains_key(&part_id) {
        return Err(ServerError::InvalidArgument(format!("Part with id '{}' already exists", part_id)));
    }

    let is_fixed = parse_opt_bool_strict(args, "is_fixed")?.unwrap_or(false);

    let stl_unit_mode = match parse_opt_str_strict(args, "stl_unit")? {
        None => ImportStlUnit::Mm,
        Some(s) => match s.trim().to_ascii_lowercase().as_str() {
            "mm" | "millimeter" | "millimeters" | "millimetre" | "millimetres" => ImportStlUnit::Mm,
            "m" | "meter" | "meters" | "metre" | "metres" => ImportStlUnit::M,
            "auto" => ImportStlUnit::Auto,
            other => {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'stl_unit' '{other}'. Supported values are 'mm', 'm', and 'auto'."
                )));
            }
        },
    };

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let resolved_path = crate::path_safety::resolve_workspace_path(filepath, "filepath")?;
    let path = resolved_path.as_path();
    let default_name = path
        .file_stem()
        .map(|s| s.to_string_lossy().to_string())
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "imported_stl".to_string());
    let part_name = explicit_name.unwrap_or(default_name);

    let mut mesh = mcp_cad_core::import_stl_file(path)?;
    let raw_dims = mesh.bounding_box().dimensions();
    let max_extent = raw_dims[0].abs().max(raw_dims[1].abs()).max(raw_dims[2].abs());
    let stl_unit_applied = match stl_unit_mode {
        ImportStlUnit::Mm => "mm",
        ImportStlUnit::M => "m",
        ImportStlUnit::Auto => {
            if max_extent > 10.0 {
                "mm"
            } else {
                "m"
            }
        }
    };
    if stl_unit_applied == "mm" {
        mesh.scale([0.001, 0.001, 0.001]);
    }

    let mut part = Part::new(&part_id, &part_name, material);
    part.is_fixed = is_fixed;
    part.mesh = mesh.clone();
    part.ensure_imported_mesh_in_dag();
    part.bump_revision();

    if !part.mesh.vertices.is_empty() {
        let _ = state.physics_world.add_part(&part, !part.is_fixed);
    }

    let warnings = state.check_scale_sanity(&part, &[], None, unit);
    let bbox = mesh.bounding_box();
    let summary = part.summary();
    let volume_m3 = summary.volume;
    let mass_kg = summary.mass;
    let part_revision = part.revision;

    state.send_gui_mesh(&mesh);
    state.parts.insert(part_id.clone(), part);

    let mut resp = json!({
        "part_id": part_id,
        "name": part_name,
        "is_fixed": is_fixed,
        "revision": part_revision,
        "vertices_count": mesh.vertices.len(),
        "triangles_count": mesh.indices.len(),
        "bounding_box": {
            "min": scale_vec3(bbox.min, k_from_m),
            "max": scale_vec3(bbox.max, k_from_m),
            "dimensions": scale_vec3(bbox.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "mass_kg": mass_kg,
        "mass": mass_kg,
        "status": "stl_imported",
        "stl_unit_applied": stl_unit_applied,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(&part_id), &mut resp);
    Ok(resp)
}

/// Helper function to parse tessellation quality preset and tolerances.
fn resolve_tessellation_settings(
    quality_opt: Option<&str>,
    chord_tolerance: Option<f64>,
    angular_tolerance_deg: Option<f64>,
    max_edge_length: Option<f64>,
    default_quality: &str,
) -> Result<(TessellationSettings, String), ServerError> {
    if let Some(c) = chord_tolerance {
        if !c.is_finite() || c <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "'chord_tolerance' must be greater than 0".to_string(),
            ));
        }
    }
    if let Some(a) = angular_tolerance_deg {
        if !a.is_finite() || a <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "'angular_tolerance_deg' must be greater than 0".to_string(),
            ));
        }
    }
    if let Some(m) = max_edge_length {
        if !m.is_finite() || m <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "'max_edge_length' must be greater than 0".to_string(),
            ));
        }
    }

    let q_str = quality_opt.unwrap_or(default_quality).to_lowercase();
    let is_custom = chord_tolerance.is_some() || angular_tolerance_deg.is_some() || max_edge_length.is_some();

    if is_custom {
        let base_settings = match q_str.as_str() {
            "coarse" => TessellationSettings::coarse(),
            "medium" => TessellationSettings::medium(),
            "fine" => TessellationSettings::fine(),
            other if quality_opt.is_some() => {
                return Err(ServerError::InvalidArgument(format!(
                    "Unknown 'quality' preset '{other}'. Supported: coarse, medium, fine"
                )));
            }
            _ => TessellationSettings::fine(),
        };

        let chord_tol = chord_tolerance.unwrap_or(base_settings.chord_tolerance);
        let ang_tol = angular_tolerance_deg.unwrap_or(base_settings.angular_tolerance_deg);
        let max_edge = max_edge_length.or(base_settings.max_edge_length);

        let settings = TessellationSettings::custom(chord_tol, ang_tol, max_edge);
        Ok((settings, "custom".to_string()))
    } else {
        match q_str.as_str() {
            "coarse" => Ok((TessellationSettings::coarse(), "coarse".to_string())),
            "medium" => Ok((TessellationSettings::medium(), "medium".to_string())),
            "fine" => Ok((TessellationSettings::fine(), "fine".to_string())),
            other => Err(ServerError::InvalidArgument(format!(
                "Unknown 'quality' preset '{other}'. Supported: coarse, medium, fine"
            ))),
        }
    }
}

/// `export_stl`: Exports one part (via `part_id` + `filepath`) or multiple parts in parallel
/// (via `output_dir` + optional `part_ids`) to STL file(s) (ASCII or compact Binary) with adaptive tessellation.
pub fn export_stl(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let binary = parse_opt_bool_strict(args, "binary")?.unwrap_or(true);

    let stl_unit = match parse_opt_str_strict(args, "stl_unit")? {
        None => LengthUnit::Mm,
        Some(s) => match s.trim().to_ascii_lowercase().as_str() {
            "mm" | "millimeter" | "millimeters" | "millimetre" | "millimetres" => LengthUnit::Mm,
            "m" | "meter" | "meters" | "metre" | "metres" => LengthUnit::M,
            other => {
                return Err(ServerError::InvalidArgument(format!(
                    "Invalid 'stl_unit' '{other}'. Supported values are 'mm' and 'm'."
                )));
            }
        },
    };
    let stl_scale = if stl_unit == LengthUnit::Mm { 1000.0 } else { 1.0 };

    let quality = match parse_opt_str_strict(args, "quality")? {
        Some(raw_q) => {
            let trimmed = raw_q.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'quality' cannot be empty".to_string(),
                ));
            }
            Some(trimmed)
        }
        None => None,
    };

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();

    let chord_tolerance = parse_opt_f64_strict(args, "chord_tolerance")?.map(|c| c * k_to_m);
    let angular_tolerance_deg = parse_opt_f64_strict(args, "angular_tolerance_deg")?;
    let max_edge_length = parse_opt_f64_strict(args, "max_edge_length")?.map(|m| m * k_to_m);

    let use_current_mesh = quality
        .is_some_and(|q| q.eq_ignore_ascii_case("current"))
        && chord_tolerance.is_none()
        && angular_tolerance_deg.is_none()
        && max_edge_length.is_none();

    let (settings_opt, quality_applied) = if use_current_mesh {
        (None, "current".to_string())
    } else {
        let (s, q) = resolve_tessellation_settings(
            quality,
            chord_tolerance,
            angular_tolerance_deg,
            max_edge_length,
            "fine",
        )?;
        (Some(s), q)
    };

    // Parallel batch multi-part STL export mode when `output_dir` (or `directory`) is provided
    let output_dir_arg = parse_opt_str_strict(args, "output_dir")?
        .or(parse_opt_str_strict(args, "directory")?);
    if let Some(raw_dir) = output_dir_arg {
        let trimmed_dir = raw_dir.trim();
        if trimmed_dir.is_empty() {
            return Err(ServerError::InvalidArgument(
                "Argument 'output_dir' cannot be empty".to_string(),
            ));
        }
        let resolved_dir = crate::path_safety::resolve_workspace_path(trimmed_dir, "output_dir")?;

        let selected_ids: Vec<String> = match args.get("part_ids") {
            Some(Value::Array(arr)) => {
                if arr.is_empty() {
                    return Err(ServerError::InvalidArgument(
                        "Argument 'part_ids' cannot be empty".to_string(),
                    ));
                }
                let mut ids = Vec::with_capacity(arr.len());
                for (idx, item) in arr.iter().enumerate() {
                    let s = item.as_str().map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Invalid 'part_ids[{idx}]': must be a non-empty string"
                        ))
                    })?;
                    if !state.parts.contains_key(s) {
                        return Err(ServerError::PartNotFound(s.to_string()));
                    }
                    ids.push(s.to_string());
                }
                ids
            }
            Some(Value::Null) | None => {
                let mut ids: Vec<String> = state
                    .parts
                    .values()
                    .filter(|p| !p.mesh().vertices.is_empty() || !p.dag.nodes.is_empty())
                    .map(|p| p.id.clone())
                    .collect();
                ids.sort();
                if ids.is_empty() {
                    return Err(ServerError::InvalidArgument(
                        "No non-empty parts available in scene for batch STL export".to_string(),
                    ));
                }
                ids
            }
            Some(_) => {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'part_ids': must be an array of non-empty strings".to_string(),
                ));
            }
        };

        std::fs::create_dir_all(&resolved_dir)?;

        // Prepare lightweight snapshots for parallel tessellation + buffered disk I/O
        let jobs: Vec<(String, Part, std::path::PathBuf)> = selected_ids
            .iter()
            .map(|pid| {
                let part = state.parts[pid].clone();
                let safe_name: String = pid
                    .chars()
                    .map(|c| {
                        if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                            c
                        } else {
                            '_'
                        }
                    })
                    .collect();
                let file_path = resolved_dir.join(format!("{safe_name}.stl"));
                (pid.clone(), part, file_path)
            })
            .collect();

        type BatchExportItem = (String, String, usize, u64, Part);
        let export_results: Result<Vec<BatchExportItem>, ServerError> = jobs
            .into_par_iter()
            .map(|(pid, mut part, out_path)| {
                if let Some(ref settings) = settings_opt {
                    if !part.dag.nodes.is_empty() {
                        let prev_rev = part.revision;
                        part.tessellate(settings).map_err(ServerError::Cad)?;
                        part.revision = prev_rev;
                    }
                }
                if part.mesh().vertices.is_empty() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Cannot export empty part '{pid}' to STL. Add features first."
                    )));
                }
                if binary {
                    write_stl_binary_file_scaled(part.mesh(), stl_scale, &out_path)
                        .map_err(ServerError::Cad)?;
                } else {
                    write_stl_ascii_file_scaled(part.mesh(), &part.name, stl_scale, &out_path)
                        .map_err(ServerError::Cad)?;
                }
                let tri_count = part.mesh().triangle_count();
                let rev = part.revision;
                let disp = crate::path_safety::format_display_path(&out_path);
                Ok((pid, disp, tri_count, rev, part))
            })
            .collect();

        let exported = export_results?;
        let mut total_triangles = 0usize;
        let mut files_json = Vec::with_capacity(exported.len());
        for (pid, disp_path, tri_count, rev, updated_part) in exported {
            total_triangles += tri_count;
            if let Some(existing) = state.parts.get_mut(&pid) {
                existing.tessellation_cache = updated_part.tessellation_cache;
            }
            files_json.push(json!({
                "part_id": pid,
                "resolved_path": disp_path,
                "triangles_count": tri_count,
                "revision": rev,
            }));
        }

        return Ok(json!({
            "status": "batch_exported",
            "output_dir": trimmed_dir,
            "resolved_dir": crate::path_safety::format_display_path(&resolved_dir),
            "parts_exported": files_json.len(),
            "total_triangles": total_triangles,
            "files": files_json,
            "quality": quality_applied,
            "quality_applied": quality_applied,
            "stl_unit": stl_unit.as_str(),
            "stl_vertex_unit": stl_unit.as_str(),
            "length_unit": unit.as_str(),
            "units": unit.units_metadata(),
        }));
    }

    let part_id = match parse_opt_str_strict(args, "part_id")? {
        Some(raw_id) => {
            let trimmed = raw_id.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'part_id' cannot be empty".to_string(),
                ));
            }
            trimmed
        }
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'part_id'".to_string(),
            ));
        }
    };

    let mut resolved_filepath: Option<(&str, &str)> = None;
    for field in ["filepath", "file_path"] {
        if let Some(raw_fp) = parse_opt_str_strict(args, field)? {
            let trimmed = raw_fp.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(format!(
                    "Argument '{field}' cannot be empty"
                )));
            }
            if resolved_filepath.is_none() {
                resolved_filepath = Some((field, trimmed));
            }
        }
    }
    let (filepath_param, filepath) = resolved_filepath.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'filepath'".to_string())
    })?;

    // Validate workspace sandbox path BEFORE mutating or tessellating the part mesh.
    let resolved_path = crate::path_safety::resolve_workspace_path(filepath, filepath_param)?;

    let (triangles_count, part_revision) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        if part.dag.nodes.is_empty() && part.mesh().vertices.is_empty() {
            return Err(ServerError::InvalidArgument(
                "Cannot export empty part mesh to STL. Add features first.".to_string(),
            ));
        }

        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;

        if let Some(ref settings) = settings_opt {
            if !part.dag.nodes.is_empty() {
                if let Err(e) = part.tessellate(settings) {
                    part.mesh = prev_mesh;
                    part.cached_mesh = prev_cached_mesh;
                    part.cached_settings = prev_cached_settings;
                    part.revision = prev_revision;
                    return Err(ServerError::Cad(e));
                }
            }
        }
        part.revision = prev_revision;

        if part.mesh().vertices.is_empty() {
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            return Err(ServerError::InvalidArgument(
                "Cannot export empty part mesh to STL. Add features first.".to_string(),
            ));
        }

        let path = resolved_path.as_path();
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                if let Err(e) = std::fs::create_dir_all(parent) {
                    part.mesh = prev_mesh;
                    part.cached_mesh = prev_cached_mesh;
                    part.cached_settings = prev_cached_settings;
                    return Err(ServerError::Io(e));
                }
            }
        }

        let write_res = if binary {
            write_stl_binary_file_scaled(part.mesh(), stl_scale, path)
        } else {
            write_stl_ascii_file_scaled(part.mesh(), &part.name, stl_scale, path)
        };
        if let Err(e) = write_res {
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            return Err(ServerError::Cad(e));
        }

        (part.mesh().triangle_count(), part.revision)
    };

    Ok(json!({
        "part_id": part_id,
        "revision": part_revision,
        "filepath": filepath,
        "file_path": filepath,
        "resolved_path": crate::path_safety::format_display_path(&resolved_path),
        "triangles_count": triangles_count,
        "triangle_count": triangles_count,
        "quality": quality_applied,
        "quality_applied": quality_applied,
        "stl_unit": stl_unit.as_str(),
        "stl_vertex_unit": stl_unit.as_str(),
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// `tessellate_part`: Evaluates lazy adaptive tessellation on a CAD part with specified quality preset or custom tolerances.
///
/// All arguments are strictly validated (JSON type, non-empty strings, finite numbers) BEFORE
/// `part.tessellate(...)` runs, so invalid input never mutates the part mesh or revision (`P5-T127`).
pub fn tessellate_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = match parse_opt_str_strict(args, "part_id")? {
        Some(raw_id) => {
            let trimmed = raw_id.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'part_id' cannot be empty".to_string(),
                ));
            }
            trimmed
        }
        None => {
            return Err(ServerError::InvalidArgument(
                "Missing required argument 'part_id'".to_string(),
            ));
        }
    };

    let quality = match parse_opt_str_strict(args, "quality")? {
        Some(raw_q) => {
            let trimmed = raw_q.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'quality' cannot be empty".to_string(),
                ));
            }
            Some(trimmed)
        }
        None => None,
    };

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let chord_tolerance = parse_opt_f64_strict(args, "chord_tolerance")?.map(|c| c * k_to_m);
    let angular_tolerance_deg = parse_opt_f64_strict(args, "angular_tolerance_deg")?;
    let max_edge_length = parse_opt_f64_strict(args, "max_edge_length")?.map(|m| m * k_to_m);

    let (settings, quality_applied) = resolve_tessellation_settings(
        quality,
        chord_tolerance,
        angular_tolerance_deg,
        max_edge_length,
        "medium",
    )?;

    let (mesh_clone, volume_m3, part_revision) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        let prev_revision = part.revision;
        if !part.dag.nodes.is_empty() {
            let prev_mesh = part.mesh.clone();
            let prev_cached_mesh = part.cached_mesh.clone();
            let prev_cached_settings = part.cached_settings.clone();
            if let Err(e) = part.tessellate(&settings) {
                part.mesh = prev_mesh;
                part.cached_mesh = prev_cached_mesh;
                part.cached_settings = prev_cached_settings;
                part.revision = prev_revision;
                return Err(ServerError::Cad(e));
            }
        }
        part.revision = prev_revision;

        (part.mesh().clone(), part.volume(), part.revision)
    };

    state.send_gui_mesh(&mesh_clone);

    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let vertex_count = mesh_clone.vertices.len();
    let triangle_count = mesh_clone.triangle_count();
    let volume_unit = volume_m3 * k_from_m.powi(3);

    Ok(json!({
        "part_id": part_id,
        "revision": part_revision,
        "quality_applied": quality_applied,
        "vertex_count": vertex_count,
        "vertices_count": vertex_count,
        "triangle_count": triangle_count,
        "triangles_count": triangle_count,
        "volume": volume_unit,
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// Formats a single `FaceInfo` (stored in SI meters) into the requested output `LengthUnit`.
fn format_face_info(f: &mcp_cad_core::FaceInfo, k_from_m: f64, k_area: f64) -> Value {
    json!({
        "id": f.id,
        "name": f.name,
        "aliases": f.aliases,
        "role": f.role,
        "kind": f.kind,
        "origin_feature": f.origin_feature,
        "area": f.area * k_area,
        "area_m2": f.area,
        "centroid": scale_vec3(f.centroid, k_from_m),
        "sample_point": scale_vec3(f.sample_point, k_from_m),
        "normal_or_axis": f.normal_or_axis,
        "radius": f.radius.map(|r| r * k_from_m),
        "triangles_count": f.triangles_count,
    })
}

fn vec3_dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn vec3_cosine_similarity(a: [f64; 3], b: [f64; 3]) -> f64 {
    let na = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let nb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
    if na < 1e-12 || nb < 1e-12 {
        return 0.0;
    }
    (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb)
}

fn parse_face_kind(s: &str) -> Result<mcp_cad_core::FaceKind, ServerError> {
    mcp_cad_core::FaceKind::from_str_ignore_case(s).ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Invalid face kind '{s}' in 'where' filter. Supported: plane, planar, cylinder, cylindrical, cone, conical, sphere, spherical, torus, toroidal, helical, other, freeform"
        ))
    })
}

fn resolve_face_by_name<'a>(
    faces: &'a [mcp_cad_core::FaceInfo],
    target: &str,
) -> Result<&'a mcp_cad_core::FaceInfo, ServerError> {
    // 0. Wildcard prefix match (e.g. "hole_wall:*" or "cut:*")
    if let Some(prefix) = target.strip_suffix('*') {
        let matched: Vec<&mcp_cad_core::FaceInfo> = faces
            .iter()
            .filter(|f| {
                f.name.starts_with(prefix)
                    || f.role.starts_with(prefix)
                    || f.aliases.iter().any(|a| a.starts_with(prefix))
            })
            .collect();
        if matched.len() == 1 {
            return Ok(matched[0]);
        }
        if matched.len() > 1 {
            let candidates: Vec<String> = matched
                .iter()
                .map(|f| format!("id={} ({})", f.id, f.name))
                .collect();
            return Err(ServerError::InvalidArgument(format!(
                "AMBIGUOUS_FACE_SELECTOR: Ambiguous face selector '{target}' matched {} faces: [{}]",
                matched.len(),
                candidates.join(", ")
            )));
        }
        let available: Vec<&str> = faces.iter().map(|f| f.name.as_str()).collect();
        return Err(ServerError::InvalidArgument(format!(
            "FACE_NOT_FOUND: Face not found for selector '{target}'. Available faces: [{}]",
            available.join(", ")
        )));
    }

    // 1. Exact canonical name match
    let exact: Vec<&mcp_cad_core::FaceInfo> = faces.iter().filter(|f| f.name == target).collect();
    if exact.len() == 1 {
        return Ok(exact[0]);
    }
    if exact.len() > 1 {
        let candidates: Vec<String> = exact
            .iter()
            .map(|f| format!("id={} ({})", f.id, f.name))
            .collect();
        return Err(ServerError::InvalidArgument(format!(
            "AMBIGUOUS_FACE_SELECTOR: Ambiguous face selector '{target}' matched {} faces: [{}]",
            exact.len(),
            candidates.join(", ")
        )));
    }

    // 2. Alias or role match
    let matched: Vec<&mcp_cad_core::FaceInfo> = faces
        .iter()
        .filter(|f| f.role == target || f.aliases.iter().any(|a| a == target))
        .collect();
    if matched.len() == 1 {
        return Ok(matched[0]);
    }
    if matched.len() > 1 {
        let candidates: Vec<String> = matched
            .iter()
            .map(|f| format!("id={} ({})", f.id, f.name))
            .collect();
        return Err(ServerError::InvalidArgument(format!(
            "AMBIGUOUS_FACE_SELECTOR: Ambiguous face selector '{target}' matched {} faces: [{}]",
            matched.len(),
            candidates.join(", ")
        )));
    }

    let available: Vec<&str> = faces.iter().map(|f| f.name.as_str()).collect();
    Err(ServerError::InvalidArgument(format!(
        "FACE_NOT_FOUND: Face not found for selector '{target}'. Available faces: [{}]",
        available.join(", ")
    )))
}

/// Resolves a `FaceSelector` (string name/alias, `{"face": ...}`, `{"face_id": ...}`,
/// `{"faces": [...]}`, or `{"where": {...}}`) against `mesh.faces`.
pub fn resolve_face_selector<'a>(
    mesh: &'a mcp_cad_core::TriangleMesh,
    selector: &Value,
    unit: LengthUnit,
) -> Result<Vec<&'a mcp_cad_core::FaceInfo>, ServerError> {
    let faces = &mesh.faces;
    if let Some(name) = selector.as_str() {
        return Ok(vec![resolve_face_by_name(faces, name)?]);
    }
    let obj = selector.as_object().ok_or_else(|| {
        ServerError::InvalidArgument(
            "Invalid 'face_selector': expected string or object with 'face', 'face_id', 'faces', or 'where'"
                .to_string(),
        )
    })?;

    if let Some(name_val) = obj.get("face") {
        let name = name_val.as_str().ok_or_else(|| {
            ServerError::InvalidArgument("Field 'face' in face_selector must be a string".to_string())
        })?;
        return Ok(vec![resolve_face_by_name(faces, name)?]);
    }

    if let Some(id_val) = obj.get("face_id") {
        if let Some(id) = id_val.as_u64() {
            let id = id as u32;
            let found = faces.iter().find(|f| f.id == id).ok_or_else(|| {
                let available: Vec<u32> = faces.iter().map(|f| f.id).collect();
                ServerError::InvalidArgument(format!(
                    "FACE_NOT_FOUND: Face not found with face_id={id}. Available face_ids: {available:?}"
                ))
            })?;
            return Ok(vec![found]);
        } else if let Some(name) = id_val.as_str() {
            return Ok(vec![resolve_face_by_name(faces, name)?]);
        } else {
            return Err(ServerError::InvalidArgument(
                "Field 'face_id' in face_selector must be a non-negative integer or face name string".to_string(),
            ));
        }
    }

    if let Some(arr_val) = obj.get("faces") {
        let arr = arr_val.as_array().ok_or_else(|| {
            ServerError::InvalidArgument("Field 'faces' in face_selector must be an array".to_string())
        })?;
        let mut out = Vec::new();
        for item in arr {
            for f in resolve_face_selector(mesh, item, unit)? {
                if !out.iter().any(|existing: &&mcp_cad_core::FaceInfo| existing.id == f.id) {
                    out.push(f);
                }
            }
        }
        return Ok(out);
    }

    let where_val = obj.get("where").unwrap_or(selector);
    let where_obj = where_val.as_object().ok_or_else(|| {
        ServerError::InvalidArgument("Field 'where' in face_selector must be an object".to_string())
    })?;

    let k_to_m = unit.to_meters_factor();
    let k_area_to_m2 = k_to_m * k_to_m;
    let tol_m = where_obj
        .get("tolerance")
        .and_then(|v| v.as_f64())
        .map(|t| t * k_to_m)
        .unwrap_or(1e-4); // default 0.1 mm = 1e-4 m

    let kind_filter = if let Some(kv) = where_obj.get("kind").and_then(|v| v.as_str()) {
        Some(parse_face_kind(kv)?)
    } else {
        None
    };
    let radius_filter = where_obj
        .get("radius")
        .and_then(|v| v.as_f64())
        .map(|r| r * k_to_m);
    let normal_filter = parse_vec3(where_val, "normal");
    let axis_filter = parse_vec3(where_val, "axis");
    let near_filter = parse_vec3(where_val, "near").map(|p| scale_vec3(p, k_to_m));
    let closest_filter = parse_vec3(where_val, "closest").map(|p| scale_vec3(p, k_to_m));
    let origin_filter = where_obj.get("origin_feature").and_then(|v| v.as_str());
    let role_filter = where_obj.get("role").and_then(|v| v.as_str());
    let min_area_filter = where_obj
        .get("min_area")
        .and_then(|v| v.as_f64())
        .map(|a| a * k_area_to_m2);
    let max_area_filter = where_obj
        .get("max_area")
        .and_then(|v| v.as_f64())
        .map(|a| a * k_area_to_m2);

    let mut candidates: Vec<&mcp_cad_core::FaceInfo> = faces
        .iter()
        .filter(|f| {
            if let Some(k) = kind_filter {
                if f.kind != k {
                    return false;
                }
            }
            if let Some(target_r) = radius_filter {
                match f.radius {
                    Some(r) if (r - target_r).abs() <= tol_m => {}
                    _ => return false,
                }
            }
            if let Some(n) = normal_filter {
                if vec3_cosine_similarity(f.normal_or_axis, n) < 0.99 {
                    return false;
                }
            }
            if let Some(ax) = axis_filter {
                if vec3_cosine_similarity(f.normal_or_axis, ax).abs() < 0.99 {
                    return false;
                }
            }
            if let Some(origin) = origin_filter {
                let matches_origin = f.origin_feature.as_deref() == Some(origin)
                    || f.aliases.iter().any(|a| a.starts_with(&format!("{origin}:")));
                if !matches_origin {
                    return false;
                }
            }
            if let Some(role) = role_filter {
                if f.role != role && !f.aliases.iter().any(|a| a == role || a.ends_with(&format!(":{role}"))) {
                    return false;
                }
            }
            if let Some(min_a) = min_area_filter {
                if f.area < min_a {
                    return false;
                }
            }
            if let Some(max_a) = max_area_filter {
                if f.area > max_a {
                    return false;
                }
            }
            if let Some(near_pt) = near_filter {
                let d = vec3_dist(f.centroid, near_pt).min(vec3_dist(f.sample_point, near_pt));
                if d > tol_m {
                    return false;
                }
            }
            true
        })
        .collect();

    if let Some(closest_pt) = closest_filter {
        candidates.sort_by(|a, b| {
            let da = vec3_dist(a.centroid, closest_pt).min(vec3_dist(a.sample_point, closest_pt));
            let db = vec3_dist(b.centroid, closest_pt).min(vec3_dist(b.sample_point, closest_pt));
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        });
        candidates.truncate(1);
    }

    if candidates.is_empty() {
        let available: Vec<&str> = faces.iter().map(|f| f.name.as_str()).collect();
        return Err(ServerError::InvalidArgument(format!(
            "FACE_NOT_FOUND: Face not found matching 'where' filter. Available faces: [{}]",
            available.join(", ")
        )));
    }

    Ok(candidates)
}

/// 21. `query_part_geometry`: Detailed geometry inspection of a part.
pub fn query_part_geometry(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let part = state
        .parts
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();
    let k_area = k_from_m.powi(2);
    let k_vol = k_from_m.powi(3);

    let inspection = part.inspect_geometry();
    let mesh_validation = mcp_cad_core::validate_mesh(&part.mesh, None);

    let planar_faces: Vec<Value> = inspection
        .detected_planar_faces
        .iter()
        .map(|f| {
            json!({
                "normal": f.normal,
                "center": scale_vec3(f.center, k_from_m),
                "area": f.area * k_area,
                "area_m2": f.area,
            })
        })
        .collect();

    let selected_faces: Vec<&mcp_cad_core::FaceInfo> = if let Some(sel) = args.get("face_selector") {
        resolve_face_selector(&part.mesh, sel, unit)?
    } else if let Some(where_val) = args.get("where") {
        let wrapper = json!({ "where": where_val });
        resolve_face_selector(&part.mesh, &wrapper, unit)?
    } else {
        part.mesh.faces.iter().collect()
    };

    let faces_json: Vec<Value> = selected_faces
        .into_iter()
        .map(|f| format_face_info(f, k_from_m, k_area))
        .collect();

    Ok(json!({
        "part_id": part_id,
        "bounding_box": {
            "min": scale_vec3(inspection.bounding_box.min, k_from_m),
            "max": scale_vec3(inspection.bounding_box.max, k_from_m),
            "dimensions": scale_vec3(inspection.bounding_box.dimensions(), k_from_m),
        },
        "volume": inspection.volume * k_vol,
        "volume_m3": inspection.volume,
        "mass": part.mass(),
        "mass_kg": part.mass(),
        "surface_area": inspection.surface_area * k_area,
        "surface_area_m2": inspection.surface_area,
        "center_of_mass": scale_vec3(inspection.center_of_mass, k_from_m),
        "faces_count": inspection.faces_count,
        "vertices_count": inspection.vertices_count,
        "faces": faces_json,
        "detected_planar_faces": planar_faces,
        "mesh_validation": mesh_validation,
        "revision": part.revision,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// Dev/diagnostic tool: `validate_mesh`: Performs thorough topology, manifoldness, and geometry validation.
pub fn validate_mesh_tool(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let part = state
        .parts
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    let expected_genus = args
        .get("expected_genus")
        .and_then(|v| v.as_i64())
        .map(|v| v as i32);

    let strict_slivers = args
        .get("strict_slivers")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let mut report =
        mcp_cad_core::diagnostics::validate_mesh_options(&part.mesh, expected_genus, strict_slivers);
    let vol_m3 = report.geometry.signed_volume;
    let area_m2 = part.surface_area();
    if (k_from_m - 1.0).abs() > 1e-12 {
        let k_vol = k_from_m.powi(3);
        for comp in &mut report.components {
            comp.min = scale_vec3(comp.min, k_from_m);
            comp.max = scale_vec3(comp.max, k_from_m);
            comp.signed_volume *= k_vol;
        }
        if let Some(ref mut details) = report.self_intersection_details {
            details.overall_min = scale_vec3(details.overall_min, k_from_m);
            details.overall_max = scale_vec3(details.overall_max, k_from_m);
            for s in &mut details.samples {
                s.min = scale_vec3(s.min, k_from_m);
                s.max = scale_vec3(s.max, k_from_m);
                s.center = scale_vec3(s.center, k_from_m);
            }
        }
    }
    let mut val = serde_json::to_value(&report).map_err(ServerError::Json)?;
    if let Some(obj) = val.as_object_mut() {
        obj.insert("part_id".to_string(), json!(part.id));
        obj.insert("revision".to_string(), json!(part.revision));
        obj.insert("volume_m3".to_string(), json!(vol_m3));
        obj.insert("surface_area_m2".to_string(), json!(area_m2));
        obj.insert("volume".to_string(), json!(vol_m3 * k_from_m.powi(3)));
        obj.insert(
            "surface_area".to_string(),
            json!(area_m2 * k_from_m.powi(2)),
        );
        obj.insert("length_unit".to_string(), json!(unit.as_str()));
        obj.insert("units".to_string(), unit.units_metadata());
    }
    Ok(val)
}

/// 22. `boolean_union`: Combines tool_part into target_part using CSG union.
pub fn boolean_union(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    execute_boolean_op(BooleanOpKind::Union, args, state)
}

/// 23. `boolean_intersection`: Intersects tool_part with target_part using CSG intersection.
pub fn boolean_intersection(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    execute_boolean_op(BooleanOpKind::Intersection, args, state)
}

/// 24. `transform_part`: Applies translation, rotation (RPY deg), and scale to a part's DAG.
pub fn transform_part(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let mut translation =
        scale_vec3(parse_vec3(args, "translation").unwrap_or([0.0, 0.0, 0.0]), k_to_m);
    let rotation_deg = parse_vec3(args, "rotation_deg")
        .or_else(|| parse_vec3(args, "rotation_rpy_deg"))
        .unwrap_or([0.0, 0.0, 0.0]);
    let scale = parse_vec3(args, "scale").unwrap_or([1.0, 1.0, 1.0]);

    if scale[0] == 0.0 || scale[1] == 0.0 || scale[2] == 0.0 {
        return Err(ServerError::InvalidArgument(
            "Scale components cannot be zero".to_string(),
        ));
    }

    // Optional `align_face`:
    //   - {"face": <selector>, "target_point"|"to_point": [x, y, z], "offset": 0.0}
    //   - {"source_face": <selector>, "target_part_id": "...", "target_face": <selector>, "offset": 0.0}
    if let Some(align_val) = args.get("align_face") {
        let align_obj = align_val.as_object().ok_or_else(|| {
            ServerError::InvalidArgument("Field 'align_face' must be an object".to_string())
        })?;
        let src_sel = align_obj
            .get("source_face")
            .or_else(|| align_obj.get("face"))
            .ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Missing 'source_face' or 'face' in 'align_face'".to_string(),
                )
            })?;
        let offset_m = align_obj
            .get("offset")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            * k_to_m;

        let src_part = state
            .parts
            .get(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;
        let src_faces = resolve_face_selector(src_part.mesh(), src_sel, unit)?;
        let src_f = src_faces[0];

        let target_pt = if let Some(pt) = parse_vec3(align_val, "target_point")
            .or_else(|| parse_vec3(align_val, "to_point"))
        {
            let pt_m = scale_vec3(pt, k_to_m);
            [
                pt_m[0] + src_f.normal_or_axis[0] * offset_m,
                pt_m[1] + src_f.normal_or_axis[1] * offset_m,
                pt_m[2] + src_f.normal_or_axis[2] * offset_m,
            ]
        } else {
            let tgt_part_id = align_obj
                .get("target_part_id")
                .and_then(|v| v.as_str())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(
                        "Missing 'target_part_id' or 'target_point' in 'align_face'".to_string(),
                    )
                })?;
            let tgt_sel = align_obj.get("target_face").ok_or_else(|| {
                ServerError::InvalidArgument("Missing 'target_face' in 'align_face'".to_string())
            })?;
            let tgt_part = state
                .parts
                .get(tgt_part_id)
                .ok_or_else(|| ServerError::PartNotFound(tgt_part_id.to_string()))?;
            let tgt_faces = resolve_face_selector(tgt_part.mesh(), tgt_sel, unit)?;
            let tgt_f = tgt_faces[0];
            [
                tgt_f.centroid[0] + tgt_f.normal_or_axis[0] * offset_m,
                tgt_f.centroid[1] + tgt_f.normal_or_axis[1] * offset_m,
                tgt_f.centroid[2] + tgt_f.normal_or_axis[2] * offset_m,
            ]
        };

        translation[0] += target_pt[0] - src_f.centroid[0];
        translation[1] += target_pt[1] - src_f.centroid[1];
        translation[2] += target_pt[2] - src_f.centroid[2];
    }

    // Optional `pivot_face`: rotate and scale about the centroid of the selected face
    if let Some(pivot_sel) = args.get("pivot_face") {
        let src_part = state
            .parts
            .get(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;
        let pivot_faces = resolve_face_selector(src_part.mesh(), pivot_sel, unit)?;
        let p = pivot_faces[0].centroid;

        // FeatureOp::Transform applies scale, then rotate_rpy_deg, then translate:
        // x' = R * (S * x) + t_final. To keep pivot `p` at `p + translation`, t_final = translation + p - R * (S * p).
        let mut dummy = mcp_cad_core::TriangleMesh::new(
            vec![mcp_cad_core::Vertex::new(p, [0.0, 0.0, 1.0])],
            vec![],
        );
        dummy.scale(scale);
        dummy.rotate_rpy_deg(rotation_deg[0], rotation_deg[1], rotation_deg[2]);
        let rsp = dummy.vertices[0].position;
        translation[0] += p[0] - rsp[0];
        translation[1] += p[1] - rsp[1];
        translation[2] += p[2] - rsp[2];
    }

    let (feature_id, aabb, volume_m3, mesh_clone, part_rev) = {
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
        let feature_id = part.dag.add_feature(
            FeatureOp::Transform {
                translation,
                rotation_deg,
                scale,
            },
            None,
        );
        if let Err(e) = part.rebuild() {
            part.dag = prev_dag;
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            part.revision = prev_revision;
            return Err(ServerError::Cad(e));
        }

        let aabb = part.bounding_box();
        let volume = part.volume();
        let mesh = part.mesh().clone();
        let part_rev = part.revision;
        (feature_id, aabb, volume, mesh, part_rev)
    };

    let warnings = if let Some(part) = state.parts.get(part_id) {
        state.check_scale_sanity(part, &[], None, unit)
    } else {
        Vec::new()
    };

    state.send_gui_mesh(&mesh_clone);

    if let Some(part) = state.parts.get(part_id) {
        if !part.mesh().vertices.is_empty() {
            let _ = state.physics_world.update_part_collider(part);
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "status": "transformed",
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
        "warnings": warnings,
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

/// 25. `define_material`: Registers a new engineering material with physical and mechanical properties.
pub fn define_material(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let id = parse_opt_str_strict(args, "id")?
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'id'".to_string()))?;

    if id.trim().is_empty() {
        return Err(ServerError::InvalidArgument("Material 'id' cannot be empty".to_string()));
    }

    let young_modulus_gpa = parse_opt_f64_strict(args, "young_modulus_gpa")?.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'young_modulus_gpa'".to_string())
    })?;

    if young_modulus_gpa <= 0.0 || !young_modulus_gpa.is_finite() {
        return Err(ServerError::InvalidArgument("Young's modulus must be greater than zero".to_string()));
    }

    let poisson_ratio = parse_opt_f64_strict(args, "poisson_ratio")?.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'poisson_ratio'".to_string())
    })?;

    if poisson_ratio <= 0.0 || poisson_ratio >= 0.5 || !poisson_ratio.is_finite() {
        return Err(ServerError::InvalidArgument("Poisson's ratio must be in range (0.0, 0.5)".to_string()));
    }

    let yield_strength_mpa = parse_opt_f64_strict(args, "yield_strength_mpa")?.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'yield_strength_mpa'".to_string())
    })?;

    if yield_strength_mpa <= 0.0 || !yield_strength_mpa.is_finite() {
        return Err(ServerError::InvalidArgument("Yield strength must be greater than zero".to_string()));
    }

    let density_kg_m3 = parse_opt_f64_strict(args, "density_kg_m3")?.ok_or_else(|| {
        ServerError::InvalidArgument("Missing required argument 'density_kg_m3'".to_string())
    })?;

    if density_kg_m3 <= 0.0 || !density_kg_m3.is_finite() {
        return Err(ServerError::InvalidArgument("Density must be greater than zero".to_string()));
    }

    let name = match parse_opt_str_strict(args, "name")? {
        Some(raw_name) => {
            let trimmed = raw_name.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'name': cannot be empty".to_string(),
                ));
            }
            Some(trimmed.to_string())
        }
        None => None,
    };
    let desc = name.clone().unwrap_or_else(|| id.to_string());

    let mut material = Material::new(
        id,
        young_modulus_gpa,
        poisson_ratio,
        yield_strength_mpa,
        density_kg_m3,
        &desc,
    );

    if let Some(mode_str) = parse_opt_str_strict(args, "failure_mode")? {
        let parsed_mode = mcp_cad_core::FailureMode::parse(mode_str)
            .map_err(|e| ServerError::InvalidArgument(format!("Invalid 'failure_mode': {e}")))?;
        material.failure_mode = parsed_mode;
        if parsed_mode == mcp_cad_core::FailureMode::Brittle {
            material.ultimate_strength_pa = yield_strength_mpa * 1.0e6;
            material.hardening_modulus_pa = 0.0;
            material.fracture_strain = 0.002;
            material.fracture_energy_j_m2 = 50.0;
            material.friction_coeff = 0.20;
        }
    }

    let ultimate_strength_pa = parse_opt_f64_strict(args, "ultimate_strength_pa")?;
    let ultimate_strength_mpa = parse_opt_f64_strict(args, "ultimate_strength_mpa")?;
    if let Some(uts_pa) = ultimate_strength_pa {
        material.ultimate_strength_pa = uts_pa;
    } else if let Some(uts_mpa) = ultimate_strength_mpa {
        material.ultimate_strength_pa = uts_mpa * 1.0e6;
    }

    let hardening_modulus_pa = parse_opt_f64_strict(args, "hardening_modulus_pa")?;
    let hardening_modulus_gpa = parse_opt_f64_strict(args, "hardening_modulus_gpa")?;
    if let Some(h_pa) = hardening_modulus_pa {
        material.hardening_modulus_pa = h_pa;
    } else if let Some(h_gpa) = hardening_modulus_gpa {
        material.hardening_modulus_pa = h_gpa * 1.0e9;
    }

    if let Some(ef) = parse_opt_f64_strict(args, "fracture_strain")? {
        material.fracture_strain = ef;
    }
    if let Some(gf) = parse_opt_f64_strict(args, "fracture_energy_j_m2")? {
        material.fracture_energy_j_m2 = gf;
    }
    if let Some(mu) = parse_opt_f64_strict(args, "friction_coeff")? {
        material.friction_coeff = mu;
    }

    material
        .validate()
        .map_err(|e| ServerError::InvalidArgument(e.to_string()))?;

    let ultimate_strength_pa = material.ultimate_strength_pa;
    let hardening_modulus_pa = material.hardening_modulus_pa;
    let fracture_strain = material.fracture_strain;
    let fracture_energy_j_m2 = material.fracture_energy_j_m2;
    let friction_coeff = material.friction_coeff;
    let failure_mode = material.failure_mode;

    state.materials.register(material.clone());

    if let Some(ref custom_name) = name {
        if custom_name != id {
            let mut alias_mat = material;
            alias_mat.name = custom_name.clone();
            alias_mat.description = format!("Alias for {}", id);
            state.materials.register(alias_mat);
        }
    }

    let unit = state.length_unit;

    Ok(json!({
        "status": "material_registered",
        "material_id": id,
        "properties": {
            "name": desc,
            "young_modulus_gpa": young_modulus_gpa,
            "young_modulus_pa": young_modulus_gpa * 1.0e9,
            "poisson_ratio": poisson_ratio,
            "yield_strength_mpa": yield_strength_mpa,
            "yield_strength_pa": yield_strength_mpa * 1.0e6,
            "ultimate_strength_pa": ultimate_strength_pa,
            "ultimate_strength_mpa": ultimate_strength_pa / 1.0e6,
            "hardening_modulus_pa": hardening_modulus_pa,
            "hardening_modulus_gpa": hardening_modulus_pa / 1.0e9,
            "fracture_strain": fracture_strain,
            "fracture_energy_j_m2": fracture_energy_j_m2,
            "friction_coeff": friction_coeff,
            "failure_mode": failure_mode.as_str(),
            "density_kg_m3": density_kg_m3,
        },
        "units": unit.units_metadata(),
    }))
}

/// 26. `batch_cad_operations`: Sequentially executes a pipeline of MCP CAD operations with `$ref` bindings.
pub fn batch_cad_operations(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let (resp, _) = super::batch::execute_batch_with_images(args, state)?;
    Ok(resp)
}

/// 28. `optimize_feature_tree`: Runs the Cost-Based CAD Query Optimizer (CBO) on a part's parametric FeatureTree (DAG).
pub fn optimize_feature_tree(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = args
        .get("part_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'part_id'".to_string()))?;

    let apply = args
        .get("apply")
        .or_else(|| args.get("apply_best_plan"))
        .and_then(|v| v.as_bool())
        .unwrap_or(true);

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();
    let k_vol = k_from_m.powi(3);

    let (mut report, mesh_opt, part_rev, vol_m3) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        let report = part.optimize_dag(apply)?;
        let mesh = if apply {
            Some(part.mesh().clone())
        } else {
            None
        };
        let rev = part.revision;
        let v_m3 = part.volume();
        (report, mesh, rev, v_m3)
    };

    if let Some(mesh_clone) = mesh_opt {
        state.send_gui_mesh(&mesh_clone);
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    for node in &mut report.logical_plan.dag {
        node.op = scale_feature_op_from_meters(&node.op, k_from_m);
    }
    for node in &mut report.physical_plan.dag {
        node.op = scale_feature_op_from_meters(&node.op, k_from_m);
    }
    for plan in &mut report.candidate_plans {
        for node in &mut plan.dag {
            node.op = scale_feature_op_from_meters(&node.op, k_from_m);
        }
    }

    let mut val = serde_json::to_value(&report).map_err(ServerError::Json)?;
    if let Some(obj) = val.as_object_mut() {
        obj.insert("revision".to_string(), json!(part_rev));
        obj.insert("volume".to_string(), json!(vol_m3 * k_vol));
        obj.insert("volume_m3".to_string(), json!(vol_m3));
        obj.insert("length_unit".to_string(), json!(unit.as_str()));
        obj.insert("units".to_string(), unit.units_metadata());
        if let Some(eq_obj) = obj
            .get_mut("equivalence_verification")
            .and_then(|v| v.as_object_mut())
        {
            eq_obj.insert(
                "volume_before".to_string(),
                json!(report.equivalence_verification.volume_before_m3 * k_vol),
            );
            eq_obj.insert(
                "volume_after".to_string(),
                json!(report.equivalence_verification.volume_after_m3 * k_vol),
            );
        }
    }
    if apply {
        super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut val);
    }
    Ok(val)
}

/// 37. `check_gear_strength`: Rapid analytical evaluation of spur gear tooth bending (Lewis / Barth) and pitting (Hertz / AGMA).
pub fn check_gear_strength(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    // 1. Inspect optional part_id for default gear parameters from DAG and material
    let part_id = match parse_opt_str_strict(args, "part_id")? {
        Some(pid) => {
            if pid.trim().is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'part_id': cannot be empty".to_string(),
                ));
            }
            Some(pid)
        }
        None => None,
    };
    let mut part_module_m = None;
    let mut part_teeth = None;
    let mut part_face_width_m = None;
    let mut part_pa_deg = None;
    let mut part_material: Option<Material> = None;

    if let Some(pid) = part_id {
        let part = state
            .parts
            .get(pid)
            .ok_or_else(|| ServerError::PartNotFound(pid.to_string()))?;
        part_material = Some(part.material.clone());

        for node in &part.dag.nodes {
            if !node.enabled {
                continue;
            }
            if let mcp_cad_core::dag::FeatureOp::AddSpurGear {
                module,
                teeth,
                pressure_angle_deg,
                face_width,
                ..
            } = node.op
            {
                part_module_m = Some(module);
                part_teeth = Some(teeth);
                part_face_width_m = Some(face_width);
                part_pa_deg = Some(pressure_angle_deg);
                break;
            }
        }
    }

    // 2. Resolve gear geometric parameters (explicit arguments override part defaults)
    let module_m = parse_opt_f64_aliases_strict(args, &["module", "m"])?
        .map(|m| m * k_to_m)
        .or(part_module_m)
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'module' (or 'm')".to_string())
        })?;

    if !module_m.is_finite() || module_m <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Module 'module' must be positive and non-zero".to_string(),
        ));
    }

    let teeth = parse_opt_u64_aliases_strict(args, &["teeth", "z", "tooth_count"])?
        .map(|z| {
            usize::try_from(z)
                .map_err(|_| ServerError::InvalidArgument("Parameter 'teeth' is out of range".to_string()))
        })
        .transpose()?
        .or(part_teeth)
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required argument 'teeth' (or 'z')".to_string())
        })?;

    if teeth < 3 {
        return Err(ServerError::InvalidArgument(
            "Teeth count 'teeth' must be at least 3".to_string(),
        ));
    }

    let face_width_m = parse_opt_f64_aliases_strict(args, &["face_width", "b", "width"])?
        .map(|b| b * k_to_m)
        .or(part_face_width_m)
        .ok_or_else(|| {
            ServerError::InvalidArgument(
                "Missing required argument 'face_width' (or 'b')".to_string(),
            )
        })?;

    if !face_width_m.is_finite() || face_width_m <= 1e-9 {
        return Err(ServerError::InvalidArgument(
            "Face width 'face_width' must be positive and non-zero".to_string(),
        ));
    }

    let pressure_angle_deg =
        parse_opt_f64_aliases_strict(args, &["pressure_angle_deg", "pressure_angle", "alpha"])?
            .or(part_pa_deg)
            .unwrap_or(20.0);

    if !pressure_angle_deg.is_finite() || pressure_angle_deg <= 0.0 || pressure_angle_deg >= 90.0 {
        return Err(ServerError::InvalidArgument(
            "Parameter 'pressure_angle_deg' must be in range (0.0, 90.0) degrees".to_string(),
        ));
    }

    // 3. Resolve torque T (N*m) or power & rotational speed
    let speed_rpm = parse_opt_f64_aliases_strict(
        args,
        &["speed_rpm", "rotational_speed_rpm", "rpm", "n"],
    )?;
    let explicit_torque = parse_opt_f64_aliases_strict(args, &["torque", "torque_nm", "t"])?;
    let explicit_power_w =
        parse_opt_f64_aliases_strict(args, &["power_watts", "power_w", "power"])?;
    let explicit_power_kw = parse_opt_f64_strict(args, "power_kw")?;

    let torque_nm = if let Some(t) = explicit_torque {
        t
    } else {
        let power_w = explicit_power_w.or_else(|| explicit_power_kw.map(|kw| kw * 1000.0));

        match (power_w, speed_rpm) {
            (Some(p), Some(rpm)) => {
                if rpm.abs() <= 1e-9 {
                    return Err(ServerError::InvalidArgument(
                        "Cannot compute torque from power when 'speed_rpm' is zero".to_string(),
                    ));
                }
                if !p.is_finite() || p <= 0.0 {
                    let param_name = if explicit_power_w.is_some() {
                        "power_watts"
                    } else {
                        "power_kw"
                    };
                    return Err(ServerError::InvalidArgument(format!(
                        "Parameter '{param_name}' must be positive (> 0)"
                    )));
                }
                let omega = 2.0 * std::f64::consts::PI * (rpm.abs() / 60.0);
                p / omega
            }
            _ => {
                return Err(ServerError::InvalidArgument(
                    "Missing required torque input: provide 'torque' (in N*m) or both 'power_watts'/'power_kw' and 'speed_rpm'".to_string(),
                ));
            }
        }
    };

    if !torque_nm.is_finite() || torque_nm <= 1e-12 {
        return Err(ServerError::InvalidArgument(
            "Torque 'torque' must be positive and non-zero (> 0)".to_string(),
        ));
    }

    // 4. Resolve manufacturing method
    let manufacturing_method = if let Some(m_str) = parse_opt_str_aliases_strict(
        args,
        &["manufacturing_method", "manufacturing_process", "quality", "finish"],
    )? {
        parse_gear_manufacturing_method(m_str)?
    } else if speed_rpm.is_some() {
        mcp_cad_core::gear_strength::GearManufacturingMethod::CommercialCut
    } else {
        mcp_cad_core::gear_strength::GearManufacturingMethod::Static
    };

    // 5. Resolve material properties
    let explicit_material = match parse_opt_str_strict(args, "material")? {
        Some(raw_mat) => {
            let trimmed = raw_mat.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'material': cannot be empty".to_string(),
                ));
            }
            Some(trimmed)
        }
        None => None,
    };

    let allowable_bending_mpa = parse_opt_f64_aliases_strict(
        args,
        &["allowable_bending_stress_mpa", "allowable_bending_mpa"],
    )?;

    let yield_strength_override = parse_opt_f64_strict(args, "yield_strength_mpa")?;

    let youngs_modulus_override_gpa =
        parse_opt_f64_aliases_strict(args, &["youngs_modulus_gpa", "young_modulus_gpa"])?;

    let poissons_ratio_override =
        parse_opt_f64_aliases_strict(args, &["poissons_ratio", "poisson_ratio"])?;

    if let Some(ab) = allowable_bending_mpa {
        if !ab.is_finite() || ab <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "Parameter 'allowable_bending_stress_mpa' must be positive".to_string(),
            ));
        }
    }
    if let Some(sy) = yield_strength_override {
        if !sy.is_finite() || sy <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "Parameter 'yield_strength_mpa' must be positive".to_string(),
            ));
        }
    }
    if let Some(e_gpa) = youngs_modulus_override_gpa {
        if !e_gpa.is_finite() || e_gpa <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "Parameter 'youngs_modulus_gpa' must be positive".to_string(),
            ));
        }
    }
    if let Some(nu) = poissons_ratio_override {
        if !nu.is_finite() || nu <= -1.0 || nu >= 0.5 {
            return Err(ServerError::InvalidArgument(
                "Parameter 'poissons_ratio' must be in (-1.0, 0.5)".to_string(),
            ));
        }
    }

    let has_full_primary_overrides = (yield_strength_override.is_some()
        || allowable_bending_mpa.is_some())
        && youngs_modulus_override_gpa.is_some()
        && poissons_ratio_override.is_some();

    let (canonical_mat, resolved_mat) = if let Some(req_mat) = explicit_material {
        if let Some(mat) = state.materials.get(req_mat).cloned() {
            (mat.name.clone(), Some(mat))
        } else if has_full_primary_overrides {
            (req_mat.to_string(), None)
        } else {
            let mut available: Vec<_> = state
                .materials
                .list()
                .into_iter()
                .map(|m| m.name.as_str())
                .collect();
            available.sort_unstable();
            return Err(ServerError::InvalidArgument(format!(
                "Material '{}' not found in registry. Available presets: {}",
                req_mat,
                available.join(", ")
            )));
        }
    } else if let Some(p_mat) = part_material {
        (p_mat.name.clone(), Some(p_mat))
    } else {
        let default_id = "steel_structural_aisi1020";
        let default_mat = state.materials.get(default_id).cloned();
        (default_id.to_string(), default_mat)
    };

    let yield_strength_mpa = yield_strength_override
        .or_else(|| resolved_mat.as_ref().map(|m| m.yield_strength_mpa));

    let youngs_modulus_pa = youngs_modulus_override_gpa
        .map(|g| g * 1.0e9)
        .or_else(|| resolved_mat.as_ref().map(|m| m.youngs_modulus_pa()))
        .unwrap_or(205.0e9);

    let poissons_ratio = poissons_ratio_override
        .or_else(|| resolved_mat.as_ref().map(|m| m.poissons_ratio))
        .unwrap_or(0.29);

    // 6. Mating gear parameters for Hertz contact stress
    let mating_teeth = parse_opt_u64_aliases_strict(
        args,
        &["mating_teeth", "mating_z", "pinion_teeth", "gear_teeth"],
    )?
    .map(|z| {
        usize::try_from(z).map_err(|_| {
            ServerError::InvalidArgument("Parameter 'mating_teeth' is out of range".to_string())
        })
    })
    .transpose()?;

    if let Some(mz) = mating_teeth {
        if mz < 3 {
            return Err(ServerError::InvalidArgument(
                "Parameter 'mating_teeth' must be an integer >= 3".to_string(),
            ));
        }
    }

    let explicit_mating_material = match parse_opt_str_strict(args, "mating_material")? {
        Some(raw_mat) => {
            let trimmed = raw_mat.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'mating_material': cannot be empty".to_string(),
                ));
            }
            Some(trimmed)
        }
        None => None,
    };

    let (mating_e_pa, mating_nu) = if let Some(m_mat_id) = explicit_mating_material {
        if let Some(m_mat) = state.materials.get(m_mat_id) {
            (Some(m_mat.youngs_modulus_pa()), Some(m_mat.poissons_ratio))
        } else {
            let mut available: Vec<_> = state
                .materials
                .list()
                .into_iter()
                .map(|m| m.name.as_str())
                .collect();
            available.sort_unstable();
            return Err(ServerError::InvalidArgument(format!(
                "Mating material '{}' not found in registry. Available presets: {}",
                m_mat_id,
                available.join(", ")
            )));
        }
    } else {
        (Some(youngs_modulus_pa), Some(poissons_ratio))
    };

    let allowable_contact_mpa = parse_opt_f64_aliases_strict(
        args,
        &["allowable_contact_stress_mpa", "allowable_contact_mpa"],
    )?;
    if let Some(ac) = allowable_contact_mpa {
        if !ac.is_finite() || ac <= 0.0 {
            return Err(ServerError::InvalidArgument(
                "Parameter 'allowable_contact_stress_mpa' must be positive".to_string(),
            ));
        }
    }

    // 7. Perform calculation
    let calc_params = mcp_cad_core::gear_strength::GearStrengthCalculationParams {
        module_m,
        teeth,
        face_width_m,
        pressure_angle_deg,
        torque_nm,
        speed_rpm,
        manufacturing_method,
        allowable_bending_stress_mpa: allowable_bending_mpa,
        yield_strength_mpa,
        youngs_modulus_pa,
        poissons_ratio,
        mating_teeth,
        mating_youngs_modulus_pa: mating_e_pa,
        mating_poissons_ratio: mating_nu,
        allowable_contact_stress_mpa: allowable_contact_mpa,
    };

    let report = mcp_cad_core::gear_strength::evaluate_gear_strength(&calc_params);

    // 8. Build JSON response honoring active length_unit
    let mut resp = serde_json::to_value(&report).map_err(ServerError::Json)?;
    if let Some(obj) = resp.as_object_mut() {
        if let Some(pid) = part_id {
            obj.insert("part_id".to_string(), json!(pid));
        }
        obj.insert("module".to_string(), json!(module_m * k_from_m));
        obj.insert("teeth".to_string(), json!(teeth));
        obj.insert("face_width".to_string(), json!(face_width_m * k_from_m));
        obj.insert("pressure_angle_deg".to_string(), json!(pressure_angle_deg));
        obj.insert("torque_nm".to_string(), json!(torque_nm));
        obj.insert("material".to_string(), json!(canonical_mat));
        obj.insert("pitch_diameter".to_string(), json!(report.pitch_diameter_mm * 1e-3 * k_from_m));
        if let Some(d2_mm) = report.mating_pitch_diameter_mm {
            obj.insert("mating_pitch_diameter".to_string(), json!(d2_mm * 1e-3 * k_from_m));
        }
        if let Some(r1_mm) = report.curvature_radius_1_mm {
            obj.insert("curvature_radius_pinion".to_string(), json!(r1_mm * 1e-3 * k_from_m));
        }
        if let Some(r2_mm) = report.curvature_radius_2_mm {
            obj.insert("curvature_radius_gear".to_string(), json!(r2_mm * 1e-3 * k_from_m));
        }
        obj.insert("length_unit".to_string(), json!(unit.as_str()));
        obj.insert("units".to_string(), unit.units_metadata());
    }

    if let Some(pid) = part_id {
        super::requirements::attach_auto_check_if_enabled(state, Some(pid), &mut resp);
    }

    Ok(resp)
}

fn parse_sculpt_brush_type(raw: &str) -> Result<SculptBrushType, ServerError> {
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "standard" => Ok(SculptBrushType::Standard),
        "clay" | "clay_buildup" | "claybuildup" => Ok(SculptBrushType::ClayBuildup),
        "inflate" => Ok(SculptBrushType::Inflate),
        "smooth" => Ok(SculptBrushType::Smooth),
        "flatten" => Ok(SculptBrushType::Flatten),
        "crease" | "dam_standard" => Ok(SculptBrushType::Crease),
        "pinch" => Ok(SculptBrushType::Pinch),
        "move" | "grab" => Ok(SculptBrushType::Move),
        "snake_hook" | "snakehook" => Ok(SculptBrushType::SnakeHook),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'brush': unknown sculpt brush '{}'. Supported: standard, clay_buildup, inflate, smooth, flatten, crease, pinch, move, grab, snake_hook",
            other
        ))),
    }
}

fn parse_sculpt_falloff_type(raw: &str) -> Result<SculptFalloffType, ServerError> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "smooth" => Ok(SculptFalloffType::Smooth),
        "linear" => Ok(SculptFalloffType::Linear),
        "sharp" => Ok(SculptFalloffType::Sharp),
        "plateau" | "sphere" => Ok(SculptFalloffType::Plateau),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'falloff': unknown sculpt falloff '{}'. Supported: smooth, linear, sharp, plateau",
            other
        ))),
    }
}

fn parse_dyntopo_mode(raw: &str) -> Result<SculptDyntopoMode, ServerError> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "relative" => Ok(SculptDyntopoMode::Relative),
        "constant" => Ok(SculptDyntopoMode::Constant),
        other => Err(ServerError::InvalidArgument(format!(
            "Invalid 'dyntopo_mode': unknown mode '{}'. Supported: relative, constant",
            other
        ))),
    }
}

/// Strictly parses a required, non-empty (trimmed) `part_id` string argument.
fn require_nonempty_part_id(args: &Value) -> Result<&str, ServerError> {
    match parse_opt_str_strict(args, "part_id")? {
        Some(raw_id) => {
            let trimmed = raw_id.trim();
            if trimmed.is_empty() {
                return Err(ServerError::InvalidArgument(
                    "Argument 'part_id' cannot be empty".to_string(),
                ));
            }
            Ok(trimmed)
        }
        None => Err(ServerError::InvalidArgument(
            "Missing required argument 'part_id'".to_string(),
        )),
    }
}

/// Strictly parses an optional 3-component finite vector `points[idx].<key>` of a sculpt stroke sample
/// (`None` or `Value::Null` => `Ok(None)`); non-array, wrong-length, non-numeric, or non-finite input is rejected.
fn parse_sculpt_point_vec3(
    pt: &Value,
    idx: usize,
    key: &str,
) -> Result<Option<[f64; 3]>, ServerError> {
    let Some(raw) = pt.get(key) else {
        return Ok(None);
    };
    if raw.is_null() {
        return Ok(None);
    }
    let arr = raw.as_array().filter(|a| a.len() == 3).ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Invalid 'points': points[{idx}].{key} must be a 3-element array of finite numbers"
        ))
    })?;
    let mut out = [0.0_f64; 3];
    for (axis, comp) in arr.iter().enumerate() {
        out[axis] = comp.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid 'points': points[{idx}].{key}[{axis}] must be a finite number"
            ))
        })?;
    }
    Ok(Some(out))
}

fn parse_sculpt_points(args: &Value, k_to_m: f64) -> Result<Vec<SculptStrokePoint>, ServerError> {
    Ok(parse_sculpt_points_with_flags(args, k_to_m)?.0)
}

fn parse_sculpt_points_with_flags(
    args: &Value,
    k_to_m: f64,
) -> Result<(Vec<SculptStrokePoint>, Vec<bool>), ServerError> {
    let mut out = Vec::new();
    let mut auto_normals = Vec::new();
    let arr = match args.get("points") {
        None => return Ok((out, auto_normals)),
        Some(v) if v.is_null() => return Ok((out, auto_normals)),
        Some(v) => v.as_array().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'points': must be an array of stroke samples [{position, normal, delta}]"
                    .to_string(),
            )
        })?,
    };
    for (idx, pt) in arr.iter().enumerate() {
        if !pt.is_object() {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid 'points': points[{idx}] must be an object {{position, normal, delta}}"
            )));
        }
        let [px, py, pz] = parse_sculpt_point_vec3(pt, idx, "position")?.ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Invalid 'points': points[{idx}].position is required as a 3-element array [x, y, z]"
            ))
        })?;

        let mut is_auto_normal = false;
        // A degenerate (zero-length) but well-typed normal falls back to +Z (or surface normal when projected).
        let normal = match parse_sculpt_point_vec3(pt, idx, "normal")? {
            Some([nx, ny, nz]) => {
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-12 && len.is_finite() {
                    [nx / len, ny / len, nz / len]
                } else {
                    is_auto_normal = true;
                    [0.0, 0.0, 1.0]
                }
            }
            None => {
                is_auto_normal = true;
                [0.0, 0.0, 1.0]
            }
        };

        let delta = parse_sculpt_point_vec3(pt, idx, "delta")?
            .map(|[dx, dy, dz]| [dx * k_to_m, dy * k_to_m, dz * k_to_m]);

        out.push(SculptStrokePoint {
            position: [px * k_to_m, py * k_to_m, pz * k_to_m],
            normal,
            delta,
        });
        auto_normals.push(is_auto_normal);
    }
    Ok((out, auto_normals))
}

fn parse_single_mask_shape(val: &Value, param: &str, k_to_m: f64) -> Result<SculptMaskShape, ServerError> {
    let obj = val.as_object().ok_or_else(|| {
        ServerError::InvalidArgument(format!("Invalid '{param}': mask entry must be an object"))
    })?;
    let feather = match obj.get("feather") {
        None | Some(Value::Null) => 0.0,
        Some(v) => v
            .as_f64()
            .filter(|x| x.is_finite() && *x >= 0.0)
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid '{param}': 'feather' must be a finite number >= 0"
                ))
            })?
            * k_to_m,
    };
    let invert = match obj.get("invert") {
        None | Some(Value::Null) => false,
        Some(v) => v.as_bool().ok_or_else(|| {
            ServerError::InvalidArgument(format!("Invalid '{param}': 'invert' must be a boolean"))
        })?,
    };
    let explicit_type = obj
        .get("type")
        .filter(|v| !v.is_null())
        .map(|v| {
            v.as_str().ok_or_else(|| {
                ServerError::InvalidArgument(format!("Invalid '{param}': 'type' must be a string"))
            })
        })
        .transpose()?;

    let is_box = match explicit_type.map(|s| s.trim().to_ascii_lowercase()).as_deref() {
        Some("sphere") => false,
        Some("box") => true,
        Some(other) => {
            return Err(ServerError::InvalidArgument(format!(
                "Invalid '{param}': unknown mask type '{other}' (expected 'sphere' or 'box')"
            )));
        }
        None => obj.contains_key("min") || obj.contains_key("max"),
    };

    let parse_vec3_req = |key: &str| -> Result<[f64; 3], ServerError> {
        let arr = obj
            .get(key)
            .and_then(|v| v.as_array())
            .filter(|a| a.len() == 3)
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid '{param}': '{key}' must be a 3-element array [x, y, z]"
                ))
            })?;
        let mut out = [0.0; 3];
        for (i, c) in arr.iter().enumerate() {
            out[i] = c
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid '{param}': '{key}[{i}]' must be a finite number"
                    ))
                })?
                * k_to_m;
        }
        Ok(out)
    };

    if is_box {
        Ok(SculptMaskShape::Box {
            min: parse_vec3_req("min")?,
            max: parse_vec3_req("max")?,
            feather,
            invert,
        })
    } else {
        let center = parse_vec3_req("center")?;
        let radius = obj
            .get("radius")
            .and_then(|v| v.as_f64())
            .filter(|r| r.is_finite() && *r > 0.0)
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid '{param}': sphere mask requires positive 'radius'"
                ))
            })?
            * k_to_m;
        Ok(SculptMaskShape::Sphere {
            center,
            radius,
            feather,
            invert,
        })
    }
}

fn parse_sculpt_masks(args: &Value, k_to_m: f64) -> Result<Vec<SculptMaskShape>, ServerError> {
    let mut out = Vec::new();
    if let Some(m) = args.get("mask") {
        if !m.is_null() {
            out.push(parse_single_mask_shape(m, "mask", k_to_m)?);
        }
    }
    if let Some(ms) = args.get("masks") {
        if !ms.is_null() {
            let arr = ms.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'masks': must be an array".to_string())
            })?;
            for (idx, item) in arr.iter().enumerate() {
                out.push(parse_single_mask_shape(
                    item,
                    &format!("masks[{idx}]"),
                    k_to_m,
                )?);
            }
        }
    }
    Ok(out)
}

/// 44. `sculpt_stroke`: Applies an organic sculpting brush stroke with optional Dyntopo remeshing to a part's DAG.
pub fn sculpt_stroke(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_part_id(args)?;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let brush = parse_opt_str_strict(args, "brush")?
        .map(parse_sculpt_brush_type)
        .transpose()?
        .unwrap_or(SculptBrushType::Standard);

    // Validate both aliases (shadowed invalid values are rejected), `radius` takes priority.
    let radius_val = parse_opt_f64_strict(args, "radius")?;
    let radius_mm_val = parse_opt_f64_strict(args, "radius_mm")?;
    if radius_val.is_some_and(|r| r <= 0.0) {
        return Err(ServerError::InvalidArgument(
            "Sculpt brush 'radius' must be finite and > 0".to_string(),
        ));
    }
    if radius_mm_val.is_some_and(|r| r <= 0.0) {
        return Err(ServerError::InvalidArgument(
            "Sculpt brush 'radius_mm' must be finite and > 0".to_string(),
        ));
    }
    let radius = radius_val
        .map(|r| r * k_to_m)
        .or_else(|| radius_mm_val.map(|r_mm| r_mm * 0.001))
        .unwrap_or(0.012);
    if !radius.is_finite() || radius <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "Sculpt brush 'radius' must be finite and > 0".to_string(),
        ));
    }

    let strength = parse_opt_f64_strict(args, "strength")?.unwrap_or(0.55);
    if !(0.0..=2.0).contains(&strength) {
        return Err(ServerError::InvalidArgument("Sculpt brush 'strength' must be in [0.0, 2.0]".to_string()));
    }

    let invert = parse_opt_bool_strict(args, "invert")?.unwrap_or(false);
    let falloff = parse_opt_str_strict(args, "falloff")?
        .map(parse_sculpt_falloff_type)
        .transpose()?
        .unwrap_or(SculptFalloffType::Smooth);

    let symmetry_x = parse_opt_bool_strict(args, "symmetry_x")?.unwrap_or(false);
    let symmetry_y = parse_opt_bool_strict(args, "symmetry_y")?.unwrap_or(false);
    let symmetry_z = parse_opt_bool_strict(args, "symmetry_z")?.unwrap_or(false);
    let radial_count = match parse_opt_u64_strict(args, "radial_count")? {
        None => 1,
        Some(c) if (1..=32).contains(&c) => c as usize,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Parameter 'radial_count' must be an integer in range 1..=32".to_string(),
            ))
        }
    };
    let auto_subdivide = parse_opt_bool_strict(args, "auto_subdivide")?.unwrap_or(true);
    let dyntopo_enabled = parse_opt_bool_strict(args, "dyntopo_enabled")?.unwrap_or(true);
    let dyntopo_mode = parse_opt_str_strict(args, "dyntopo_mode")?
        .map(parse_dyntopo_mode)
        .transpose()?
        .unwrap_or(SculptDyntopoMode::Relative);
    let dyntopo_detail_ratio = parse_opt_f64_strict(args, "dyntopo_detail_ratio")?.unwrap_or(0.22);
    if dyntopo_detail_ratio <= 0.0 {
        return Err(ServerError::InvalidArgument("'dyntopo_detail_ratio' must be finite and > 0".to_string()));
    }
    // Validate both aliases (shadowed invalid values are rejected), `dyntopo_constant_detail` takes priority.
    let constant_detail_val = parse_opt_f64_strict(args, "dyntopo_constant_detail")?;
    let constant_mm_val = parse_opt_f64_strict(args, "dyntopo_constant_mm")?;
    if constant_detail_val.is_some_and(|v| v <= 0.0) {
        return Err(ServerError::InvalidArgument(
            "'dyntopo_constant_detail' must be finite and > 0".to_string(),
        ));
    }
    if constant_mm_val.is_some_and(|v| v <= 0.0) {
        return Err(ServerError::InvalidArgument(
            "'dyntopo_constant_mm' must be finite and > 0".to_string(),
        ));
    }
    let dyntopo_constant_detail_m = constant_detail_val
        .map(|v| v * k_to_m)
        .or_else(|| constant_mm_val.map(|v| v * 0.001))
        .unwrap_or(0.0018);
    if !dyntopo_constant_detail_m.is_finite() || dyntopo_constant_detail_m <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "'dyntopo_constant_detail' must be finite and > 0".to_string(),
        ));
    }
    let dyntopo_split_factor = parse_opt_f64_strict(args, "dyntopo_split_factor")?.unwrap_or(1.48);
    if dyntopo_split_factor <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "'dyntopo_split_factor' must be finite and > 0".to_string(),
        ));
    }
    let dyntopo_collapse_factor = parse_opt_f64_strict(args, "dyntopo_collapse_factor")?.unwrap_or(0.48);
    if dyntopo_collapse_factor <= 0.0 {
        return Err(ServerError::InvalidArgument(
            "'dyntopo_collapse_factor' must be finite and > 0".to_string(),
        ));
    }

    let (mut points, auto_normals) = parse_sculpt_points_with_flags(args, k_to_m)?;
    let masks = parse_sculpt_masks(args, k_to_m)?;
    let project_to_surface = parse_opt_bool_strict(args, "project_to_surface")?.unwrap_or(false);
    let ray_direction = match args.get("ray_direction") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let arr = v.as_array().filter(|a| a.len() == 3).ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'ray_direction': must be a 3-element array [dx, dy, dz]".to_string(),
                )
            })?;
            let mut d = [0.0; 3];
            for (i, c) in arr.iter().enumerate() {
                d[i] = c.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'ray_direction': element {i} must be a finite number"
                    ))
                })?;
            }
            if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() <= 1e-12 {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'ray_direction': vector length must be > 0".to_string(),
                ));
            }
            Some(d)
        }
    };

    let mut snapped_points_count = 0usize;
    let mut projected_points_snapshot: Option<Vec<SculptStrokePoint>> = None;

    let (feature_id, aabb, volume_m3, mesh_clone, part_rev, tris_count, verts_count) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        if points.is_empty() {
            let bbox = part.bounding_box();
            points.push(SculptStrokePoint {
                position: [
                    0.5 * (bbox.min[0] + bbox.max[0]),
                    0.5 * (bbox.min[1] + bbox.max[1]),
                    bbox.max[2],
                ],
                normal: [0.0, 0.0, 1.0],
                delta: None,
            });
        } else if project_to_surface || ray_direction.is_some() {
            snapped_points_count = project_sculpt_points_to_surface(
                &part.mesh,
                &mut points,
                Some(&auto_normals),
                ray_direction,
                project_to_surface,
            );
            projected_points_snapshot = Some(points.clone());
        }

        let op = FeatureOp::SculptStroke {
            brush,
            radius,
            strength,
            invert,
            falloff,
            symmetry_x,
            symmetry_y,
            symmetry_z,
            radial_count,
            auto_subdivide,
            dyntopo_enabled,
            dyntopo_mode,
            dyntopo_detail_ratio,
            dyntopo_constant_detail_m,
            dyntopo_split_factor,
            dyntopo_collapse_factor,
            points,
            masks,
        };

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;
        part.ensure_imported_mesh_in_dag();
        let label = format!("Z-Sculpt: {:?} ({})", brush, if invert { "ZSub" } else { "ZAdd" });
        let feature_id = part.dag.add_feature(op, Some(label));
        if let Err(e) = part.rebuild_appended() {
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
            part.mesh.indices.len(),
            part.mesh.vertices.len(),
        )
    };

    state.send_gui_mesh(&mesh_clone);
    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "triangles_count": tris_count,
        "vertices_count": verts_count,
        "dyntopo_enabled": dyntopo_enabled,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    if let Some(snapped) = projected_points_snapshot {
        resp["snapped_points_count"] = json!(snapped_points_count);
        resp["projected_points"] = json!(snapped
            .into_iter()
            .map(|p| json!({
                "position": scale_vec3(p.position, k_from_m),
                "normal": p.normal,
            }))
            .collect::<Vec<_>>());
    }
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

/// 45. `subdivide_mesh`: Performs watertight 1-to-4 edge-midpoint subdivision with optional Taubin smoothing.
pub fn subdivide_mesh(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_part_id(args)?;

    let unit = state.resolve_length_unit(args)?;
    let k_from_m = unit.from_meters_factor();

    let iterations = match parse_opt_u64_strict(args, "iterations")? {
        None => 1,
        Some(i) if (1..=3).contains(&i) => i as usize,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Parameter 'iterations' must be an integer in range 1..=3".to_string(),
            ))
        }
    };
    let smooth_factor = parse_opt_f64_strict(args, "smooth_factor")?.unwrap_or(0.12);
    if !(0.0..=1.0).contains(&smooth_factor) {
        return Err(ServerError::InvalidArgument("'smooth_factor' must be in [0.0, 1.0]".to_string()));
    }

    let (feature_id, aabb, volume_m3, mesh_clone, part_rev, tris_count, verts_count) = {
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
        let feature_id = part.dag.add_feature(
            FeatureOp::SubdivideMesh {
                iterations,
                smooth_factor,
            },
            Some(format!("Subdivide ({}x)", iterations)),
        );
        if let Err(e) = part.rebuild_appended() {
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
            part.mesh.indices.len(),
            part.mesh.vertices.len(),
        )
    };

    state.send_gui_mesh(&mesh_clone);
    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "iterations": iterations,
        "smooth_factor": smooth_factor,
        "triangles_count": tris_count,
        "vertices_count": verts_count,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

/// Tool 64 (`raycast_surface`): Queries exact 3D surface positions and normals via rays, closest points,
/// or camera viewport screen coordinates (`screen_points` / `pixels`).
pub fn raycast_surface(args: &Value, state: &EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_part_id(args)?;
    let part = state
        .parts
        .get(part_id)
        .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

    if part.mesh.vertices.is_empty() || part.mesh.indices.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Part '{part_id}' has an empty mesh"
        )));
    }

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let all_hits = parse_opt_bool_strict(args, "all_hits")?.unwrap_or(false);
    let max_distance = match parse_opt_f64_strict(args, "max_distance")? {
        None => None,
        Some(d) if d > 0.0 => Some(d * k_to_m),
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Invalid 'max_distance': must be finite and > 0".to_string(),
            ));
        }
    };

    let parse_vec3_field = |obj: &Value, key: &str, ctx: &str| -> Result<[f64; 3], ServerError> {
        let arr = obj
            .get(key)
            .and_then(|v| v.as_array())
            .filter(|a| a.len() == 3)
            .ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid '{ctx}': '{key}' must be a 3-element array [x, y, z]"
                ))
            })?;
        let mut out = [0.0; 3];
        for (i, c) in arr.iter().enumerate() {
            out[i] = c.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid '{ctx}': '{key}[{i}]' must be a finite number"
                ))
            })?;
        }
        Ok(out)
    };

    let bvh = MeshBvh::build(&part.mesh);

    let hit_to_json = |h: mcp_cad_core::remesh::SurfaceHit| -> Value {
        json!({
            "hit": true,
            "position": scale_vec3(h.position, k_from_m),
            "normal": h.normal,
            "distance": h.distance * k_from_m,
            "triangle_index": h.triangle_index,
            "face_id": h.face_id,
        })
    };

    // 1. World-space rays (`rays` array or single `origin` + `direction`)
    let mut ray_specs: Vec<([f64; 3], [f64; 3])> = Vec::new();
    if args.get("origin").is_some() || args.get("direction").is_some() {
        let orig = scale_vec3(parse_vec3_field(args, "origin", "origin")?, k_to_m);
        let dir = parse_vec3_field(args, "direction", "direction")?;
        if (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt() <= 1e-12 {
            return Err(ServerError::InvalidArgument(
                "Invalid 'direction': vector length must be > 0".to_string(),
            ));
        }
        ray_specs.push((orig, dir));
    }
    if let Some(rays_val) = args.get("rays") {
        if !rays_val.is_null() {
            let arr = rays_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'rays': must be an array".to_string())
            })?;
            for (idx, item) in arr.iter().enumerate() {
                if !item.is_object() {
                    return Err(ServerError::InvalidArgument(format!(
                        "Invalid 'rays[{idx}]': must be an object {{origin, direction}}"
                    )));
                }
                let orig = scale_vec3(
                    parse_vec3_field(item, "origin", &format!("rays[{idx}]"))?,
                    k_to_m,
                );
                let dir = parse_vec3_field(item, "direction", &format!("rays[{idx}]"))?;
                if (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt() <= 1e-12 {
                    return Err(ServerError::InvalidArgument(format!(
                        "Invalid 'rays[{idx}].direction': vector length must be > 0"
                    )));
                }
                ray_specs.push((orig, dir));
            }
        }
    }

    let mut ray_results = Vec::with_capacity(ray_specs.len());
    for (orig, dir) in ray_specs {
        if all_hits {
            let hits = bvh.raycast_all(orig, dir, max_distance);
            ray_results.push(json!({
                "hit": !hits.is_empty(),
                "hits": hits.into_iter().map(hit_to_json).collect::<Vec<_>>(),
            }));
        } else if let Some(h) = bvh.raycast_nearest(orig, dir, max_distance) {
            ray_results.push(hit_to_json(h));
        } else {
            ray_results.push(json!({ "hit": false }));
        }
    }

    // 2. Closest surface points (`point` or `closest_points`)
    let mut query_pts: Vec<[f64; 3]> = Vec::new();
    if let Some(pv) = args.get("point") {
        if !pv.is_null() {
            query_pts.push(scale_vec3(parse_vec3_field(args, "point", "point")?, k_to_m));
        }
    }
    if let Some(pts_val) = args.get("closest_points") {
        if !pts_val.is_null() {
            let arr = pts_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument(
                    "Invalid 'closest_points': must be an array of [x, y, z]".to_string(),
                )
            })?;
            for (idx, item) in arr.iter().enumerate() {
                let p_arr = item.as_array().filter(|a| a.len() == 3).ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'closest_points[{idx}]': must be [x, y, z]"
                    ))
                })?;
                let mut p = [0.0; 3];
                for (ax, c) in p_arr.iter().enumerate() {
                    p[ax] = c.as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                        ServerError::InvalidArgument(format!(
                            "Invalid 'closest_points[{idx}][{ax}]': must be finite"
                        ))
                    })? * k_to_m;
                }
                query_pts.push(p);
            }
        }
    }

    let closest_results: Vec<Value> = query_pts
        .into_iter()
        .map(|p| match bvh.closest_point(p) {
            Some(h) => hit_to_json(h),
            None => json!({ "hit": false }),
        })
        .collect();

    // 3. Screen-space viewport projection (`screen_points`: [[u, v]] in [0..1] or `pixels`: [[px, py]])
    let mut screen_uvs: Vec<(f32, f32)> = Vec::new();
    let (width, height) = crate::path_safety::validate_render_dimensions(args, 800, 600)?;

    if let Some(sp_val) = args.get("screen_points") {
        if !sp_val.is_null() {
            let arr = sp_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'screen_points': must be an array of [u, v]".to_string())
            })?;
            for (idx, item) in arr.iter().enumerate() {
                let uv = item.as_array().filter(|a| a.len() == 2).ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'screen_points[{idx}]': must be [u, v]"
                    ))
                })?;
                let u = uv[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid 'screen_points[{idx}][0]'"))
                })? as f32;
                let v = uv[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid 'screen_points[{idx}][1]'"))
                })? as f32;
                screen_uvs.push((u, v));
            }
        }
    }
    if let Some(px_val) = args.get("pixels") {
        if !px_val.is_null() {
            let arr = px_val.as_array().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'pixels': must be an array of [px, py]".to_string())
            })?;
            for (idx, item) in arr.iter().enumerate() {
                let xy = item.as_array().filter(|a| a.len() == 2).ok_or_else(|| {
                    ServerError::InvalidArgument(format!(
                        "Invalid 'pixels[{idx}]': must be [px, py]"
                    ))
                })?;
                let px = xy[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid 'pixels[{idx}][0]'"))
                })? as f32;
                let py = xy[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| {
                    ServerError::InvalidArgument(format!("Invalid 'pixels[{idx}][1]'"))
                })? as f32;
                screen_uvs.push((px / (width as f32), py / (height as f32)));
            }
        }
    }

    let mut screen_results = Vec::with_capacity(screen_uvs.len());
    if !screen_uvs.is_empty() {
        let (options, _preset) = super::render::parse_viewport_render_options(
            args,
            mcp_cad_viewer::DebugRenderMode::None,
            k_to_m,
        )?;
        let cam = mcp_cad_viewer::OffscreenRenderer::resolve_camera_for_mesh(
            &options.camera,
            &part.mesh,
            width,
            height,
        );
        for (u, v) in screen_uvs {
            if let Some((orig, dir)) = cam.screen_uv_to_ray(u, v) {
                if let Some(h) = bvh.raycast_nearest(orig, dir, max_distance) {
                    let mut obj = hit_to_json(h);
                    obj["ray_origin"] = json!(scale_vec3(orig, k_from_m));
                    obj["ray_direction"] = json!(dir);
                    screen_results.push(obj);
                } else {
                    screen_results.push(json!({
                        "hit": false,
                        "ray_origin": scale_vec3(orig, k_from_m),
                        "ray_direction": dir,
                    }));
                }
            } else {
                screen_results.push(json!({ "hit": false }));
            }
        }
    }

    Ok(json!({
        "part_id": part_id,
        "ray_hits": ray_results,
        "closest_hits": closest_results,
        "screen_hits": screen_results,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    }))
}

/// Tool 65 (`remesh_mesh`): Watertight Surface-Nets Voxel Remesher that merges overlapping geometry,
/// eliminates CSG/snake_hook slivers, and generates an isotropic manifold mesh.
pub fn remesh_mesh(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let part_id = require_nonempty_part_id(args)?;

    let unit = state.resolve_length_unit(args)?;
    let k_to_m = unit.to_meters_factor();
    let k_from_m = unit.from_meters_factor();

    let voxel_size_opt = match parse_opt_f64_strict(args, "voxel_size")? {
        None => None,
        Some(v) if v > 0.0 => Some(v * k_to_m),
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Parameter 'voxel_size' must be finite and > 0".to_string(),
            ));
        }
    };
    let smooth_iterations = match parse_opt_u64_strict(args, "smooth_iterations")? {
        None => 3usize,
        Some(i) if i <= 20 => i as usize,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Parameter 'smooth_iterations' must be an integer in 0..=20".to_string(),
            ));
        }
    };
    let reproject_strength = match parse_opt_f64_strict(args, "reproject_strength")? {
        None => 0.25,
        Some(r) if (0.0..=1.0).contains(&r) => r,
        Some(_) => {
            return Err(ServerError::InvalidArgument(
                "Parameter 'reproject_strength' must be in [0.0, 1.0]".to_string(),
            ));
        }
    };

    let (feature_id, voxel_size_m, aabb, volume_m3, mesh_clone, part_rev, tris_count, verts_count) = {
        let part = state
            .parts
            .get_mut(part_id)
            .ok_or_else(|| ServerError::PartNotFound(part_id.to_string()))?;

        let voxel_size_m = voxel_size_opt.unwrap_or_else(|| {
            let dims = part.bounding_box().dimensions();
            let max_d = dims[0].max(dims[1]).max(dims[2]).max(0.02);
            (max_d / 64.0).max(0.0008)
        });

        let prev_dag = part.dag.clone();
        let prev_mesh = part.mesh.clone();
        let prev_cached_mesh = part.cached_mesh.clone();
        let prev_cached_settings = part.cached_settings.clone();
        let prev_revision = part.revision;
        part.ensure_imported_mesh_in_dag();
        let feature_id = part.dag.add_feature(
            FeatureOp::RemeshMesh {
                voxel_size: voxel_size_m,
                smooth_iterations,
                reproject_strength,
            },
            Some(format!("Voxel Remesh ({:.2}mm)", voxel_size_m * 1000.0)),
        );
        if let Err(e) = part.rebuild_appended() {
            part.dag = prev_dag;
            part.mesh = prev_mesh;
            part.cached_mesh = prev_cached_mesh;
            part.cached_settings = prev_cached_settings;
            part.revision = prev_revision;
            return Err(ServerError::Cad(e));
        }

        (
            feature_id,
            voxel_size_m,
            part.bounding_box(),
            part.volume(),
            part.mesh.clone(),
            part.revision,
            part.mesh.indices.len(),
            part.mesh.vertices.len(),
        )
    };

    state.send_gui_mesh(&mesh_clone);
    if state.physics_world.has_part(part_id) {
        if let Some(part) = state.parts.get(part_id) {
            if !part.mesh().vertices.is_empty() {
                let _ = state.physics_world.update_part_collider(part);
            }
        }
    }

    let mut resp = json!({
        "part_id": part_id,
        "feature_id": feature_id.to_string(),
        "revision": part_rev,
        "voxel_size": voxel_size_m * k_from_m,
        "smooth_iterations": smooth_iterations,
        "reproject_strength": reproject_strength,
        "triangles_count": tris_count,
        "vertices_count": verts_count,
        "bounding_box": {
            "min": scale_vec3(aabb.min, k_from_m),
            "max": scale_vec3(aabb.max, k_from_m),
            "dimensions": scale_vec3(aabb.dimensions(), k_from_m),
        },
        "volume": volume_m3 * k_from_m.powi(3),
        "volume_m3": volume_m3,
        "length_unit": unit.as_str(),
        "units": unit.units_metadata(),
    });
    super::requirements::attach_auto_check_if_enabled(state, Some(part_id), &mut resp);
    Ok(resp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::physics;

    #[test]
    fn test_p2_t12_fixed_part_preserved_and_batch_physics_rollback() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create a fixed base part (`is_fixed: true`) and a tool part (`is_fixed: false`)
        create_part(
            &json!({
                "name": "Fixed Base",
                "part_id": "fixed_base",
                "material": "steel_structural_aisi1020",
                "is_fixed": true
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "fixed_base",
                "primitive_type": "box",
                "params": { "width": 100.0, "height": 40.0, "depth": 40.0 }
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "name": "Tool Block",
                "part_id": "tool_block",
                "material": "aluminum_6061_t6",
                "is_fixed": false
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "tool_block",
                "primitive_type": "box",
                "params": { "width": 30.0, "height": 30.0, "depth": 30.0, "position": [10.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        // 2. Verify boolean_difference, boolean_union, boolean_intersection, transform_part,
        //    and optimize_feature_tree register `fixed_base` with `is_dynamic == false` (`!part.is_fixed`).
        boolean_difference(
            &json!({
                "target_part_id": "fixed_base",
                "tool_part_id": "tool_block"
            }),
            &mut state,
        )
        .unwrap();
        assert!(state.physics_world.has_part("fixed_base"));
        assert!(
            !state.physics_world.is_part_dynamic("fixed_base").unwrap(),
            "boolean_difference must register fixed part as non-dynamic (!part.is_fixed)"
        );

        boolean_union(
            &json!({
                "target_part_id": "fixed_base",
                "tool_part_id": "tool_block"
            }),
            &mut state,
        )
        .unwrap();
        assert!(
            !state.physics_world.is_part_dynamic("fixed_base").unwrap(),
            "boolean_union must preserve !part.is_fixed"
        );

        boolean_intersection(
            &json!({
                "target_part_id": "fixed_base",
                "tool_part_id": "tool_block"
            }),
            &mut state,
        )
        .unwrap();
        assert!(
            !state.physics_world.is_part_dynamic("fixed_base").unwrap(),
            "boolean_intersection must preserve !part.is_fixed"
        );

        transform_part(
            &json!({
                "part_id": "fixed_base",
                "translation": [0.0, 5.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();
        assert!(
            !state.physics_world.is_part_dynamic("fixed_base").unwrap(),
            "transform_part must preserve !part.is_fixed"
        );

        optimize_feature_tree(
            &json!({
                "part_id": "fixed_base",
                "apply": true
            }),
            &mut state,
        )
        .unwrap();
        assert!(
            !state.physics_world.is_part_dynamic("fixed_base").unwrap(),
            "optimize_feature_tree must preserve !part.is_fixed"
        );

        // Also check that a dynamic part (`is_fixed: false`) is registered as dynamic (`true`)
        transform_part(
            &json!({
                "part_id": "tool_block",
                "translation": [0.0, 0.0, 2.0]
            }),
            &mut state,
        )
        .unwrap();
        assert!(
            state.physics_world.is_part_dynamic("tool_block").unwrap(),
            "transform_part must register dynamic part with is_dynamic == true"
        );

        // 3. Create an initial joint between fixed_base and tool_block before batch operation
        let j_init = physics::create_joint(
            &json!({
                "joint_type": "revolute",
                "part_a": "fixed_base",
                "part_b": "tool_block",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        let initial_joint_id = j_init["joint_id"].as_str().unwrap().to_string();
        assert_eq!(state.physics_world.joints().len(), 1);

        // 4. Execute a batch_cad_operations that mutates physics_world (deletes tool_block,
        //    creates temp_part + joint) and then fails on the final step -> physics_world must roll back!
        let batch_err = batch_cad_operations(
            &json!({
                "operations": [
                    {
                        "tool": "delete_part",
                        "params": { "part_id": "tool_block" }
                    },
                    {
                        "tool": "create_part",
                        "params": {
                            "name": "Temp Rotor",
                            "part_id": "temp_rotor",
                            "material": "aluminum_6061_t6"
                        }
                    },
                    {
                        "tool": "add_feature_primitive",
                        "params": {
                            "part_id": "temp_rotor",
                            "primitive_type": "cylinder",
                            "params": { "radius": 10.0, "height": 20.0 }
                        }
                    },
                    {
                        "tool": "create_joint",
                        "params": {
                            "joint_type": "revolute",
                            "part_a": "ground",
                            "part_b": "temp_rotor",
                            "axis": [0.0, 0.0, 1.0]
                        }
                    },
                    {
                        "tool": "delete_part",
                        "params": { "part_id": "non_existent_part_triggering_rollback" }
                    }
                ]
            }),
            &mut state,
        );
        assert!(batch_err.is_err(), "Batch must fail on the invalid final step");

        // Verify full rollback of both `state.parts` and `state.physics_world`
        assert!(state.parts.contains_key("tool_block"));
        assert!(!state.parts.contains_key("temp_rotor"));
        assert!(
            state.physics_world.has_part("tool_block"),
            "physics_world must restore deleted part 'tool_block' on batch rollback"
        );
        assert!(
            !state.physics_world.has_part("temp_rotor"),
            "physics_world must not retain 'temp_rotor' added during failed batch"
        );
        assert_eq!(
            state.physics_world.joints().len(),
            1,
            "physics_world joints count must roll back to 1"
        );
        assert!(
            state.physics_world.joints().contains_key(&initial_joint_id),
            "Original joint must be restored in physics_world after batch rollback"
        );
    }

    #[test]
    fn test_p2_t13_through_hole_revolve_inner_radius_and_polygon_prism_aliases() {
        let mut state = EngineState::new().expect("EngineState init");
        state.length_unit = LengthUnit::M;

        // 1. Revolve with 2-point profile + inner_radius (T07 annular bushing)
        create_part(
            &json!({ "name": "Bushing", "part_id": "t07_bushing", "material": "brass_c36000" }),
            &mut state,
        )
        .expect("brass_c36000 alias should resolve");
        add_feature_primitive(
            &json!({
                "part_id": "t07_bushing",
                "primitive_type": "revolve",
                "params": {
                    "profile": [[0.035, -0.04], [0.035, 0.04]],
                    "inner_radius": 0.015,
                    "angle_deg": 360
                }
            }),
            &mut state,
        )
        .expect("2-point profile with inner_radius should succeed");
        let bushing_part = state.parts.get("t07_bushing").unwrap();
        let bushing_report = mcp_cad_core::validate_mesh(&bushing_part.mesh, Some(1));
        assert!(bushing_report.topology.is_watertight);
        assert_eq!(bushing_report.topology.genus.round() as i32, 1);

        // 2. Polygon prism with outer_radius and chamfer_radius + cut_hole with through: true (T08 nut)
        create_part(
            &json!({ "name": "Nut M10", "part_id": "t08_nut", "material": "steel_4140" }),
            &mut state,
        )
        .expect("steel_4140 alias should resolve");
        add_feature_primitive(
            &json!({
                "part_id": "t08_nut",
                "primitive_type": "polygon_prism",
                "params": {
                    "sides": 6,
                    "outer_radius": 0.0098,
                    "height": 0.008,
                    "chamfer_radius": 0.0008
                }
            }),
            &mut state,
        )
        .expect("polygon_prism with outer_radius and chamfer_radius should succeed");
        cut_hole(
            &json!({
                "part_id": "t08_nut",
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 0.00425,
                "through": true
            }),
            &mut state,
        )
        .expect("cut_hole with through: true and no depth should succeed");
        let nut_part = state.parts.get("t08_nut").unwrap();
        let nut_report = mcp_cad_core::validate_mesh(&nut_part.mesh, Some(1));
        assert!(nut_report.topology.is_watertight);
        assert_eq!(nut_report.topology.genus.round() as i32, 1);

        // 3. cut_hole with 'direction' and 'diameter' aliases + 'through': true
        create_part(
            &json!({ "name": "Plate", "part_id": "plate_dir", "material": "Al6061-T6" }),
            &mut state,
        )
        .expect("Al6061-T6 alias should resolve");
        add_feature_primitive(
            &json!({
                "part_id": "plate_dir",
                "primitive_type": "box",
                "params": { "width": 0.1, "height": 0.06, "depth": 0.01 }
            }),
            &mut state,
        )
        .unwrap();
        cut_hole(
            &json!({
                "part_id": "plate_dir",
                "position": [0.0, 0.0, 0.0],
                "direction": [0.0, 0.0, -1.0],
                "diameter": 0.016,
                "through": true
            }),
            &mut state,
        )
        .expect("cut_hole with direction + diameter + through: true should succeed");
        let plate_part = state.parts.get("plate_dir").unwrap();
        let plate_report = mcp_cad_core::validate_mesh(&plate_part.mesh, Some(1));
        assert!(plate_report.topology.is_watertight);
        assert_eq!(plate_report.topology.genus.round() as i32, 1);
    }

    #[test]
    fn test_p2_t18_joints_preserved_on_csg_transform_and_collider_updated_on_feature_ops() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create rotor, follower, and cutter parts
        create_part(
            &json!({
                "name": "Rotor",
                "part_id": "rotor",
                "material": "steel_structural_aisi1020",
                "is_fixed": false
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "rotor",
                "primitive_type": "box",
                "params": { "width": 100.0, "height": 100.0, "depth": 40.0 }
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "name": "Follower Shaft",
                "part_id": "follower",
                "material": "aluminum_6061_t6",
                "is_fixed": false
            }),
            &mut state,
        )
        .unwrap();
        let follower_feat = add_feature_primitive(
            &json!({
                "part_id": "follower",
                "primitive_type": "cylinder",
                "params": { "radius": 20.0, "height": 60.0 }
            }),
            &mut state,
        )
        .unwrap();
        let follower_cyl_id = follower_feat["feature_id"].as_str().unwrap().to_string();

        create_part(
            &json!({
                "name": "Cutter Tool",
                "part_id": "cutter",
                "material": "steel_structural_aisi1020",
                "is_fixed": false
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "cutter",
                "primitive_type": "box",
                "params": { "width": 30.0, "height": 30.0, "depth": 30.0, "position": [20.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        // 2. Register revolute joint (with motor) and gear joint BEFORE running CSG / transform / optimize
        physics::create_joint(
            &json!({
                "joint_id": "j_rev_rotor",
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "rotor",
                "axis": [0.0, 0.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        physics::set_joint_motor(
            &json!({
                "joint_id": "j_rev_rotor",
                "target_velocity": 6.0,
                "max_force": 200.0
            }),
            &mut state,
        )
        .unwrap();
        physics::create_joint(
            &json!({
                "joint_id": "j_gear_pair",
                "joint_type": "gear",
                "part_a": "rotor",
                "part_b": "follower",
                "ratio": 0.5
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(state.physics_world.joints().len(), 2);

        let rotor_mass_init = state.physics_world.part_mass("rotor").unwrap();

        // 3. Run boolean_difference, boolean_union, boolean_intersection, transform_part, and optimize_feature_tree
        //    on `rotor` and verify joints and motor remain intact at every step!
        boolean_difference(
            &json!({ "target_part_id": "rotor", "tool_part_id": "cutter" }),
            &mut state,
        )
        .unwrap();
        let rotor_mass_after_diff = state.physics_world.part_mass("rotor").unwrap();
        assert!(
            rotor_mass_after_diff < rotor_mass_init,
            "boolean_difference must reduce rotor mass in physics_world ({rotor_mass_after_diff} vs {rotor_mass_init})"
        );
        assert_eq!(state.physics_world.joints().len(), 2);
        assert!(state.physics_world.joints()["j_rev_rotor"].motor.is_some());

        boolean_union(
            &json!({ "target_part_id": "rotor", "tool_part_id": "cutter" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(state.physics_world.joints().len(), 2);

        transform_part(
            &json!({ "part_id": "rotor", "scale": [2.0, 1.0, 1.0] }),
            &mut state,
        )
        .unwrap();
        let (_, aabb_max_scaled) = state.physics_world.part_collider_aabb("rotor").unwrap();
        assert!(
            aabb_max_scaled[0] > 0.09,
            "transform_part scale [2,1,1] must update rotor collider X max in physics_world, got {}",
            aabb_max_scaled[0]
        );
        assert_eq!(state.physics_world.joints().len(), 2);

        boolean_intersection(
            &json!({ "target_part_id": "rotor", "tool_part_id": "cutter" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(state.physics_world.joints().len(), 2);

        optimize_feature_tree(
            &json!({ "part_id": "rotor", "apply": true }),
            &mut state,
        )
        .unwrap();
        assert_eq!(
            state.physics_world.joints().len(),
            2,
            "optimize_feature_tree must preserve all attached joints"
        );
        assert!(state.physics_world.joints().contains_key("j_rev_rotor"));
        assert!(state.physics_world.joints().contains_key("j_gear_pair"));

        // 4. Verify geometry-modifying feature tools on `follower` (already in physics_world via j_gear_pair)
        //    update its collider AABB and mass in `physics_world` while preserving joints.
        let follower_mass_0 = state.physics_world.part_mass("follower").unwrap();

        // 4a. modify_feature: double radius from 20 mm to 40 mm
        modify_feature(
            &json!({
                "part_id": "follower",
                "feature_id": follower_cyl_id,
                "params": { "radius": 40.0, "height": 60.0 }
            }),
            &mut state,
        )
        .unwrap();
        let follower_mass_1 = state.physics_world.part_mass("follower").unwrap();
        let (f_min_1, f_max_1) = state.physics_world.part_collider_aabb("follower").unwrap();
        assert!(
            follower_mass_1 > follower_mass_0 * 3.5,
            "modify_feature must update follower mass in physics_world ({follower_mass_1} vs {follower_mass_0})"
        );
        assert!((f_max_1[0] - f_min_1[0] - 0.08).abs() < 0.005);

        // 4b. cut_hole: cut central bore R=20 mm through follower -> mass decreases
        cut_hole(
            &json!({
                "part_id": "follower",
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 20.0,
                "through": true
            }),
            &mut state,
        )
        .unwrap();
        // Note: ConvexHull of hollow cylinder has same outer hull; switch follower to fixed (`is_fixed: true`)
        // so it uses exact TriMesh collider whose volume/AABB reflects internal/cut features, or add outer boss:
        add_feature_primitive(
            &json!({
                "part_id": "follower",
                "primitive_type": "box",
                "params": { "width": 120.0, "height": 20.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();
        let (f_min_2, f_max_2) = state.physics_world.part_collider_aabb("follower").unwrap();
        assert!(
            (f_max_2[0] - f_min_2[0] - 0.12).abs() < 0.005,
            "add_feature_primitive must update follower collider X span to ~0.12 m, got [{}, {}]",
            f_min_2[0],
            f_max_2[0]
        );

        // 4c. cut_helical_groove and tessellate_part preserve joints and keep collider valid
        cut_helical_groove(
            &json!({
                "part_id": "follower",
                "helix_radius": 40.0,
                "groove_radius": 3.0,
                "pitch": 20.0,
                "height": 40.0,
                "start_z": -20.0,
                "starts": 1
            }),
            &mut state,
        )
        .unwrap();
        tessellate_part(
            &json!({ "part_id": "follower", "quality": "fine" }),
            &mut state,
        )
        .unwrap();

        assert_eq!(state.physics_world.joints().len(), 2);
        assert!(state.physics_world.joints()["j_rev_rotor"].motor.is_some());
    }

    #[test]
    fn test_p2_t19_modify_feature_rollback_and_helical_groove_auto_start_z() {
        let mut state = EngineState::new().expect("EngineState init");
        state.length_unit = LengthUnit::M;

        // 1. Transactional rollback in modify_feature: create a box + revolve + transform part,
        //    tessellate with "fine" so cached_mesh is populated, then attempt invalid modifications
        //    and verify dag, mesh, cached_mesh, and revision remain 100% intact.
        create_part(
            &json!({
                "name": "Rollback Target",
                "part_id": "p_rollback",
                "material": "steel_4140"
            }),
            &mut state,
        )
        .unwrap();

        let box_feat = add_feature_primitive(
            &json!({
                "part_id": "p_rollback",
                "primitive_type": "box",
                "params": { "width": 0.08, "height": 0.06, "depth": 0.04 }
            }),
            &mut state,
        )
        .unwrap();
        let box_feat_id = box_feat["feature_id"].as_str().unwrap().to_string();

        let rev_feat = add_feature_primitive(
            &json!({
                "part_id": "p_rollback",
                "primitive_type": "revolve",
                "params": {
                    "profile": [[0.01, -0.02], [0.02, -0.02], [0.02, 0.02], [0.01, 0.02]],
                    "angle_deg": 360.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let rev_feat_id = rev_feat["feature_id"].as_str().unwrap().to_string();

        let tf_feat = transform_part(
            &json!({
                "part_id": "p_rollback",
                "translation": [0.0, 0.0, 0.01],
                "scale": [1.0, 1.0, 1.0]
            }),
            &mut state,
        )
        .unwrap();
        let tf_feat_id = tf_feat["feature_id"].as_str().unwrap().to_string();

        tessellate_part(
            &json!({ "part_id": "p_rollback", "quality": "fine" }),
            &mut state,
        )
        .unwrap();

        let (orig_vol, orig_tri_count, orig_rev, orig_dag_json) = {
            let p = state.parts.get("p_rollback").unwrap();
            (
                p.volume(),
                p.mesh().triangle_count(),
                p.revision,
                serde_json::to_string(&p.dag.nodes).unwrap(),
            )
        };

        // 1a. Negative box width -> must fail and roll back
        assert!(modify_feature(
            &json!({
                "part_id": "p_rollback",
                "feature_id": box_feat_id,
                "params": { "width": -0.05 }
            }),
            &mut state,
        )
        .is_err());

        // 1b. Empty revolve profile -> must fail and roll back (not silently keep old profile)
        assert!(modify_feature(
            &json!({
                "part_id": "p_rollback",
                "feature_id": rev_feat_id,
                "params": { "profile": [] }
            }),
            &mut state,
        )
        .is_err());

        // 1c. Self-intersecting (bowtie) revolve profile -> must fail in rebuild() and roll back
        assert!(modify_feature(
            &json!({
                "part_id": "p_rollback",
                "feature_id": rev_feat_id,
                "params": {
                    "profile": [[0.01, 0.0], [0.03, 0.02], [0.03, 0.0], [0.01, 0.02]]
                }
            }),
            &mut state,
        )
        .is_err());

        // 1d. Malformed 2-element scale array on Transform feature -> must return Err (no panic!) and roll back
        assert!(modify_feature(
            &json!({
                "part_id": "p_rollback",
                "feature_id": tf_feat_id,
                "params": { "scale": [1.0, 2.0] }
            }),
            &mut state,
        )
        .is_err());

        // 1e. Zero scale component on Transform feature -> must fail in rebuild() and roll back
        assert!(modify_feature(
            &json!({
                "part_id": "p_rollback",
                "feature_id": tf_feat_id,
                "params": { "scale": [1.0, 0.0, 1.0] }
            }),
            &mut state,
        )
        .is_err());

        {
            let p = state.parts.get("p_rollback").unwrap();
            assert!((p.volume() - orig_vol).abs() < 1e-12);
            assert_eq!(p.mesh().triangle_count(), orig_tri_count);
            assert_eq!(p.revision, orig_rev);
            assert_eq!(serde_json::to_string(&p.dag.nodes).unwrap(), orig_dag_json);
        }

        // 2. Auto-alignment of omitted `start_z` to bottom of part (`bounding_box.min[2]`) in `cut_helical_groove`
        //    (Benchmark T08 M10x1.5 hex nut workflow: height = 0.008 m centered at z=0 -> z in [-0.004, +0.004]).
        create_part(
            &json!({
                "name": "M10 Hex Nut",
                "part_id": "t08_nut_auto_z",
                "material": "steel_4140"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "t08_nut_auto_z",
                "primitive_type": "polygon_prism",
                "params": {
                    "sides": 6,
                    "outer_radius": 0.0098,
                    "height": 0.008,
                    "chamfer_radius": 0.0008
                }
            }),
            &mut state,
        )
        .unwrap();
        cut_hole(
            &json!({
                "part_id": "t08_nut_auto_z",
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 0.00425,
                "through": true
            }),
            &mut state,
        )
        .unwrap();

        let groove_resp = cut_helical_groove(
            &json!({
                "part_id": "t08_nut_auto_z",
                "helix_radius": 0.005,
                "groove_radius": 0.00075,
                "pitch": 0.0015,
                "height": 0.008,
                "starts": 1,
                "profile_type": "metric_60"
            }),
            &mut state,
        )
        .expect("cut_helical_groove without start_z should succeed");

        let auto_start_z = groove_resp["start_z"].as_f64().unwrap();
        assert!(
            (auto_start_z - (-0.004)).abs() < 1e-6,
            "Omitted start_z must default to bottom of part (-0.004 m), got {auto_start_z}"
        );

        let nut_part = state.parts.get("t08_nut_auto_z").unwrap();
        if let FeatureOp::CutHelicalGroove { start_z, .. } = &nut_part.dag.nodes[2].op {
            assert!(
                (*start_z - (-0.004)).abs() < 1e-6,
                "DAG node start_z must be -0.004 m, got {start_z}"
            );
        } else {
            panic!("Expected CutHelicalGroove at DAG node index 2");
        }
        assert!(!nut_part.mesh.vertices.is_empty());
        let nut_aabb = nut_part.bounding_box();
        assert!((nut_aabb.min[2] - (-0.004)).abs() < 1e-4);
        assert!((nut_aabb.max[2] - 0.004).abs() < 1e-4);
    }

    #[test]
    fn test_p2_t21_modify_feature_wheel_rim_scale_warning() {
        let mut state = EngineState::new().expect("EngineState init");
        // Default length_unit is "mm"
        create_part(
            &json!({
                "part_id": "rim_part",
                "name": "Car Rim",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();

        // 1. Add WheelRim with valid diameter 400 mm (0.4 m >= 0.15 m) -> no WHEEL_RIM_SCALE warning
        let add_res = add_feature_primitive(
            &json!({
                "part_id": "rim_part",
                "primitive_type": "wheel_rim",
                "rim_diameter": 400.0,
                "rim_width": 200.0,
                "hub_diameter": 120.0,
                "spokes": 5
            }),
            &mut state,
        )
        .unwrap();
        let feat_id = add_res["feature_id"].as_str().unwrap().to_string();
        let add_warnings = add_res["warnings"].as_array().unwrap();
        assert!(
            !add_warnings
                .iter()
                .any(|w| w.as_str().is_some_and(|s| s.contains("WHEEL_RIM_SCALE"))),
            "400 mm rim must not trigger WHEEL_RIM_SCALE warning, got {add_warnings:?}"
        );

        // 2. Modify rim_diameter down to 100 mm (0.10 m < 0.15 m) -> must emit WHEEL_RIM_SCALE warning
        let mod_small = modify_feature(
            &json!({
                "part_id": "rim_part",
                "feature_id": feat_id,
                "parameters": {
                    "rim_diameter": 100.0,
                    "rim_width": 50.0,
                    "hub_diameter": 35.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let small_warnings = mod_small["warnings"].as_array().unwrap();
        assert!(
            small_warnings
                .iter()
                .any(|w| w.as_str().is_some_and(|s| s.contains("WHEEL_RIM_SCALE"))),
            "modify_feature reducing rim_diameter to 100 mm (< 150 mm) must emit WHEEL_RIM_SCALE warning, got {small_warnings:?}"
        );

        // 3. Modify rim_diameter back up to 450 mm (0.45 m >= 0.15 m) -> WHEEL_RIM_SCALE warning must clear
        let mod_normal = modify_feature(
            &json!({
                "part_id": "rim_part",
                "feature_id": feat_id,
                "parameters": {
                    "rim_diameter": 450.0,
                    "rim_width": 210.0,
                    "hub_diameter": 130.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let normal_warnings = mod_normal["warnings"].as_array().unwrap();
        assert!(
            !normal_warnings
                .iter()
                .any(|w| w.as_str().is_some_and(|s| s.contains("WHEEL_RIM_SCALE"))),
            "modify_feature restoring rim_diameter to 450 mm must not emit WHEEL_RIM_SCALE warning, got {normal_warnings:?}"
        );
    }

    #[test]
    fn test_p2_t24_export_stl_and_tessellate_part_preserve_fea_freshness() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create a part and add a cylinder feature (default medium tessellation -> revision = 1)
        create_part(
            &json!({
                "part_id": "shaft_p2t24",
                "name": "Drive Shaft",
                "material": "steel_4140"
            }),
            &mut state,
        )
        .unwrap();

        let add_res = add_feature_primitive(
            &json!({
                "part_id": "shaft_p2t24",
                "primitive_type": "cylinder",
                "params": {
                    "radius": 20.0,
                    "height": 100.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let feat_id = add_res["feature_id"].as_str().unwrap().to_string();
        assert_eq!(add_res["revision"], 1);

        // 2. Declare engineering requirements including min_safety_factor
        crate::tools::requirements::set_requirements(
            &json!({
                "part_id": "shaft_p2t24",
                "auto_check": true,
                "requirements": [
                    {
                        "id": "req_fos",
                        "type": "min_safety_factor",
                        "value": 1.5
                    },
                    {
                        "id": "req_mesh",
                        "type": "mesh_valid"
                    }
                ]
            }),
            &mut state,
        )
        .unwrap();

        // 3. Run FEA analysis -> records fea_revision = 1
        let fea_res = crate::tools::fea::run_fea_analysis(
            &json!({
                "part_id": "shaft_p2t24",
                "mesh_density": "coarse",
                "fixed": [{"face": "cap_bottom"}],
                "loads": [{"face": "cap_top", "force": [0.0, 0.0, 1000.0]}]
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(fea_res["part_revision"], 1);

        // Verify requirements PASS and get_scene_summary reports last_fea.stale == false
        let check_before = crate::tools::requirements::check_requirements(
            &json!({ "part_id": "shaft_p2t24" }),
            &state,
        )
        .unwrap();
        assert_eq!(check_before["status"], "PASS");
        assert_eq!(check_before["stale"], 0);

        // 4. Call tessellate_part with "coarse", "fine", and custom chord_tolerance
        let tess_coarse = tessellate_part(
            &json!({ "part_id": "shaft_p2t24", "quality": "coarse" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(tess_coarse["revision"], 1);

        let tess_fine = tessellate_part(
            &json!({ "part_id": "shaft_p2t24", "quality": "fine" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(tess_fine["revision"], 1);
        assert!(
            tess_fine["triangles_count"].as_u64().unwrap()
                > tess_coarse["triangles_count"].as_u64().unwrap()
        );

        // 5. Call export_stl (defaults to "fine" quality, then "coarse")
        let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p2t24_{}", Uuid::new_v4().simple()));
        let stl_fine_path = tmp_dir.join("shaft_fine.stl");
        let exp_fine = export_stl(
            &json!({
                "part_id": "shaft_p2t24",
                "filepath": stl_fine_path.to_str().unwrap(),
                "binary": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(exp_fine["revision"], 1);
        assert_eq!(exp_fine["quality_applied"], "fine");

        let stl_coarse_path = tmp_dir.join("shaft_coarse.stl");
        let exp_coarse = export_stl(
            &json!({
                "part_id": "shaft_p2t24",
                "filepath": stl_coarse_path.to_str().unwrap(),
                "quality": "coarse",
                "binary": false
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(exp_coarse["revision"], 1);
        assert_eq!(exp_coarse["quality_applied"], "coarse");
        let _ = std::fs::remove_dir_all(&tmp_dir);

        // 6. Verify part.revision is STILL 1, check_requirements is STILL PASS (0 stale),
        //    and get_scene_summary reports last_fea.stale == false ("FRESH")
        assert_eq!(state.parts.get("shaft_p2t24").unwrap().revision, 1);

        let check_after_export = crate::tools::requirements::check_requirements(
            &json!({ "part_id": "shaft_p2t24" }),
            &state,
        )
        .unwrap();
        assert_eq!(
            check_after_export["status"], "PASS",
            "export_stl and tessellate_part must not mark FEA requirements STALE: {check_after_export}"
        );
        assert_eq!(check_after_export["stale"], 0);
        assert_eq!(check_after_export["passed"], 2);

        let summary = crate::tools::metrics::get_scene_summary(&json!({}), &state).unwrap();
        assert_eq!(summary["parts"][0]["revision"], 1);
        assert_eq!(summary["parts"][0]["last_fea"]["stale"], false);
        assert_eq!(summary["parts"][0]["last_fea"]["status"], "FRESH");

        // 7. Modifying actual geometry via modify_feature MUST increment revision to 2 and mark FEA as STALE
        let mod_res = modify_feature(
            &json!({
                "part_id": "shaft_p2t24",
                "feature_id": feat_id,
                "params": { "radius": 25.0, "height": 100.0 }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(mod_res["revision"], 2);
        assert_eq!(mod_res["requirements_status"]["status"], "STALE");
        assert_eq!(mod_res["requirements_status"]["stale"], 1);

        let summary_after_mod = crate::tools::metrics::get_scene_summary(&json!({}), &state).unwrap();
        assert_eq!(summary_after_mod["parts"][0]["revision"], 2);
        assert_eq!(summary_after_mod["parts"][0]["last_fea"]["stale"], true);
        assert_eq!(summary_after_mod["parts"][0]["last_fea"]["status"], "STALE");
    }

    #[test]
    fn test_p2_t26_boolean_ops_metadata_unit_override_and_warnings() {
        let mut state = EngineState::new().unwrap();

        // Create target part (20 x 20 x 20 mm cube = 8000 mm^3 = 8e-6 m^3)
        create_part(
            &json!({
                "part_id": "target_b",
                "name": "Target",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "target_b",
                "primitive_type": "box",
                "params": {
                    "width": 20.0,
                    "height": 20.0,
                    "depth": 20.0
                }
            }),
            &mut state,
        )
        .unwrap();

        // Create tool part (10 x 10 x 10 mm cube = 1000 mm^3, shifted to [10, 0, 0] mm so it overlaps [5..10] in X -> 5 x 10 x 10 = 500 mm^3 overlap)
        create_part(
            &json!({
                "part_id": "tool_b",
                "name": "Tool",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "tool_b",
                "primitive_type": "box",
                "params": {
                    "width": 10.0,
                    "height": 10.0,
                    "depth": 10.0,
                    "position": [10.0, 0.0, 0.0]
                }
            }),
            &mut state,
        )
        .unwrap();

        // 1. boolean_difference with per-call length_unit = "m"
        let diff_res = boolean_difference(
            &json!({
                "target_part_id": "target_b",
                "tool_part_id": "tool_b",
                "length_unit": "m"
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(diff_res["part_id"], "target_b");
        assert_eq!(diff_res["target_part_id"], "target_b");
        assert_eq!(diff_res["revision"], 2);
        assert_eq!(diff_res["status"], "boolean_difference_applied");
        assert_eq!(diff_res["length_unit"], "m");
        assert_eq!(diff_res["units"]["volume"], "m³");
        assert!(diff_res["vertices_count"].as_u64().unwrap() > 0);
        assert!(diff_res["triangles_count"].as_u64().unwrap() > 0);
        // 8000 mm^3 - 500 mm^3 = 7500 mm^3 = 7.5e-6 m^3
        let vol_m = diff_res["volume"].as_f64().unwrap();
        let vol_m3 = diff_res["volume_m3"].as_f64().unwrap();
        assert!((vol_m - 7.5e-6).abs() < 1e-7, "Expected ~7.5e-6 m^3, got {vol_m}");
        assert!((vol_m3 - 7.5e-6).abs() < 1e-7);
        let dims_m = diff_res["bounding_box"]["dimensions"].as_array().unwrap();
        assert!((dims_m[0].as_f64().unwrap() - 0.02).abs() < 1e-4);
        assert!(diff_res["warnings"].as_array().unwrap().is_empty());

        // 2. boolean_union in default session unit ("mm") -> restores cut + adds protruding [10..15] mm half (8500 mm^3)
        let union_res = boolean_union(
            &json!({
                "target_part_id": "target_b",
                "tool_part_id": "tool_b"
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(union_res["part_id"], "target_b");
        assert_eq!(union_res["target_part_id"], "target_b");
        assert_eq!(union_res["revision"], 3);
        assert_eq!(union_res["status"], "union_applied");
        assert_eq!(union_res["length_unit"], "mm");
        assert_eq!(union_res["units"]["volume"], "mm³");
        let vol_mm3 = union_res["volume"].as_f64().unwrap();
        assert!((vol_mm3 - 8500.0).abs() < 10.0, "Expected ~8500 mm^3, got {vol_mm3}");
        let dims_mm = union_res["bounding_box"]["dimensions"].as_array().unwrap();
        assert!((dims_mm[0].as_f64().unwrap() - 25.0).abs() < 0.1);
        assert!(union_res["warnings"].as_array().unwrap().is_empty());

        // 3. boolean_intersection with tool_b -> leaves only tool_b volume (1000 mm^3)
        let inter_res = boolean_intersection(
            &json!({
                "target_part_id": "target_b",
                "tool_part_id": "tool_b"
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(inter_res["part_id"], "target_b");
        assert_eq!(inter_res["target_part_id"], "target_b");
        assert_eq!(inter_res["revision"], 4);
        assert_eq!(inter_res["status"], "intersection_applied");
        assert_eq!(inter_res["length_unit"], "mm");
        let inter_vol_mm3 = inter_res["volume"].as_f64().unwrap();
        assert!((inter_vol_mm3 - 1000.0).abs() < 5.0, "Expected ~1000 mm^3, got {inter_vol_mm3}");
        let inter_dims = inter_res["bounding_box"]["dimensions"].as_array().unwrap();
        assert!((inter_dims[0].as_f64().unwrap() - 10.0).abs() < 0.1);
        assert!(inter_res["warnings"].is_array());
    }

    #[test]
    fn test_p2_t27_optimize_feature_tree_revision_and_length_unit_override() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "bushing_p2t27",
                "name": "Coaxial Bushing",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "bushing_p2t27",
                "primitive_type": "cylinder",
                "params": { "radius": 30.0, "height": 50.0, "segments": 32 }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(state.parts["bushing_p2t27"].revision, 1);

        // 1. Calling optimize_feature_tree on single cylinder (no rules apply) must keep revision == 1
        let noop_res = optimize_feature_tree(
            &json!({
                "part_id": "bushing_p2t27",
                "apply": true,
                "length_unit": "m"
            }),
            &mut state,
        )
        .unwrap();
        assert!(noop_res["applied_rules"].as_array().unwrap().is_empty());
        assert_eq!(noop_res["revision"], 1);
        assert_eq!(noop_res["length_unit"], "m");
        assert_eq!(noop_res["units"]["volume"], "m³");
        assert!((noop_res["volume"].as_f64().unwrap() - noop_res["volume_m3"].as_f64().unwrap()).abs() < 1e-12);
        assert_eq!(state.parts["bushing_p2t27"].revision, 1);

        // 2. Add coaxial through hole -> revision becomes 2
        cut_hole(
            &json!({
                "part_id": "bushing_p2t27",
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 15.0,
                "depth": 60.0
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(state.parts["bushing_p2t27"].revision, 2);

        // 3. Calling optimize_feature_tree(apply: true) applies R4_COAXIAL_REVOLVE_REDUCTION -> revision bumps to 3
        let opt_res = optimize_feature_tree(
            &json!({
                "part_id": "bushing_p2t27",
                "apply": true,
                "length_unit": "mm"
            }),
            &mut state,
        )
        .unwrap();
        assert!(!opt_res["applied_rules"].as_array().unwrap().is_empty());
        assert_eq!(opt_res["revision"], 3);
        assert_eq!(opt_res["length_unit"], "mm");
        assert_eq!(opt_res["units"]["volume"], "mm³");
        assert!(opt_res["volume"].as_f64().unwrap() > 100_000.0);
        assert!(opt_res["equivalence_verification"]["volume_after"].as_f64().unwrap() > 100_000.0);
        assert_eq!(state.parts["bushing_p2t27"].revision, 3);

        // 4. Calling optimize_feature_tree(apply: true) a second time on already-optimized DAG keeps revision == 3
        let opt_again = optimize_feature_tree(
            &json!({
                "part_id": "bushing_p2t27",
                "apply": true
            }),
            &mut state,
        )
        .unwrap();
        assert!(opt_again["applied_rules"].as_array().unwrap().is_empty());
        assert_eq!(opt_again["revision"], 3);
        assert_eq!(state.parts["bushing_p2t27"].revision, 3);
    }

    #[test]
    fn test_p2_t29_list_parts_respects_length_unit_override_and_rejects_invalid_unit() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "block_p2t29",
                "name": "Precision Block",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "block_p2t29",
                "primitive_type": "box",
                "params": { "width": 100.0, "height": 40.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        // 1. Default session unit ("mm")
        let res_mm = list_parts(&json!({}), &state).unwrap();
        assert_eq!(res_mm["length_unit"], "mm");
        assert_eq!(res_mm["units"]["length"], "mm");
        assert_eq!(res_mm["units"]["volume"], "mm³");
        assert_eq!(res_mm["parts_count"], 1);
        let p_mm = &res_mm["parts"][0];
        assert_eq!(p_mm["part_id"], "block_p2t29");
        assert_eq!(p_mm["length_unit"], "mm");
        assert!((p_mm["bounding_box_dimensions"][0].as_f64().unwrap() - 100.0).abs() < 1e-6);
        assert!((p_mm["bounding_box"]["min"][0].as_f64().unwrap() - (-50.0)).abs() < 1e-6);
        assert!((p_mm["bounding_box"]["max"][0].as_f64().unwrap() - 50.0).abs() < 1e-6);
        assert!((p_mm["volume"].as_f64().unwrap() - 80_000.0).abs() < 1e-3);
        assert!((p_mm["volume_m3"].as_f64().unwrap() - 8.0e-5).abs() < 1e-10);

        // 2. Per-call override length_unit = "m" without mutating session length_unit
        let res_m = list_parts(&json!({ "length_unit": "m" }), &state).unwrap();
        assert_eq!(res_m["length_unit"], "m");
        assert_eq!(res_m["units"]["length"], "m");
        assert_eq!(res_m["units"]["volume"], "m³");
        assert_eq!(res_m["parts_count"], 1);
        let p_m = &res_m["parts"][0];
        assert_eq!(p_m["part_id"], "block_p2t29");
        assert_eq!(p_m["length_unit"], "m");
        assert!((p_m["bounding_box_dimensions"][0].as_f64().unwrap() - 0.1).abs() < 1e-8);
        assert!((p_m["bounding_box"]["min"][0].as_f64().unwrap() - (-0.05)).abs() < 1e-8);
        assert!((p_m["bounding_box"]["max"][0].as_f64().unwrap() - 0.05).abs() < 1e-8);
        assert!((p_m["volume"].as_f64().unwrap() - 8.0e-5).abs() < 1e-10);
        assert!((p_m["volume_m3"].as_f64().unwrap() - 8.0e-5).abs() < 1e-10);
        assert_eq!(state.length_unit, LengthUnit::Mm);

        // 3. Invalid length_unit override must return InvalidArgument
        let err = list_parts(&json!({ "length_unit": "inch" }), &state).unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "INVALID_ARGUMENT");
        assert_eq!(body.param.as_deref(), Some("length_unit"));
    }

    #[test]
    fn test_p2_t30_import_stl_parameters_physics_registration_and_metadata() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create a box part and export it to STL
        create_part(
            &json!({
                "part_id": "source_box",
                "name": "Source Box",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "source_box",
                "primitive_type": "box",
                "params": { "width": 50.0, "height": 30.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p2t30_{}", Uuid::new_v4().simple()));
        let stl_path = tmp_dir.join("box.stl");
        export_stl(
            &json!({
                "part_id": "source_box",
                "file_path": stl_path.to_str().unwrap(),
                "binary": true
            }),
            &mut state,
        )
        .unwrap();
        assert!(stl_path.exists());

        // 2. Import with alias `file_path`, explicit `part_id`, `is_fixed: true`, and custom name
        let import_res = import_stl(
            &json!({
                "file_path": stl_path.to_str().unwrap(),
                "part_id": "imported_fixed_box",
                "name": "Imported Fixed Box",
                "is_fixed": true,
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(import_res["part_id"], "imported_fixed_box");
        assert_eq!(import_res["name"], "Imported Fixed Box");
        assert_eq!(import_res["is_fixed"], true);
        assert_eq!(import_res["status"], "stl_imported");
        assert_eq!(import_res["revision"], 1);
        assert_eq!(import_res["triangles_count"], 12);
        assert_eq!(import_res["vertices_count"], 36);
        assert_eq!(import_res["length_unit"], "mm");
        assert_eq!(import_res["units"]["length"], "mm");
        assert_eq!(import_res["units"]["volume"], "mm³");

        // Bounding box dimensions [50, 30, 20] in mm
        let dims = import_res["bounding_box"]["dimensions"].as_array().unwrap();
        assert!((dims[0].as_f64().unwrap() - 50.0).abs() < 1e-4);
        assert!((dims[1].as_f64().unwrap() - 30.0).abs() < 1e-4);
        assert!((dims[2].as_f64().unwrap() - 20.0).abs() < 1e-4);

        // Volume: 50 * 30 * 20 = 30000 mm³ = 3e-5 m³
        let vol_mm = import_res["volume"].as_f64().unwrap();
        let vol_m3 = import_res["volume_m3"].as_f64().unwrap();
        assert!((vol_mm - 30_000.0).abs() < 1.0);
        assert!((vol_m3 - 3.0e-5).abs() < 1e-9);

        // Mass: Al6061 ~ 2700 kg/m3 * 3e-5 m3 ~ 0.081 kg
        let mass_kg = import_res["mass_kg"].as_f64().unwrap();
        assert!((mass_kg - 0.081).abs() < 1e-3);

        // 3. Verify registration in state.physics_world as fixed body
        assert!(state.physics_world.has_part("imported_fixed_box"));
        assert!(!state.physics_world.is_part_dynamic("imported_fixed_box").unwrap());

        // 4. Import another part with `is_fixed: false` (dynamic)
        let dynamic_res = import_stl(
            &json!({
                "filepath": stl_path.to_str().unwrap(),
                "part_id": "imported_dyn_box",
                "is_fixed": false,
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(dynamic_res["is_fixed"], false);
        assert!(state.physics_world.has_part("imported_dyn_box"));
        assert!(state.physics_world.is_part_dynamic("imported_dyn_box").unwrap());

        // 5. Duplicate part_id must fail with PART_ALREADY_EXISTS
        let dup_err = import_stl(
            &json!({
                "file_path": stl_path.to_str().unwrap(),
                "part_id": "imported_fixed_box",
            }),
            &mut state,
        )
        .unwrap_err();
        let dup_body = dup_err.to_error_body();
        assert_eq!(dup_body.code, "PART_ALREADY_EXISTS");
        assert_eq!(dup_body.param.as_deref(), Some("part_id"));

        // 6. Reserved ID "ground" or "world" must fail with INVALID_ARGUMENT
        let reserved_err = import_stl(
            &json!({
                "file_path": stl_path.to_str().unwrap(),
                "part_id": "Ground",
            }),
            &mut state,
        )
        .unwrap_err();
        let res_body = reserved_err.to_error_body();
        assert_eq!(res_body.code, "INVALID_ARGUMENT");
        assert_eq!(res_body.param.as_deref(), Some("part_id"));

        let _ = std::fs::remove_dir_all(tmp_dir);
    }

    #[test]
    fn test_p2_t32_get_feature_tree_and_validate_mesh_metadata_and_length_unit() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "test_p2t32_part",
                "name": "Metadata Test Part",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "test_p2t32_part",
                "primitive_type": "box",
                "params": { "width": 40.0, "height": 20.0, "depth": 10.0 }
            }),
            &mut state,
        )
        .unwrap();

        // 1. get_feature_tree in mm (default)
        let tree_mm = get_feature_tree(
            &json!({ "part_id": "test_p2t32_part" }),
            &state,
        )
        .unwrap();
        assert_eq!(tree_mm["part_id"], "test_p2t32_part");
        assert_eq!(tree_mm["revision"], 1);
        assert_eq!(tree_mm["features_count"], 1);
        assert_eq!(tree_mm["length_unit"], "mm");
        assert_eq!(tree_mm["dag"].as_array().unwrap().len(), 1);

        // 2. get_feature_tree with length_unit override: "m"
        let tree_m = get_feature_tree(
            &json!({ "part_id": "test_p2t32_part", "length_unit": "m" }),
            &state,
        )
        .unwrap();
        assert_eq!(tree_m["part_id"], "test_p2t32_part");
        assert_eq!(tree_m["revision"], 1);
        assert_eq!(tree_m["features_count"], 1);
        assert_eq!(tree_m["length_unit"], "m");

        // 3. validate_mesh_tool in mm (default)
        let val_mm = validate_mesh_tool(
            &json!({ "part_id": "test_p2t32_part" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(val_mm["part_id"], "test_p2t32_part");
        assert_eq!(val_mm["revision"], 1);
        assert_eq!(val_mm["length_unit"], "mm");
        assert_eq!(val_mm["status"], "PASS");
        assert!((val_mm["volume"].as_f64().unwrap() - 8000.0).abs() < 1e-3);
        assert!((val_mm["volume_m3"].as_f64().unwrap() - 8.0e-6).abs() < 1e-9);

        // 4. validate_mesh_tool with length_unit override: "m"
        let val_m = validate_mesh_tool(
            &json!({ "part_id": "test_p2t32_part", "length_unit": "m" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(val_m["part_id"], "test_p2t32_part");
        assert_eq!(val_m["revision"], 1);
        assert_eq!(val_m["length_unit"], "m");
        assert!((val_m["volume"].as_f64().unwrap() - 8.0e-6).abs() < 1e-9);
        assert!((val_m["volume_m3"].as_f64().unwrap() - 8.0e-6).abs() < 1e-9);

        // 5. Invalid length_unit returns error
        assert!(get_feature_tree(
            &json!({ "part_id": "test_p2t32_part", "length_unit": "invalid" }),
            &state
        )
        .is_err());
        assert!(validate_mesh_tool(
            &json!({ "part_id": "test_p2t32_part", "length_unit": "invalid" }),
            &mut state
        )
        .is_err());
    }

    #[test]
    fn test_p2_t33_transform_imported_stl_part_and_empty_dag_fallback() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create a reference box part (40x20x10 mm) and export it to a temporary binary STL
        create_part(
            &json!({
                "part_id": "src_box",
                "name": "Source Box",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "src_box",
                "primitive_type": "box",
                "params": { "width": 40.0, "height": 20.0, "depth": 10.0 }
            }),
            &mut state,
        )
        .unwrap();

        let temp_dir = std::env::temp_dir().join(format!("mcpcad_p2t33_{}", Uuid::new_v4()));
        let stl_path = temp_dir.join("p2t33_box.stl");
        let stl_path_str = stl_path.to_str().unwrap();

        export_stl(
            &json!({
                "part_id": "src_box",
                "filepath": stl_path_str,
                "binary": true
            }),
            &mut state,
        )
        .unwrap();

        // 2. Import the STL as a new part `imp_box`
        let imp_resp = import_stl(
            &json!({
                "filepath": stl_path_str,
                "part_id": "imp_box",
                "name": "Imported Box"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(imp_resp["part_id"], "imp_box");
        assert_eq!(imp_resp["revision"], 1);
        assert!((imp_resp["volume"].as_f64().unwrap() - 8000.0).abs() < 1e-2);

        // 3. Apply transform_part on the imported STL part (translation + scale)
        let tr_resp = transform_part(
            &json!({
                "part_id": "imp_box",
                "translation": [100.0, -50.0, 25.0],
                "scale": [2.0, 2.0, 2.0]
            }),
            &mut state,
        )
        .expect("transform_part on imported STL part must succeed without 'Cannot transform empty solid'");
        assert_eq!(tr_resp["part_id"], "imp_box");
        assert_eq!(tr_resp["status"], "transformed");
        assert_eq!(tr_resp["revision"], 2);
        // Scaled by 2x along all 3 axes -> volume increases by 8x (8000 * 8 = 64000 mm^3)
        assert!((tr_resp["volume"].as_f64().unwrap() - 64000.0).abs() < 1e-1);
        let dims = tr_resp["bounding_box"]["dimensions"].as_array().unwrap();
        assert!((dims[0].as_f64().unwrap() - 80.0).abs() < 1e-3);
        assert!((dims[1].as_f64().unwrap() - 40.0).abs() < 1e-3);
        assert!((dims[2].as_f64().unwrap() - 20.0).abs() < 1e-3);
        let min_pt = tr_resp["bounding_box"]["min"].as_array().unwrap();
        let max_pt = tr_resp["bounding_box"]["max"].as_array().unwrap();
        let cx = (min_pt[0].as_f64().unwrap() + max_pt[0].as_f64().unwrap()) * 0.5;
        let cy = (min_pt[1].as_f64().unwrap() + max_pt[1].as_f64().unwrap()) * 0.5;
        let cz = (min_pt[2].as_f64().unwrap() + max_pt[2].as_f64().unwrap()) * 0.5;
        assert!((cx - 100.0).abs() < 1e-3);
        assert!((cy - (-50.0)).abs() < 1e-3);
        assert!((cz - 25.0).abs() < 1e-3);

        // 4. Also verify legacy/manual Part with empty DAG (`dag.nodes.is_empty()`) and non-empty mesh
        if let Some(p) = state.parts.get_mut("imp_box") {
            p.dag.nodes.clear();
            assert!(p.dag.nodes.is_empty());
        }
        let tr2_resp = transform_part(
            &json!({
                "part_id": "imp_box",
                "translation": [10.0, 20.0, 5.0]
            }),
            &mut state,
        )
        .expect("transform_part on part with cleared DAG but non-empty mesh must auto-seed ImportedMesh");
        assert_eq!(tr2_resp["revision"], 3);
        let tree_resp = get_feature_tree(&json!({ "part_id": "imp_box" }), &state).unwrap();
        assert_eq!(tree_resp["features_count"], 2);

        // 5. Verify truly empty part (`dag.nodes.is_empty()` and `mesh.vertices.is_empty()`) still returns error
        create_part(
            &json!({
                "part_id": "empty_part",
                "name": "Empty Part",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        let empty_err = transform_part(
            &json!({
                "part_id": "empty_part",
                "translation": [10.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap_err();
        assert!(
            empty_err.to_string().contains("Cannot transform empty solid"),
            "Expected 'Cannot transform empty solid' for truly empty part, got: {empty_err}"
        );

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_p2_t34_get_feature_tree_scales_mesh_operands_and_face_metrics() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Create a base cylinder (r=20 mm, h=50 mm) and a tool cylinder (r=8 mm, h=60 mm)
        create_part(
            &json!({
                "part_id": "base_cyl",
                "name": "Base Cylinder",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "base_cyl",
                "primitive_type": "cylinder",
                "params": { "radius": 20.0, "height": 50.0, "segments": 24 }
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "part_id": "tool_cyl",
                "name": "Tool Cylinder",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "tool_cyl",
                "primitive_type": "cylinder",
                "params": { "radius": 8.0, "height": 60.0, "segments": 24 }
            }),
            &mut state,
        )
        .unwrap();

        // 2. Apply boolean_difference, boolean_union, boolean_intersection on base_cyl
        boolean_difference(
            &json!({
                "target_part_id": "base_cyl",
                "tool_part_id": "tool_cyl"
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "part_id": "boss_box",
                "name": "Boss Box",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "boss_box",
                "primitive_type": "box",
                "params": { "width": 50.0, "height": 10.0, "depth": 10.0 }
            }),
            &mut state,
        )
        .unwrap();
        boolean_union(
            &json!({
                "target_part_id": "base_cyl",
                "tool_part_id": "boss_box"
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({
                "part_id": "clip_box",
                "name": "Clip Box",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "clip_box",
                "primitive_type": "box",
                "params": { "width": 60.0, "height": 60.0, "depth": 60.0 }
            }),
            &mut state,
        )
        .unwrap();
        boolean_intersection(
            &json!({
                "target_part_id": "base_cyl",
                "tool_part_id": "clip_box"
            }),
            &mut state,
        )
        .unwrap();

        // 3. Query get_feature_tree in "mm" vs "m"
        let tree_mm = get_feature_tree(
            &json!({ "part_id": "base_cyl", "length_unit": "mm" }),
            &state,
        )
        .unwrap();
        let tree_m = get_feature_tree(
            &json!({ "part_id": "base_cyl", "length_unit": "m" }),
            &state,
        )
        .unwrap();

        let dag_mm = tree_mm["dag"].as_array().unwrap();
        let dag_m = tree_m["dag"].as_array().unwrap();
        assert_eq!(dag_mm.len(), 4);
        assert_eq!(dag_m.len(), 4);

        // Node 1: BooleanDifferenceMesh (tool_cyl: r=8 mm / 0.008 m, h=60 mm / 0.06 m)
        let diff_mesh_mm = &dag_mm[1]["op"]["BooleanDifferenceMesh"]["tool_mesh"];
        let diff_mesh_m = &dag_m[1]["op"]["BooleanDifferenceMesh"]["tool_mesh"];
        let max_z_mm = diff_mesh_mm["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][2].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        let max_z_m = diff_mesh_m["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][2].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((max_z_mm - 30.0).abs() < 1e-6);
        assert!((max_z_m - 0.03).abs() < 1e-9);

        // Check face metrics scaling on tool_mesh (area scales by 1e6, centroid/sample_point/radius scale by 1e3)
        let faces_mm = diff_mesh_mm["faces"].as_array().unwrap();
        let faces_m = diff_mesh_m["faces"].as_array().unwrap();
        assert!(!faces_mm.is_empty());
        assert_eq!(faces_mm.len(), faces_m.len());
        for (f_mm, f_m) in faces_mm.iter().zip(faces_m.iter()) {
            let area_mm = f_mm["area"].as_f64().unwrap();
            let area_m = f_m["area"].as_f64().unwrap();
            assert!((area_mm - area_m * 1e6).abs() < 1e-4);

            let c_mm = f_mm["centroid"].as_array().unwrap();
            let c_m = f_m["centroid"].as_array().unwrap();
            for axis in 0..3 {
                assert!(
                    (c_mm[axis].as_f64().unwrap() - c_m[axis].as_f64().unwrap() * 1000.0).abs()
                        < 1e-6
                );
            }

            let s_mm = f_mm["sample_point"].as_array().unwrap();
            let s_m = f_m["sample_point"].as_array().unwrap();
            for axis in 0..3 {
                assert!(
                    (s_mm[axis].as_f64().unwrap() - s_m[axis].as_f64().unwrap() * 1000.0).abs()
                        < 1e-6
                );
            }

            if let (Some(r_mm), Some(r_m)) = (f_mm["radius"].as_f64(), f_m["radius"].as_f64()) {
                assert!((r_mm - r_m * 1000.0).abs() < 1e-6);
            }
        }

        // Node 2: BooleanUnionMesh (boss_box: width=50 mm -> max_x = 25 mm vs 0.025 m)
        let union_max_x_mm = dag_mm[2]["op"]["BooleanUnionMesh"]["tool_mesh"]["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][0].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        let union_max_x_m = dag_m[2]["op"]["BooleanUnionMesh"]["tool_mesh"]["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][0].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((union_max_x_mm - 25.0).abs() < 1e-6);
        assert!((union_max_x_m - 0.025).abs() < 1e-9);

        // Node 3: BooleanIntersectionMesh (clip_box: width=60 mm -> max_x = 30 mm vs 0.03 m)
        let inter_max_x_mm = dag_mm[3]["op"]["BooleanIntersectionMesh"]["tool_mesh"]["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][0].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        let inter_max_x_m = dag_m[3]["op"]["BooleanIntersectionMesh"]["tool_mesh"]["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][0].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((inter_max_x_mm - 30.0).abs() < 1e-6);
        assert!((inter_max_x_m - 0.03).abs() < 1e-9);

        // 4. Also verify ImportedMesh scaling on an imported STL part
        let temp_dir = std::env::temp_dir().join(format!("mcpcad_p2t34_{}", Uuid::new_v4()));
        let stl_path = temp_dir.join("p2t34_cyl.stl");
        let stl_path_str = stl_path.to_str().unwrap();

        export_stl(
            &json!({
                "part_id": "tool_cyl",
                "filepath": stl_path_str,
                "binary": true
            }),
            &mut state,
        )
        .unwrap();

        import_stl(
            &json!({
                "filepath": stl_path_str,
                "part_id": "imp_cyl",
                "name": "Imported Cylinder"
            }),
            &mut state,
        )
        .unwrap();

        let imp_tree_mm = get_feature_tree(
            &json!({ "part_id": "imp_cyl", "length_unit": "mm" }),
            &state,
        )
        .unwrap();
        let imp_tree_m = get_feature_tree(
            &json!({ "part_id": "imp_cyl", "length_unit": "m" }),
            &state,
        )
        .unwrap();
        let imp_mesh_mm = &imp_tree_mm["dag"][0]["op"]["ImportedMesh"]["mesh"];
        let imp_mesh_m = &imp_tree_m["dag"][0]["op"]["ImportedMesh"]["mesh"];
        let imp_max_z_mm = imp_mesh_mm["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][2].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        let imp_max_z_m = imp_mesh_m["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v["position"][2].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((imp_max_z_mm - 30.0).abs() < 1e-4);
        assert!((imp_max_z_m - 0.03).abs() < 1e-7);

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_p2_t35_feature_mutation_tools_return_part_id_and_geometric_metadata() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "shaft_p2t35",
                "name": "Shaft P2T35",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        // 1. add_feature_primitive: returns part_id, feature_id, primitive_type, revision, bounding_box, volume, volume_m3
        let prim_resp = add_feature_primitive(
            &json!({
                "part_id": "shaft_p2t35",
                "primitive_type": "cylinder",
                "params": { "radius": 20.0, "height": 80.0, "segments": 32 }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(prim_resp["part_id"], "shaft_p2t35");
        assert_eq!(prim_resp["primitive_type"], "cylinder");
        assert_eq!(prim_resp["revision"], 1);
        let feat_id = prim_resp["feature_id"].as_str().unwrap().to_string();
        assert!(!feat_id.is_empty());
        assert!((prim_resp["bounding_box"]["dimensions"][2].as_f64().unwrap() - 80.0).abs() < 1e-6);
        assert!(prim_resp["volume"].as_f64().unwrap() > 0.0);
        assert!(prim_resp["volume_m3"].as_f64().unwrap() > 0.0);

        // 2. modify_feature: returns part_id, feature_id, status, revision, bounding_box, volume, volume_m3
        let mod_resp = modify_feature(
            &json!({
                "part_id": "shaft_p2t35",
                "feature_id": feat_id,
                "params": { "height": 100.0 }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(mod_resp["part_id"], "shaft_p2t35");
        assert_eq!(mod_resp["feature_id"], feat_id);
        assert_eq!(mod_resp["status"], "updated");
        assert_eq!(mod_resp["revision"], 2);
        assert!((mod_resp["dimensions"][2].as_f64().unwrap() - 100.0).abs() < 1e-6);
        assert!((mod_resp["bounding_box"]["dimensions"][2].as_f64().unwrap() - 100.0).abs() < 1e-6);
        assert!(mod_resp["volume"].as_f64().unwrap() > prim_resp["volume"].as_f64().unwrap());

        // 3. cut_hole (with through: true): returns part_id, feature_id, revision, depth (in length_unit), depth_m, through, bounding_box, volume, volume_m3
        let hole_resp = cut_hole(
            &json!({
                "part_id": "shaft_p2t35",
                "position": [0.0, 0.0, 50.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 6.0,
                "through": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(hole_resp["part_id"], "shaft_p2t35");
        assert!(hole_resp["feature_id"].as_str().is_some());
        assert_eq!(hole_resp["revision"], 3);
        assert_eq!(hole_resp["through"], true);
        assert!((hole_resp["depth"].as_f64().unwrap() - 100.0).abs() < 1e-6);
        assert!((hole_resp["depth_m"].as_f64().unwrap() - 0.1).abs() < 1e-9);
        assert!(hole_resp["volume"].as_f64().unwrap() < mod_resp["volume"].as_f64().unwrap());

        // Also verify cut_hole with length_unit: "m" scales returned `depth` in meters
        let hole_m_resp = cut_hole(
            &json!({
                "part_id": "shaft_p2t35",
                "position": [0.012, 0.0, 0.05],
                "normal": [0.0, 0.0, -1.0],
                "radius": 0.002,
                "depth": 0.025,
                "length_unit": "m"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(hole_m_resp["part_id"], "shaft_p2t35");
        assert_eq!(hole_m_resp["through"], false);
        assert_eq!(hole_m_resp["length_unit"], "m");
        assert!((hole_m_resp["depth"].as_f64().unwrap() - 0.025).abs() < 1e-9);
        assert!((hole_m_resp["depth_m"].as_f64().unwrap() - 0.025).abs() < 1e-9);
        let shaft_hb = state
            .parts
            .get("shaft_p2t35")
            .unwrap()
            .mesh
            .faces
            .iter()
            .find(|f| f.role == "hole_bottom")
            .expect("Blind hole in shaft_p2t35 must have hole_bottom");
        assert!(
            (shaft_hb.centroid[2] - 0.025).abs() < 1e-5,
            "Blind hole from Z=+0.05m with normal [0,0,-1] and depth 0.025m must end at Z=+0.025m, got {}",
            shaft_hb.centroid[2]
        );

        // 4. cut_helical_groove: returns part_id, feature_id, revision, start_z, bounding_box, volume, volume_m3
        let groove_resp = cut_helical_groove(
            &json!({
                "part_id": "shaft_p2t35",
                "helix_radius": 20.0,
                "groove_radius": 1.2,
                "pitch": 10.0,
                "height": 40.0
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(groove_resp["part_id"], "shaft_p2t35");
        assert!(groove_resp["feature_id"].as_str().is_some());
        assert_eq!(groove_resp["revision"], 5);
        assert_eq!(groove_resp["status"], "helical_groove_cut");
        assert!((groove_resp["start_z"].as_f64().unwrap() - (-50.0)).abs() < 1e-6);
        assert!(groove_resp["bounding_box"]["dimensions"].is_array());
        assert!(groove_resp["volume"].as_f64().unwrap() > 0.0);
        assert!(groove_resp["volume_m3"].as_f64().unwrap() > 0.0);
    }

    #[test]
    fn test_p2_t36_optimize_feature_tree_dag_scaling_and_delete_part_id() {
        let mut state = EngineState::new().unwrap();
        create_part(
            &json!({
                "part_id": "bushing_p2t36",
                "name": "Bushing P2-T36",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "bushing_p2t36",
                "primitive_type": "cylinder",
                "params": { "radius": 28.0, "height": 60.0 }
            }),
            &mut state,
        )
        .unwrap();

        cut_hole(
            &json!({
                "part_id": "bushing_p2t36",
                "position": [0.0, 0.0, 30.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 14.0,
                "depth": 60.0
            }),
            &mut state,
        )
        .unwrap();

        // 1. Explain-only in default "mm": verify logical_plan.dag, physical_plan.dag, and candidate_plans[i].dag are scaled in mm
        let opt_mm = optimize_feature_tree(
            &json!({
                "part_id": "bushing_p2t36",
                "apply": false
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(opt_mm["length_unit"], "mm");

        // logical_plan.dag[0] is AddCylinder with radius=28.0 mm, height=60.0 mm
        let log_cyl = &opt_mm["logical_plan"]["dag"][0]["op"]["AddCylinder"];
        assert!((log_cyl["radius"].as_f64().unwrap() - 28.0).abs() < 1e-6);
        assert!((log_cyl["height"].as_f64().unwrap() - 60.0).abs() < 1e-6);

        // logical_plan.dag[1] is CutHole with radius=14.0 mm, depth=60.0 mm, center[2]=30.0 mm
        let log_hole = &opt_mm["logical_plan"]["dag"][1]["op"]["CutHole"];
        assert!((log_hole["radius"].as_f64().unwrap() - 14.0).abs() < 1e-6);
        assert!((log_hole["depth"].as_f64().unwrap() - 60.0).abs() < 1e-6);
        assert!((log_hole["center"][2].as_f64().unwrap() - 30.0).abs() < 1e-6);

        // physical_plan.dag[0] is AddRevolve (R4 Coaxial Revolve Reduction) with profile points in mm (14.0..28.0, -30.0..30.0)
        let phys_rev = &opt_mm["physical_plan"]["dag"][0]["op"]["AddRevolve"];
        let prof_pt0 = &phys_rev["profile"][0];
        assert!((prof_pt0[0].as_f64().unwrap() - 14.0).abs() < 1e-6);
        assert!((prof_pt0[1].as_f64().unwrap() - (-30.0)).abs() < 1e-6);

        // candidate_plans[0].dag[0] (naive plan) and candidate_plans[last].dag[0] (CBO plan) must also be scaled in mm
        let cand0_cyl = &opt_mm["candidate_plans"][0]["dag"][0]["op"]["AddCylinder"];
        assert!((cand0_cyl["radius"].as_f64().unwrap() - 28.0).abs() < 1e-6);
        let cands = opt_mm["candidate_plans"].as_array().unwrap();
        let cand_last_rev = &cands.last().unwrap()["dag"][0]["op"]["AddRevolve"];
        assert!((cand_last_rev["profile"][1][0].as_f64().unwrap() - 28.0).abs() < 1e-6);

        // 2. Call optimize_feature_tree with length_unit: "m" and apply: true -> verify SI meters in all plan DAGs
        let opt_m = optimize_feature_tree(
            &json!({
                "part_id": "bushing_p2t36",
                "apply": true,
                "length_unit": "m"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(opt_m["length_unit"], "m");
        let log_cyl_m = &opt_m["logical_plan"]["dag"][0]["op"]["AddCylinder"];
        assert!((log_cyl_m["radius"].as_f64().unwrap() - 0.028).abs() < 1e-9);
        assert!((log_cyl_m["height"].as_f64().unwrap() - 0.06).abs() < 1e-9);
        let phys_rev_m = &opt_m["physical_plan"]["dag"][0]["op"]["AddRevolve"];
        assert!((phys_rev_m["profile"][0][0].as_f64().unwrap() - 0.014).abs() < 1e-9);
        assert!((phys_rev_m["profile"][1][0].as_f64().unwrap() - 0.028).abs() < 1e-9);

        // Verify internal part DAG was preserved in meters and get_feature_tree in "mm" scales it back to 14.0 / 28.0 mm
        let tree_mm = get_feature_tree(
            &json!({
                "part_id": "bushing_p2t36",
                "length_unit": "mm"
            }),
            &state,
        )
        .unwrap();
        let tree_rev = &tree_mm["dag"][0]["op"]["AddRevolve"];
        assert!((tree_rev["profile"][0][0].as_f64().unwrap() - 14.0).abs() < 1e-6);
        assert!((tree_rev["profile"][1][0].as_f64().unwrap() - 28.0).abs() < 1e-6);

        // 3. Verify delete_part returns status, part_id, and deleted_part_id
        let del_resp = delete_part(
            &json!({
                "part_id": "bushing_p2t36"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(del_resp["status"], "deleted");
        assert_eq!(del_resp["part_id"], "bushing_p2t36");
        assert_eq!(del_resp["deleted_part_id"], "bushing_p2t36");
    }

    #[test]
    fn test_check_gear_strength_manual_criteria() {
        let mut state = EngineState::new().unwrap();

        // Acceptance criteria: m=3mm, z=20, b=30mm, T=100 N*m, Kv=1:
        // d=60mm, Wt=3333.3 N, at Y=0.322 sigma_b ≈ 115.0 MPa, sigma_H ≈ 906.1 MPa.
        let resp = check_gear_strength(
            &json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "steel_structural_aisi1020",
                "pressure_angle_deg": 20.0,
                "manufacturing_method": "static"
            }),
            &mut state,
        )
        .unwrap();

        assert!((resp["pitch_diameter"].as_f64().unwrap() - 60.0).abs() < 1e-3);
        assert!((resp["tangential_force_n"].as_f64().unwrap() - 3333.333).abs() < 1e-2);
        assert!((resp["lewis_form_factor_y"].as_f64().unwrap() - 0.322).abs() < 1e-4);
        assert_eq!(resp["dynamic_factor_kv"].as_f64().unwrap(), 1.0);
        assert!((resp["bending_stress_mpa"].as_f64().unwrap() - 115.02).abs() < 0.1);

        let bending_sf = resp["bending_safety_factor"].as_f64().unwrap();
        assert!((bending_sf - 2.173).abs() < 0.02);

        let contact_stress = resp["contact_stress_mpa"].as_f64().unwrap();
        assert!((contact_stress - 906.1).abs() < 1.0);

        assert_eq!(resp["length_unit"].as_str().unwrap(), "mm");
        assert!(resp["warnings"].as_array().unwrap().is_empty());
        assert!(!resp["assumptions"].as_array().unwrap().is_empty());
        assert!(!resp["references"].as_array().unwrap().is_empty());
    }

    #[test]
    fn test_check_gear_strength_with_part_in_scene_and_power_input() {
        let mut state = EngineState::new().unwrap();

        // 1. Create part in scene with spur_gear primitive
        create_part(
            &json!({
                "name": "HighStrengthPinion",
                "part_id": "pinion_test",
                "material": "steel_high_strength_4140"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "pinion_test",
                "primitive_type": "spur_gear",
                "params": {
                    "module": 2.5,
                    "teeth": 24,
                    "face_width": 25.0,
                    "pressure_angle_deg": 20.0
                }
            }),
            &mut state,
        )
        .unwrap();

        // 2. Check gear strength using part_id and power_kw + speed_rpm
        // P = 10 kW, n = 1500 RPM => omega = 2*pi*1500/60 = 157.0796 rad/s => T = 10000 / 157.0796 = 63.662 N*m
        let resp = check_gear_strength(
            &json!({
                "part_id": "pinion_test",
                "power_kw": 10.0,
                "speed_rpm": 1500.0,
                "manufacturing_method": "precision_ground",
                "mating_teeth": 48
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(resp["part_id"].as_str().unwrap(), "pinion_test");
        assert!((resp["module"].as_f64().unwrap() - 2.5).abs() < 1e-4);
        assert_eq!(resp["teeth"].as_u64().unwrap(), 24);
        assert!((resp["face_width"].as_f64().unwrap() - 25.0).abs() < 1e-4);
        assert!((resp["pitch_diameter"].as_f64().unwrap() - 60.0).abs() < 1e-4);
        assert!((resp["mating_pitch_diameter"].as_f64().unwrap() - 120.0).abs() < 1e-4);

        // Torque ≈ 63.66 N*m
        let torque = resp["torque_nm"].as_f64().unwrap();
        assert!((torque - 63.662).abs() < 0.1);

        // V = pi * 0.06 * 1500 / 60 = 4.712 m/s
        let v = resp["pitch_line_velocity_m_s"].as_f64().unwrap();
        assert!((v - 4.712).abs() < 0.01);

        // Kv for precision ground: (15.2 + 4.712) / 15.2 ≈ 1.310
        let kv = resp["dynamic_factor_kv"].as_f64().unwrap();
        assert!((kv - 1.310).abs() < 0.02);

        // Material is 4140, yield strength 655 MPa
        let bending_sf = resp["bending_safety_factor"].as_f64().unwrap();
        assert!(bending_sf > 4.0);
    }

    #[test]
    fn test_check_gear_strength_units_m() {
        let mut state = EngineState::new().unwrap();

        // Test in SI meters override
        let resp = check_gear_strength(
            &json!({
                "length_unit": "m",
                "module": 0.003,
                "teeth": 20,
                "face_width": 0.030,
                "torque": 100.0,
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(resp["length_unit"].as_str().unwrap(), "m");
        assert!((resp["pitch_diameter"].as_f64().unwrap() - 0.060).abs() < 1e-6);
        assert!((resp["module"].as_f64().unwrap() - 0.003).abs() < 1e-6);
        assert!((resp["face_width"].as_f64().unwrap() - 0.030).abs() < 1e-6);
        assert!((resp["bending_stress_mpa"].as_f64().unwrap() - 115.02).abs() < 0.1);
    }

    #[test]
    fn test_p5_t18_check_gear_strength_unknown_material_and_overrides() {
        let mut state = EngineState::new().unwrap();
        let expected_builtins: Vec<String> = {
            let mut ids: Vec<String> = mcp_cad_core::MaterialRegistry::new()
                .list()
                .into_iter()
                .map(|m| m.name.clone())
                .collect();
            ids.sort_unstable();
            ids
        };

        // 1. Unknown primary material without overrides -> UNKNOWN_MATERIAL
        let err_primary = check_gear_strength(
            &json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "vibranium"
            }),
            &mut state,
        )
        .expect_err("unknown primary material must fail");
        let body_primary = err_primary.to_error_body();
        assert_eq!(body_primary.code, "UNKNOWN_MATERIAL");
        assert_eq!(body_primary.param.as_deref(), Some("material"));
        let listed_primary: Vec<String> = body_primary.details["builtin_materials"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap().to_string())
            .collect();
        assert_eq!(listed_primary, expected_builtins);

        // 2. Unknown primary material with only partial override (missing E and nu) -> still UNKNOWN_MATERIAL
        let err_partial = check_gear_strength(
            &json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "vibranium",
                "yield_strength_mpa": 500.0
            }),
            &mut state,
        )
        .expect_err("partial override must not silently fall back to AISI 1020 E/nu");
        assert_eq!(err_partial.to_error_body().code, "UNKNOWN_MATERIAL");

        // 3. Unknown mating_material -> UNKNOWN_MATERIAL
        let err_mating = check_gear_strength(
            &json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "steel_structural_aisi1020",
                "mating_material": "unobtanium"
            }),
            &mut state,
        )
        .expect_err("unknown mating_material must fail");
        let body_mating = err_mating.to_error_body();
        assert_eq!(body_mating.code, "UNKNOWN_MATERIAL");
        assert_eq!(body_mating.param.as_deref(), Some("material"));
        let listed_mating: Vec<String> = body_mating.details["builtin_materials"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap().to_string())
            .collect();
        assert_eq!(listed_mating, expected_builtins);

        // 4. Unknown primary material WITH full mechanical overrides -> succeeds using overrides
        let override_resp = check_gear_strength(
            &json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "custom_gear_alloy",
                "yield_strength_mpa": 500.0,
                "youngs_modulus_gpa": 100.0,
                "poissons_ratio": 0.30,
                "manufacturing_method": "static"
            }),
            &mut state,
        )
        .expect("full mechanical property overrides must succeed");
        assert_eq!(override_resp["material"], "custom_gear_alloy");
        assert!((override_resp["bending_safety_factor"].as_f64().unwrap() - (500.0 / 115.02)).abs() < 0.05);
        // Cp for E=100 GPa, nu=0.30 is much smaller than for E=205 GPa (~188.74 -> ~132.4 MPa^0.5)
        assert!(override_resp["elastic_coefficient_cp_mpa_half"].as_f64().unwrap() < 140.0);

        // 5. Valid alias in material and mating_material (and custom material via define_material) -> succeeds
        let alias_resp = check_gear_strength(
            &json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "steel_1045",
                "mating_material": "brass",
                "manufacturing_method": "static"
            }),
            &mut state,
        )
        .expect("known material aliases must resolve");
        assert_eq!(alias_resp["material"], "steel_carbon_aisi1045");
        assert!(alias_resp["elastic_coefficient_cp_mpa_half"].as_f64().unwrap() < 188.0);
    }

    #[test]
    fn test_p3_t17_transform_part_then_cut_helical_groove_nut_and_drill() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Hex nut -> transform_part(pos=[25,-15,10], rot=[35,-20,45]) -> cut_helical_groove (omitted start_z)
        create_part(
            &json!({ "part_id": "tilted_nut", "name": "Tilted Hex Nut", "material": "steel_structural_aisi1020" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({ "part_id": "tilted_nut", "primitive_type": "polygon_prism", "radius": 9.0, "height": 8.0, "sides": 6 }),
            &mut state,
        )
        .unwrap();
        cut_hole(
            &json!({ "part_id": "tilted_nut", "center": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0], "radius": 4.5, "depth": 12.0 }),
            &mut state,
        )
        .unwrap();
        transform_part(
            &json!({ "part_id": "tilted_nut", "translation": [25.0, -15.0, 10.0], "rotation_deg": [35.0, -20.0, 45.0] }),
            &mut state,
        )
        .unwrap();
        let nut_groove_resp = cut_helical_groove(
            &json!({
                "part_id": "tilted_nut",
                "helix_radius": 4.5,
                "groove_radius": 0.8,
                "pitch": 2.0,
                "height": 8.0,
                "starts": 1,
                "is_right_hand": true,
                "profile_type": "metric_60"
            }),
            &mut state,
        )
        .unwrap();
        let nut_auto_start_z = nut_groove_resp["start_z"].as_f64().unwrap();
        assert!(
            (nut_auto_start_z - (-4.0)).abs() < 1e-4,
            "Tilted nut auto start_z must be -4.0 mm, got {nut_auto_start_z}"
        );
        let nut_part = state.parts.get("tilted_nut").unwrap();
        let nut_rep = mcp_cad_core::diagnostics::validate_mesh_strict(nut_part.mesh(), Some(1));
        assert_eq!(nut_rep.status, "PASS", "Tilted nut failed strict check: {:?}", nut_rep.issues);
        assert!(nut_rep.topology.is_watertight);
        let nut_geom = query_part_geometry(&json!({ "part_id": "tilted_nut" }), &mut state).unwrap();
        let nut_roles: Vec<&str> = nut_geom["faces"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|f| f["role"].as_str())
            .collect();
        assert!(nut_roles.contains(&"helical_groove"));
        assert!(nut_roles.contains(&"hole_wall"));

        // 2. Upright shifted nut -> transform_part(pos=[25,-15,10], rot=[0,0,0]) -> cut_helical_groove (omitted start_z)
        create_part(
            &json!({ "part_id": "shifted_nut", "name": "Shifted Nut", "material": "steel_structural_aisi1020" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({ "part_id": "shifted_nut", "primitive_type": "polygon_prism", "radius": 9.0, "height": 8.0, "sides": 6 }),
            &mut state,
        )
        .unwrap();
        cut_hole(
            &json!({ "part_id": "shifted_nut", "center": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0], "radius": 4.5, "depth": 12.0 }),
            &mut state,
        )
        .unwrap();
        transform_part(
            &json!({ "part_id": "shifted_nut", "translation": [25.0, -15.0, 10.0], "rotation_deg": [0.0, 0.0, 0.0] }),
            &mut state,
        )
        .unwrap();
        let shifted_resp = cut_helical_groove(
            &json!({
                "part_id": "shifted_nut",
                "helix_radius": 4.5,
                "groove_radius": 0.8,
                "pitch": 2.0,
                "height": 8.0,
                "starts": 1,
                "is_right_hand": true,
                "profile_type": "metric_60"
            }),
            &mut state,
        )
        .unwrap();
        let shifted_auto_start_z = shifted_resp["start_z"].as_f64().unwrap();
        assert!(
            (shifted_auto_start_z - 6.0).abs() < 1e-4,
            "Upright shifted nut auto start_z must be +6.0 mm, got {shifted_auto_start_z}"
        );
        let shifted_rep = mcp_cad_core::diagnostics::validate_mesh_strict(
            state.parts.get("shifted_nut").unwrap().mesh(),
            Some(1),
        );
        assert_eq!(shifted_rep.status, "PASS", "Shifted nut failed strict check: {:?}", shifted_rep.issues);

        // 3. Drill bit (cylinder + cone) -> transform_part -> cut_helical_groove
        create_part(
            &json!({ "part_id": "tilted_drill", "name": "Tilted Drill", "material": "steel_4140" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({ "part_id": "tilted_drill", "primitive_type": "cylinder", "radius": 5.0, "height": 50.0, "segments": 32 }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({ "part_id": "tilted_drill", "primitive_type": "cone", "radius_bottom": 5.0, "radius_top": 0.0, "height": 10.0, "segments": 32, "position": [0.0, 0.0, 25.0] }),
            &mut state,
        )
        .unwrap();
        transform_part(
            &json!({ "part_id": "tilted_drill", "translation": [-20.0, 30.0, 12.0], "rotation_deg": [50.0, -25.0, 15.0] }),
            &mut state,
        )
        .unwrap();
        cut_helical_groove(
            &json!({
                "part_id": "tilted_drill",
                "helix_radius": 5.0,
                "groove_radius": 1.2,
                "pitch": 20.0,
                "height": 42.0,
                "start_z": -22.0,
                "starts": 2,
                "is_right_hand": true,
                "profile_type": "circular"
            }),
            &mut state,
        )
        .unwrap();
        let drill_rep = mcp_cad_core::diagnostics::validate_mesh_strict(
            state.parts.get("tilted_drill").unwrap().mesh(),
            Some(0),
        );
        assert_eq!(drill_rep.status, "PASS", "Tilted drill failed strict check: {:?}", drill_rep.issues);
        assert!(drill_rep.topology.is_watertight);
        let drill_geom = query_part_geometry(&json!({ "part_id": "tilted_drill" }), &mut state).unwrap();
        let drill_roles: Vec<&str> = drill_geom["faces"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|f| f["role"].as_str())
            .collect();
        assert!(drill_roles.contains(&"helical_groove"));
    }

    #[test]
    fn test_add_and_modify_helix_primitive_and_coil_spring_alias() {
        let mut state = EngineState::new().unwrap();

        // 1. Direct additive helix primitive (R=17.5 mm, r=2.5 mm, pitch=12 mm, turns=5 -> height=60 mm)
        create_part(
            &json!({ "part_id": "spring_1", "name": "Coil Spring", "material": "steel_4140" }),
            &mut state,
        )
        .unwrap();
        let add_res = add_feature_primitive(
            &json!({
                "part_id": "spring_1",
                "primitive_type": "helix",
                "params": {
                    "helix_radius": 17.5,
                    "wire_radius": 2.5,
                    "pitch": 12.0,
                    "turns": 5.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let feat_id = add_res["feature_id"].as_str().unwrap().to_string();
        let val = validate_mesh_tool(&json!({ "part_id": "spring_1" }), &mut state).unwrap();
        assert_eq!(val["status"], "PASS");
        assert_eq!(val["topology"]["is_watertight"], true);

        // 2. Parametric modify_feature on AddHelix (update wire_radius and turns)
        modify_feature(
            &json!({
                "part_id": "spring_1",
                "feature_id": feat_id,
                "params": { "wire_radius": 2.0, "turns": 6.0 }
            }),
            &mut state,
        )
        .unwrap();
        let val2 = validate_mesh_tool(&json!({ "part_id": "spring_1" }), &mut state).unwrap();
        assert_eq!(val2["status"], "PASS");
        assert_eq!(val2["topology"]["is_watertight"], true);

        // 3. Alias 'coil_spring' with diameter inputs
        create_part(
            &json!({ "part_id": "spring_alias", "name": "Alias Spring", "material": "steel_4140" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "spring_alias",
                "primitive_type": "coil_spring",
                "params": {
                    "mean_diameter": 35.0,
                    "wire_diameter": 5.0,
                    "pitch": 12.0,
                    "height": 60.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let val_alias = validate_mesh_tool(&json!({ "part_id": "spring_alias" }), &mut state).unwrap();
        assert_eq!(val_alias["topology"]["is_watertight"], true);
    }

    #[test]
    fn test_p5_t24_define_material_hardening_modulus_gpa_and_ultimate_strength_mpa() {
        let mut state = EngineState::new().unwrap();

        // 1. Register custom material using hardening_modulus_gpa and ultimate_strength_mpa
        let res = define_material(
            &json!({
                "id": "maraging_steel_300",
                "name": "Maraging Steel 300",
                "young_modulus_gpa": 190.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 1900.0,
                "density_kg_m3": 8000.0,
                "ultimate_strength_mpa": 2050.0,
                "hardening_modulus_gpa": 3.25,
                "fracture_strain": 0.08,
                "fracture_energy_j_m2": 18000.0,
                "friction_coeff": 0.24,
                "failure_mode": "ductile"
            }),
            &mut state,
        )
        .expect("define_material with hardening_modulus_gpa and ultimate_strength_mpa must succeed");

        assert_eq!(res["status"], "material_registered");
        assert_eq!(res["material_id"], "maraging_steel_300");
        assert!((res["properties"]["hardening_modulus_pa"].as_f64().unwrap() - 3.25e9).abs() < 1e-3);
        assert!((res["properties"]["hardening_modulus_gpa"].as_f64().unwrap() - 3.25).abs() < 1e-12);
        assert!((res["properties"]["ultimate_strength_pa"].as_f64().unwrap() - 2050e6).abs() < 1e-3);
        assert!((res["properties"]["ultimate_strength_mpa"].as_f64().unwrap() - 2050.0).abs() < 1e-12);

        let stored = state
            .materials
            .get("maraging_steel_300")
            .expect("registered material must exist in registry");
        assert!((stored.hardening_modulus_pa - 3.25e9).abs() < 1e-3);
        assert!((stored.ultimate_strength_pa - 2050e6).abs() < 1e-3);

        // 2. Explicit hardening_modulus_gpa: 0.0 overrides ductile default (0.01 * E)
        let res_zero = define_material(
            &json!({
                "id": "perfect_plastic_alloy",
                "young_modulus_gpa": 100.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 300.0,
                "density_kg_m3": 4500.0,
                "ultimate_strength_mpa": 300.0,
                "hardening_modulus_gpa": 0.0
            }),
            &mut state,
        )
        .expect("hardening_modulus_gpa = 0.0 must be accepted");
        assert_eq!(res_zero["properties"]["hardening_modulus_pa"].as_f64().unwrap(), 0.0);
        assert_eq!(res_zero["properties"]["hardening_modulus_gpa"].as_f64().unwrap(), 0.0);

        // 3. Precedence: hardening_modulus_pa wins over hardening_modulus_gpa if both are provided
        let res_prec = define_material(
            &json!({
                "id": "precedence_alloy",
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.29,
                "yield_strength_mpa": 400.0,
                "density_kg_m3": 7850.0,
                "hardening_modulus_pa": 1.5e9,
                "hardening_modulus_gpa": 9.0
            }),
            &mut state,
        )
        .expect("precedence call must succeed");
        assert!((res_prec["properties"]["hardening_modulus_pa"].as_f64().unwrap() - 1.5e9).abs() < 1e-3);
        assert!((res_prec["properties"]["hardening_modulus_gpa"].as_f64().unwrap() - 1.5).abs() < 1e-12);

        // 4. Negative hardening_modulus_gpa is rejected with InvalidArgument
        let err = define_material(
            &json!({
                "id": "bad_hardening_gpa",
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.29,
                "yield_strength_mpa": 400.0,
                "density_kg_m3": 7850.0,
                "hardening_modulus_gpa": -0.25
            }),
            &mut state,
        )
        .expect_err("negative hardening_modulus_gpa must be rejected");
        assert!(
            matches!(err, ServerError::InvalidArgument(_)),
            "Expected ServerError::InvalidArgument, got {err:?}"
        );
    }

    #[test]
    fn test_p5_t26_create_part_rejects_empty_whitespace_name_and_part_id() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Empty / whitespace-only `name` is rejected with INVALID_ARGUMENT (param: "name")
        for bad_name in ["", "   ", "\t\n"] {
            let err = create_part(
                &json!({
                    "name": bad_name,
                    "material": "aluminum_6061_t6"
                }),
                &mut state,
            )
            .expect_err("create_part must reject empty or whitespace-only name");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "bad_name={bad_name:?}");
            assert_eq!(body.param.as_deref(), Some("name"), "bad_name={bad_name:?}");
        }

        // 2. Empty / whitespace-only / non-string `part_id` and alias `id` are rejected with INVALID_ARGUMENT (param: "part_id")
        for bad_payload in [
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": "" }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": "   " }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": "\t\n" }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "id": "" }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "id": "  " }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": 123 }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": false }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": "  ground  " }),
            json!({ "name": "Valid Part", "material": "aluminum_6061_t6", "part_id": "  WORLD  " }),
        ] {
            let err = create_part(&bad_payload, &mut state)
                .expect_err("create_part must reject invalid part_id/id payload");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "payload={bad_payload}");
            assert_eq!(body.param.as_deref(), Some("part_id"), "payload={bad_payload}");
        }

        assert!(
            state.parts.is_empty(),
            "Rejected create_part calls must not insert any parts into state"
        );

        // 3. Valid trimmed `name` and `part_id` succeed
        let res_trimmed = create_part(
            &json!({
                "name": "  Support Bracket  ",
                "material": "aluminum_6061_t6",
                "part_id": "  bracket_p5t26  "
            }),
            &mut state,
        )
        .expect("trimmed valid create_part must succeed");
        assert_eq!(res_trimmed["part_id"], "bracket_p5t26");
        let stored = state
            .parts
            .get("bracket_p5t26")
            .expect("trimmed part_id must be stored");
        assert_eq!(stored.name, "Support Bracket");

        // 4. Omitted or null `part_id` auto-generates a `part-...` UUID
        let res_auto = create_part(
            &json!({
                "name": "Auto ID Part",
                "material": "steel_structural_aisi1020",
                "part_id": null
            }),
            &mut state,
        )
        .expect("create_part with null part_id must auto-generate UUID");
        let auto_id = res_auto["part_id"]
            .as_str()
            .expect("part_id must be a string");
        assert!(auto_id.starts_with("part-"), "unexpected auto_id: {auto_id}");
        assert!(state.parts.contains_key(auto_id));
    }

    #[test]
    fn test_sculpt_clay_sphere_subdivide_and_stroke_handlers() {
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({
                "name": "Clay Head",
                "part_id": "clay_1",
                "material": "pla_filament_3dprint"
            }),
            &mut state,
        )
        .unwrap();

        let p_res = add_feature_primitive(
            &json!({
                "part_id": "clay_1",
                "primitive_type": "sculpt_clay_sphere",
                "params": { "radius": 36.0, "subdivisions": 2 }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(p_res["primitive_type"], "sculpt_clay_sphere");

        let sub_res = subdivide_mesh(
            &json!({
                "part_id": "clay_1",
                "iterations": 1,
                "smooth_factor": 0.12
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(sub_res["triangles_count"], 1280);

        let stroke_res = sculpt_stroke(
            &json!({
                "part_id": "clay_1",
                "brush": "clay_buildup",
                "radius_mm": 12.0,
                "strength": 0.6,
                "symmetry_x": true,
                "dyntopo_enabled": true,
                "points": [{
                    "position": [16.0, 0.0, 31.0],
                    "normal": [0.46, 0.0, 0.88],
                    "delta": [1.5, 0.0, 3.0]
                }]
            }),
            &mut state,
        )
        .unwrap();
        assert!(stroke_res["triangles_count"].as_u64().unwrap() >= 1280);

        let tree_res = get_feature_tree(&json!({ "part_id": "clay_1" }), &state).unwrap();
        let features = tree_res["dag"].as_array().unwrap();
        assert_eq!(features.len(), 3);
    }

    /// verifies P5-T124: strict JSON type and range validation of `sculpt_stroke` / `subdivide_mesh`
    /// arguments (no silent `.and_then(...)` fallback or `.clamp(...)`), with the DAG left untouched.
    #[test]
    fn test_p5_t124_sculpt_stroke_and_subdivide_mesh_strict_validation() {
        let mut state = EngineState::new().expect("EngineState init");
        create_part(
            &json!({ "name": "Clay T124", "part_id": "clay_t124", "material": "pla_filament_3dprint" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "clay_t124",
                "primitive_type": "sculpt_clay_sphere",
                "params": { "radius": 30.0, "subdivisions": 1 }
            }),
            &mut state,
        )
        .unwrap();
        let (rev_before, dag_len_before) = {
            let p = state.parts.get("clay_t124").unwrap();
            (p.revision, p.dag.nodes.len())
        };

        let pid = "clay_t124";
        let pt = json!([{ "position": [0.0, 0.0, 30.0] }]);
        let sub_cases: Vec<(&str, Value)> = vec![
            ("part_id", json!({ "iterations": 1 })),
            ("part_id", json!({ "part_id": "   " })),
            ("part_id", json!({ "part_id": 42 })),
            ("iterations", json!({ "part_id": pid, "iterations": 0 })),
            ("iterations", json!({ "part_id": pid, "iterations": 4 })),
            ("iterations", json!({ "part_id": pid, "iterations": 1.5 })),
            ("iterations", json!({ "part_id": pid, "iterations": "2" })),
            ("iterations", json!({ "part_id": pid, "iterations": -1 })),
            ("iterations", json!({ "part_id": pid, "iterations": true })),
            ("smooth_factor", json!({ "part_id": pid, "smooth_factor": "0.1" })),
            ("smooth_factor", json!({ "part_id": pid, "smooth_factor": false })),
            ("smooth_factor", json!({ "part_id": pid, "smooth_factor": 1.5 })),
        ];
        for (param, bad) in &sub_cases {
            let err = subdivide_mesh(bad, &mut state).expect_err(&format!("must reject {bad}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "bad={bad}: {body:?}");
            assert_eq!(body.param.as_deref(), Some(*param), "bad={bad}: {body:?}");
        }

        let stroke_cases: Vec<(&str, Value)> = vec![
            ("part_id", json!({ "points": pt })),
            ("part_id", json!({ "part_id": "", "points": pt })),
            ("part_id", json!({ "part_id": ["clay_t124"], "points": pt })),
            ("brush", json!({ "part_id": pid, "brush": 7, "points": pt })),
            ("brush", json!({ "part_id": pid, "brush": "hammer", "points": pt })),
            ("radius", json!({ "part_id": pid, "radius": "5", "points": pt })),
            ("radius", json!({ "part_id": pid, "radius": -1.0, "points": pt })),
            ("radius_mm", json!({ "part_id": pid, "radius": 5.0, "radius_mm": "bad", "points": pt })),
            ("radius_mm", json!({ "part_id": pid, "radius_mm": 0.0, "points": pt })),
            ("strength", json!({ "part_id": pid, "strength": "high", "points": pt })),
            ("strength", json!({ "part_id": pid, "strength": 2.5, "points": pt })),
            ("invert", json!({ "part_id": pid, "invert": "yes", "points": pt })),
            ("falloff", json!({ "part_id": pid, "falloff": 1, "points": pt })),
            ("symmetry_x", json!({ "part_id": pid, "symmetry_x": 1, "points": pt })),
            ("symmetry_y", json!({ "part_id": pid, "symmetry_y": "true", "points": pt })),
            ("symmetry_z", json!({ "part_id": pid, "symmetry_z": [], "points": pt })),
            ("radial_count", json!({ "part_id": pid, "radial_count": 0, "points": pt })),
            ("radial_count", json!({ "part_id": pid, "radial_count": 33, "points": pt })),
            ("radial_count", json!({ "part_id": pid, "radial_count": 2.5, "points": pt })),
            ("radial_count", json!({ "part_id": pid, "radial_count": "4", "points": pt })),
            ("auto_subdivide", json!({ "part_id": pid, "auto_subdivide": 0, "points": pt })),
            ("dyntopo_enabled", json!({ "part_id": pid, "dyntopo_enabled": "false", "points": pt })),
            ("dyntopo_mode", json!({ "part_id": pid, "dyntopo_mode": true, "points": pt })),
            ("dyntopo_detail_ratio", json!({ "part_id": pid, "dyntopo_detail_ratio": "0.2", "points": pt })),
            ("dyntopo_constant_detail", json!({ "part_id": pid, "dyntopo_constant_detail": "1", "points": pt })),
            ("dyntopo_constant_mm", json!({ "part_id": pid, "dyntopo_constant_detail": 1.0, "dyntopo_constant_mm": -2.0, "points": pt })),
            ("dyntopo_split_factor", json!({ "part_id": pid, "dyntopo_split_factor": "1.5", "points": pt })),
            ("dyntopo_split_factor", json!({ "part_id": pid, "dyntopo_split_factor": 0.0, "points": pt })),
            ("dyntopo_collapse_factor", json!({ "part_id": pid, "dyntopo_collapse_factor": {}, "points": pt })),
            ("dyntopo_collapse_factor", json!({ "part_id": pid, "dyntopo_collapse_factor": -0.5, "points": pt })),
            ("points", json!({ "part_id": pid, "points": "stroke" })),
            ("points", json!({ "part_id": pid, "points": [42] })),
            ("points", json!({ "part_id": pid, "points": [{ "normal": [0.0, 0.0, 1.0] }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0] }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, "0", 30.0] }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "normal": "up" }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "normal": [0.0, null, 1.0] }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "normal": [0.0, 1.0] }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "delta": [1.0, "x", 0.0] }] })),
            ("points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "delta": 5.0 }] })),
        ];
        for (param, bad) in &stroke_cases {
            let err = sculpt_stroke(bad, &mut state).expect_err(&format!("must reject {bad}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "bad={bad}: {body:?}");
            assert_eq!(body.param.as_deref(), Some(*param), "bad={bad}: {body:?}");
        }

        {
            let p = state.parts.get("clay_t124").unwrap();
            assert_eq!(p.revision, rev_before, "rejected calls must not bump revision");
            assert_eq!(p.dag.nodes.len(), dag_len_before, "rejected calls must not touch DAG");
        }

        // Explicit `null` optional arguments fall back to defaults; boundary values are accepted.
        let sub_ok = subdivide_mesh(
            &json!({ "part_id": " clay_t124 ", "iterations": 3, "smooth_factor": null, "length_unit": null }),
            &mut state,
        )
        .expect("iterations=3 with null smooth_factor must be accepted");
        assert_eq!(sub_ok["iterations"], 3);
        assert!((sub_ok["smooth_factor"].as_f64().unwrap() - 0.12).abs() < 1e-12);
        assert_eq!(sub_ok["part_id"], "clay_t124");

        let stroke_ok = sculpt_stroke(
            &json!({
                "part_id": "clay_t124",
                "brush": null,
                "radius": null,
                "radius_mm": 10.0,
                "strength": null,
                "invert": null,
                "falloff": null,
                "symmetry_x": null,
                "radial_count": 32,
                "auto_subdivide": null,
                "dyntopo_enabled": false,
                "dyntopo_mode": null,
                "dyntopo_detail_ratio": null,
                "dyntopo_constant_detail": null,
                "dyntopo_split_factor": null,
                "dyntopo_collapse_factor": null,
                "points": [{ "position": [0.0, 0.0, 30.0], "normal": null, "delta": null }]
            }),
            &mut state,
        )
        .expect("radial_count=32 with null optional arguments must be accepted");
        assert_eq!(stroke_ok["part_id"], "clay_t124");
        let p = state.parts.get("clay_t124").unwrap();
        assert_eq!(p.dag.nodes.len(), dag_len_before + 2);
        let last = p.dag.nodes.last().unwrap();
        match &last.op {
            FeatureOp::SculptStroke { radial_count, strength, radius, .. } => {
                assert_eq!(*radial_count, 32);
                assert!((*strength - 0.55).abs() < 1e-12);
                assert!((*radius - 0.010).abs() < 1e-12);
            }
            other => panic!("expected SculptStroke, got {other:?}"),
        }
    }

    #[test]
    fn test_p5_t60_define_material_strict_optional_parameter_types() {
        let mut state = EngineState::new().expect("EngineState init");
        let initial_count = state.materials.len();

        let base_payload = || {
            json!({
                "id": "p5_t60_strict_mat",
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 400.0,
                "density_kg_m3": 7850.0
            })
        };

        // 1. Non-string or empty/whitespace-only `name` and `failure_mode` must fail with INVALID_ARGUMENT
        for (field, bad_vals) in [
            ("name", vec![json!(123), json!(true), json!([]), json!({}), json!(""), json!("   ")]),
            (
                "failure_mode",
                vec![json!(123), json!(false), json!([]), json!({}), json!(""), json!("plastic")],
            ),
        ] {
            for bad_val in bad_vals {
                let mut args = base_payload();
                args[field] = bad_val.clone();
                let err = define_material(&args, &mut state)
                    .expect_err(&format!("field={field} bad_val={bad_val} must be rejected"));
                let body = err.to_error_body();
                assert_eq!(body.code, "INVALID_ARGUMENT", "field={field} bad_val={bad_val}");
                assert_eq!(
                    body.param.as_deref(),
                    Some(field),
                    "field={field} bad_val={bad_val}"
                );
            }
        }

        // 2. Non-numeric non-null Phase 5 optional parameters must fail with INVALID_ARGUMENT
        for field in [
            "ultimate_strength_pa",
            "ultimate_strength_mpa",
            "hardening_modulus_pa",
            "hardening_modulus_gpa",
            "fracture_strain",
            "fracture_energy_j_m2",
            "friction_coeff",
        ] {
            for bad_val in [json!("abc"), json!(""), json!(true), json!(false), json!([]), json!({})] {
                let mut args = base_payload();
                args[field] = bad_val.clone();
                let err = define_material(&args, &mut state)
                    .expect_err(&format!("field={field} bad_val={bad_val} must be rejected"));
                let body = err.to_error_body();
                assert_eq!(body.code, "INVALID_ARGUMENT", "field={field} bad_val={bad_val}");
                assert_eq!(
                    body.param.as_deref(),
                    Some(field),
                    "field={field} bad_val={bad_val}"
                );
            }
        }

        // 3. Shadowed alias with invalid type must still be rejected (no short-circuit bypass)
        {
            let mut args = base_payload();
            args["ultimate_strength_pa"] = json!(520.0e6);
            args["ultimate_strength_mpa"] = json!("not_a_number");
            let err = define_material(&args, &mut state)
                .expect_err("invalid shadowed ultimate_strength_mpa must be rejected");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("ultimate_strength_mpa"));
        }
        {
            let mut args = base_payload();
            args["hardening_modulus_pa"] = json!(1.5e9);
            args["hardening_modulus_gpa"] = json!(true);
            let err = define_material(&args, &mut state)
                .expect_err("invalid shadowed hardening_modulus_gpa must be rejected");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("hardening_modulus_gpa"));
        }

        assert_eq!(
            state.materials.len(),
            initial_count,
            "Rejected define_material calls must not mutate state.materials"
        );
        assert!(state.materials.get("p5_t60_strict_mat").is_none());

        // 4. Explicit Value::Null for all optional parameters must fall back to ductile defaults cleanly
        let null_res = define_material(
            &json!({
                "id": "p5_t60_null_defaults",
                "name": null,
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 400.0,
                "density_kg_m3": 7850.0,
                "ultimate_strength_pa": null,
                "ultimate_strength_mpa": null,
                "hardening_modulus_pa": null,
                "hardening_modulus_gpa": null,
                "fracture_strain": null,
                "fracture_energy_j_m2": null,
                "friction_coeff": null,
                "failure_mode": null
            }),
            &mut state,
        )
        .expect("explicit null optional parameters must fall back to defaults");
        assert_eq!(null_res["status"], "material_registered");
        assert_eq!(null_res["properties"]["name"], "p5_t60_null_defaults");
        assert_eq!(null_res["properties"]["failure_mode"], "ductile");
        assert!((null_res["properties"]["ultimate_strength_mpa"].as_f64().unwrap() - 500.0).abs() < 1e-9);
        assert!((null_res["properties"]["hardening_modulus_gpa"].as_f64().unwrap() - 2.0).abs() < 1e-9);
    }

    #[test]
    fn test_p5_t62_check_gear_strength_strict_types_and_ranges() {
        let mut state = EngineState::new().expect("EngineState init");

        let base_payload = || {
            json!({
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "material": "steel_structural_aisi1020"
            })
        };

        // 1. Range violations must return INVALID_ARGUMENT with expected `param`
        let range_cases = [
            ("torque", json!(0.0)),
            ("torque", json!(-100.0)),
            ("torque", json!(1e-15)),
            ("allowable_bending_stress_mpa", json!(0.0)),
            ("allowable_bending_stress_mpa", json!(-50.0)),
            ("allowable_contact_stress_mpa", json!(0.0)),
            ("allowable_contact_stress_mpa", json!(-200.0)),
            ("yield_strength_mpa", json!(0.0)),
            ("yield_strength_mpa", json!(-250.0)),
            ("youngs_modulus_gpa", json!(0.0)),
            ("youngs_modulus_gpa", json!(-200.0)),
            ("poissons_ratio", json!(-1.0)),
            ("poissons_ratio", json!(0.5)),
            ("mating_teeth", json!(0)),
            ("mating_teeth", json!(2)),
            ("pressure_angle_deg", json!(0.0)),
            ("pressure_angle_deg", json!(-20.0)),
            ("pressure_angle_deg", json!(90.0)),
            ("pressure_angle_deg", json!(120.0)),
            ("manufacturing_method", json!("")),
            ("manufacturing_method", json!("   ")),
            ("manufacturing_method", json!("laser_sintered")),
            ("material", json!("")),
            ("material", json!("   ")),
            ("mating_material", json!("")),
        ];

        for (field, bad_val) in range_cases {
            let mut args = base_payload();
            args[field] = bad_val.clone();
            let err = check_gear_strength(&args, &mut state)
                .expect_err(&format!("field={field} bad_val={bad_val} must be rejected"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "field={field} bad_val={bad_val}");
            assert_eq!(
                body.param.as_deref(),
                Some(field),
                "field={field} bad_val={bad_val}"
            );
        }

        // 2. Non-positive power inputs (when torque is omitted) must be rejected
        for (p_field, p_val) in [
            ("power_watts", json!(0.0)),
            ("power_watts", json!(-500.0)),
            ("power_kw", json!(0.0)),
            ("power_kw", json!(-2.5)),
        ] {
            let err = check_gear_strength(
                &json!({
                    "module": 3.0,
                    "teeth": 20,
                    "face_width": 30.0,
                    p_field: p_val,
                    "speed_rpm": 1200.0,
                    "material": "steel_structural_aisi1020"
                }),
                &mut state,
            )
            .expect_err("non-positive power must be rejected");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some(p_field));
        }

        // 3. Non-null wrong JSON types for optional numeric & string overrides must be rejected
        for field in [
            "module",
            "face_width",
            "torque",
            "power_watts",
            "power_kw",
            "speed_rpm",
            "pressure_angle_deg",
            "allowable_bending_stress_mpa",
            "allowable_contact_stress_mpa",
            "yield_strength_mpa",
            "youngs_modulus_gpa",
            "poissons_ratio",
        ] {
            for bad_val in [json!("abc"), json!(""), json!(true), json!([]), json!({})] {
                let mut args = base_payload();
                args[field] = bad_val.clone();
                let err = check_gear_strength(&args, &mut state)
                    .expect_err(&format!("numeric field={field} bad_val={bad_val} must fail"));
                let body = err.to_error_body();
                assert_eq!(body.code, "INVALID_ARGUMENT", "field={field} bad_val={bad_val}");
                assert_eq!(
                    body.param.as_deref(),
                    Some(field),
                    "field={field} bad_val={bad_val}"
                );
            }
        }

        for int_field in ["teeth", "mating_teeth"] {
            for bad_val in [json!("20"), json!(20.5), json!(-5), json!(true), json!([]), json!({})] {
                let mut args = base_payload();
                args[int_field] = bad_val.clone();
                let err = check_gear_strength(&args, &mut state)
                    .expect_err(&format!("int field={int_field} bad_val={bad_val} must fail"));
                let body = err.to_error_body();
                assert_eq!(
                    body.code, "INVALID_ARGUMENT",
                    "field={int_field} bad_val={bad_val}"
                );
                assert_eq!(
                    body.param.as_deref(),
                    Some(int_field),
                    "field={int_field} bad_val={bad_val}"
                );
            }
        }

        for str_field in ["manufacturing_method", "material", "mating_material", "part_id"] {
            for bad_val in [json!(123), json!(false), json!([]), json!({})] {
                let mut args = base_payload();
                args[str_field] = bad_val.clone();
                let err = check_gear_strength(&args, &mut state)
                    .expect_err(&format!("str field={str_field} bad_val={bad_val} must fail"));
                let body = err.to_error_body();
                assert_eq!(
                    body.code, "INVALID_ARGUMENT",
                    "field={str_field} bad_val={bad_val}"
                );
                assert_eq!(
                    body.param.as_deref(),
                    Some(str_field),
                    "field={str_field} bad_val={bad_val}"
                );
            }
        }

        // 4. Shadowed invalid alias must still be rejected
        {
            let mut args = base_payload();
            args["youngs_modulus_gpa"] = json!(205.0);
            args["young_modulus_gpa"] = json!("bad");
            let err = check_gear_strength(&args, &mut state)
                .expect_err("invalid shadowed young_modulus_gpa must be rejected");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("young_modulus_gpa"));
        }

        // 5. Explicit `null` for optional fields and valid aliases/values succeed cleanly
        let ok_resp = check_gear_strength(
            &json!({
                "part_id": null,
                "module": 3.0,
                "teeth": 20,
                "face_width": 30.0,
                "torque": 100.0,
                "pressure_angle_deg": null,
                "speed_rpm": null,
                "manufacturing_method": "commercial_cut",
                "material": null,
                "allowable_bending_stress_mpa": null,
                "yield_strength_mpa": null,
                "youngs_modulus_gpa": null,
                "poissons_ratio": null,
                "mating_teeth": null,
                "mating_material": null,
                "allowable_contact_stress_mpa": null
            }),
            &mut state,
        )
        .expect("explicit null optional fields with commercial_cut must succeed");
        assert!((ok_resp["bending_stress_mpa"].as_f64().unwrap() - 115.02).abs() < 0.1);
    }

    #[test]
    fn test_p5_t63_check_gear_strength_skips_disabled_dag_nodes_and_dynamic_kv_assumptions() {
        let mut state = EngineState::new().unwrap();

        create_part(
            &json!({
                "name": "MultiGearDag",
                "part_id": "gear_disabled_test",
                "material": "steel_high_strength_4140"
            }),
            &mut state,
        )
        .unwrap();

        // Add first spur_gear (which will be disabled)
        let first_gear = add_feature_primitive(
            &json!({
                "part_id": "gear_disabled_test",
                "primitive_type": "spur_gear",
                "params": {
                    "module": 1.5,
                    "teeth": 14,
                    "face_width": 10.0,
                    "pressure_angle_deg": 14.5
                }
            }),
            &mut state,
        )
        .unwrap();
        let first_id = Uuid::parse_str(first_gear["feature_id"].as_str().unwrap()).unwrap();

        // Add second spur_gear (remains enabled)
        let second_gear = add_feature_primitive(
            &json!({
                "part_id": "gear_disabled_test",
                "primitive_type": "spur_gear",
                "params": {
                    "module": 3.0,
                    "teeth": 24,
                    "face_width": 28.0,
                    "pressure_angle_deg": 20.0
                }
            }),
            &mut state,
        )
        .unwrap();
        let second_id = Uuid::parse_str(second_gear["feature_id"].as_str().unwrap()).unwrap();

        // Disable the first AddSpurGear node
        {
            let part = state.parts.get_mut("gear_disabled_test").unwrap();
            part.dag.set_feature_enabled(first_id, false).unwrap();
        }

        // 1. check_gear_strength must skip the disabled first node and pick the enabled second node
        let resp_enabled_second = check_gear_strength(
            &json!({
                "part_id": "gear_disabled_test",
                "torque": 120.0,
                "speed_rpm": 1200.0,
                "manufacturing_method": "precision_ground"
            }),
            &mut state,
        )
        .expect("check_gear_strength must pick the enabled AddSpurGear node");
        assert!((resp_enabled_second["module"].as_f64().unwrap() - 3.0).abs() < 1e-6);
        assert_eq!(resp_enabled_second["teeth"].as_u64().unwrap(), 24);
        assert!((resp_enabled_second["face_width"].as_f64().unwrap() - 28.0).abs() < 1e-6);
        assert!((resp_enabled_second["pressure_angle_deg"].as_f64().unwrap() - 20.0).abs() < 1e-6);

        let pg_assumptions = resp_enabled_second["assumptions"].as_array().unwrap();
        assert!(pg_assumptions.iter().any(|v| {
            v.as_str()
                .is_some_and(|s| s.contains("(15.2 + V) / 15.2") && !s.contains("6.1"))
        }));

        // 2. Disable the second AddSpurGear node as well -> no enabled gear nodes remain
        {
            let part = state.parts.get_mut("gear_disabled_test").unwrap();
            part.dag.set_feature_enabled(second_id, false).unwrap();
        }

        let err_all_disabled = check_gear_strength(
            &json!({
                "part_id": "gear_disabled_test",
                "torque": 120.0
            }),
            &mut state,
        )
        .expect_err("all AddSpurGear nodes disabled must require explicit geometry");
        let err_body = err_all_disabled.to_error_body();
        assert_eq!(err_body.code, "INVALID_ARGUMENT");
        assert_eq!(err_body.param.as_deref(), Some("module"));

        // 3. Explicit geometry with part_id still works using part's material, and static/commercial_cut assumptions differ
        let resp_static = check_gear_strength(
            &json!({
                "part_id": "gear_disabled_test",
                "module": 2.5,
                "teeth": 20,
                "face_width": 25.0,
                "torque": 80.0,
                "manufacturing_method": "static"
            }),
            &mut state,
        )
        .expect("explicit geometry with disabled DAG gear nodes must succeed");
        assert_eq!(resp_static["material"], "steel_high_strength_4140");
        let static_assumptions = resp_static["assumptions"].as_array().unwrap();
        assert!(static_assumptions.iter().any(|v| {
            v.as_str()
                .is_some_and(|s| s.contains("Kv = 1.0") && !s.contains("6.1") && !s.contains("15.2"))
        }));
    }

    #[test]
    fn test_p5_t64_import_stl_early_strict_validation_and_create_part_is_fixed() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. create_part rejects non-boolean non-null `is_fixed` with INVALID_ARGUMENT (param: "is_fixed")
        for bad_fixed in [json!("true"), json!("false"), json!(1), json!(0), json!([]), json!({})] {
            let err = create_part(
                &json!({
                    "name": "Bracket",
                    "material": "aluminum_6061_t6",
                    "is_fixed": bad_fixed
                }),
                &mut state,
            )
            .expect_err("create_part must reject non-boolean is_fixed");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("is_fixed"));
        }
        assert!(state.parts.is_empty());

        // create_part with explicit `is_fixed: null` defaults to false; `is_fixed: true` sets true
        let null_fixed = create_part(
            &json!({
                "part_id": "existing_p5t64",
                "name": "Existing Part",
                "material": "aluminum_6061_t6",
                "is_fixed": null
            }),
            &mut state,
        )
        .expect("create_part with is_fixed: null must succeed");
        assert_eq!(null_fixed["is_fixed"], false);
        assert!(!state.parts.get("existing_p5t64").unwrap().is_fixed);

        // Also reject shadowed invalid `id` alias in create_part
        let shadowed_create_err = create_part(
            &json!({
                "part_id": "ok_p5t64",
                "id": "  ",
                "name": "Shadowed",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .expect_err("create_part must reject shadowed empty id alias");
        let shadowed_body = shadowed_create_err.to_error_body();
        assert_eq!(shadowed_body.code, "INVALID_ARGUMENT");
        assert_eq!(shadowed_body.param.as_deref(), Some("part_id"));
        assert_eq!(state.parts.len(), 1);

        // 2. import_stl must validate all arguments BEFORE any file I/O (using a nonexistent path)
        let nonexistent_stl = "./output/nonexistent_p5t64_never_opened.stl";

        // 2a. Missing / null / empty / whitespace / non-string `filepath` and `file_path`
        for (expected_param, bad_payload) in [
            ("filepath", json!({})),
            ("filepath", json!({ "filepath": null, "file_path": null })),
            ("filepath", json!({ "filepath": "" })),
            ("filepath", json!({ "filepath": "   \t\n" })),
            ("filepath", json!({ "filepath": 123 })),
            ("filepath", json!({ "filepath": true })),
            ("file_path", json!({ "file_path": "" })),
            ("file_path", json!({ "file_path": "   " })),
            ("file_path", json!({ "file_path": 42 })),
            ("file_path", json!({ "filepath": nonexistent_stl, "file_path": "" })),
            ("file_path", json!({ "filepath": nonexistent_stl, "file_path": false })),
        ] {
            let err = import_stl(&bad_payload, &mut state)
                .expect_err(&format!("import_stl must reject payload={bad_payload}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "payload={bad_payload}");
            assert_eq!(body.param.as_deref(), Some(expected_param), "payload={bad_payload}");
        }

        // 2b. Empty / whitespace / non-string `name`, `part_id`, `id`, `material`, and non-boolean `is_fixed`
        let invalid_cases = [
            ("name", json!({ "filepath": nonexistent_stl, "name": "" })),
            ("name", json!({ "filepath": nonexistent_stl, "name": "   " })),
            ("name", json!({ "filepath": nonexistent_stl, "name": 123 })),
            ("name", json!({ "filepath": nonexistent_stl, "name": true })),
            ("name", json!({ "filepath": nonexistent_stl, "name": [] })),
            ("part_id", json!({ "filepath": nonexistent_stl, "part_id": "" })),
            ("part_id", json!({ "filepath": nonexistent_stl, "part_id": "   " })),
            ("part_id", json!({ "filepath": nonexistent_stl, "id": "" })),
            ("part_id", json!({ "filepath": nonexistent_stl, "id": "\t\n" })),
            ("part_id", json!({ "filepath": nonexistent_stl, "part_id": 99 })),
            ("part_id", json!({ "filepath": nonexistent_stl, "id": false })),
            ("part_id", json!({ "filepath": nonexistent_stl, "part_id": "ok_id", "id": "  " })),
            ("part_id", json!({ "filepath": nonexistent_stl, "part_id": "  ground  " })),
            ("part_id", json!({ "filepath": nonexistent_stl, "id": "WORLD" })),
            ("part_id", json!({ "filepath": nonexistent_stl, "part_id": "ok_id", "id": "Ground" })),
            ("material", json!({ "filepath": nonexistent_stl, "material": "" })),
            ("material", json!({ "filepath": nonexistent_stl, "material": "   " })),
            ("material", json!({ "filepath": nonexistent_stl, "material": 123 })),
            ("material", json!({ "filepath": nonexistent_stl, "material": false })),
            ("is_fixed", json!({ "filepath": nonexistent_stl, "is_fixed": "true" })),
            ("is_fixed", json!({ "filepath": nonexistent_stl, "is_fixed": 1 })),
            ("is_fixed", json!({ "filepath": nonexistent_stl, "is_fixed": [] })),
            ("is_fixed", json!({ "filepath": nonexistent_stl, "is_fixed": {} })),
        ];
        for (expected_param, bad_payload) in invalid_cases {
            let err = import_stl(&bad_payload, &mut state)
                .expect_err(&format!("import_stl must reject payload={bad_payload} before file I/O"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "payload={bad_payload}");
            assert_eq!(body.param.as_deref(), Some(expected_param), "payload={bad_payload}");
        }

        // 2c. Duplicate `part_id` and unknown `material` fail BEFORE `import_stl_file` (not IO_ERROR)
        let dup_err = import_stl(
            &json!({
                "filepath": nonexistent_stl,
                "part_id": "  existing_p5t64  "
            }),
            &mut state,
        )
        .expect_err("duplicate part_id must fail before file I/O");
        let dup_body = dup_err.to_error_body();
        assert_eq!(dup_body.code, "PART_ALREADY_EXISTS");
        assert_eq!(dup_body.param.as_deref(), Some("part_id"));

        let mat_err = import_stl(
            &json!({
                "filepath": nonexistent_stl,
                "material": "vibranium"
            }),
            &mut state,
        )
        .expect_err("unknown material must fail before file I/O");
        let mat_body = mat_err.to_error_body();
        assert_eq!(mat_body.code, "UNKNOWN_MATERIAL");
        assert_eq!(mat_body.param.as_deref(), Some("material"));

        assert_eq!(state.parts.len(), 1);

        // 3. Valid import_stl with `filepath: null`, `file_path`, trimmed `name`/`part_id`, and `is_fixed: null`
        add_feature_primitive(
            &json!({
                "part_id": "existing_p5t64",
                "primitive_type": "box",
                "params": { "width": 20.0, "height": 20.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();
        let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p5t64_{}", Uuid::new_v4().simple()));
        let stl_path = tmp_dir.join("p5t64_box.stl");
        export_stl(
            &json!({
                "part_id": "existing_p5t64",
                "filepath": stl_path.to_str().unwrap(),
                "binary": true
            }),
            &mut state,
        )
        .unwrap();

        let ok_res = import_stl(
            &json!({
                "filepath": null,
                "file_path": stl_path.to_str().unwrap(),
                "part_id": "  imported_p5t64  ",
                "name": "  Trimmed STL Part  ",
                "material": null,
                "is_fixed": null
            }),
            &mut state,
        )
        .expect("valid import_stl with null optional fields and file_path alias must succeed");
        assert_eq!(ok_res["part_id"], "imported_p5t64");
        assert_eq!(ok_res["name"], "Trimmed STL Part");
        assert_eq!(ok_res["is_fixed"], false);
        assert_eq!(state.parts.get("imported_p5t64").unwrap().name, "Trimmed STL Part");

        let _ = std::fs::remove_dir_all(tmp_dir);
    }

    #[test]
    fn test_p5_t110_spur_gear_add_and_modify_strict_types_and_ranges() {
        let mut state = EngineState::new().unwrap();
        create_part(
            &json!({
                "part_id": "gear_p5_t110",
                "name": "Strict Spur Gear",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();

        let base_params = || {
            json!({
                "module": 2.0,
                "teeth": 20,
                "face_width": 15.0,
                "pressure_angle_deg": 20.0
            })
        };

        // 1. add_feature_primitive("spur_gear") rejects invalid ranges, types, and shadowed aliases
        let add_invalid_cases: Vec<(&str, Value)> = vec![
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 0.0 })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": -20.0 })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 90.0 })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 120.0 })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": "20" })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": "" })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": true })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": [] })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": {} })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle": 0.0 })),
            ("pressure_angle_deg", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle": 90.0 })),
            ("pressure_angle", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle": "20" })),
            ("pressure_angle", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 20.0, "pressure_angle": "bad" })),
            ("module", json!({ "module": 0.0, "teeth": 20, "face_width": 15.0 })),
            ("module", json!({ "module": -2.0, "teeth": 20, "face_width": 15.0 })),
            ("module", json!({ "module": "2.0", "teeth": 20, "face_width": 15.0 })),
            ("module", json!({ "module": true, "teeth": 20, "face_width": 15.0 })),
            ("m", json!({ "module": 2.0, "m": "bad", "teeth": 20, "face_width": 15.0 })),
            ("teeth", json!({ "module": 2.0, "teeth": 0, "face_width": 15.0 })),
            ("teeth", json!({ "module": 2.0, "teeth": 2, "face_width": 15.0 })),
            ("teeth", json!({ "module": 2.0, "teeth": 20.5, "face_width": 15.0 })),
            ("teeth", json!({ "module": 2.0, "teeth": -5, "face_width": 15.0 })),
            ("teeth", json!({ "module": 2.0, "teeth": "20", "face_width": 15.0 })),
            ("teeth", json!({ "module": 2.0, "teeth": true, "face_width": 15.0 })),
            ("z", json!({ "module": 2.0, "teeth": 20, "z": "bad", "face_width": 15.0 })),
            ("face_width", json!({ "module": 2.0, "teeth": 20, "face_width": 0.0 })),
            ("face_width", json!({ "module": 2.0, "teeth": 20, "face_width": -15.0 })),
            ("face_width", json!({ "module": 2.0, "teeth": 20, "face_width": "15" })),
            ("b", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "b": false })),
            ("bore_radius", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "bore_radius": -1.0 })),
            ("bore_radius", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "bore_radius": "5" })),
            ("bore_diameter", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "bore_radius": 5.0, "bore_diameter": "bad" })),
            ("bore_diameter", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "bore_diameter": -10.0 })),
            ("keyway_width", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "keyway_width": -0.5 })),
            ("keyway_width", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "keyway_width": true })),
            ("keyway_depth", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "keyway_depth": [] })),
            ("hub_diameter", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "hub_diameter": -5.0 })),
            ("hub_diameter", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "hub_diameter": {} })),
            ("hub_length", json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "hub_length": "10" })),
        ];

        for (expected_param, bad_params) in add_invalid_cases {
            let err = add_feature_primitive(
                &json!({
                    "part_id": "gear_p5_t110",
                    "primitive_type": "spur_gear",
                    "params": bad_params
                }),
                &mut state,
            )
            .expect_err(&format!("add_feature_primitive must reject params={bad_params}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "params={bad_params}");
            assert_eq!(
                body.param.as_deref(),
                Some(expected_param),
                "params={bad_params}"
            );
        }
        assert!(
            state.parts.get("gear_p5_t110").unwrap().dag.nodes.is_empty(),
            "failed add_feature_primitive must leave DAG untouched"
        );

        // 2. Valid add_feature_primitive with explicit `null` optional fields and valid pressure_angle_deg
        let add_ok = add_feature_primitive(
            &json!({
                "part_id": "gear_p5_t110",
                "primitive_type": "spur_gear",
                "params": {
                    "module": 2.0,
                    "teeth": 20,
                    "face_width": 15.0,
                    "pressure_angle_deg": 25.0,
                    "bore_radius": null,
                    "bore_diameter": 10.0,
                    "keyway_width": null,
                    "keyway_depth": null,
                    "hub_diameter": null,
                    "hub_length": null
                }
            }),
            &mut state,
        )
        .expect("valid add_feature_primitive spur_gear with null optional fields must succeed");
        let feature_id = add_ok["feature_id"].as_str().unwrap().to_string();
        let rev_before = state.parts.get("gear_p5_t110").unwrap().revision;

        // 3. modify_feature(AddSpurGear) rejects non-numeric overrides and out-of-range values
        let modify_invalid_cases: Vec<(&str, Value)> = vec![
            ("pressure_angle_deg", json!({ "pressure_angle_deg": 0.0 })),
            ("pressure_angle_deg", json!({ "pressure_angle_deg": -15.0 })),
            ("pressure_angle_deg", json!({ "pressure_angle_deg": 90.0 })),
            ("pressure_angle_deg", json!({ "pressure_angle_deg": 100.0 })),
            ("pressure_angle_deg", json!({ "pressure_angle_deg": "14.5" })),
            ("pressure_angle_deg", json!({ "pressure_angle_deg": true })),
            ("pressure_angle_deg", json!({ "pressure_angle_deg": [] })),
            ("pressure_angle_deg", json!({ "pressure_angle": 0.0 })),
            ("pressure_angle", json!({ "pressure_angle": "20" })),
            ("pressure_angle", json!({ "pressure_angle_deg": 20.0, "pressure_angle": "bad" })),
            ("module", json!({ "module": 0.0 })),
            ("module", json!({ "module": -1.0 })),
            ("module", json!({ "module": "3.0" })),
            ("m", json!({ "module": 3.0, "m": "bad" })),
            ("teeth", json!({ "teeth": 2 })),
            ("teeth", json!({ "teeth": 24.5 })),
            ("teeth", json!({ "teeth": "24" })),
            ("z", json!({ "teeth": 24, "z": false })),
            ("face_width", json!({ "face_width": 0.0 })),
            ("face_width", json!({ "face_width": "20" })),
            ("face_width", json!({ "b": -5.0 })),
            ("bore_radius", json!({ "bore_radius": -2.0 })),
            ("bore_radius", json!({ "bore_radius": "5" })),
            ("bore_diameter", json!({ "bore_diameter": "bad" })),
            ("keyway_width", json!({ "keyway_width": "4" })),
            ("keyway_depth", json!({ "keyway_depth": -1.0 })),
            ("hub_diameter", json!({ "hub_diameter": true })),
            ("hub_length", json!({ "hub_length": -3.0 })),
        ];

        for (expected_param, bad_override) in modify_invalid_cases {
            let err = modify_feature(
                &json!({
                    "part_id": "gear_p5_t110",
                    "feature_id": feature_id,
                    "params": bad_override
                }),
                &mut state,
            )
            .expect_err(&format!("modify_feature must reject override={bad_override}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "override={bad_override}");
            assert_eq!(
                body.param.as_deref(),
                Some(expected_param),
                "override={bad_override}"
            );
        }
        assert_eq!(
            state.parts.get("gear_p5_t110").unwrap().revision,
            rev_before,
            "failed modify_feature calls must not increment revision"
        );

        // 4. Explicit `null` overrides in modify_feature preserve existing values, while valid overrides update them
        modify_feature(
            &json!({
                "part_id": "gear_p5_t110",
                "feature_id": feature_id,
                "params": {
                    "module": null,
                    "teeth": null,
                    "face_width": null,
                    "pressure_angle_deg": null,
                    "bore_radius": null,
                    "bore_diameter": null,
                    "keyway_width": null,
                    "keyway_depth": null,
                    "hub_diameter": null,
                    "hub_length": null
                }
            }),
            &mut state,
        )
        .expect("modify_feature with explicit null fields must preserve existing AddSpurGear");

        let mut mod_ok_params = base_params();
        mod_ok_params["pressure_angle_deg"] = json!(14.5);
        modify_feature(
            &json!({
                "part_id": "gear_p5_t110",
                "feature_id": feature_id,
                "params": mod_ok_params
            }),
            &mut state,
        )
        .expect("modify_feature with valid pressure_angle_deg=14.5 must succeed");

        let node = state
            .parts
            .get("gear_p5_t110")
            .unwrap()
            .dag
            .get_feature(Uuid::parse_str(&feature_id).unwrap())
            .unwrap();
        match &node.op {
            FeatureOp::AddSpurGear {
                pressure_angle_deg,
                bore_radius,
                ..
            } => {
                assert!((*pressure_angle_deg - 14.5).abs() < 1e-12);
                assert!((bore_radius.unwrap() - 0.005).abs() < 1e-9);
            }
            other => panic!("Expected AddSpurGear, got {other:?}"),
        }
    }

    #[test]
    fn test_p5_t111_export_stl_early_strict_validation_and_sandbox_before_tessellation() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "export_p5_t111",
                "name": "Export Strict Test Cylinder",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();

        add_feature_primitive(
            &json!({
                "part_id": "export_p5_t111",
                "primitive_type": "cylinder",
                "params": { "radius": 20.0, "height": 40.0 }
            }),
            &mut state,
        )
        .unwrap();

        crate::tools::requirements::set_requirements(
            &json!({
                "part_id": "export_p5_t111",
                "auto_check": true,
                "requirements": [
                    { "id": "req_fos", "type": "min_safety_factor", "value": 1.5 },
                    { "id": "req_mesh", "type": "mesh_valid" }
                ]
            }),
            &mut state,
        )
        .unwrap();

        crate::tools::fea::run_fea_analysis(
            &json!({
                "part_id": "export_p5_t111",
                "mesh_density": "coarse",
                "fixed": [{ "face": "cap_bottom" }],
                "loads": [{ "face": "cap_top", "force": [0.0, 0.0, 500.0] }]
            }),
            &mut state,
        )
        .unwrap();

        let (rev_before, tris_before, cached_settings_before) = {
            let p = state.parts.get("export_p5_t111").unwrap();
            (p.revision, p.mesh().triangle_count(), p.cached_settings.clone())
        };
        assert_eq!(rev_before, 1);

        let valid_out = "./output/never_written_p5_t111.stl";
        let invalid_cases: Vec<(&str, Value)> = vec![
            ("part_id", json!({ "filepath": valid_out })),
            ("part_id", json!({ "part_id": null, "filepath": valid_out })),
            ("part_id", json!({ "part_id": "", "filepath": valid_out })),
            ("part_id", json!({ "part_id": "   ", "filepath": valid_out })),
            ("part_id", json!({ "part_id": 123, "filepath": valid_out })),
            ("filepath", json!({ "part_id": "export_p5_t111" })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": null, "file_path": null })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": "" })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": "  \t\n" })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": 42 })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": true })),
            ("file_path", json!({ "part_id": "export_p5_t111", "file_path": "" })),
            ("file_path", json!({ "part_id": "export_p5_t111", "file_path": "   " })),
            ("file_path", json!({ "part_id": "export_p5_t111", "file_path": false })),
            ("file_path", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "file_path": "" })),
            ("file_path", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "file_path": 99 })),
            // Sandbox escapes (with quality: "coarse" to verify tessellation was NOT run)
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": "../escape_p5_t111.stl", "quality": "coarse" })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": "../../etc/passwd", "quality": "coarse" })),
            ("filepath", json!({ "part_id": "export_p5_t111", "filepath": "output/bad\0.stl", "quality": "coarse" })),
            ("file_path", json!({ "part_id": "export_p5_t111", "filepath": null, "file_path": "../escape_p5_t111.stl", "quality": "coarse" })),
            // Strict boolean `binary`
            ("binary", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "binary": "false" })),
            ("binary", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "binary": "true" })),
            ("binary", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "binary": 0 })),
            ("binary", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "binary": 1 })),
            ("binary", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "binary": [] })),
            // Strict string/enum `quality`
            ("quality", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "quality": "" })),
            ("quality", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "quality": "   " })),
            ("quality", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "quality": 123 })),
            ("quality", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "quality": true })),
            ("quality", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "quality": "ultra" })),
            ("quality", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "quality": "ultra", "chord_tolerance": 0.1 })),
            // Strict numeric/positive tolerances
            ("chord_tolerance", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "chord_tolerance": "0.1" })),
            ("chord_tolerance", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "chord_tolerance": true })),
            ("chord_tolerance", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "chord_tolerance": 0.0 })),
            ("chord_tolerance", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "chord_tolerance": -0.05 })),
            ("angular_tolerance_deg", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "angular_tolerance_deg": "5.0" })),
            ("angular_tolerance_deg", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "angular_tolerance_deg": false })),
            ("angular_tolerance_deg", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "angular_tolerance_deg": 0.0 })),
            ("angular_tolerance_deg", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "angular_tolerance_deg": -2.0 })),
            ("max_edge_length", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "max_edge_length": "1.0" })),
            ("max_edge_length", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "max_edge_length": [] })),
            ("max_edge_length", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "max_edge_length": 0.0 })),
            ("max_edge_length", json!({ "part_id": "export_p5_t111", "filepath": valid_out, "max_edge_length": -1.0 })),
        ];

        for (expected_param, payload) in &invalid_cases {
            let err = export_stl(payload, &mut state)
                .expect_err(&format!("export_stl must reject payload={payload}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "payload={payload}");
            assert_eq!(
                body.param.as_deref(),
                Some(*expected_param),
                "payload={payload}: {body:?}"
            );

            let p = state.parts.get("export_p5_t111").unwrap();
            assert_eq!(p.revision, rev_before, "revision changed on failed export_stl: {payload}");
            assert_eq!(
                p.mesh().triangle_count(),
                tris_before,
                "part.tessellate must not run before validation/sandbox check: {payload}"
            );
            assert_eq!(
                p.cached_settings,
                cached_settings_before,
                "part.cached_settings must remain untouched on invalid export_stl: {payload}"
            );
        }

        // Valid export with `filepath: null`, `file_path` alias, and `null` optional fields
        let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p5t111_{}", Uuid::new_v4().simple()));
        let bin_path = tmp_dir.join("alias_bin.stl");
        let ok_alias = export_stl(
            &json!({
                "part_id": "  export_p5_t111  ",
                "filepath": null,
                "file_path": bin_path.to_str().unwrap(),
                "binary": null,
                "quality": null,
                "chord_tolerance": null,
                "angular_tolerance_deg": null,
                "max_edge_length": null
            }),
            &mut state,
        )
        .expect("export_stl with filepath: null and valid file_path must succeed");
        assert_eq!(ok_alias["part_id"], "export_p5_t111");
        assert_eq!(ok_alias["revision"], 1);
        assert_eq!(ok_alias["quality_applied"], "fine");
        assert!(bin_path.exists());

        // Valid ASCII export with custom tolerances
        let ascii_path = tmp_dir.join("custom_ascii.stl");
        let ok_ascii = export_stl(
            &json!({
                "part_id": "export_p5_t111",
                "filepath": ascii_path.to_str().unwrap(),
                "binary": false,
                "chord_tolerance": 0.05,
                "angular_tolerance_deg": 5.0,
                "max_edge_length": 4.0
            }),
            &mut state,
        )
        .expect("export_stl with binary=false and custom tolerances must succeed");
        assert_eq!(ok_ascii["revision"], 1);
        assert_eq!(ok_ascii["quality_applied"], "custom");
        let ascii_text = std::fs::read_to_string(&ascii_path).unwrap();
        assert!(ascii_text.starts_with("solid "));

        let check_after = crate::tools::requirements::check_requirements(
            &json!({ "part_id": "export_p5_t111" }),
            &state,
        )
        .unwrap();
        assert_eq!(check_after["status"], "PASS");
        assert_eq!(check_after["stale"], 0);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    /// verifies P5-T127: strict JSON-type / non-empty validation in `tessellate_part`
    /// before `part.tessellate(...)`, without mutating the mesh, cache or revision.
    #[test]
    fn test_p5_t127_tessellate_part_strict_validation_before_tessellation() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "tess_p5_t127",
                "name": "Tessellate Strict Test Cylinder",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "tess_p5_t127",
                "primitive_type": "cylinder",
                "params": { "radius": 20.0, "height": 40.0 }
            }),
            &mut state,
        )
        .unwrap();

        let (rev_before, tris_before, cached_settings_before) = {
            let p = state.parts.get("tess_p5_t127").unwrap();
            (p.revision, p.mesh().triangle_count(), p.cached_settings.clone())
        };

        let pid = "tess_p5_t127";
        let invalid_cases: Vec<(&str, Value)> = vec![
            ("part_id", json!({})),
            ("part_id", json!({ "part_id": null })),
            ("part_id", json!({ "part_id": "" })),
            ("part_id", json!({ "part_id": "  \t\n" })),
            ("part_id", json!({ "part_id": 123 })),
            ("part_id", json!({ "part_id": ["tess_p5_t127"] })),
            ("part_id", json!({ "part_id": true })),
            // `quality: "coarse"` alongside an invalid tolerance verifies no tessellation runs
            ("quality", json!({ "part_id": pid, "quality": "" })),
            ("quality", json!({ "part_id": pid, "quality": "   " })),
            ("quality", json!({ "part_id": pid, "quality": 123 })),
            ("quality", json!({ "part_id": pid, "quality": true })),
            ("quality", json!({ "part_id": pid, "quality": ["coarse"] })),
            ("quality", json!({ "part_id": pid, "quality": "ultra" })),
            ("chord_tolerance", json!({ "part_id": pid, "quality": "coarse", "chord_tolerance": "0.1" })),
            ("chord_tolerance", json!({ "part_id": pid, "chord_tolerance": true })),
            ("chord_tolerance", json!({ "part_id": pid, "chord_tolerance": {} })),
            ("chord_tolerance", json!({ "part_id": pid, "chord_tolerance": 0.0 })),
            ("chord_tolerance", json!({ "part_id": pid, "chord_tolerance": -0.05 })),
            ("angular_tolerance_deg", json!({ "part_id": pid, "quality": "coarse", "angular_tolerance_deg": "5.0" })),
            ("angular_tolerance_deg", json!({ "part_id": pid, "angular_tolerance_deg": false })),
            ("angular_tolerance_deg", json!({ "part_id": pid, "angular_tolerance_deg": -2.0 })),
            ("max_edge_length", json!({ "part_id": pid, "quality": "coarse", "max_edge_length": "1.0" })),
            ("max_edge_length", json!({ "part_id": pid, "max_edge_length": [] })),
            ("max_edge_length", json!({ "part_id": pid, "max_edge_length": 0.0 })),
        ];

        for (expected_param, payload) in &invalid_cases {
            let err = tessellate_part(payload, &mut state)
                .expect_err(&format!("tessellate_part must reject payload={payload}"));
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT", "payload={payload}: {body:?}");
            assert_eq!(
                body.param.as_deref(),
                Some(*expected_param),
                "payload={payload}: {body:?}"
            );

            let p = state.parts.get(pid).unwrap();
            assert_eq!(p.revision, rev_before, "revision changed: {payload}");
            assert_eq!(
                p.mesh().triangle_count(),
                tris_before,
                "part.tessellate must not run before validation: {payload}"
            );
            assert_eq!(
                p.cached_settings, cached_settings_before,
                "part.cached_settings must remain untouched: {payload}"
            );
        }

        // Unknown (but well-formed) part_id still reports PART_NOT_FOUND.
        let nf = tessellate_part(&json!({ "part_id": "missing_p5_t127" }), &mut state)
            .expect_err("unknown part must fail");
        assert_eq!(nf.to_error_body().code, "PART_NOT_FOUND");

        // Valid: trimmed part_id, explicit nulls fall back to defaults ("medium").
        let ok_default = tessellate_part(
            &json!({
                "part_id": "  tess_p5_t127  ",
                "quality": null,
                "chord_tolerance": null,
                "angular_tolerance_deg": null,
                "max_edge_length": null
            }),
            &mut state,
        )
        .expect("tessellate_part with null optional fields must succeed");
        assert_eq!(ok_default["part_id"], pid);
        assert_eq!(ok_default["quality_applied"], "medium");
        assert_eq!(ok_default["revision"].as_u64(), Some(rev_before));

        // Valid: trimmed quality preset.
        let ok_coarse = tessellate_part(&json!({ "part_id": pid, "quality": " coarse " }), &mut state)
            .expect("tessellate_part with padded quality must succeed");
        assert_eq!(ok_coarse["quality_applied"], "coarse");

        // Valid: custom numeric tolerances.
        let ok_custom = tessellate_part(
            &json!({
                "part_id": pid,
                "chord_tolerance": 0.05,
                "angular_tolerance_deg": 5.0,
                "max_edge_length": 4.0
            }),
            &mut state,
        )
        .expect("tessellate_part with custom tolerances must succeed");
        assert_eq!(ok_custom["quality_applied"], "custom");
        assert!(ok_custom["triangle_count"].as_u64().unwrap() > 0);
        assert_eq!(state.parts.get(pid).unwrap().revision, rev_before);
    }

    #[test]
    fn test_opt03_manage_feature_update_part_and_clone_part() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({
                "part_id": "base_opt03",
                "name": "Base Bracket",
                "material": "aluminum_6061_t6"
            }),
            &mut state,
        )
        .unwrap();
        let box_res = add_feature_primitive(
            &json!({
                "part_id": "base_opt03",
                "primitive_type": "box",
                "params": { "width": 40.0, "height": 20.0, "depth": 10.0 }
            }),
            &mut state,
        )
        .unwrap();
        let box_feat_id = box_res["feature_id"].as_str().unwrap().to_string();

        let hole_res = cut_hole(
            &json!({
                "part_id": "base_opt03",
                "position": [0.0, 0.0, 5.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 4.0,
                "through": true
            }),
            &mut state,
        )
        .unwrap();
        let hole_feat_id = hole_res["feature_id"].as_str().unwrap().to_string();

        // Run FEA so we can check STALE reporting on manage_feature and update_part
        crate::tools::fea::run_fea_analysis(
            &json!({
                "part_id": "base_opt03",
                "mesh_density": "coarse",
                "fixed_faces": ["min_x"],
                "applied_forces": [{ "face": "max_x", "force_vector": [0.0, 0.0, -100.0] }]
            }),
            &mut state,
        )
        .unwrap();

        // 1. Suppressing base box with dependent hole must fail and rollback cleanly
        let bad_suppress = manage_feature(
            &json!({
                "part_id": "base_opt03",
                "feature_id": box_feat_id,
                "action": "suppress"
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad_suppress.to_error_body().code, "CAD_EVALUATION_ERROR");
        assert!(state.parts["base_opt03"].dag.nodes[0].enabled);

        // 2. Suppressing hole succeeds, bumps revision, marks FEA STALE
        let sup_res = manage_feature(
            &json!({
                "part_id": "base_opt03",
                "feature_id": hole_feat_id,
                "action": "SUPPRESS"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(sup_res["status"], "feature_suppressed");
        assert_eq!(sup_res["enabled"], false);
        assert_eq!(sup_res["remaining_features"], 2);
        assert_eq!(sup_res["fea_status"], "STALE");
        assert_eq!(sup_res["revision"], 3);

        // 3. Unsuppressing restores hole
        let unsup_res = manage_feature(
            &json!({
                "part_id": "base_opt03",
                "feature_id": hole_feat_id,
                "action": "unsuppress"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(unsup_res["status"], "feature_unsuppressed");
        assert_eq!(unsup_res["enabled"], true);
        assert_eq!(unsup_res["revision"], 4);

        // 4. Deleting hole succeeds; deleting base box with dependent hole would fail, so delete hole first
        let del_res = manage_feature(
            &json!({
                "part_id": "base_opt03",
                "feature_id": hole_feat_id,
                "action": "delete"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(del_res["status"], "feature_deleted");
        assert_eq!(del_res["remaining_features"], 1);
        assert_eq!(del_res["revision"], 5);

        // 5. update_part: requires at least one updatable field
        let empty_upd = update_part(&json!({ "part_id": "base_opt03" }), &mut state).unwrap_err();
        assert_eq!(empty_upd.to_error_body().code, "INVALID_ARGUMENT");

        let upd_res = update_part(
            &json!({
                "part_id": "base_opt03",
                "name": "Renamed Steel Bracket",
                "material": "steel_structural_aisi1020",
                "is_fixed": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(upd_res["status"], "updated");
        assert_eq!(upd_res["name"], "Renamed Steel Bracket");
        assert_eq!(upd_res["material"], "steel_structural_aisi1020");
        assert_eq!(upd_res["is_fixed"], true);
        assert_eq!(upd_res["revision"], 6);
        assert_eq!(upd_res["fea_status"], "STALE");
        assert!(!state.physics_world.is_part_dynamic("base_opt03").unwrap());

        // 6. clone_part with requirements & translation
        crate::tools::requirements::set_requirements(
            &json!({
                "part_id": "base_opt03",
                "requirements": [{ "id": "req_mass", "type": "mass_max", "kg": 1.0 }]
            }),
            &mut state,
        )
        .unwrap();

        let clone_res = clone_part(
            &json!({
                "source_part_id": "base_opt03",
                "translation": [100.0, 0.0, 0.0],
                "is_fixed": false,
                "copy_requirements": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(clone_res["part_id"], "base_opt03_copy_1");
        assert_eq!(clone_res["source_part_id"], "base_opt03");
        assert_eq!(clone_res["revision"], 1);
        assert_eq!(clone_res["is_fixed"], false);
        assert!(state.physics_world.is_part_dynamic("base_opt03_copy_1").unwrap());
        assert!(state.requirements.part_requirements.contains_key("base_opt03_copy_1"));
        let min_x = clone_res["bounding_box"]["min"][0].as_f64().unwrap();
        assert!((min_x - 80.0).abs() < 1e-3);
    }

    #[test]
    fn test_opt05_stl_units_and_boolean_options() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({ "part_id": "b_target", "name": "Target", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "b_target",
                "primitive_type": "box",
                "params": { "width": 20.0, "height": 20.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();

        create_part(
            &json!({ "part_id": "b_tool", "name": "Tool", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "b_tool",
                "primitive_type": "box",
                "params": { "width": 10.0, "height": 10.0, "depth": 10.0, "position": [10.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        // 1. Export STL in mm (default) -> file coordinates are 1000x larger, part.mesh stays in SI meters
        let tmp_dir = std::env::temp_dir().join(format!("mcpcad_opt05_{}", Uuid::new_v4().simple()));
        let stl_mm_path = tmp_dir.join("target_mm.stl");
        let exp_mm = export_stl(
            &json!({
                "part_id": "b_target",
                "filepath": stl_mm_path.to_str().unwrap(),
                "binary": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(exp_mm["stl_unit"], "mm");
        let raw_mm_mesh = mcp_cad_core::import_stl_file(&stl_mm_path).unwrap();
        let raw_mm_dims = raw_mm_mesh.bounding_box().dimensions();
        assert!((raw_mm_dims[0] - 20.0).abs() < 1e-4);
        assert!((state.parts["b_target"].bounding_box().dimensions()[0] - 0.02).abs() < 1e-6);

        // 2. Import with stl_unit: "auto" -> detects max_extent=20 > 10 => applies "mm"
        let imp_auto = import_stl(
            &json!({
                "filepath": stl_mm_path.to_str().unwrap(),
                "part_id": "imp_auto_mm",
                "stl_unit": "auto"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(imp_auto["stl_unit_applied"], "mm");
        assert!((imp_auto["bounding_box"]["dimensions"][0].as_f64().unwrap() - 20.0).abs() < 1e-3);

        // 3. Export STL in meters & import with stl_unit: "m"
        let stl_m_path = tmp_dir.join("target_m.stl");
        let exp_m = export_stl(
            &json!({
                "part_id": "b_target",
                "filepath": stl_m_path.to_str().unwrap(),
                "stl_unit": "m"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(exp_m["stl_unit"], "m");
        let imp_m = import_stl(
            &json!({
                "filepath": stl_m_path.to_str().unwrap(),
                "part_id": "imp_m",
                "stl_unit": "m"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(imp_m["stl_unit_applied"], "m");
        assert!((imp_m["bounding_box"]["dimensions"][0].as_f64().unwrap() - 20.0).abs() < 1e-3);

        // 4. Boolean with new_part_id & keep_tool: false
        let bool_res = boolean_difference(
            &json!({
                "target_part_id": "b_target",
                "tool_part_id": "b_tool",
                "new_part_id": "b_cut_out",
                "keep_tool": false
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(bool_res["part_id"], "b_cut_out");
        assert_eq!(bool_res["target_part_id"], "b_target");
        assert_eq!(bool_res["tool_part_id"], "b_tool");
        assert_eq!(bool_res["keep_tool"], false);
        assert_eq!(bool_res["deleted_tool"], true);
        assert!(state.parts.contains_key("b_target"));
        assert!(state.parts.contains_key("b_cut_out"));
        assert!(!state.parts.contains_key("b_tool"));

        let _ = std::fs::remove_dir_all(tmp_dir);
    }

    #[test]
    fn test_p5_t133_t136_strict_modify_sculpt_subdivide_and_define_material() {
        let mut state = EngineState::new().expect("EngineState init");

        // P5-T136: define_material distinguishes missing/null vs wrong JSON type
        let missing_err = define_material(&json!({}), &mut state).unwrap_err();
        assert!(missing_err.to_string().contains("Missing required argument 'id'"));

        let wrong_id_err = define_material(
            &json!({
                "id": 123,
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.3,
                "yield_strength_mpa": 400.0,
                "density_kg_m3": 7850.0
            }),
            &mut state,
        )
        .unwrap_err();
        let wrong_id_body = wrong_id_err.to_error_body();
        assert_eq!(wrong_id_body.code, "INVALID_ARGUMENT");
        assert_eq!(wrong_id_body.param.as_deref(), Some("id"));
        assert!(wrong_id_err.to_string().contains("Invalid 'id': must be a string"));

        let wrong_e_err = define_material(
            &json!({
                "id": "mat_136",
                "young_modulus_gpa": "200.0",
                "poisson_ratio": 0.3,
                "yield_strength_mpa": 400.0,
                "density_kg_m3": 7850.0
            }),
            &mut state,
        )
        .unwrap_err();
        let wrong_e_body = wrong_e_err.to_error_body();
        assert_eq!(wrong_e_body.code, "INVALID_ARGUMENT");
        assert_eq!(wrong_e_body.param.as_deref(), Some("young_modulus_gpa"));
        assert!(wrong_e_err
            .to_string()
            .contains("Invalid 'young_modulus_gpa': must be a finite number"));

        // P5-T133: modify_feature strict validation for SubdivideMesh and SculptStroke
        create_part(
            &json!({ "part_id": "sculpt_133", "name": "Sculpt Part", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "sculpt_133",
                "primitive_type": "box",
                "params": { "width": 20.0, "height": 20.0, "depth": 20.0 }
            }),
            &mut state,
        )
        .unwrap();
        let sub_res = subdivide_mesh(
            &json!({ "part_id": "sculpt_133", "iterations": 1, "smooth_factor": 0.1 }),
            &mut state,
        )
        .unwrap();
        let sub_feat_id = sub_res["feature_id"].as_str().unwrap().to_string();

        let stroke_res = sculpt_stroke(
            &json!({
                "part_id": "sculpt_133",
                "radius": 5.0,
                "strength": 0.5
            }),
            &mut state,
        )
        .unwrap();
        let stroke_feat_id = stroke_res["feature_id"].as_str().unwrap().to_string();
        let rev_before = state.parts["sculpt_133"].revision;

        for bad_sub in [
            json!({ "iterations": 0 }),
            json!({ "iterations": 4 }),
            json!({ "iterations": "2" }),
            json!({ "smooth_factor": -0.1 }),
            json!({ "smooth_factor": 1.5 }),
            json!({ "smooth_factor": "0.5" }),
        ] {
            let err = modify_feature(
                &json!({
                    "part_id": "sculpt_133",
                    "feature_id": sub_feat_id,
                    "params": bad_sub
                }),
                &mut state,
            )
            .unwrap_err();
            assert_eq!(err.to_error_body().code, "INVALID_ARGUMENT");
            assert_eq!(state.parts["sculpt_133"].revision, rev_before);
        }

        for bad_stroke in [
            json!({ "strength": -0.2 }),
            json!({ "strength": 2.5 }),
            json!({ "strength": "0.5" }),
            json!({ "radial_count": 0 }),
            json!({ "radial_count": 33 }),
            json!({ "invert": "true" }),
            json!({ "symmetry_x": 1 }),
            json!({ "brush": "nonexistent_brush" }),
            json!({ "falloff": "bad_falloff" }),
            json!({ "dyntopo_mode": "bad_mode" }),
            json!({ "dyntopo_detail_ratio": 0.0 }),
            json!({ "dyntopo_split_factor": -1.0 }),
            json!({ "dyntopo_collapse_factor": 0.0 }),
        ] {
            let err = modify_feature(
                &json!({
                    "part_id": "sculpt_133",
                    "feature_id": stroke_feat_id,
                    "params": bad_stroke
                }),
                &mut state,
            )
            .unwrap_err();
            assert_eq!(err.to_error_body().code, "INVALID_ARGUMENT");
            assert_eq!(state.parts["sculpt_133"].revision, rev_before);
        }
    }

    #[test]
    fn test_organic_sculpting_bust_raycast_projection_remesh_and_hair_strand() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({ "part_id": "bust_e2e", "name": "Portrait Bust", "material": "pla_filament_3dprint" }),
            &mut state,
        )
        .unwrap();

        let bust_res = add_feature_primitive(
            &json!({
                "part_id": "bust_e2e",
                "primitive_type": "sculpt_bust_blank",
                "params": { "scale": 100.0, "subdivisions": 2, "include_shoulders": true }
            }),
            &mut state,
        )
        .unwrap();
        let dims = bust_res["bounding_box"]["dimensions"].as_array().unwrap();
        let dx = dims[0].as_f64().unwrap();
        let dy = dims[1].as_f64().unwrap();
        let dz = dims[2].as_f64().unwrap();
        assert!(dx > 250.0, "shoulders should give broad X width: {dx}");
        assert!(dz > 240.0 && dz > dy, "Z-up bust height must exceed depth: {dz} vs {dy}");

        // Raycast via world ray and front-camera screen_points
        let rc = raycast_surface(
            &json!({
                "part_id": "bust_e2e",
                "origin": [0.0, -300.0, 40.0],
                "direction": [0.0, 1.0, 0.0],
                "screen_points": [[0.5, 0.35]],
                "camera_preset": "front",
                "width": 800,
                "height": 600
            }),
            &state,
        )
        .unwrap();
        let ray_hit = &rc["ray_hits"][0];
        assert_eq!(ray_hit["hit"], true);
        assert!(ray_hit["position"][1].as_f64().unwrap() < 0.0, "front hit must have Y < 0");
        assert!(ray_hit["normal"][1].as_f64().unwrap() < -0.4, "front normal must face -Y");
        assert_eq!(rc["screen_hits"][0]["hit"], true);

        // Blind sculpt point with ray_direction projection + pinch + mask
        let stroke = sculpt_stroke(
            &json!({
                "part_id": "bust_e2e",
                "brush": "pinch",
                "radius": 18.0,
                "strength": 0.65,
                "symmetry_x": true,
                "ray_direction": [0.0, 1.0, 0.0],
                "points": [{ "position": [0.0, -250.0, 20.0] }],
                "masks": [{ "type": "sphere", "center": [0.0, 0.0, -120.0], "radius": 40.0 }]
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(stroke["snapped_points_count"], 1);
        assert!(stroke["projected_points"][0]["position"][1].as_f64().unwrap() > -180.0);

        // Add a ribbon hair strand and voxel-remesh cleanly
        add_feature_primitive(
            &json!({
                "part_id": "bust_e2e",
                "primitive_type": "hair_strand",
                "params": {
                    "points": [[0.0, -20.0, 155.0], [55.0, -45.0, 120.0], [75.0, -35.0, 40.0]],
                    "radius": 16.0,
                    "radius_end": 5.0,
                    "profile_flatten": 0.45,
                    "segments": 10
                }
            }),
            &mut state,
        )
        .unwrap();

        let remeshed = remesh_mesh(
            &json!({
                "part_id": "bust_e2e",
                "voxel_size": 9.0,
                "smooth_iterations": 3,
                "reproject_strength": 0.25
            }),
            &mut state,
        )
        .unwrap();
        assert!(remeshed["triangles_count"].as_u64().unwrap() > 200);

        let val = validate_mesh_tool(&json!({ "part_id": "bust_e2e" }), &mut state).unwrap();
        assert_eq!(val["topology"]["is_watertight"], true);
        assert_eq!(val["topology"]["non_manifold_edges_count"], 0);
        assert_eq!(val["geometry"]["lt_1_deg_count"], 0);
        assert_eq!(val["geometry"]["normals_vs_winding_mismatches"], 0);
    }

    #[test]
    fn test_part_color_lifecycle_render_exports_and_project_persistence() {
        use base64::Engine as _;

        let mut state = EngineState::new().expect("EngineState init");

        // 1. create_part with named color and hex color
        let c_red = create_part(
            &json!({
                "part_id": "part_red",
                "name": "Red Block",
                "material": "aluminum_6061_t6",
                "color": "red"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(c_red["color"], "#E53935");
        assert_eq!(c_red["effective_color"], "#E53935");

        add_feature_primitive(
            &json!({
                "part_id": "part_red",
                "primitive_type": "box",
                "params": { "width": 30.0, "height": 30.0, "depth": 30.0, "position": [-35.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        let c_blue = create_part(
            &json!({
                "part_id": "part_blue",
                "name": "Blue Block",
                "material": "aluminum_6061_t6",
                "color": "#1D4ED8"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(c_blue["color"], "#1D4ED8");

        add_feature_primitive(
            &json!({
                "part_id": "part_blue",
                "primitive_type": "box",
                "params": { "width": 30.0, "height": 30.0, "depth": 30.0, "position": [35.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();

        // 2. Run FEA on part_red, then update color -> FEA must remain FRESH and revision unchanged
        crate::tools::fea::run_fea_analysis(
            &json!({
                "part_id": "part_red",
                "mesh_density": "coarse",
                "accuracy_mode": "fast",
                "fixed": [{ "face": "left" }],
                "loads": [{ "face": "right", "force": [0.0, 0.0, -50.0] }]
            }),
            &mut state,
        )
        .unwrap();
        let rev_before = state.parts["part_red"].revision;

        let upd = update_part(
            &json!({
                "part_id": "part_red",
                "color": [1.0, 0.0, 0.0]
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(upd["color"], "#FF0000");
        assert_eq!(upd["effective_color"], "#FF0000");
        assert_eq!(upd["revision"], rev_before);
        assert_eq!(upd["fea_status"], "FRESH");

        // 3. list_parts & get_scene_summary include color
        let listed = list_parts(&json!({}), &state).unwrap();
        assert_eq!(listed["parts"].as_array().unwrap().len(), 2);
        let summary = crate::tools::metrics::get_scene_summary(&json!({}), &state).unwrap();
        let red_summary = summary["parts"]
            .as_array()
            .unwrap()
            .iter()
            .find(|p| p["part_id"] == "part_red")
            .unwrap();
        assert_eq!(red_summary["color"], "#FF0000");
        assert_eq!(red_summary["effective_color"], "#FF0000");

        // 4. capture_viewport renders distinct red & blue pixels in one multi-part scene
        let cap = crate::tools::render::capture_viewport(
            &json!({ "camera_preset": "front", "width": 320, "height": 240 }),
            &state,
        )
        .unwrap();
        let png_bytes = base64::engine::general_purpose::STANDARD
            .decode(cap["image_base64"].as_str().unwrap())
            .unwrap();
        let (_w, _h, rgba) = mcp_cad_viewer::offscreen::decode_png_rgba(&png_bytes).unwrap();
        let red_px = rgba
            .chunks_exact(4)
            .filter(|p| p[0] > 140 && p[1] < 80 && p[2] < 80)
            .count();
        let blue_px = rgba
            .chunks_exact(4)
            .filter(|p| p[2] > 120 && p[0] < 80)
            .count();
        assert!(red_px > 400, "Expected red part pixels in capture_viewport, got {red_px}");
        assert!(blue_px > 400, "Expected blue part pixels in capture_viewport, got {blue_px}");

        // 5. export_3mf & export_glb preserve both parts' distinct colors even though both use aluminum_6061_t6
        let tmp_dir = std::env::temp_dir().join(format!(
            "mcpcad_color_test_{}",
            uuid::Uuid::new_v4().simple()
        ));
        std::fs::create_dir_all(&tmp_dir).unwrap();
        let threemf_path = tmp_dir.join("colored.3mf");
        let glb_path = tmp_dir.join("colored.glb");
        let proj_path = tmp_dir.join("colored.mcpcad.json");

        crate::tools::export_ops::export_3mf(
            &json!({ "filepath": threemf_path.to_str().unwrap() }),
            &state,
        )
        .unwrap();
        let threemf_bytes = std::fs::read(&threemf_path).unwrap();
        let mut cursor = 0usize;
        let mut model_xml = String::new();
        while cursor + 30 <= threemf_bytes.len() {
            let sig = u32::from_le_bytes(threemf_bytes[cursor..cursor + 4].try_into().unwrap());
            if sig != 0x0403_4B50 {
                break;
            }
            let method = u16::from_le_bytes(threemf_bytes[cursor + 8..cursor + 10].try_into().unwrap());
            let comp_size =
                u32::from_le_bytes(threemf_bytes[cursor + 18..cursor + 22].try_into().unwrap()) as usize;
            let name_len =
                u16::from_le_bytes(threemf_bytes[cursor + 26..cursor + 28].try_into().unwrap()) as usize;
            let extra_len =
                u16::from_le_bytes(threemf_bytes[cursor + 28..cursor + 30].try_into().unwrap()) as usize;
            let name_start = cursor + 30;
            let data_start = name_start + name_len + extra_len;
            let entry_name =
                String::from_utf8(threemf_bytes[name_start..name_start + name_len].to_vec()).unwrap();
            let payload = &threemf_bytes[data_start..data_start + comp_size];
            if entry_name == "3D/3dmodel.model" {
                if method == 8 {
                    let mut dec = flate2::read::DeflateDecoder::new(payload);
                    std::io::Read::read_to_string(&mut dec, &mut model_xml).unwrap();
                } else {
                    model_xml = String::from_utf8(payload.to_vec()).unwrap();
                }
                break;
            }
            cursor = data_start + comp_size;
        }
        assert!(model_xml.contains("displaycolor=\"#FF0000FF\""));
        assert!(model_xml.contains("displaycolor=\"#1D4ED8FF\""));

        crate::tools::export_ops::export_glb(
            &json!({ "filepath": glb_path.to_str().unwrap() }),
            &state,
        )
        .unwrap();
        let glb_bytes = std::fs::read(&glb_path).unwrap();
        let json_len = u32::from_le_bytes(glb_bytes[12..16].try_into().unwrap()) as usize;
        let gltf_json: Value = serde_json::from_slice(&glb_bytes[20..20 + json_len]).unwrap();
        let mats = gltf_json["materials"].as_array().unwrap();
        assert_eq!(mats.len(), 2, "GLB must emit 2 distinct materials for 2 colored parts");

        // 6. save_project / load_project preserves colors; clone_part inherits/overrides; null resets
        crate::tools::project::save_project(
            &json!({ "path": proj_path.to_str().unwrap() }),
            &mut state,
        )
        .unwrap();
        state.parts.clear();
        crate::tools::project::load_project(
            &json!({ "path": proj_path.to_str().unwrap() }),
            &mut state,
        )
        .unwrap();
        assert_eq!(state.parts["part_red"].color.as_deref(), Some("#FF0000"));
        assert_eq!(state.parts["part_blue"].color.as_deref(), Some("#1D4ED8"));

        let cloned_inherit = clone_part(
            &json!({ "source_part_id": "part_red", "new_part_id": "part_red_copy" }),
            &mut state,
        )
        .unwrap();
        assert_eq!(cloned_inherit["color"], "#FF0000");

        let reset = update_part(
            &json!({ "part_id": "part_red", "color": null }),
            &mut state,
        )
        .unwrap();
        assert!(reset["color"].is_null());
        assert_ne!(reset["effective_color"], "#FF0000");

        // Invalid color rejected cleanly
        let bad = update_part(
            &json!({ "part_id": "part_red", "color": "not_a_real_color" }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad.to_error_body().code, "INVALID_ARGUMENT");

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_stage2b_primitive_boolean_cap_style_modify_feature_and_validate_mesh_units() {
        let mut state = EngineState::new().expect("EngineState init");

        create_part(
            &json!({ "part_id": "p_s2b", "name": "Stage2B", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();

        // 1. Add base box (default operation="add")
        let add_box = add_feature_primitive(
            &json!({
                "part_id": "p_s2b",
                "primitive_type": "box",
                "params": { "width": 40.0, "height": 40.0, "depth": 40.0 }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(add_box["operation"], "add");
        let box_fid = add_box["feature_id"].as_str().unwrap().to_string();

        // 2. Cut cylinder via add_feature_primitive operation="cut"
        let cut_cyl = add_feature_primitive(
            &json!({
                "part_id": "p_s2b",
                "primitive_type": "cylinder",
                "params": { "radius": 10.0, "height": 50.0, "operation": "cut" }
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(cut_cyl["operation"], "cut");
        let cyl_fid = Uuid::parse_str(cut_cyl["feature_id"].as_str().unwrap()).unwrap();
        assert!(matches!(
            &state.parts["p_s2b"].dag.get_feature(cyl_fid).unwrap().op,
            FeatureOp::PrimitiveBoolean { operation: mcp_cad_core::SketchBooleanOp::Cut, .. }
        ));
        assert!(cut_cyl["volume"].as_f64().unwrap() < 40.0 * 40.0 * 40.0);

        // Verify scale_feature_op_from_meters preserves PrimitiveBoolean
        let scaled_prim_bool = scale_feature_op_from_meters(
            &state.parts["p_s2b"].dag.get_feature(cyl_fid).unwrap().op,
            1000.0,
        );
        assert!(matches!(
            scaled_prim_bool,
            FeatureOp::PrimitiveBoolean { operation: mcp_cad_core::SketchBooleanOp::Cut, .. }
        ));

        // 3. modify_feature on PrimitiveBoolean: reject unknown key
        let bad_key = modify_feature(
            &json!({
                "part_id": "p_s2b",
                "feature_id": cyl_fid.to_string(),
                "params": { "bogus_param": 123 }
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad_key.to_error_body().code, "INVALID_ARGUMENT");
        assert!(bad_key.to_string().contains("bogus_param"));

        // 4. modify_feature on PrimitiveBoolean: change operation="add" unwraps to AddCylinder
        modify_feature(
            &json!({
                "part_id": "p_s2b",
                "feature_id": cyl_fid.to_string(),
                "params": { "operation": "add", "radius": 8.0 }
            }),
            &mut state,
        )
        .unwrap();
        assert!(matches!(
            &state.parts["p_s2b"].dag.get_feature(cyl_fid).unwrap().op,
            FeatureOp::AddCylinder { .. }
        ));

        // 5. modify_feature on AddBox: change operation="add" with no change -> zero-change warning
        let same_box = modify_feature(
            &json!({
                "part_id": "p_s2b",
                "feature_id": box_fid,
                "params": { "width": 40.0 }
            }),
            &mut state,
        )
        .unwrap();
        assert!(
            same_box["warnings"]
                .as_array()
                .unwrap()
                .iter()
                .any(|w| w.as_str().unwrap_or("").contains("did not change")),
            "Expected zero-change warning, got {:?}",
            same_box["warnings"]
        );

        // 6. curve_tube with cap_style="flat" + modify_feature all fields & operation="cut"
        create_part(
            &json!({ "part_id": "p_tube", "name": "Tube", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "p_tube",
                "primitive_type": "box",
                "params": { "width": 80.0, "height": 80.0, "depth": 80.0 }
            }),
            &mut state,
        )
        .unwrap();
        let bad_cap = add_feature_primitive(
            &json!({
                "part_id": "p_tube",
                "primitive_type": "curve_tube",
                "params": {
                    "points": [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
                    "radius": 2.0,
                    "cap_style": "beveled"
                }
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad_cap.to_error_body().code, "INVALID_ARGUMENT");

        let tube_res = add_feature_primitive(
            &json!({
                "part_id": "p_tube",
                "primitive_type": "curve_tube",
                "params": {
                    "points": [[-20.0, 0.0, 0.0], [20.0, 0.0, 0.0]],
                    "radius": 3.0,
                    "cap_style": "flat"
                }
            }),
            &mut state,
        )
        .unwrap();
        let tube_fid = Uuid::parse_str(tube_res["feature_id"].as_str().unwrap()).unwrap();
        assert!(matches!(
            &state.parts["p_tube"].dag.get_feature(tube_fid).unwrap().op,
            FeatureOp::AddCurveTube { cap_style: mcp_cad_core::CurveTubeCapStyle::Flat, .. }
        ));

        modify_feature(
            &json!({
                "part_id": "p_tube",
                "feature_id": tube_fid.to_string(),
                "params": {
                    "points": [[-25.0, 0.0, 0.0], [0.0, 2.0, 0.0], [25.0, 0.0, 0.0]],
                    "radii": [4.0, 5.0, 4.0],
                    "radius": 4.0,
                    "radius_end": 3.5,
                    "profile_flatten": 0.9,
                    "segments": 12,
                    "cap_style": "hemisphere",
                    "position": [0.0, 0.0, 0.0],
                    "rotation_deg": [0.0, 0.0, 0.0],
                    "operation": "cut"
                }
            }),
            &mut state,
        )
        .unwrap();
        match &state.parts["p_tube"].dag.get_feature(tube_fid).unwrap().op {
            FeatureOp::PrimitiveBoolean { inner, operation } => {
                assert_eq!(*operation, mcp_cad_core::SketchBooleanOp::Cut);
                assert!(matches!(
                    inner.as_ref(),
                    FeatureOp::AddCurveTube {
                        cap_style: mcp_cad_core::CurveTubeCapStyle::Hemisphere,
                        segments: 12,
                        ..
                    }
                ));
            }
            other => panic!("Expected PrimitiveBoolean wrapping AddCurveTube, got {other:?}"),
        }

        // 7. CutHole strict validation & ImportedMesh rejection in modify_feature
        let hole_res = cut_hole(
            &json!({
                "part_id": "p_s2b",
                "position": [0.0, 0.0, 20.0],
                "normal": [0.0, 0.0, -1.0],
                "radius": 3.0,
                "depth": 10.0
            }),
            &mut state,
        )
        .unwrap();
        let hole_fid = hole_res["feature_id"].as_str().unwrap().to_string();
        let bad_hole = modify_feature(
            &json!({
                "part_id": "p_s2b",
                "feature_id": hole_fid,
                "params": { "position": [0.0, "bad", 20.0] }
            }),
            &mut state,
        )
        .unwrap_err();
        assert_eq!(bad_hole.to_error_body().code, "INVALID_ARGUMENT");

        // 8. validate_mesh_tool scales components in mm vs m
        create_part(
            &json!({ "part_id": "p_multi", "name": "Multi", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "p_multi",
                "primitive_type": "box",
                "params": { "width": 10.0, "height": 10.0, "depth": 10.0, "position": [0.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "p_multi",
                "primitive_type": "box",
                "params": { "width": 10.0, "height": 10.0, "depth": 10.0, "position": [50.0, 0.0, 0.0] }
            }),
            &mut state,
        )
        .unwrap();
        let val_mm = validate_mesh_tool(&json!({ "part_id": "p_multi" }), &mut state).unwrap();
        let val_m = validate_mesh_tool(
            &json!({ "part_id": "p_multi", "length_unit": "m" }),
            &mut state,
        )
        .unwrap();
        let comps_mm = val_mm["components"].as_array().unwrap();
        let comps_m = val_m["components"].as_array().unwrap();
        assert_eq!(comps_mm.len(), 2);
        assert!((comps_mm[0]["signed_volume"].as_f64().unwrap() - 1000.0).abs() < 1e-2);
        assert!((comps_m[0]["signed_volume"].as_f64().unwrap() - 1e-6).abs() < 1e-10);
        assert!((comps_mm[1]["max"][0].as_f64().unwrap() - 55.0).abs() < 1e-3);
        assert!((comps_m[1]["max"][0].as_f64().unwrap() - 0.055).abs() < 1e-6);
    }

    #[test]
    fn test_feedback_mcp_internal_gear_spline_metric_thread_and_batch_export_stl() {
        let mut state = EngineState::new().expect("EngineState init");

        // 1. Internal gear via `internal_gear` primitive + auto collider_type
        let cp = create_part(
            &json!({
                "part_id": "ring_z48",
                "name": "Ring Z48",
                "material": "steel_4140",
                "collider_type": "auto"
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(cp["collider_type"], "auto");

        add_feature_primitive(
            &json!({
                "part_id": "ring_z48",
                "primitive_type": "internal_gear",
                "params": {
                    "module": 2.0,
                    "teeth": 48,
                    "face_width": 16.0,
                    "outer_diameter": 114.0,
                    "backlash": 0.1
                }
            }),
            &mut state,
        )
        .unwrap();
        let val_ring = validate_mesh_tool(&json!({ "part_id": "ring_z48" }), &mut state).unwrap();
        assert_eq!(val_ring["status"], "PASS");

        // 2. Internal spline coupling via `spline` primitive
        create_part(
            &json!({
                "part_id": "spline_sleeve",
                "name": "Spline Coupling",
                "material": "steel_4140"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "spline_sleeve",
                "primitive_type": "spline",
                "params": {
                    "teeth": 16,
                    "length": 20.0,
                    "is_internal": true,
                    "profile": "involute",
                    "module": 1.5,
                    "outer_diameter": 38.0,
                    "clearance": 0.1
                }
            }),
            &mut state,
        )
        .unwrap();
        let val_spline =
            validate_mesh_tool(&json!({ "part_id": "spline_sleeve" }), &mut state).unwrap();
        assert_eq!(val_spline["status"], "PASS");

        // 3. M16x2.0 external thread with 45° lead-in chamfer via `cut_helical_groove`
        create_part(
            &json!({
                "part_id": "bolt_m16",
                "name": "M16 Screw",
                "material": "steel_4140"
            }),
            &mut state,
        )
        .unwrap();
        add_feature_primitive(
            &json!({
                "part_id": "bolt_m16",
                "primitive_type": "cylinder",
                "params": { "radius": 8.0, "height": 30.0 }
            }),
            &mut state,
        )
        .unwrap();
        let th_res = cut_helical_groove(
            &json!({
                "part_id": "bolt_m16",
                "thread_spec": "M16x2.0",
                "height": 24.0,
                "start_z": -15.0,
                "lead_in_chamfer": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(th_res["status"], "metric_thread_cut");
        assert!((th_res["nominal_diameter"].as_f64().unwrap() - 16.0).abs() < 1e-6);
        assert!((th_res["pitch"].as_f64().unwrap() - 2.0).abs() < 1e-6);
        let val_bolt = validate_mesh_tool(&json!({ "part_id": "bolt_m16" }), &mut state).unwrap();
        assert_eq!(val_bolt["status"], "PASS");
        assert_eq!(val_bolt["topology"]["connected_components"], 1);

        // 4. Parallel batch export_stl with quality="current" into workspace-safe temp directory
        let out_dir = format!("output/test_batch_stl_{}", Uuid::new_v4());
        let batch_res = export_stl(
            &json!({
                "output_dir": out_dir,
                "part_ids": ["ring_z48", "spline_sleeve", "bolt_m16"],
                "quality": "current",
                "binary": true
            }),
            &mut state,
        )
        .unwrap();
        assert_eq!(batch_res["status"], "batch_exported");
        assert_eq!(batch_res["parts_exported"], 3);
        assert_eq!(batch_res["quality"], "current");

        let resolved_dir = crate::path_safety::resolve_workspace_path(&out_dir, "output_dir").unwrap();
        for pid in ["ring_z48", "spline_sleeve", "bolt_m16"] {
            let fpath = resolved_dir.join(format!("{pid}.stl"));
            assert!(fpath.exists(), "Batch STL file missing: {}", fpath.display());
            assert!(std::fs::metadata(&fpath).unwrap().len() > 84);
        }
        let _ = std::fs::remove_dir_all(&resolved_dir);
    }
}
