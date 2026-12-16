//! Pipeline-capable `batch_cad_operations` executor with `$ref` variable bindings,
//! compact response modes, and optional `post_check` inspection/rendering.

use std::collections::{BTreeSet, HashMap};

use serde_json::{json, Map, Value};

use crate::error::ServerError;
use crate::protocol::{ToolCallResult, ToolContent};
use crate::state::EngineState;

/// Output verbosity mode for `batch_cad_operations`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResponseMode {
    Full,
    Summary,
    LastOnly,
}

impl ResponseMode {
    fn parse(raw: Option<&Value>) -> Result<Self, ServerError> {
        let Some(val) = raw else {
            return Ok(Self::Full);
        };
        if val.is_null() {
            return Ok(Self::Full);
        }
        let s = val.as_str().ok_or_else(|| {
            ServerError::InvalidArgument(
                "Invalid 'response_mode': expected 'full', 'summary', or 'last_only'".to_string(),
            )
        })?;
        match s.trim().to_ascii_lowercase().as_str() {
            "full" => Ok(Self::Full),
            "summary" => Ok(Self::Summary),
            "last_only" | "last" => Ok(Self::LastOnly),
            other => Err(ServerError::InvalidArgument(format!(
                "Invalid 'response_mode' value '{other}': expected 'full', 'summary', or 'last_only'"
            ))),
        }
    }
}

/// Variable binding store accumulated across steps in a batch pipeline.
#[derive(Debug, Default)]
struct BatchContext {
    step_results: Vec<Value>,
    aliases: HashMap<String, Value>,
    vars: Map<String, Value>,
}

impl BatchContext {
    fn available_roots(&self) -> Vec<String> {
        let mut roots: Vec<String> = Vec::new();
        if !self.step_results.is_empty() {
            roots.push("$prev".to_string());
            roots.push(format!("$0..${}", self.step_results.len() - 1));
        }
        let mut alias_keys: Vec<&String> = self.aliases.keys().collect();
        alias_keys.sort();
        for k in alias_keys {
            roots.push(format!("${k}"));
        }
        let mut var_keys: Vec<&String> = self.vars.keys().collect();
        var_keys.sort();
        for k in var_keys {
            roots.push(format!("$vars.{k}"));
        }
        roots
    }

    fn resolve_root(&self, root: &str) -> Option<Value> {
        if root == "prev" {
            return self.step_results.last().cloned();
        }
        if root == "vars" {
            return Some(Value::Object(self.vars.clone()));
        }
        if root.chars().all(|c| c.is_ascii_digit()) {
            if let Ok(idx) = root.parse::<usize>() {
                return self.step_results.get(idx).cloned();
            }
        }
        if let Some(val) = self.aliases.get(root) {
            return Some(val.clone());
        }
        self.vars.get(root).cloned()
    }
}

/// Path segment parsed from a `$ref` expression.
#[derive(Debug, Clone)]
enum PathSeg {
    Key(String),
    Index(isize),
    Filter {
        key: String,
        expected: String,
        all: bool,
    },
    Wildcard,
}

fn validate_alias_name(alias: &str, idx: usize) -> Result<(), ServerError> {
    if alias.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Operation at index {idx} has empty 'as' alias"
        )));
    }
    if alias == "prev" || alias == "vars" {
        return Err(ServerError::InvalidArgument(format!(
            "Operation at index {idx} cannot use reserved alias '{alias}' in 'as'"
        )));
    }
    let mut chars = alias.chars();
    let first_ok = chars
        .next()
        .is_some_and(|c| c.is_ascii_alphabetic() || c == '_');
    let rest_ok = chars.all(|c| c.is_ascii_alphanumeric() || c == '_');
    if !first_ok || !rest_ok {
        return Err(ServerError::InvalidArgument(format!(
            "Operation at index {idx} has invalid 'as' alias '{alias}': expected [A-Za-z_][A-Za-z0-9_]*"
        )));
    }
    Ok(())
}

/// Parses a `$root.field[0][role=top]` expression (without leading `$`).
fn parse_ref_expr(expr: &str) -> Result<(String, Vec<PathSeg>), String> {
    let bytes = expr.as_bytes();
    if bytes.is_empty() {
        return Err("empty reference".to_string());
    }
    let mut pos = 0;
    while pos < bytes.len() {
        let ch = bytes[pos] as char;
        if ch.is_ascii_alphanumeric() || ch == '_' {
            pos += 1;
        } else {
            break;
        }
    }
    if pos == 0 {
        return Err(format!("invalid root in '${expr}'"));
    }
    let root = expr[..pos].to_string();
    let mut segs = Vec::new();

    while pos < bytes.len() {
        match bytes[pos] as char {
            '.' => {
                pos += 1;
                let start = pos;
                while pos < bytes.len() {
                    let ch = bytes[pos] as char;
                    if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
                        pos += 1;
                    } else {
                        break;
                    }
                }
                if pos == start {
                    return Err(format!("expected property name after '.' in '${expr}'"));
                }
                let key = &expr[start..pos];
                if let Ok(idx) = key.parse::<isize>() {
                    segs.push(PathSeg::Index(idx));
                } else {
                    segs.push(PathSeg::Key(key.to_string()));
                }
            }
            '[' => {
                pos += 1;
                let close_rel = expr[pos..]
                    .find(']')
                    .ok_or_else(|| format!("unclosed '[' in '${expr}'"))?;
                let inner = expr[pos..pos + close_rel].trim();
                pos += close_rel + 1;

                let mut all_matches = false;
                if pos < bytes.len() && bytes[pos] as char == '*' {
                    all_matches = true;
                    pos += 1;
                }

                if inner == "*" {
                    segs.push(PathSeg::Wildcard);
                } else if let Some(eq_idx) = inner.find('=') {
                    let key = inner[..eq_idx].trim();
                    let raw_val = inner[eq_idx + 1..].trim();
                    if key.is_empty() || raw_val.is_empty() {
                        return Err(format!("invalid filter '[{inner}]' in '${expr}'"));
                    }
                    let unquoted = if (raw_val.starts_with('\'') && raw_val.ends_with('\'') && raw_val.len() >= 2)
                        || (raw_val.starts_with('"') && raw_val.ends_with('"') && raw_val.len() >= 2)
                    {
                        &raw_val[1..raw_val.len() - 1]
                    } else {
                        raw_val
                    };
                    segs.push(PathSeg::Filter {
                        key: key.to_string(),
                        expected: unquoted.to_string(),
                        all: all_matches,
                    });
                } else if let Ok(idx) = inner.parse::<isize>() {
                    if all_matches {
                        return Err(format!("unexpected '*' after index '[{inner}]' in '${expr}'"));
                    }
                    segs.push(PathSeg::Index(idx));
                } else {
                    return Err(format!("invalid bracket segment '[{inner}]' in '${expr}'"));
                }
            }
            other => {
                return Err(format!("unexpected character '{other}' in '${expr}'"));
            }
        }
    }

    Ok((root, segs))
}

fn value_matches_filter(val: &Value, expected: &str) -> bool {
    match val {
        Value::String(s) => s == expected,
        Value::Bool(b) => (expected == "true" && *b) || (expected == "false" && !*b),
        Value::Null => expected == "null",
        Value::Number(n) => {
            if n.to_string() == expected {
                return true;
            }
            match (n.as_f64(), expected.parse::<f64>()) {
                (Some(a), Ok(b)) => (a - b).abs() <= 1e-9,
                _ => false,
            }
        }
        _ => false,
    }
}

fn apply_segment(current: &Value, seg: &PathSeg, expr: &str) -> Result<(Value, bool), String> {
    match seg {
        PathSeg::Key(k) => match current {
            Value::Object(map) => map
                .get(k)
                .cloned()
                .map(|v| (v, false))
                .ok_or_else(|| format!("missing key '.{k}' while evaluating '${expr}'")),
            _ => Err(format!(
                "cannot access key '.{k}' on non-object value while evaluating '${expr}'"
            )),
        },
        PathSeg::Index(idx) => match current {
            Value::Array(arr) => {
                let len = arr.len() as isize;
                let resolved_idx = if *idx < 0 { len + *idx } else { *idx };
                if resolved_idx < 0 || resolved_idx >= len {
                    return Err(format!(
                        "array index {idx} out of bounds (len={len}) while evaluating '${expr}'"
                    ));
                }
                Ok((arr[resolved_idx as usize].clone(), false))
            }
            _ => Err(format!(
                "cannot index [{idx}] on non-array value while evaluating '${expr}'"
            )),
        },
        PathSeg::Wildcard => match current {
            Value::Array(arr) => Ok((Value::Array(arr.clone()), true)),
            _ => Err(format!(
                "cannot apply [*] wildcard on non-array value while evaluating '${expr}'"
            )),
        },
        PathSeg::Filter { key, expected, all } => match current {
            Value::Array(arr) => {
                let matches: Vec<Value> = arr
                    .iter()
                    .filter(|item| {
                        item.as_object()
                            .and_then(|m| m.get(key))
                            .is_some_and(|v| value_matches_filter(v, expected))
                    })
                    .cloned()
                    .collect();
                if *all {
                    Ok((Value::Array(matches), true))
                } else {
                    matches
                        .into_iter()
                        .next()
                        .map(|v| (v, false))
                        .ok_or_else(|| {
                            format!(
                                "no element matched '[{key}={expected}]' while evaluating '${expr}'"
                            )
                        })
                }
            }
            _ => Err(format!(
                "cannot filter '[{key}={expected}]' on non-array value while evaluating '${expr}'"
            )),
        },
    }
}

fn eval_ref_expr(expr: &str, ctx: &BatchContext) -> Result<Value, String> {
    let (root, segs) = parse_ref_expr(expr)?;
    let mut current = ctx.resolve_root(&root).ok_or_else(|| {
        let avail = ctx.available_roots();
        let avail_hint = if avail.is_empty() {
            "none yet".to_string()
        } else {
            avail.join(", ")
        };
        format!("unknown reference root '${root}' in '${expr}' (available: {avail_hint})")
    })?;

    let mut mapped_array = false;
    for seg in &segs {
        if mapped_array {
            match seg {
                PathSeg::Wildcard => continue,
                PathSeg::Filter { .. } => {
                    let (next, still_mapped) = apply_segment(&current, seg, expr)?;
                    current = next;
                    mapped_array = still_mapped;
                }
                _ => {
                    let arr = current
                        .as_array()
                        .ok_or_else(|| format!("expected array during projection in '${expr}'"))?;
                    let mut projected = Vec::with_capacity(arr.len());
                    for elem in arr {
                        let (next, _) = apply_segment(elem, seg, expr)?;
                        projected.push(next);
                    }
                    current = Value::Array(projected);
                }
            }
        } else {
            let (next, now_mapped) = apply_segment(&current, seg, expr)?;
            current = next;
            mapped_array = now_mapped;
        }
    }

    Ok(current)
}

fn format_scalar_for_interpolation(val: &Value, expr: &str) -> Result<String, String> {
    match val {
        Value::String(s) => Ok(s.clone()),
        Value::Number(n) => Ok(n.to_string()),
        Value::Bool(b) => Ok(b.to_string()),
        Value::Null => Ok("null".to_string()),
        Value::Array(_) | Value::Object(_) => Err(format!(
            "cannot interpolate non-scalar value '${{{expr}}}' into string"
        )),
    }
}

/// Resolves `$ref` expressions and `${...}` interpolations in a parameter string.
fn resolve_string(s: &str, ctx: &BatchContext) -> Result<Value, String> {
    if let Some(rest) = s.strip_prefix("$$") {
        // Escaped literal `$...`
        return Ok(Value::String(format!("${rest}")));
    }

    // Standalone `$root...` expression preserving exact JSON type.
    if let Some(expr) = s.strip_prefix('$') {
        let starts_like_ref = expr
            .chars()
            .next()
            .is_some_and(|c| c.is_ascii_alphanumeric() || c == '_');
        if starts_like_ref {
            return eval_ref_expr(expr, ctx);
        }
    }

    if !s.contains("${") {
        return Ok(Value::String(s.to_string()));
    }

    // Inline `${...}` string interpolation (supports `$${...}` escape).
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(idx) = rest.find("${") {
        if idx > 0 && rest.as_bytes()[idx - 1] == b'$' {
            out.push_str(&rest[..idx - 1]);
            out.push_str("${");
            rest = &rest[idx + 2..];
            continue;
        }
        out.push_str(&rest[..idx]);
        let after_open = &rest[idx + 2..];
        let close = after_open
            .find('}')
            .ok_or_else(|| format!("unclosed '${{' interpolation in '{s}'"))?;
        let expr = after_open[..close].trim();
        let val = eval_ref_expr(expr, ctx)?;
        out.push_str(&format_scalar_for_interpolation(&val, expr)?);
        rest = &after_open[close + 1..];
    }
    out.push_str(rest);
    Ok(Value::String(out))
}

fn resolve_params_recursive(val: &Value, ctx: &BatchContext) -> Result<Value, String> {
    match val {
        Value::String(s) => resolve_string(s, ctx),
        Value::Array(arr) => {
            let mut out = Vec::with_capacity(arr.len());
            for item in arr {
                out.push(resolve_params_recursive(item, ctx)?);
            }
            Ok(Value::Array(out))
        }
        Value::Object(map) => {
            let mut out = Map::with_capacity(map.len());
            for (k, v) in map {
                out.insert(k.clone(), resolve_params_recursive(v, ctx)?);
            }
            Ok(Value::Object(out))
        }
        other => Ok(other.clone()),
    }
}

/// Collects part IDs mentioned in resolved step parameters or step result for `post_check`.
fn collect_touched_parts(val: &Value, out: &mut BTreeSet<String>) {
    let Some(obj) = val.as_object() else {
        return;
    };
    for key in ["part_id", "target_part_id", "new_part_id"] {
        if let Some(id) = obj.get(key).and_then(|v| v.as_str()) {
            let trimmed = id.trim();
            if !trimmed.is_empty() && trimmed != "ground" && trimmed != "world" {
                out.insert(trimmed.to_string());
            }
        }
    }
    if let Some(arr) = obj.get("part_ids").and_then(|v| v.as_array()) {
        for item in arr {
            if let Some(id) = item.as_str() {
                let trimmed = id.trim();
                if !trimmed.is_empty() && trimmed != "ground" && trimmed != "world" {
                    out.insert(trimmed.to_string());
                }
            }
        }
    }
}

/// Produces a compact token-efficient summary of a step's JSON result.
fn summarize_step_result(
    step_idx: usize,
    tool_name: &str,
    alias: Option<&str>,
    res: &Value,
    had_image: bool,
) -> Value {
    let mut summary = Map::new();
    summary.insert("step".to_string(), json!(step_idx));
    summary.insert("tool".to_string(), json!(tool_name));
    if let Some(a) = alias {
        summary.insert("as".to_string(), json!(a));
    }

    if let Some(obj) = res.as_object() {
        const KEEP_KEYS: &[&str] = &[
            "success",
            "status",
            "part_id",
            "part_ids",
            "name",
            "material",
            "feature_id",
            "joint_id",
            "joint_type",
            "action",
            "revision",
            "volume",
            "mass",
            "mass_kg",
            "surface_area",
            "bounding_box",
            "center_of_mass",
            "is_valid_solid",
            "fea_ready",
            "genus",
            "min_safety_factor",
            "safety_factor",
            "verdict",
            "fea_case",
            "part_revision",
            "max_von_mises_mpa",
            "max_displacement_mm",
            "overall_status",
            "passed",
            "failed",
            "faces_count",
            "vertices_count",
            "distance",
            "has_interference",
            "dof",
            "filepath",
            "output_path",
            "message",
            "length_unit",
        ];
        for key in KEEP_KEYS {
            if let Some(v) = obj.get(*key) {
                summary.insert((*key).to_string(), v.clone());
            }
        }
        if let Some(faces) = obj.get("faces").and_then(|v| v.as_array()) {
            let compact_faces: Vec<Value> = faces
                .iter()
                .map(|f| {
                    json!({
                        "id": f.get("id"),
                        "name": f.get("name"),
                        "role": f.get("role"),
                        "kind": f.get("kind"),
                    })
                })
                .collect();
            summary.insert("faces".to_string(), Value::Array(compact_faces));
        }
        if let Some(warnings) = obj.get("warnings").and_then(|v| v.as_array()) {
            summary.insert("warnings_count".to_string(), json!(warnings.len()));
            if !warnings.is_empty() {
                summary.insert("warnings".to_string(), Value::Array(warnings.clone()));
            }
        }
        if let Some(errors) = obj.get("errors").and_then(|v| v.as_array()) {
            if !errors.is_empty() {
                summary.insert("errors".to_string(), Value::Array(errors.clone()));
            }
        }
    } else {
        summary.insert("value".to_string(), res.clone());
    }

    if had_image {
        summary.insert("image_attached".to_string(), json!(true));
    }

    Value::Object(summary)
}

fn strip_inline_image_base64(mut val: Value) -> Value {
    if let Some(obj) = val.as_object_mut() {
        if obj.contains_key("image_base64") {
            obj.remove("image_base64");
            obj.insert("image_attached".to_string(), json!(true));
        }
    }
    val
}

fn resolve_post_check_parts(
    post_check: &Map<String, Value>,
    touched_parts: &BTreeSet<String>,
    state: &EngineState,
) -> Result<Vec<String>, ServerError> {
    if let Some(explicit) = post_check.get("part_ids") {
        let arr = explicit.as_array().ok_or_else(|| {
            ServerError::InvalidArgument("Invalid 'post_check.part_ids': expected array of strings".to_string())
        })?;
        let mut out = Vec::with_capacity(arr.len());
        for (i, item) in arr.iter().enumerate() {
            let pid = item.as_str().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Invalid 'post_check.part_ids[{i}]': expected string"
                ))
            })?;
            out.push(pid.to_string());
        }
        return Ok(out);
    }

    let existing_touched: Vec<String> = touched_parts
        .iter()
        .filter(|id| state.parts.contains_key(id.as_str()))
        .cloned()
        .collect();
    if !existing_touched.is_empty() {
        return Ok(existing_touched);
    }

    let mut all_parts: Vec<String> = state.parts.keys().cloned().collect();
    all_parts.sort();
    Ok(all_parts)
}

fn run_post_check(
    post_check_val: &Value,
    touched_parts: &BTreeSet<String>,
    state: &mut EngineState,
    images: &mut Vec<String>,
    ctx: &BatchContext,
) -> Result<Value, ServerError> {
    let resolved_pc = resolve_params_recursive(post_check_val, ctx).map_err(|msg| {
        ServerError::InvalidArgument(format!("Invalid reference in 'post_check': {msg}"))
    })?;
    let pc_obj = resolved_pc.as_object().ok_or_else(|| {
        ServerError::InvalidArgument("Invalid 'post_check': expected JSON object".to_string())
    })?;

    let target_parts = resolve_post_check_parts(pc_obj, touched_parts, state)?;
    let mut pc_out = Map::new();

    if pc_obj
        .get("validate_mesh")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        let mut val_map = Map::new();
        for pid in &target_parts {
            let vres = super::cad::validate_mesh_tool(&json!({ "part_id": pid }), state)?;
            val_map.insert(
                pid.clone(),
                json!({
                    "status": vres.get("status"),
                    "is_valid_solid": vres.get("is_valid_solid"),
                    "fea_ready": vres.get("fea_ready"),
                    "genus": vres.get("euler_genus").or_else(|| vres.get("genus")),
                    "warnings": vres.get("warnings"),
                    "errors": vres.get("errors"),
                }),
            );
        }
        pc_out.insert("validation".to_string(), Value::Object(val_map));
    }

    if let Some(qg) = pc_obj.get("query_geometry") {
        let qg_opts = match qg {
            Value::Bool(true) => Some(json!({})),
            Value::Bool(false) | Value::Null => None,
            Value::Object(_) => Some(qg.clone()),
            _ => {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'post_check.query_geometry': expected boolean or filter object"
                        .to_string(),
                ));
            }
        };
        if let Some(opts) = qg_opts {
            let mut geom_map = Map::new();
            for pid in &target_parts {
                let mut qargs = opts.as_object().cloned().unwrap_or_default();
                qargs.insert("part_id".to_string(), json!(pid));
                let gres = super::cad::query_part_geometry(&Value::Object(qargs), state)?;
                let faces_compact: Vec<Value> = gres
                    .get("faces")
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .map(|f| {
                                json!({
                                    "id": f.get("id"),
                                    "name": f.get("name"),
                                    "role": f.get("role"),
                                    "kind": f.get("kind"),
                                    "centroid": f.get("centroid"),
                                    "normal_or_axis": f.get("normal_or_axis"),
                                })
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                geom_map.insert(
                    pid.clone(),
                    json!({
                        "bounding_box": gres.get("bounding_box"),
                        "volume": gres.get("volume"),
                        "mass_kg": gres.get("mass_kg"),
                        "revision": gres.get("revision"),
                        "faces_count": gres.get("faces_count"),
                        "faces": faces_compact,
                    }),
                );
            }
            pc_out.insert("geometry".to_string(), Value::Object(geom_map));
        }
    }

    if pc_obj
        .get("check_requirements")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        let req_res = super::requirements::check_requirements(&json!({}), state)?;
        pc_out.insert("requirements".to_string(), req_res);
    }

    if pc_obj
        .get("scene_summary")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
    {
        let summary_res = super::metrics::get_scene_summary(&json!({}), state)?;
        pc_out.insert("scene_summary".to_string(), summary_res);
    }

    if let Some(cv) = pc_obj.get("capture_viewport") {
        let cv_args_opt = match cv {
            Value::Bool(true) => {
                let mut obj = Map::new();
                obj.insert("layout".to_string(), json!("multiview_2x2"));
                if target_parts.len() == 1 {
                    obj.insert("part_id".to_string(), json!(target_parts[0]));
                }
                Some(Value::Object(obj))
            }
            Value::Bool(false) | Value::Null => None,
            Value::Object(map) => {
                let mut obj = map.clone();
                if !obj.contains_key("part_id") && target_parts.len() == 1 {
                    obj.insert("part_id".to_string(), json!(target_parts[0]));
                }
                Some(Value::Object(obj))
            }
            _ => {
                return Err(ServerError::InvalidArgument(
                    "Invalid 'post_check.capture_viewport': expected boolean or options object"
                        .to_string(),
                ));
            }
        };
        if let Some(cv_args) = cv_args_opt {
            let mut vres = super::render::capture_viewport(&cv_args, state)?;
            if let Some(b64) = vres.get("image_base64").and_then(|v| v.as_str()) {
                if !b64.is_empty() {
                    images.push(b64.to_string());
                }
            }
            vres = strip_inline_image_base64(vres);
            pc_out.insert("viewport".to_string(), vres);
        }
    }

    Ok(Value::Object(pc_out))
}

/// Core batch pipeline executor returning the JSON payload and any rendered base64 PNGs.
pub fn execute_batch_with_images(
    args: &Value,
    state: &mut EngineState,
) -> Result<(Value, Vec<String>), ServerError> {
    let operations = args
        .get("operations")
        .and_then(|v| v.as_array())
        .ok_or_else(|| {
            ServerError::InvalidArgument("Missing required array 'operations'".to_string())
        })?;

    let response_mode = ResponseMode::parse(args.get("response_mode"))?;

    let mut ctx = BatchContext::default();
    if let Some(vars_val) = args.get("vars") {
        if !vars_val.is_null() {
            let vars_map = vars_val.as_object().ok_or_else(|| {
                ServerError::InvalidArgument("Invalid 'vars': expected JSON object".to_string())
            })?;
            ctx.vars = vars_map.clone();
        }
    }

    let prev_snapshot = state.capture_snapshot();

    let mut raw_results = Vec::with_capacity(operations.len());
    let mut step_meta: Vec<(String, Option<String>, bool)> = Vec::with_capacity(operations.len());
    let mut touched_parts: BTreeSet<String> = BTreeSet::new();
    let mut images: Vec<String> = Vec::new();

    for (idx, op) in operations.iter().enumerate() {
        let tool_name = match op
            .get("tool")
            .or_else(|| op.get("name"))
            .and_then(|v| v.as_str())
        {
            Some(name) => name,
            None => {
                state.restore_snapshot(prev_snapshot);
                return Err(ServerError::InvalidArgument(format!(
                    "Operation at index {idx} missing 'tool' field"
                )));
            }
        };

        if tool_name == "batch_cad_operations" {
            state.restore_snapshot(prev_snapshot);
            return Err(ServerError::InvalidParameter(format!(
                "Nested 'batch_cad_operations' is not permitted (at index {idx})"
            )));
        }

        let alias = match op.get("as") {
            Some(v) if !v.is_null() => {
                let s = v.as_str().ok_or_else(|| {
                    state.restore_snapshot(prev_snapshot.clone());
                    ServerError::InvalidArgument(format!(
                        "Operation at index {idx} has non-string 'as' alias"
                    ))
                })?;
                if let Err(err) = validate_alias_name(s, idx) {
                    state.restore_snapshot(prev_snapshot);
                    return Err(err);
                }
                Some(s.to_string())
            }
            _ => None,
        };

        let empty_params = json!({});
        let raw_params = op
            .get("params")
            .or_else(|| op.get("args"))
            .unwrap_or(&empty_params);

        let resolved_params = match resolve_params_recursive(raw_params, &ctx) {
            Ok(p) => p,
            Err(msg) => {
                state.restore_snapshot(prev_snapshot);
                return Err(ServerError::InvalidArgument(format!(
                    "Batch operation at index {idx} ('{tool_name}') reference error: {msg}"
                )));
            }
        };

        collect_touched_parts(&resolved_params, &mut touched_parts);

        match super::dispatch_tool(tool_name, &resolved_params, state) {
            Ok(call_result) => {
                let mut had_image = false;
                for item in &call_result.content {
                    if let ToolContent::Image { data, .. } = item {
                        if !data.is_empty() {
                            images.push(data.clone());
                            had_image = true;
                        }
                    }
                }

                let val = if let Some(ToolContent::Text { text }) = call_result.content.first() {
                    serde_json::from_str::<Value>(text).unwrap_or_else(|_| json!(text))
                } else {
                    serde_json::to_value(&call_result).unwrap_or(json!({}))
                };

                collect_touched_parts(&val, &mut touched_parts);
                if let Some(ref alias_name) = alias {
                    ctx.aliases.insert(alias_name.clone(), val.clone());
                }
                ctx.step_results.push(val.clone());
                raw_results.push(val);
                step_meta.push((tool_name.to_string(), alias, had_image));
            }
            Err(err) => {
                state.restore_snapshot(prev_snapshot);
                return Err(ServerError::InvalidArgument(format!(
                    "Batch operation at index {idx} ('{tool_name}') failed: {err}"
                )));
            }
        }
    }

    let post_check_out = match args.get("post_check") {
        Some(pc_val) if !pc_val.is_null() => {
            match run_post_check(pc_val, &touched_parts, state, &mut images, &ctx) {
                Ok(out) => Some(out),
                Err(err) => {
                    state.restore_snapshot(prev_snapshot);
                    return Err(err);
                }
            }
        }
        _ => None,
    };

    let unit = state.length_unit;
    let mut resp = Map::new();
    resp.insert("success".to_string(), json!(true));
    resp.insert("count".to_string(), json!(operations.len()));
    resp.insert("completed_steps".to_string(), json!(operations.len()));

    match response_mode {
        ResponseMode::Full => {
            resp.insert("results".to_string(), Value::Array(raw_results));
        }
        ResponseMode::Summary => {
            let summaries: Vec<Value> = raw_results
                .iter()
                .enumerate()
                .map(|(i, val)| {
                    let (tool_name, alias, had_image) = &step_meta[i];
                    summarize_step_result(i, tool_name, alias.as_deref(), val, *had_image)
                })
                .collect();
            resp.insert("response_mode".to_string(), json!("summary"));
            resp.insert("results".to_string(), Value::Array(summaries));
        }
        ResponseMode::LastOnly => {
            let last = raw_results
                .pop()
                .map(strip_inline_image_base64)
                .unwrap_or(Value::Null);
            resp.insert("response_mode".to_string(), json!("last_only"));
            resp.insert("last_result".to_string(), last);
        }
    }

    if let Some(pc) = post_check_out {
        resp.insert("post_check".to_string(), pc);
    }

    resp.insert("length_unit".to_string(), json!(unit.as_str()));
    resp.insert("units".to_string(), unit.units_metadata());

    let mut resp_val = Value::Object(resp);
    super::requirements::attach_auto_check_if_enabled(state, None, &mut resp_val);
    Ok((resp_val, images))
}

/// Executes `batch_cad_operations` and packs both JSON text and any captured PNG images into `ToolCallResult`.
pub fn batch_cad_operations_tool(
    args: &Value,
    state: &mut EngineState,
) -> Result<ToolCallResult, ServerError> {
    let (resp, images) = execute_batch_with_images(args, state)?;
    let text = serde_json::to_string_pretty(&resp).map_err(ServerError::Json)?;
    let mut content = vec![ToolContent::Text { text }];
    for b64 in images {
        content.push(ToolContent::Image {
            data: b64,
            mime_type: "image/png".to_string(),
        });
    }
    Ok(ToolCallResult {
        content,
        is_error: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_ref_resolution_paths_filters_and_interpolation() {
        let mut ctx = BatchContext::default();
        ctx.vars.insert("thickness".to_string(), json!(22.5));
        ctx.step_results.push(json!({
            "part_id": "bracket",
            "bounding_box": { "min": [-50.0, -10.0, -10.0], "max": [50.0, 10.0, 10.0] },
            "faces": [
                { "id": 1, "name": "cap_bottom", "role": "cap_bottom", "kind": "plane" },
                { "id": 2, "name": "cap_top", "role": "cap_top", "kind": "plane" },
                { "id": 3, "name": "hole_wall:feat_1", "role": "hole_wall:feat_1", "kind": "cylinder" }
            ]
        }));
        ctx.aliases.insert("g".to_string(), ctx.step_results[0].clone());

        assert_eq!(eval_ref_expr("prev.part_id", &ctx).unwrap(), json!("bracket"));
        assert_eq!(eval_ref_expr("0.part_id", &ctx).unwrap(), json!("bracket"));
        assert_eq!(eval_ref_expr("thickness", &ctx).unwrap(), json!(22.5));
        assert_eq!(eval_ref_expr("vars.thickness", &ctx).unwrap(), json!(22.5));
        assert_eq!(eval_ref_expr("g.bounding_box.max[2]", &ctx).unwrap(), json!(10.0));
        assert_eq!(eval_ref_expr("g.bounding_box.min[-1]", &ctx).unwrap(), json!(-10.0));
        assert_eq!(eval_ref_expr("g.faces[role=cap_top].id", &ctx).unwrap(), json!(2));
        assert_eq!(eval_ref_expr("g.faces[kind=plane]*.id", &ctx).unwrap(), json!([1, 2]));

        let resolved_tpl = resolve_params_recursive(
            &json!({
                "part_id": "${g.part_id}_v2",
                "pos": [0.0, 0.0, "$g.bounding_box.max[2]"],
                "literal_dollar": "$$not_a_var"
            }),
            &ctx,
        )
        .unwrap();
        assert_eq!(resolved_tpl["part_id"], json!("bracket_v2"));
        assert_eq!(resolved_tpl["pos"], json!([0.0, 0.0, 10.0]));
        assert_eq!(resolved_tpl["literal_dollar"], json!("$not_a_var"));
    }
}
