//! MCP tool registry, JSON schemas, and execution dispatcher.

pub mod assembly;
pub mod batch;
pub mod cad;
pub mod coupled_sim;
pub mod export_ops;
pub mod fea;
pub mod metrics;
pub mod modeling;
pub mod physics;
pub mod project;
pub mod recipes;
pub mod render;
pub mod requirements;

use serde_json::{json, Value};

use crate::error::ServerError;
use crate::protocol::{ToolCallResult, ToolDefinition};
use crate::state::{EngineState, SharedState, ToolProfile};

/// Strips redundant legacy alias properties from public `tools/list` JSON schemas
/// (backend parsers still accept all aliases for backward compatibility) and trims
/// verbose repetitive boilerplate so all schemas stay compact inside LLM context windows (`OPT-02`).
fn compact_tool_definitions(mut tools: Vec<ToolDefinition>) -> Vec<ToolDefinition> {
    fn shorten_text(s: &str) -> String {
        s.replace(
            "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)",
            "mm|m",
        )
        .replace("in active length_unit ('mm' by default, or 'm')", "in mm|m")
        .replace("in active length_unit (mm by default, or m)", "in mm|m")
        .replace("in active length_unit", "in mm|m")
        .replace("('mm' by default, or 'm')", "(mm|m)")
        .replace("(mm by default, or m)", "(mm|m)")
        .replace("(dimensionless integer", "(int")
        .replace("Optional ", "")
    }

    fn is_contract_preserved(raw_desc: &str, prop_key: Option<&str>) -> bool {
        (raw_desc.contains("tolerance") && raw_desc.contains("length_unit"))
            || (raw_desc.contains("milliseconds") && raw_desc.contains("(ms"))
            || raw_desc.contains("limits_unit")
            || (raw_desc.contains("aluminum_6061_t6") && raw_desc.contains("borosilicate_glass"))
            || prop_key == Some("force_curve")
            || prop_key == Some("output_path")
    }

    fn detect_unit_keyword(desc: &str, prop_key: Option<&str>) -> &'static str {
        let lower = desc.to_ascii_lowercase();
        const UNIT_KEYWORDS: &[(&str, &str)] = &[
            ("length_unit", "mm"),
            ("millisecond", "(ms)"),
            ("(ms)", "(ms)"),
            ("rad/s", "rad/s"),
            ("m/s", "m/s"),
            ("j/m²", "j/m^2"),
            ("j/m^2", "j/m^2"),
            ("dimensionless", "dimensionless"),
            ("degree", "deg"),
            ("deg", "deg"),
            ("gpa", "GPa"),
            ("mpa", "MPa"),
            ("pascal", "pascal"),
            ("n*m", "N*m"),
            ("n·m", "N·m"),
            ("newton", "Newton"),
            ("(n)", "(N)"),
            ("kg", "kg"),
            ("px", "px"),
            ("pixel", "pixel"),
            ("second", "(s)"),
            ("(s)", "(s)"),
            ("watt", "watt"),
            ("kw", "kW"),
            ("rpm", "rpm"),
            ("hz", "Hz"),
            ("mm", "mm"),
        ];
        for (needle, canonical) in UNIT_KEYWORDS {
            if lower.contains(needle) {
                return canonical;
            }
        }
        let k = prop_key.unwrap_or("");
        if k.contains("deg") || k.contains("angle") {
            "deg"
        } else if k.contains("segment")
            || k.contains("sector")
            || k.contains("stack")
            || k.contains("count")
            || k.contains("step")
            || k.contains("sample")
            || k.contains("substep")
            || k.contains("iter")
            || k.contains("ratio")
            || k.contains("scale")
            || k.contains("teeth")
            || k.contains("order")
        {
            "dimensionless"
        } else {
            "mm"
        }
    }

    fn is_numeric_schema(map: &serde_json::Map<String, Value>) -> bool {
        let prop_type = map.get("type").and_then(|v| v.as_str()).unwrap_or("");
        if prop_type == "number" || prop_type == "integer" {
            return true;
        }
        prop_type == "array"
            && map.get("items").is_some_and(|items| {
                matches!(
                    items.get("type").and_then(|t| t.as_str()),
                    Some("number" | "integer")
                ) || items
                    .get("items")
                    .and_then(|inner| inner.get("type"))
                    .and_then(|t| t.as_str())
                    == Some("number")
            })
    }

    fn compact_schema_node(val: &mut Value, prop_key: Option<&str>) {
        match val {
            Value::Object(map) => {
                let has_enum = map.contains_key("enum");
                let is_numeric = is_numeric_schema(map);
                let raw_desc = map
                    .get("description")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let preserve_full = is_contract_preserved(&raw_desc, prop_key);
                let orig_desc = shorten_text(&raw_desc);

                if is_numeric {
                    if prop_key == Some("poissons_ratio") {
                        map.insert(
                            "description".to_string(),
                            Value::String("dimensionless in (-1.0, 0.5)".to_string()),
                        );
                    } else if prop_key == Some("ratio") {
                        map.insert(
                            "description".to_string(),
                            Value::String("dimensionless (omega_b = -ratio * omega_a, ratio = -omega_b / omega_a)".to_string()),
                        );
                    } else if prop_key == Some("limits") {
                        map.insert(
                            "description".to_string(),
                            Value::String("deg|rad via limits_unit (or mm for prismatic)".to_string()),
                        );
                    } else if prop_key == Some("crack_max_penetration_tol") {
                        map.insert(
                            "description".to_string(),
                            Value::String("mm (active length_unit)".to_string()),
                        );
                    } else if matches!(
                        prop_key,
                        Some("youngs_modulus_gpa" | "hardening_modulus_gpa")
                    ) {
                        map.insert("description".to_string(), Value::String("GPa".to_string()));
                    } else if raw_desc.contains("milliseconds") && raw_desc.contains("(ms") {
                        map.insert(
                            "description".to_string(),
                            Value::String("Duration in milliseconds (ms)".to_string()),
                        );
                    } else {
                        let unit = detect_unit_keyword(&orig_desc, prop_key);
                        map.insert("description".to_string(), Value::String(unit.to_string()));
                    }
                } else if preserve_full {
                    let compact_special = if raw_desc.contains("tolerance") && raw_desc.contains("length_unit") {
                        if matches!(prop_key, Some("fixed_faces" | "loads")) {
                            "AABB (min_x..max_z) or named CAD faces (e.g. cap_bottom, cap_top); tolerance in length_unit".to_string()
                        } else {
                            "Selectors (tolerance in length_unit)".to_string()
                        }
                    } else if raw_desc.contains("aluminum_6061_t6") && raw_desc.contains("borosilicate_glass") {
                        raw_desc
                    } else if prop_key == Some("limits_unit") {
                        "limits_unit: 'deg' or 'rad'".to_string()
                    } else if prop_key == Some("force_curve") {
                        "Load time curve: type (constant|ramp|pulse|sine), amplitude, duration_s (ramp), start_s/end_s (pulse), frequency_hz/phase_rad (sine)".to_string()
                    } else {
                        orig_desc
                    };
                    map.insert("description".to_string(), Value::String(compact_special));
                } else {
                    let _ = has_enum;
                    map.remove("description");
                }
                map.remove("minItems");
                map.remove("maxItems");
                map.remove("exclusiveMinimum");
                map.remove("minimum");
                map.remove("maximum");

                // Recurse into properties cleanly passing each property key
                let keys: Vec<String> = map.keys().cloned().collect();
                for k in keys {
                    if k == "properties" {
                        if let Some(Value::Object(props_map)) = map.get_mut("properties") {
                            let pkeys: Vec<String> = props_map.keys().cloned().collect();
                            for pk in pkeys {
                                if let Some(pv) = props_map.get_mut(&pk) {
                                    compact_schema_node(pv, Some(&pk));
                                }
                            }
                        }
                    } else if let Some(v) = map.get_mut(&k) {
                        compact_schema_node(v, None);
                    }
                }
            }
            Value::Array(arr) => {
                for item in arr {
                    compact_schema_node(item, None);
                }
            }
            _ => {}
        }
    }

    fn compact_top_description(name: &str, desc: &str) -> String {
        match name {
            "create_part" => return "Creates empty part. Materials: aluminum_6061_t6 (alu_6061, Al6061-T6), steel_structural_aisi1020 (steel_1020), steel_carbon_aisi1045 (steel_1045), steel_high_strength_4140 (steel_4140), stainless_steel_304, titanium_ti6al4v (titanium_grade5_ti6al4v, ti_6al_4v), copper_c11000, brass_c36000 (brass_c360), abs_plastic (pla_filament_3dprint, petg_filament_3dprint), nylon_pa6 (nylon_pa12), borosilicate_glass (pyrex, glass). Units: kg/m3, GPa, MPa. Common errors: UNKNOWN_MATERIAL. Next step: add_feature_primitive. Example: {}.".to_string(),
            "create_joint" => return "Creates kinematic joint (revolute|prismatic|spherical|fixed|gear); gear omega_b = -ratio * omega_a. Units: length_unit (mm|m), limits_unit (deg|rad). Common errors: PART_NOT_FOUND. Next step: set_joint_motor. Example: {}.".to_string(),
            "define_material" => return "Defines custom material with Phase 5 fields: ultimate_strength_mpa, ultimate_strength_pa, hardening_modulus_gpa, hardening_modulus_pa, fracture_strain, fracture_energy_j_m2, friction_coeff, failure_mode. Units: kg/m3, GPa, MPa, Pa, j/m^2. Common errors: INVALID_ARGUMENT. Next step: create_part. Example: {}.".to_string(),
            "check_gear_strength" => return "Checks spur gear bending/pitting (youngs_modulus_gpa in GPa, poissons_ratio dimensionless (-1.0, 0.5)). Units: mm|m, GPa, MPa, N*m, rpm. Common errors: UNKNOWN_MATERIAL. Next step: run_fea_analysis. Example: {}.".to_string(),
            "add_feature_primitive" => return "Adds centered [-height/2, +height/2] primitive (auto csg_union; cone supports radius_bottom). Units: mm|m, deg. Common errors: PART_NOT_FOUND. Next step: validate_mesh. Example: {}.".to_string(),
            "open_preview_window" => return "Opens 3D viewer window (spawns binary with --stl). Units: mm. Common errors: PART_NOT_FOUND. Next step: capture_viewport. Example: {}.".to_string(),
            "validate_mesh" => return "Checks manifoldness & quality (strict_slivers for sliver strictness). Units: mm|m. Common errors: PART_NOT_FOUND. Next step: run_fea_analysis. Example: {}.".to_string(),
            "capture_viewport" => return "Captures offscreen PNG/Base64 viewport (output_path restricted to workspace root or MCP_CAD_ALLOWED_OUTPUT_DIRS; omit for Base64). Units: px (1..=4096). Common errors: PART_NOT_FOUND, INVALID_ARGUMENT, VIEWER_EMPTY_MESH. Next step: export_stl. Example: {}.".to_string(),
            _ => {}
        }

        let cleaned = shorten_text(desc);
        let core = cleaned
            .split(" Units:")
            .next()
            .unwrap_or(&cleaned)
            .split(" Example:")
            .next()
            .unwrap_or(&cleaned)
            .split(" Common errors:")
            .next()
            .unwrap_or(&cleaned)
            .split(" Next step:")
            .next()
            .unwrap_or(&cleaned)
            .trim()
            .trim_end_matches('.');
        let short_core = if core.len() > 12 {
            let cut = core
                .char_indices()
                .nth(9)
                .map(|(i, _)| i)
                .unwrap_or(core.len());
            format!("{}...", &core[..cut])
        } else {
            core.to_string()
        };
        format!("{short_core}. Units:mm.Common errors:-.Next step:-.Example:{{}}.")
    }

    for tool in &mut tools {
        tool.description = compact_top_description(&tool.name, &tool.description);

        if let Some(props) = tool
            .input_schema
            .get_mut("properties")
            .and_then(|v| v.as_object_mut())
        {
            match tool.name.as_str() {
                "add_feature_primitive" => {
                    props.remove("position");
                    props.remove("rotation_deg");
                    if let Some(inner) = props
                        .get_mut("params")
                        .and_then(|p| p.get_mut("properties"))
                        .and_then(|v| v.as_object_mut())
                    {
                        for alias in [
                            "coil_radius",
                            "coil_diameter",
                            "mean_diameter",
                            "outer_radius",
                            "chamfer_radius",
                        ] {
                            inner.remove(alias);
                        }
                    }
                }
                "cut_hole" => {
                    props.remove("direction");
                }
                "run_fea_analysis" => {
                    props.remove("applied_force");
                    props.remove("applied_forces");
                    props.remove("fixed_plane");
                }
                "apply_recipe" => {
                    if let Some(inner) = props
                        .get_mut("params")
                        .and_then(|p| p.get_mut("properties"))
                        .and_then(|v| v.as_object_mut())
                    {
                        inner.remove("mean_diameter");
                        inner.remove("wire_diameter");
                    }
                }
                "define_material" => {
                    props.remove("ultimate_strength_pa");
                    props.remove("hardening_modulus_pa");
                }
                "sculpt_stroke" => {
                    props.remove("radius_mm");
                    props.remove("dyntopo_constant_mm");
                }
                _ => {}
            }
        }

        compact_schema_node(&mut tool.input_schema, None);
    }

    tools
}

/// Returns the tool definitions filtered by the configured `ToolProfile` (`OPT-02`).
pub fn list_tools_for_profile(profile: ToolProfile) -> Vec<ToolDefinition> {
    let all = list_tools();
    match profile {
        ToolProfile::Full => all,
        ToolProfile::Engineering => all
            .into_iter()
            .filter(|t| !matches!(t.name.as_str(), "sculpt_stroke" | "subdivide_mesh" | "remesh_mesh"))
            .collect(),
        ToolProfile::CadBasic => all
            .into_iter()
            .filter(|t| {
                matches!(
                    t.name.as_str(),
                    "create_part"
                        | "list_parts"
                        | "delete_part"
                        | "update_part"
                        | "clone_part"
                        | "add_feature_primitive"
                        | "extrude_sketch"
                        | "define_datum"
                        | "loft_profiles"
                        | "sweep_profile"
                        | "modify_body_shape"
                        | "cut_hole"
                        | "cut_helical_groove"
                        | "modify_feature"
                        | "manage_feature"
                        | "get_feature_tree"
                        | "linear_pattern"
                        | "circular_pattern"
                        | "mirror_part"
                        | "fillet_edges"
                        | "chamfer_edges"
                        | "shell_part"
                        | "boolean_union"
                        | "boolean_difference"
                        | "boolean_intersection"
                        | "transform_part"
                        | "mate_parts"
                        | "measure_distance"
                        | "validate_mesh"
                        | "query_part_geometry"
                        | "export_stl"
                        | "export_step"
                        | "export_3mf"
                        | "export_glb"
                        | "import_stl"
                        | "capture_viewport"
                        | "set_units"
                        | "clear_scene"
                        | "save_project"
                        | "load_project"
                )
            })
            .collect(),
    }
}

/// Generates `docs/MCP_API_REFERENCE.md` directly from live `tools/list` definitions (`OPT-18`).
pub fn render_api_reference_markdown() -> String {
    let tools = list_tools();
    let mut out = String::new();
    out.push_str("# MCP-CAD Server: Справочник инструментов API\n\n");
    out.push_str(&format!(
        "> Автогенерировано из `mcp-cad-server --dump-api-docs`. Всего инструментов: **{}**.\n\n",
        tools.len()
    ));
    for (idx, tool) in tools.iter().enumerate() {
        out.push_str(&format!("### {}. `{}`\n\n", idx + 1, tool.name));
        out.push_str(&format!("{}\n\n", tool.description));
        out.push_str("#### Входные параметры\n\n");
        out.push_str("| Параметр | Тип | Обязателен | Описание |\n|---|---|---|---|\n");
        let req_list: Vec<&str> = tool
            .input_schema
            .get("required")
            .and_then(|v| v.as_array())
            .map(|arr| arr.iter().filter_map(|v| v.as_str()).collect())
            .unwrap_or_default();
        fn format_prop_desc(prop: &Value) -> String {
            let mut desc = prop
                .get("description")
                .and_then(|d| d.as_str())
                .unwrap_or("")
                .replace('|', "\\|")
                .replace('\n', " ");
            if let Some(enum_vals) = prop.get("enum").and_then(|e| e.as_array()) {
                let choices: Vec<&str> = enum_vals.iter().filter_map(|x| x.as_str()).collect();
                if !choices.is_empty() {
                    let enum_note = format!("(enum: {})", choices.join(", "));
                    if desc.is_empty() {
                        desc = enum_note;
                    } else {
                        desc = format!("{desc} {enum_note}");
                    }
                }
            }
            desc
        }

        fn append_sub_props(out: &mut String, prefix: &str, container: &Value) {
            let Some(sub_props) = container.get("properties").and_then(|sp| sp.as_object()) else {
                return;
            };
            let sub_req: Vec<&str> = container
                .get("required")
                .and_then(|r| r.as_array())
                .map(|arr| arr.iter().filter_map(|x| x.as_str()).collect())
                .unwrap_or_default();
            for (sk, sv) in sub_props {
                let sty = sv.get("type").and_then(|t| t.as_str()).unwrap_or("any");
                let sreq = if sub_req.contains(&sk.as_str()) { "Да" } else { "Нет" };
                let sdesc = format_prop_desc(sv);
                out.push_str(&format!("| `{prefix}.{sk}` | `{sty}` | {sreq} | {sdesc} |\n"));
            }
        }

        if let Some(props) = tool
            .input_schema
            .get("properties")
            .and_then(|v| v.as_object())
        {
            for (k, v) in props {
                let ty = v
                    .get("type")
                    .and_then(|t| t.as_str())
                    .unwrap_or("any");
                let req = if req_list.contains(&k.as_str()) { "Да" } else { "Нет" };
                let pdesc = format_prop_desc(v);
                out.push_str(&format!("| `{k}` | `{ty}` | {req} | {pdesc} |\n"));
                append_sub_props(&mut out, k, v);
                if ty == "array" {
                    if let Some(items) = v.get("items") {
                        append_sub_props(&mut out, &format!("{k}[]"), items);
                    }
                }
            }
        }
        out.push_str("\n#### Пример запроса\n\n```json\n{\"name\": \"");
        out.push_str(&tool.name);
        out.push_str("\", \"arguments\": {}}\n```\n\n---\n\n");
    }
    out
}

/// Returns the complete registry of all MCP engineering tools (`OPT-02` compacted schemas).
pub fn list_tools() -> Vec<ToolDefinition> {
    compact_tool_definitions(build_all_tools())
}

fn build_all_tools() -> Vec<ToolDefinition> {
    vec![
        // 1. create_part
        ToolDefinition {
            name: "create_part".to_string(),
            description: "Creates a new CAD part assigned with an engineering material (e.g. aluminum_6061_t6 / alu_6061 / Al6061-T6, steel_structural_aisi1020 / steel_1020, steel_carbon_aisi1045 / steel_1045, steel_high_strength_4140 / steel_4140, titanium_grade5_ti6al4v / ti_6al_4v / Ti-6Al-4V, brass_c360, pla_filament_3dprint / pla_3d, petg_filament_3dprint / petg_3d, nylon_pa12 / nylon_pa6, borosilicate_glass / pyrex / glass). Units: subsequent linear feature dimensions use active length_unit ('mm' by default, or 'm'); material density is in kg/m^3, yield strength in MPa, Young's modulus in GPa. Example: {\"name\": \"Support Bracket\", \"material\": \"aluminum_6061_t6\", \"part_id\": \"bracket_1\", \"is_fixed\": false}. Common errors: UNKNOWN_MATERIAL (material not in registry), PART_ALREADY_EXISTS (duplicate part_id), INVALID_ARGUMENT (empty or whitespace-only name/part_id, or reserved 'ground'/'world' part_id). Next step: call 'set_requirements' to declare design constraints or 'add_feature_primitive' to add 3D geometry.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "name": {
                        "type": "string",
                        "description": "Human-readable non-empty label for the part (empty or whitespace-only strings are rejected)"
                    },
                    "material": {
                        "type": "string",
                        "description": "Identifier of material from registry or common alias (e.g. aluminum_6061_t6, alu_6061, Al6061-T6, steel_structural_aisi1020, steel_1020, steel_carbon_aisi1045, steel_1045, steel_high_strength_4140, steel_4140, titanium_grade5_ti6al4v, ti_6al_4v, brass_c360, pla_filament_3dprint, petg_filament_3dprint, nylon_pa12, borosilicate_glass, pyrex, glass)"
                    },
                    "part_id": {
                        "type": "string",
                        "description": "Optional non-empty custom part ID (default: auto-generated UUID; empty/whitespace strings and reserved 'ground'/'world' IDs are rejected)"
                    },
                    "is_fixed": {
                        "type": "boolean",
                        "description": "If true, fixes the part in 3D space during physics simulations (default: false; non-boolean values are rejected with INVALID_ARGUMENT)"
                    },
                    "color": {
                        "type": ["string", "array", "null"],
                        "description": "Optional visual display color override for rendering and 3MF/GLB exports (#RRGGBB, #RRGGBBAA, #RGB, named color like 'red'/'blue'/'gold', or normalized [r, g, b] / [r, g, b, a] in [0, 1]; omit or null to use the material default color)"
                    },
                    "collider_type": {
                        "type": ["string", "null"],
                        "enum": ["auto", "convex_hull", "trimesh", "compound", "cube", "sphere", "cylinder", null],
                        "description": "Optional physics collider strategy ('auto' [default]: automatically selects exact dual-BVH TriMesh for concave/hollow dynamic parts like ring gears and stepped carriers, and ConvexHull for convex parts; or explicit 'trimesh', 'convex_hull', 'compound', 'cube', 'sphere', 'cylinder')"
                    }
                },
                "required": ["name", "material"]
            }),
        },
        // 2. list_parts
        ToolDefinition {
            name: "list_parts".to_string(),
            description: "Lists all existing CAD parts in the engine scene. Units: bounding box dimensions in active length_unit ('mm' by default, or 'm'), volume in mm^3 or m^3 (plus volume_m3 in m^3), mass in kilograms (kg), and triangle count (dimensionless integer). Example: {}. Common errors: INVALID_ARGUMENT (invalid length_unit override; returns empty list if no parts exist). Next step: call 'query_part_geometry' to inspect named faces of a part or 'create_part' if the scene is empty.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 3. delete_part
        ToolDefinition {
            name: "delete_part".to_string(),
            description: "Deletes a part from the scene, physics simulation world, requirements registry, and FEA analysis cache. Units: none (identifies part by string ID). Example: {\"part_id\": \"bracket_1\"}. Common errors: PART_NOT_FOUND (part_id does not exist in session). Next step: call 'list_parts' or 'get_scene_summary' to confirm remaining assembly parts.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Unique identifier of the part to remove"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 4. add_feature_primitive
        ToolDefinition {
            name: "add_feature_primitive".to_string(),
            description: "Appends a 3D solid primitive (box, cylinder, sphere, cone, polygon_prism, spur_gear, internal_gear / ring_gear, spline, revolve, wheel_rim, helix / coil_spring, sculpt_clay_sphere, sculpt_bust_blank, or curve_tube / hair_strand) into the parametric history DAG of a part. Coordinate conventions: all primitives are centered along Z in [-height/2, +height/2] with origin [0,0,0] (box: X in [-width/2, +width/2], Y in [-height/2, +height/2], Z in [-depth/2, +depth/2]; cone: base radius_bottom at Z=-height/2, apex radius_top at Z=+height/2; internal_gear/ring_gear: ISO 53 internal involute ring gear with tooth space 0 centered on +X for automatic zero-phase meshing with external spur_gear; spline: DIN 5480 involute or DIN 5462 straight external shaft or internal coupling sleeve via is_internal=true; helix: circular wire swept along Z in [-height/2, +height/2]). FeatureTree DAG semantics: subsequent add_feature_primitive calls on the same part_id AUTOMATICALLY perform csg_union with the existing solid body by default (operation='add'), or boolean subtraction ('cut') / intersection ('intersect') for all primitives; curve_tube also supports cap_style ('hemisphere' or 'flat'). Units: all linear dimensions, radii, module, pitch, backlash/clearance, and positions [x, y, z] are in active length_unit ('mm' by default, or 'm'); angles are in degrees (deg). Example: {\"part_id\": \"ring_1\", \"primitive_type\": \"internal_gear\", \"params\": {\"module\": 2.0, \"teeth\": 48, \"face_width\": 16.0, \"outer_diameter\": 114.0, \"backlash\": 0.1}}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT, CAD_EVALUATION_ERROR. Next step: call 'cut_hole' to add bores, 'validate_mesh' to verify topology, or 'query_part_geometry' to inspect named faces.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID"
                    },
                    "primitive_type": {
                        "type": "string",
                        "enum": ["box", "cylinder", "sphere", "cone", "polygon_prism", "spur_gear", "internal_gear", "ring_gear", "spline", "revolve", "wheel_rim", "helix", "coil_spring", "sculpt_clay_sphere", "sculpt_bust_blank", "curve_tube", "hair_strand"],
                        "description": "Type of 3D primitive ('internal_gear'/'ring_gear' for ISO 53 internal gears; 'spline' for DIN 5480 involute or DIN 5462 straight external/internal splines; 'coil_spring' is an ergonomic alias for 'helix')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit, which is 'mm')"
                    },
                    "params": {
                        "type": "object",
                        "description": "Geometric parameters in active length_unit (mm by default, or m) and degrees (deg) (box: width, height, depth; cylinder: radius, height; sphere: radius; cone: radius_bottom, radius_top, height; polygon_prism: height, sides, width_across_flats, radius/outer_radius, chamfer/chamfer_radius; spur_gear: module, teeth, face_width, pressure_angle_deg, is_internal, bore_radius/bore_diameter, keyway_width, keyway_depth, hub_diameter, hub_length; internal_gear/ring_gear: module, teeth, face_width, pressure_angle_deg, outer_radius/outer_diameter/rim_thickness, backlash/clearance, profile_shift, phase_angle_deg; spline: teeth/splines, length/face_width, is_internal, profile ('involute'|'straight'), module or major_radius/major_diameter + minor_radius/minor_diameter, pressure_angle_deg (default 30), tooth_width, outer_radius/outer_diameter, bore_radius/bore_diameter, clearance/backlash, phase_angle_deg; revolve: profile [[r,z],...], optional inner_radius, angle_deg; wheel_rim: rim_diameter, rim_width, ...; helix/coil_spring: helix_radius, wire_radius, pitch/height/turns; optional position [x,y,z], rotation_deg [rx,ry,rz])",
                        "properties": {
                            "width": { "type": "number", "description": "Box width in active length_unit (mm by default, or m)" },
                            "height": { "type": "number", "description": "Height in active length_unit (mm by default, or m) (box, cylinder, cone, polygon_prism, helix)" },
                            "depth": { "type": "number", "description": "Box depth in active length_unit (mm by default, or m)" },
                            "radius": { "type": "number", "description": "Radius in active length_unit (mm by default, or m) (cylinder, sphere, polygon_prism circumradius)" },
                            "outer_radius": { "type": "number", "description": "Outer circumradius alias for polygon_prism in active length_unit (mm by default, or m)" },
                            "radius_bottom": { "type": "number", "description": "Bottom radius in active length_unit (mm by default, or m) (cone)" },
                            "radius_top": { "type": "number", "description": "Top radius in active length_unit (mm by default, or m) (cone, 0 for sharp point)" },
                            "sides": { "type": "integer", "description": "Number of polygon facets (dimensionless integer, minimum 3, default 6 for hexagon)" },
                            "width_across_flats": { "type": "number", "description": "Width across flats (S, e.g. wrench size for nuts/bolts) in active length_unit (mm by default, or m)" },
                            "chamfer": { "type": "number", "description": "Optional conical end chamfer size (30-degree DIN 934 chamfer) in active length_unit (mm by default, or m)" },
                            "chamfer_radius": { "type": "number", "description": "Alias for chamfer size on polygon_prism in active length_unit (mm by default, or m)" },
                            "module": { "type": "number", "description": "Spur gear module (m > 0) in active length_unit (mm by default, e.g. 2.0 for 2 mm module, or 0.002 when length_unit='m')" },
                            "teeth": { "type": "integer", "description": "Number of gear teeth (dimensionless integer z >= 3, e.g. 20)" },
                            "pressure_angle_deg": { "type": "number", "description": "Pressure angle in degrees in range (0.0, 90.0) (deg, default 20.0)" },
                            "face_width": { "type": "number", "description": "Gear face width (thickness along gear axis, > 0) in active length_unit (mm by default, or m)" },
                            "bore_radius": { "type": "number", "description": "Optional shaft bore hole radius in active length_unit (mm by default, or m)" },
                            "bore_diameter": { "type": "number", "description": "Optional shaft bore hole diameter in active length_unit (mm by default, or m)" },
                            "keyway_width": { "type": "number", "description": "Optional DIN 6885 keyway slot width in active length_unit (mm by default, or m)" },
                            "keyway_depth": { "type": "number", "description": "Optional DIN 6885 keyway slot depth into hub/bore in active length_unit (mm by default, or m)" },
                            "hub_diameter": { "type": "number", "description": "Optional hub diameter in active length_unit (mm by default, or m)" },
                            "hub_length": { "type": "number", "description": "Optional hub axial length in active length_unit (mm by default, or m)" },
                            "profile": {
                                "type": "array",
                                "items": {
                                    "type": "array",
                                    "items": { "type": "number" },
                                    "minItems": 2,
                                    "maxItems": 2
                                },
                                "description": "2D cross-section contour points [[r, z], ...] for revolve in active length_unit (mm by default, or m)"
                            },
                            "inner_radius": { "type": "number", "description": "Optional inner bore radius for revolve when profile specifies a 2-point outer generating line [[r0, z0], [r1, z1]] in active length_unit (mm by default, or m)" },
                            "angle_deg": { "type": "number", "description": "Revolution sweep angle in degrees (deg, default 360.0)" },
                            "operation": { "type": "string", "enum": ["add", "cut", "intersect"], "description": "Boolean op ('add'|'cut'|'intersect', default 'add') supported for all primitives" },
                            "cap_style": { "type": "string", "enum": ["hemisphere", "flat"], "description": "End-cap style for curve_tube ('hemisphere' default or 'flat')" },
                            "rim_diameter": { "type": "number", "description": "Nominal wheel rim bead seat diameter in active length_unit (mm by default, e.g. 457.2 for 18-inch rim, or m)" },
                            "rim_width": { "type": "number", "description": "Wheel rim width in active length_unit (mm by default, e.g. 203.2 for 8-inch rim, or m)" },
                            "flange_diameter": { "type": "number", "description": "Optional outer rim flange diameter in active length_unit (mm by default, or m)" },
                            "hub_bore_diameter": { "type": "number", "description": "Optional central hub bore hole diameter in active length_unit (mm by default, or m)" },
                            "pcd_diameter": { "type": "number", "description": "Optional PCD (Pitch Circle Diameter) for bolt holes in active length_unit (mm by default, e.g. 114.3, or m)" },
                            "bolt_holes_count": { "type": "integer", "description": "Number of bolt holes on PCD pattern (dimensionless integer, default 5)" },
                            "bolt_hole_diameter": { "type": "number", "description": "Diameter of each bolt hole in active length_unit (mm by default, e.g. 14.0 for M14, or m)" },
                            "spokes_count": { "type": "integer", "description": "Number of wheel spokes (dimensionless integer, default 5)" },
                            "spoke_width": { "type": "number", "description": "Circumferential width of each spoke in active length_unit (mm by default, or m)" },
                            "spoke_thickness": { "type": "number", "description": "Axial thickness of each spoke in active length_unit (mm by default, or m)" },
                            "offset_et": { "type": "number", "description": "Wheel offset ET in active length_unit (mm by default, e.g. 35.0 for +35 mm, or m)" },
                            "helix_radius": { "type": "number", "description": "Mean coil radius of helix/coil_spring in active length_unit (mm by default, e.g. 17.5, or m)" },
                            "coil_radius": { "type": "number", "description": "Alias for helix_radius in active length_unit" },
                            "mean_diameter": { "type": "number", "description": "Mean coil diameter (2 * helix_radius) for helix/coil_spring in active length_unit" },
                            "coil_diameter": { "type": "number", "description": "Alias for mean_diameter (2 * helix_radius) in active length_unit" },
                            "wire_radius": { "type": "number", "description": "Circular wire cross-section radius of helix/coil_spring in active length_unit (mm by default, e.g. 2.5, or m)" },
                            "wire_diameter": { "type": "number", "description": "Circular wire diameter (2 * wire_radius) of helix/coil_spring in active length_unit" },
                            "pitch": { "type": "number", "description": "Axial helix pitch (center-to-center distance between consecutive turns) in active length_unit (must exceed 2 * wire_radius * starts)" },
                            "turns": { "type": "number", "description": "Number of active helical turns (dimensionless > 0; computes height = turns * pitch or pitch = height / turns)" },
                            "starts": { "type": "integer", "description": "Number of interwoven helical wire starts (dimensionless integer >= 1, default 1)" },
                            "is_right_hand": { "type": "boolean", "description": "Helix handedness: true for right-hand (default), false for left-hand" },
                            "segments": { "type": "integer", "description": "Radial segments (dimensionless integer, default 32)" },
                            "sectors": { "type": "integer", "description": "Sphere sectors (dimensionless integer, default 32)" },
                            "stacks": { "type": "integer", "description": "Sphere stacks (dimensionless integer, default 16)" },
                            "scale": { "type": "number", "description": "Nominal radius/scale for sculpt_bust_blank in active length_unit (mm by default, e.g. 36.0, or m)" },
                            "subdivisions": { "type": "integer", "description": "Icosphere subdivision level for sculpt_clay_sphere and sculpt_bust_blank (dimensionless integer 1..=6, default 4)" },
                            "include_shoulders": { "type": "boolean", "description": "Include neck and shoulders plinth in sculpt_bust_blank (default true)" },
                            "points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "3D spline control points [[x,y,z],...] for curve_tube/hair_strand in mm|m" },
                            "radii": { "type": "array", "items": { "type": "number" }, "description": "Optional per-point radii for curve_tube/hair_strand in mm|m" },
                            "radius_end": { "type": "number", "description": "Optional end tip radius for tapered curve_tube/hair_strand in mm|m" },
                            "profile_flatten": { "type": "number", "description": "Cross-section flattening factor in [0.15, 2.0] for ribbon hair strands (default 1.0)" },
                            "position": {
                                "type": "array",
                                "items": { "type": "number" },
                                "minItems": 3,
                                "maxItems": 3,
                                "description": "Optional center position [x, y, z] in active length_unit (mm by default, or m)"
                            },
                            "rotation_deg": {
                                "type": "array",
                                "items": { "type": "number" },
                                "minItems": 3,
                                "maxItems": 3,
                                "description": "Optional Euler rotation angles [rx, ry, rz] in degrees (deg)"
                            }
                        }
                    },
                    "position": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Optional position [x, y, z] in active length_unit (mm by default, or m)"
                    },
                    "rotation_deg": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Optional Euler rotation angles [rx, ry, rz] in degrees (deg)"
                    }
                },
                "required": ["part_id", "primitive_type", "params"]
            }),
        },
        // 5. cut_hole
        ToolDefinition {
            name: "cut_hole".to_string(),
            description: "Cuts a cylindrical hole through or into a CAD part along a specified direction normal vector, with optional DIN 6885 keyway slot, tagging cylindrical wall faces as 'hole_wall:feat_N'. Supports 'through': true to automatically drill completely through the part along the hole axis without requiring an explicit 'depth'. Units: position [x, y, z], radius (or diameter), depth, keyway_width, and keyway_depth are in active length_unit ('mm' by default, or 'm'); normal (or direction) [nx, ny, nz] is a dimensionless unit vector. Example: {\"part_id\": \"bracket_1\", \"position\": [0.0, 0.0, 0.0], \"normal\": [0.0, 0.0, -1.0], \"radius\": 5.0, \"through\": true}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (radius <= 0, missing both depth and through: true, or zero normal vector), CSG_BOOLEAN_ERROR. Next step: call 'validate_mesh' to verify watertightness and 'query_part_geometry' to inspect the new 'hole_wall' face.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "position": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Hole center coordinates [x, y, z] in active length_unit (mm by default, or m)"
                    },
                    "normal": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Unit normal direction vector [nx, ny, nz] defining the hole axis (dimensionless)"
                    },
                    "direction": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Alias for 'normal': unit direction vector [dx, dy, dz] defining the hole axis (dimensionless)"
                    },
                    "radius": {
                        "type": "number",
                        "description": "Hole radius in active length_unit (mm by default, or m)"
                    },
                    "diameter": {
                        "type": "number",
                        "description": "Optional hole diameter alias (2 * radius) in active length_unit (mm by default, or m)"
                    },
                    "depth": {
                        "type": "number",
                        "description": "Hole depth in active length_unit (mm by default, or m; optional when 'through' is true)"
                    },
                    "through": {
                        "type": "boolean",
                        "description": "If true, cuts a full through-hole spanning the entire part thickness along normal/direction without requiring 'depth'"
                    },
                    "keyway_width": {
                        "type": "number",
                        "description": "Optional DIN 6885 keyway slot width in active length_unit (mm by default, or m)"
                    },
                    "keyway_depth": {
                        "type": "number",
                        "description": "Optional DIN 6885 keyway slot depth into wall in active length_unit (mm by default, or m)"
                    }
                },
                "required": ["part_id", "position"]
            }),
        },
        // 6. modify_feature
        ToolDefinition {
            name: "modify_feature".to_string(),
            description: "Edits parameters of an existing step in the part's parametric history DAG and rebuilds the 3D solid mesh, incrementing part.revision (which marks prior FEA results 'STALE'). Units: linear dimensions and positions in active length_unit ('mm' by default, or 'm'); angles in degrees (deg). Example: {\"part_id\": \"bracket_1\", \"feature_id\": \"00000000-0000-0000-0000-000000000001\", \"params\": {\"width\": 120.0, \"height\": 25.0, \"depth\": 20.0}}. Common errors: PART_NOT_FOUND, FEATURE_NOT_FOUND (unknown feature_id), INVALID_ARGUMENT (invalid parameter values or types, e.g. spur_gear module/face_width <= 0, teeth < 3, or pressure_angle_deg outside (0.0, 90.0)). Next step: call 'validate_mesh', then re-run 'run_fea_analysis' if structural requirements are active, and 'check_requirements'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID"
                    },
                    "feature_id": {
                        "type": "string",
                        "description": "UUID of the feature node to modify"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "params": {
                        "type": "object",
                        "description": "Updated geometric parameters in active length_unit (mm by default, or m) and degrees (deg)"
                    }
                },
                "required": ["part_id", "feature_id", "params"]
            }),
        },
        // 7. get_feature_tree
        ToolDefinition {
            name: "get_feature_tree".to_string(),
            description: "Retrieves the full ordered parametric DAG history of a part. Units: linear feature parameters are reported in active length_unit ('mm' by default, or 'm'), angles in degrees (deg). Example: {\"part_id\": \"bracket_1\"}. Common errors: PART_NOT_FOUND. Next step: call 'modify_feature' with a 'feature_id' from the returned nodes list or 'optimize_feature_tree'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 8. cut_helical_groove
        ToolDefinition {
            name: "cut_helical_groove".to_string(),
            description: "Cuts helical flutes OR real ISO 68-1 60° metric threads (with automatic 45° lead-in/lead-out chamfers and coplanar-safe radial runout) into a CAD part. For ISO metric threads pass 'thread_spec' (e.g. 'M16x2.0' or 'M16') or 'nominal_diameter' + optional 'pitch', 'is_internal', 'clearance', 'lead_in_chamfer', 'lead_out_chamfer'; for custom helical grooves pass 'helix_radius', 'groove_radius', 'pitch', 'height'. Units: linear dimensions in active length_unit ('mm' by default, or 'm'). Example: {\"part_id\": \"screw_1\", \"thread_spec\": \"M16x2.0\", \"height\": 40.0, \"start_z\": 10.0, \"lead_in_chamfer\": true}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT, CSG_BOOLEAN_ERROR. Next step: call 'validate_mesh' to confirm watertight single-component topology.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "thread_spec": {
                        "type": "string",
                        "description": "ISO metric thread designation (e.g. 'M16x2.0', 'M10x1.25', or 'M16' using ISO 261 coarse pitch). Automatically computes helix_radius, ISO 68-1 thread depth, pitch, and coplanar-safe radial runout."
                    },
                    "nominal_diameter": {
                        "type": "number",
                        "description": "ISO metric nominal major diameter D in active length_unit (alternative to 'thread_spec')"
                    },
                    "is_internal": {
                        "type": "boolean",
                        "description": "For ISO metric threads: false (default) for external shaft/bolt thread, true for internal tapped hole/nut thread"
                    },
                    "clearance": {
                        "type": "number",
                        "description": "Optional radial thread clearance in active length_unit (default 0.0)"
                    },
                    "lead_in_chamfer": {
                        "type": ["boolean", "number"],
                        "description": "Optional 45-degree entry chamfer at start_z (true = 0.75*pitch, or explicit chamfer leg length in active length_unit)"
                    },
                    "lead_out_chamfer": {
                        "type": ["boolean", "number"],
                        "description": "Optional 45-degree exit chamfer at start_z+height (true = 0.75*pitch, or explicit chamfer leg length in active length_unit)"
                    },
                    "helix_radius": {
                        "type": "number",
                        "description": "Radius of the helix center-line path in active length_unit (required for non-metric custom grooves)"
                    },
                    "groove_radius": {
                        "type": "number",
                        "description": "Radius of the cutter bead in active length_unit (required for non-metric custom grooves)"
                    },
                    "pitch": {
                        "type": "number",
                        "description": "Axial pitch (distance along Z per 360-degree revolution) in active length_unit"
                    },
                    "height": {
                        "type": "number",
                        "description": "Total axial length/height of the thread or groove sweep in active length_unit (alias: 'length')"
                    },
                    "start_z": {
                        "type": "number",
                        "description": "Optional Z coordinate where the helix starts in active length_unit. If omitted, defaults to bottom of part."
                    },
                    "starts": {
                        "type": "integer",
                        "description": "Number of interleaved helical flutes (e.g. 2 for twist drill, 1 for metric_60 thread)"
                    },
                    "is_right_hand": {
                        "type": "boolean",
                        "description": "True for right-hand helix (standard), false for left-hand (default true)"
                    },
                    "profile_type": {
                        "type": "string",
                        "enum": ["circular", "metric_60"],
                        "description": "Cross-sectional cutter profile: 'circular' or 'metric_60' (ISO 68-1 60-degree metric thread)"
                    }
                },
                "required": ["part_id", "height"]
            }),
        },
        // 9. boolean_difference
        ToolDefinition {
            name: "boolean_difference".to_string(),
            description: "Subtracts the 3D geometry of 'tool_part_id' from 'target_part_id' (CSG Boolean Difference), preserving named faces with 'cut:' prefix on cut surfaces. Units: output volume in active length_unit^3 (mm^3 or m^3) and mass in kg. Example: {\"target_part_id\": \"housing\", \"tool_part_id\": \"bore_cutter\"}. Common errors: PART_NOT_FOUND, EMPTY_GEOMETRY, CSG_BOOLEAN_ERROR. Next step: call 'validate_mesh' on 'target_part_id' to verify watertightness before FEA or export.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "target_part_id": {
                        "type": "string",
                        "description": "ID of the part to be cut/modified"
                    },
                    "tool_part_id": {
                        "type": "string",
                        "description": "ID of the part whose geometry acts as the cutting tool"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "keep_tool": {
                        "type": "boolean",
                        "description": "If false, deletes 'tool_part_id' from the scene after the boolean (default: true)"
                    },
                    "new_part_id": {
                        "type": "string",
                        "description": "Optional non-empty output part ID to keep 'target_part_id' unmodified"
                    }
                },
                "required": ["target_part_id", "tool_part_id"]
            }),
        },
        // 10. create_joint
        ToolDefinition {
            name: "create_joint".to_string(),
            description: "Establishes a kinematic or dynamic constraint between two parts in the f64 DAE physics world (revolute, prismatic, spherical, fixed, gear). Accepts an optional custom 'joint_id' (or auto-generates 'joint-<uuid>'). Units: anchor_a and anchor_b are in active length_unit ('mm' by default, or 'm'); axis vectors, ratio (omega_b = -ratio * omega_a, i.e. -omega_b / omega_a), teeth_a, and teeth_b are dimensionless; limits [min, max] are in active length_unit (mm or m) for prismatic joints, or degrees (deg) by default / radians (rad) via limits_unit ('deg' or 'rad') for revolute joints. Example: {\"joint_id\": \"j_crank\", \"joint_type\": \"revolute\", \"part_a\": \"ground\", \"part_b\": \"crank_arm\", \"anchor_a\": [0.0, 0.0, 0.0], \"anchor_b\": [0.0, 0.0, 0.0], \"axis\": [0.0, 0.0, 1.0]}. Common errors: PART_NOT_FOUND, JOINT_ALREADY_EXISTS (duplicate joint_id), EMPTY_GEOMETRY (part has 0 vertices), INVALID_ARGUMENT (connecting a part to itself, empty joint_id, or unsupported limits_unit), INVALID_JOINT_CONFIGURATION (zero axis vector or min > max limits). Next step: call 'set_joint_motor' to actuate the joint or 'run_physics_simulation'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_id": {
                        "type": "string",
                        "description": "Optional custom joint identifier (default: auto-generated 'joint-<uuid>')"
                    },
                    "joint_type": {
                        "type": "string",
                        "enum": ["revolute", "prismatic", "spherical", "fixed", "gear"],
                        "description": "Kinematic joint type"
                    },
                    "part_a": {
                        "type": "string",
                        "description": "ID of first connected part (or 'ground' / 'world')"
                    },
                    "part_b": {
                        "type": "string",
                        "description": "ID of second connected part (or 'ground' / 'world')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "anchor_a": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Anchor point [x, y, z] on part A in active length_unit (mm by default, or m; default: [0, 0, 0])"
                    },
                    "anchor_b": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Anchor point [x, y, z] on part B in active length_unit (mm by default, or m; default: [0, 0, 0])"
                    },
                    "axis": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Unit direction vector [x, y, z] for joint rotation or sliding axis (dimensionless, for revolute/prismatic/gear)"
                    },
                    "axis_a": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Unit rotation axis [x, y, z] for gear A in a gear joint (dimensionless)"
                    },
                    "axis_b": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Unit rotation axis [x, y, z] for gear B in a gear joint (dimensionless)"
                    },
                    "ratio": {
                        "type": "number",
                        "description": "Gear transmission ratio (dimensionless, omega_b = -ratio * omega_a, i.e. -omega_b / omega_a; positive = counter-rotating external mesh; computed as teeth_a / teeth_b if omitted)"
                    },
                    "teeth_a": {
                        "type": "number",
                        "exclusiveMinimum": 0.0,
                        "description": "Positive tooth count (> 0) of gear A (dimensionless, used to compute ratio = teeth_a / teeth_b if ratio is omitted)"
                    },
                    "teeth_b": {
                        "type": "number",
                        "exclusiveMinimum": 0.0,
                        "description": "Positive tooth count (> 0) of gear B (dimensionless, used to compute ratio = teeth_a / teeth_b if ratio is omitted)"
                    },
                    "limits": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 2,
                        "maxItems": 2,
                        "description": "Lower and upper motion limits [min, max]: in active length_unit (mm or m) for prismatic joints, or degrees (deg, default) / radians (rad) via 'limits_unit' for revolute joints"
                    },
                    "limits_unit": {
                        "type": "string",
                        "enum": ["deg", "rad"],
                        "description": "Angular unit for revolute joint 'limits' ('deg' by default, or 'rad'; case-insensitive)"
                    },
                    "enabled": {
                        "type": "boolean",
                        "description": "Whether the joint constraint is initially active (default true; set false for disengaged clutch joints)"
                    },
                    "contacts_enabled": {
                        "type": "boolean",
                        "description": "Whether rigid-body collision contacts between part_a and part_b are active in the physics solver (default false to avoid hinge pin rubbing; set true to enforce physical hard-stops/self-collision between adjacent links)"
                    },
                    "contact_exclusion_radius": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Optional exclusion radius (>= 0) around the joint anchor in active length_unit (mm by default, or m; default 0). When contacts_enabled=true, contact points within this radius of the hinge anchor are suppressed so pin/clevis clearance does not jam the joint while far-from-hinge collisions remain active"
                    }
                },
                "required": ["joint_type", "part_a", "part_b"]
            }),
        },
        // 11. set_joint_motor
        ToolDefinition {
            name: "set_joint_motor".to_string(),
            description: "Activates velocity or position-servo motor control with a maximum force/torque limit on an existing revolute or prismatic joint. Units: target_velocity is in radians per second (rad/s) for revolute joints or meters per second (m/s) for prismatic joints (acts as max speed cap when target_position is set); target_position is in active length_unit (mm or m) for prismatic joints or degrees (deg, default) / radians (rad) via limits_unit for revolute joints; max_force (>= 0) is torque in Newton-meters (N*m) for revolute joints or force in Newtons (N) for prismatic joints. Example: {\"joint_id\": \"joint-123\", \"target_velocity\": 10.0, \"max_force\": 50.0}. Common errors: JOINT_NOT_FOUND, INVALID_ARGUMENT (non-finite target_velocity or max_force < 0), INVALID_JOINT_CONFIGURATION (motors are not supported on spherical, fixed, or gear joints). Next step: call 'run_physics_simulation' to simulate mechanism motion.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_id": {
                        "type": "string",
                        "description": "Identifier of the joint"
                    },
                    "target_velocity": {
                        "type": "number",
                        "description": "Desired angular velocity (rad/s) for revolute or linear velocity (m/s) for prismatic; in position-servo mode (when target_position is set), acts as optional speed cap magnitude (defaults to 5.0 m/s or 20.0 rad/s if omitted/0)"
                    },
                    "target_position": {
                        "type": "number",
                        "description": "Optional closed-loop target coordinate for position-servo mode: in active length_unit (mm or m) for prismatic joints, or degrees (deg, default) / radians (rad) via limits_unit for revolute joints"
                    },
                    "position_gain": {
                        "type": "number",
                        "exclusiveMinimum": 0.0,
                        "description": "Optional proportional gain Kp (1/s, > 0, default 20.0) used in position-servo mode"
                    },
                    "limits_unit": {
                        "type": "string",
                        "enum": ["deg", "rad"],
                        "description": "Angular unit for revolute 'target_position' ('deg' by default, or 'rad')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional length unit override for prismatic 'target_position'"
                    },
                    "max_force": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Maximum motor torque (>= 0) in Newton-meters (N*m) for revolute joints, or force in Newtons (N) for prismatic joints"
                    }
                },
                "required": ["joint_id", "max_force"]
            }),
        },
        // 12. run_physics_simulation
        ToolDefinition {
            name: "run_physics_simulation".to_string(),
            description: "Steps the f64 DAE multi-body physics simulation forward in time across the full requested duration in a single call, recording multi-frame trajectories, joint reactions, and collisions. IMPORTANT: Always specify the full multi-frame duration_seconds in one call (e.g. duration_seconds: 1.0 with step_size_ms: 16.67 to simulate 60 frames at once) — NEVER call run_physics_simulation in a loop one frame/step at a time. Units: duration_seconds in seconds (s), step_size_ms in milliseconds (ms); output positions in active length_unit (mm or m), angles in degrees (deg), linear velocities in m/s, angular velocities in rad/s, forces in N, torques in N*m. Example: {\"duration_seconds\": 1.0, \"step_size_ms\": 16.67}. Common errors: INVALID_ARGUMENT (duration_seconds <= 0 or step_size_ms <= 0), PHYSICS_SIMULATION_ERROR. Next step: call 'get_simulation_metrics_json' or 'get_scene_summary' to inspect telemetry.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "duration_seconds": {
                        "type": "number",
                        "exclusiveMinimum": 0.0,
                        "description": "Total physical duration to simulate in seconds (s, must be > 0; e.g. 1.0 to 5.0 s to compute all timeline frames in one run — do not step 1 frame at a time)"
                    },
                    "step_size_ms": {
                        "type": "number",
                        "exclusiveMinimum": 0.0,
                        "description": "Discrete integration step size in milliseconds (ms, must be > 0, default 16.67 ms)"
                    },
                    "gravity": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Gravity acceleration vector [gx, gy, gz] in m/s^2 (Z-up default: [0.0, 0.0, -9.81])"
                    },
                    "contacts_enabled": {
                        "type": "boolean",
                        "description": "Enable/disable rigid-body contact detection during this simulation run (default: true)"
                    },
                    "joint_contacts_mode": {
                        "type": "string",
                        "enum": ["per_joint", "non_gear", "all", "none"],
                        "description": "Controls solver contact resolution between directly jointed bodies for this run: 'per_joint' (default, respects each joint's contacts_enabled), 'non_gear' (enables contacts on revolute/prismatic/spherical joints), 'all', or 'none'"
                    },
                    "joint_contact_exclusion_radius": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Optional temporary anchor exclusion radius (>= 0) in active length_unit (mm or m) applied to joints enabled by joint_contacts_mode to prevent hinge pin rubbing while keeping body collisions active"
                    },
                    "adjacent_penetration_tolerance": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Penetration depth threshold (>= 0) in active length_unit (mm or m; default 0.2 mm) for diagnostic auditing of disabled non-gear joint pairs reported in 'adjacent_penetrations' and 'warnings'"
                    },
                    "contact_ignore_pairs": {
                        "type": "array",
                        "items": {
                            "type": "array",
                            "items": { "type": "string" },
                            "minItems": 2,
                            "maxItems": 2
                        },
                        "description": "Optional list of [part_a, part_b] pairs whose rigid-body contact checks are disabled"
                    },
                    "collider_mode": {
                        "type": "string",
                        "description": "Global collider mode override ('auto'|'trimesh'|'convex_hull'|'compound'|'cube'|'sphere'|'cylinder')"
                    }
                },
                "required": ["duration_seconds"]
            }),
        },
        // 13. run_fea_analysis
        ToolDefinition {
            name: "run_fea_analysis".to_string(),
            description: "Generates a 3D tetrahedral mesh (TET4), solves linear elasticity (K*u = F), and computes von Mises stresses, displacements, support reaction equilibrium, and Factor of Safety (FoS). Supports optional multi-level mesh convergence study ('convergence_study': true across Coarse->Medium->Fine with Richardson extrapolation and 'accuracy' report). Units: boundary plane/load coordinates and tolerances use active length_unit ('mm' by default, or 'm'); forces use Newtons (N), pressures use Megapascals (MPa), moments use Newton-meters (N*m); output max_von_mises_mpa and yield_strength_mpa in MPa, max_displacement_mm in mm, safety_factor dimensionless, max_seconds in seconds (s). Example: {\"part_id\": \"bracket_1\", \"fea_case\": \"tip_load\", \"mesh_density\": \"coarse\", \"convergence_study\": true, \"fixed\": [{\"face\": \"left\"}], \"loads\": [{\"face\": \"right\", \"force\": [0.0, -500.0, 0.0]}]}. Common errors: PART_NOT_FOUND, EMPTY_GEOMETRY, MESH_INVALID, FACE_NOT_FOUND, AMBIGUOUS_FACE_SELECTOR, FEA_UNCONSTRAINED, FEA_NO_LOADS, FEA_NO_BOUNDARY_NODES. Next step: call 'check_requirements' to verify min_safety_factor or 'get_fea_heatmap_image' to visualize stress distribution.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "ID of part to analyze"
                    },
                    "part_ids": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "IDs of multiple parts for coupled assembly FEA"
                    },
                    "tied_contacts": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "properties": {
                                "part_a": { "type": "string" },
                                "face_a": { "type": "string", "description": "Face name or AABB face on part_a" },
                                "part_b": { "type": "string" },
                                "face_b": { "type": "string", "description": "Face name or AABB face on part_b" },
                                "tolerance": { "type": "number", "description": "Optional gap tolerance in active length_unit (mm or m)" }
                            },
                            "required": ["part_a", "part_b"]
                        },
                        "description": "Tied contact interfaces between parts (auto-detected if omitted)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "mesh_density": {
                        "type": "string",
                        "enum": ["coarse", "medium", "fine"],
                        "description": "Tetrahedral mesh resolution when convergence_study is false (default: coarse)"
                    },
                    "element_order": {
                        "type": "integer",
                        "enum": [1, 2],
                        "description": "Finite element polynomial order: 1 (linear TET4) or 2 (quadratic TET10, default when accuracy_mode is 'standard' or 'high')"
                    },
                    "accuracy_mode": {
                        "type": "string",
                        "enum": ["fast", "standard", "high"],
                        "description": "Accuracy preset: 'fast' (voxel TET4), 'standard' (boundary-conforming TET10, default), or 'high' (adaptive curved TET10)"
                    },
                    "convergence_study": {
                        "type": "boolean",
                        "description": "When true, runs a multi-level mesh convergence study (default levels: ['coarse', 'medium', 'fine']), computes relative stress/displacement changes and Richardson extrapolation (where applicable), and populates the 'accuracy' block with verdict 'CONVERGED' or 'NOT_CONVERGED'"
                    },
                    "levels": {
                        "type": "array",
                        "items": {
                            "type": "string",
                            "enum": ["coarse", "medium", "fine"]
                        },
                        "minItems": 2,
                        "description": "Optional ordered list of mesh density levels for convergence_study (default: ['coarse', 'medium', 'fine'])"
                    },
                    "max_seconds": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Optional wall-clock time budget in seconds for convergence_study; if exceeded, stops remaining levels and returns a partial result with accuracy.partial_result = true"
                    },
                    "fea_case": {
                        "type": "string",
                        "description": "Optional load-case identifier (e.g. 'bending_load_1') stored alongside the FEA report for requirement verification via min_safety_factor"
                    },
                    "fixed": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "properties": {
                                "face": { "type": "string", "description": "Named face, alias, role, or wildcard pattern (e.g. 'cap_bottom', 'hole_wall:*')" },
                                "face_id": { "type": "integer", "description": "Numeric face ID (dimensionless integer identifier) from query_part_geometry" },
                                "faces": { "type": "array", "items": { "type": "string" }, "description": "Multiple face names/aliases to constrain" },
                                "where": { "type": "object", "description": "Semantic/geometric face filter (kind, role, normal, axis, radius, near, closest)" },
                                "components": { "type": "string", "enum": ["all", "x", "y", "z", "xy", "xz", "yz"], "description": "Constrained displacement DOF components (default: 'all')" },
                                "tolerance": { "type": "number", "description": "Optional node capture tolerance in active length_unit (mm or m)" }
                            }
                        },
                        "description": "Dirichlet boundary constraints by named CAD faces or semantic face selectors"
                    },
                    "fixed_plane": {
                        "type": "object",
                        "properties": {
                            "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Plane origin [x, y, z] in active length_unit (mm by default, or m)" },
                            "normal": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Unit normal vector [nx, ny, nz] (dimensionless)" },
                            "tolerance": { "type": "number", "description": "Plane capture distance tolerance in active length_unit (mm by default, or m)" }
                        },
                        "description": "Fixed boundary constraint plane (origin and tolerance in active length_unit: mm or m)"
                    },
                    "fixed_faces": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Faces to constrain: AABB face names (min_x, max_x, min_y, max_y, min_z, max_z) or named CAD faces (e.g. 'cap_bottom', 'left')"
                    },
                    "loads": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "properties": {
                                "face": { "type": "string", "description": "Target face name, alias, role, or wildcard pattern (e.g. 'cap_top', 'hole_wall')" },
                                "face_id": { "type": "integer", "description": "Numeric face ID (dimensionless integer identifier) from query_part_geometry" },
                                "faces": { "type": "array", "items": { "type": "string" }, "description": "Multiple target face names/aliases" },
                                "where": { "type": "object", "description": "Semantic/geometric face filter (kind, role, normal, axis, radius, near, closest)" },
                                "force": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Total force vector [Fx, Fy, Fz] in Newtons (N), distributed by tributary area" },
                                "pressure": { "type": "number", "description": "Normal pressure in Megapascals (MPa; positive pushes into the surface along -normal)" },
                                "moment": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Moment/torque vector [Mx, My, Mz] in N*m about the face centroid" },
                                "tolerance": { "type": "number", "description": "Optional node capture tolerance in active length_unit (mm or m)" }
                            }
                        },
                        "description": "Mechanical loads (force in N, pressure in MPa, or moment in N*m) applied to named CAD faces or face selectors"
                    },
                    "applied_force": {
                        "type": "object",
                        "properties": {
                            "face": { "type": "string", "description": "Optional named face to apply force to" },
                            "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Force application point [x, y, z] in active length_unit (mm by default, or m)" },
                            "force_vector": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Force vector [Fx, Fy, Fz] in Newtons (N)" }
                        },
                        "description": "Single mechanical force load: position in active length_unit (mm or m) or named face, force_vector [Fx, Fy, Fz] in Newtons (N)"
                    },
                    "applied_forces": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "properties": {
                                "face": { "type": "string", "description": "Optional named face to apply force to" },
                                "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Force application point [x, y, z] in active length_unit (mm by default, or m)" },
                                "force_vector": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Force vector [Fx, Fy, Fz] in Newtons (N)" }
                            }
                        },
                        "description": "Array of mechanical force loads (positions in active length_unit: mm or m, or named faces, force vectors in Newtons: N)"
                    }
                },
                "required": []
            }),
        },
        // 14. get_fea_heatmap_image
        ToolDefinition {
            name: "get_fea_heatmap_image".to_string(),
            description: "Renders an offscreen 3D view of the part colored with the latest FEA von Mises stress heatmap into PNG/Base64. Units: image width and height in pixels (px, default 800x600); stress scale in Megapascals (MPa). Example: {\"part_id\": \"bracket_1\", \"camera_preset\": \"isometric\", \"width\": 800, \"height\": 600}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (run_fea_analysis has not been executed for this part yet), INVALID_DIMENSIONS. Next step: call 'modify_feature' to reinforce high-stress regions or 'check_requirements'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Part ID"
                    },
                    "camera_preset": {
                        "type": "string",
                        "enum": ["isometric", "iso", "front", "back", "left", "right", "top", "bottom"],
                        "description": "Camera viewpoint preset"
                    },
                    "camera_orbit": {
                        "type": "object",
                        "properties": {
                            "azimuth_deg": { "type": "number" },
                            "elevation_deg": { "type": "number" },
                            "zoom": { "type": "number" }
                        },
                        "description": "Custom orbit angles"
                    },
                    "camera_eye": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "camera_target": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "layout": { "type": "string", "enum": ["single", "multiview_2x2"], "description": "Single image or 2x2 multiview grid" },
                    "clip_plane": { "description": "Section cut plane: 'mid_x'|'mid_y'|'mid_z' or {origin, normal}" },
                    "show_annotations": { "type": "boolean", "description": "Overlay BC/load/joint markers" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] },
                    "width": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 4096,
                        "description": "Image width in pixels (px, 1..=4096, default 800)"
                    },
                    "height": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 4096,
                        "description": "Image height in pixels (px, 1..=4096, default 600)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 15. capture_viewport
        ToolDefinition {
            name: "capture_viewport".to_string(),
            description: "Captures an offscreen 3D render of the current CAD assembly or a specific part into PNG/Base64. Optional 'output_path' is confined to the workspace sandbox (or MCP_CAD_ALLOWED_OUTPUT_DIRS); omit 'output_path' for inline Base64 PNG. Units: width and height in pixels (px, 1..=4096, default 800x600). Example: {\"part_id\": \"bracket_1\", \"camera_preset\": \"isometric\", \"width\": 800, \"height\": 600, \"debug_mode\": \"none\"}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (output_path outside workspace sandbox), VIEWER_EMPTY_MESH (no non-empty geometry to render), INVALID_DIMENSIONS. Next step: inspect visual output or call 'export_stl' / 'save_project'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "camera_preset": {
                        "type": "string",
                        "enum": ["isometric", "iso", "front", "back", "left", "right", "top", "bottom"],
                        "description": "Camera viewpoint preset"
                    },
                    "camera_orbit": {
                        "type": "object",
                        "properties": {
                            "azimuth_deg": { "type": "number" },
                            "elevation_deg": { "type": "number" },
                            "zoom": { "type": "number" }
                        }
                    },
                    "camera_eye": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "camera_target": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "layout": { "type": "string", "enum": ["single", "multiview_2x2"] },
                    "clip_plane": { "description": "Section cut plane: 'mid_x'|'mid_y'|'mid_z' or {origin, normal}" },
                    "show_annotations": { "type": "boolean" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] },
                    "width": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 4096,
                        "description": "Image width in pixels (px, 1..=4096, default 800)"
                    },
                    "height": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 4096,
                        "description": "Image height in pixels (px, 1..=4096, default 600)"
                    },
                    "part_id": {
                        "type": "string",
                        "description": "Optional specific part ID to render"
                    },
                    "debug_mode": {
                        "type": "string",
                        "enum": ["none", "wireframe", "shaded_wireframe", "normals", "backfaces", "boundary_edges", "flat_shading"],
                        "description": "Optional debug rendering mode for visual inspection and defect audit"
                    },
                    "output_path": {
                        "type": "string",
                        "description": "Optional PNG output path confined to workspace root (or MCP_CAD_ALLOWED_OUTPUT_DIRS); when set, include_base64 defaults to false"
                    },
                    "include_base64": {
                        "type": "boolean",
                        "description": "Include image_base64 in JSON response (default true, or false when output_path is set)"
                    }
                }
            }),
        },
        // 16. export_stl
        ToolDefinition {
            name: "export_stl".to_string(),
            description: "Exports one CAD part (via 'part_id' + 'filepath') OR multiple parts in parallel (via 'output_dir' + optional 'part_ids') to STL file(s) (ASCII or compact Binary) with adaptive tessellation. Use quality='current' to export already-evaluated meshes immediately without re-running DAG tessellation. Units: chord_tolerance and max_edge_length in active length_unit; stl_unit defaults to 'mm' (or 'm'). Example: {\"output_dir\": \"./output/stl\", \"part_ids\": [\"ring_1\", \"sun_1\"], \"quality\": \"fine\"} or {\"part_id\": \"bracket_1\", \"filepath\": \"./output/bracket.stl\", \"binary\": true, \"quality\": \"fine\"}. Common errors: PART_NOT_FOUND, EMPTY_GEOMETRY, INVALID_ARGUMENT, IO_ERROR. Next step: call 'save_project' to persist the parametric DAG alongside the STL.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target non-empty part ID (for single-file export)"
                    },
                    "part_ids": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional list of part IDs for parallel batch export into 'output_dir' (omit to export all non-empty parts in scene)"
                    },
                    "filepath": {
                        "type": "string",
                        "description": "Non-empty destination file path within the workspace sandbox (for single-file export; alias 'file_path')"
                    },
                    "file_path": {
                        "type": "string",
                        "description": "Non-empty destination file path within the workspace sandbox (alias for 'filepath')"
                    },
                    "output_dir": {
                        "type": "string",
                        "description": "Destination directory within the workspace sandbox for parallel batch multi-part STL export (writes <part_id>.stl per part)"
                    },
                    "binary": {
                        "type": "boolean",
                        "description": "Export in compact Binary STL format if true; ASCII if false (default: true; non-boolean values are rejected with INVALID_ARGUMENT)"
                    },
                    "quality": {
                        "type": "string",
                        "enum": ["current", "coarse", "medium", "fine"],
                        "description": "Tessellation quality preset ('current' exports existing mesh without re-tessellation, 'coarse', 'medium', 'fine', default: 'fine')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "chord_tolerance": {
                        "type": "number",
                        "description": "Optional positive maximum chordal deviation (sagitta tolerance) in active length_unit (mm by default, e.g. 0.05 for 0.05 mm, or m)"
                    },
                    "angular_tolerance_deg": {
                        "type": "number",
                        "description": "Optional positive maximum angular deflection between adjacent segments in degrees (deg)"
                    },
                    "max_edge_length": {
                        "type": "number",
                        "description": "Optional positive maximum polygon edge length in active length_unit (mm by default, or m)"
                    },
                    "stl_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Vertex coordinate unit written into the STL file ('mm' default, or 'm')"
                    }
                }
            }),
        },
        // 17. get_simulation_metrics_json
        ToolDefinition {
            name: "get_simulation_metrics_json".to_string(),
            description: "Returns the comprehensive engineering metrics report across all parts, FEA reports, and physics simulations. Units: bounding boxes and trajectories in active length_unit (mm or m), volume in mm^3 or m^3, mass in kg, FEA stresses in MPa, displacements in mm, time in s/ms. Example: {}. Common errors: none. Next step: call 'get_scene_summary' for a compact overview or 'check_requirements' to verify design targets.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 18. open_preview_window
        ToolDefinition {
            name: "open_preview_window".to_string(),
            description: "Opens or focuses the interactive native 3D CAD preview window, optionally displaying a specified part. When running in a standard headless stdio session (without --gui), automatically exports a live binary STL file and spawns a background interactive 3D window (mcp-cad-server --stl <path>). Units: none (identifies optional part by string ID). Example: {\"part_id\": \"bracket_1\"}. Common errors: PART_NOT_FOUND, VIEWER_EMPTY_MESH (scene has no non-empty geometry), IO_ERROR. Next step: use 'capture_viewport' to inspect an offscreen Base64 PNG render directly in headless environments.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Optional ID of the part to focus and render in the preview window"
                    }
                }
            }),
        },
        // 19. import_stl
        ToolDefinition {
            name: "import_stl".to_string(),
            description: "Imports an external 3D STL file (ASCII or binary) from disk into the CAD scene as a new Part. Units: STL file vertex coordinates on disk are interpreted in SI meters (m); returned bounding_box and volume are converted to active length_unit (mm or m), mass in kg. Example: {\"filepath\": \"./output/bracket.stl\", \"part_id\": \"bracket_1\", \"is_fixed\": false, \"material\": \"steel_structural_aisi1020\"}. Common errors: INVALID_ARGUMENT (empty/whitespace/non-string filepath, name, part_id, material, non-boolean is_fixed, or reserved 'ground'/'world' part_id), UNKNOWN_MATERIAL, PART_ALREADY_EXISTS (validated before file I/O), IO_ERROR (file not found), CAD_EVALUATION_ERROR (malformed STL). Next step: call 'validate_mesh' and 'query_part_geometry' on the imported part_id.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "filepath": {
                        "type": "string",
                        "description": "Non-empty path to the .stl file on disk (or alias 'file_path'; empty/whitespace or non-string values are rejected)"
                    },
                    "file_path": {
                        "type": "string",
                        "description": "Non-empty path to the .stl file on disk (alias for 'filepath'; empty/whitespace or non-string values are rejected)"
                    },
                    "part_id": {
                        "type": "string",
                        "description": "Optional non-empty custom part identifier (alias 'id', default: auto-generated UUID; empty/whitespace strings, non-string values, reserved 'ground'/'world' IDs, and duplicates are rejected before file I/O)"
                    },
                    "name": {
                        "type": "string",
                        "description": "Optional non-empty custom name for the part (defaults to file name without extension; empty/whitespace or non-string values are rejected)"
                    },
                    "material": {
                        "type": "string",
                        "description": "Optional non-empty material identifier from registry (defaults to 'steel_structural_aisi1020'; non-string/empty values return INVALID_ARGUMENT)"
                    },
                    "is_fixed": {
                        "type": "boolean",
                        "description": "Whether the part is anchored/fixed in physics simulation (default: false; non-boolean values are rejected with INVALID_ARGUMENT)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "stl_unit": {
                        "type": "string",
                        "enum": ["mm", "m", "auto"],
                        "description": "Unit of vertex coordinates in the STL file ('mm' default, 'm', or 'auto')"
                    }
                }
            }),
        },
        // 20. tessellate_part
        ToolDefinition {
            name: "tessellate_part".to_string(),
            description: "Evaluates adaptive tessellation on a CAD part with a quality preset or custom tolerances, updating the cached polygon mesh. Units: chord_tolerance and max_edge_length in active length_unit ('mm' by default, or 'm'); angular_tolerance_deg in degrees (deg). Example: {\"part_id\": \"bracket_1\", \"quality\": \"fine\", \"chord_tolerance\": 0.05, \"angular_tolerance_deg\": 5.0}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (non-positive tolerances). Next step: call 'validate_mesh' or 'export_stl'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID"
                    },
                    "quality": {
                        "type": "string",
                        "enum": ["coarse", "medium", "fine"],
                        "description": "Optional tessellation quality preset ('coarse', 'medium', 'fine', default: 'medium')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "chord_tolerance": {
                        "type": "number",
                        "description": "Optional maximum chordal deviation (sagitta error) in active length_unit (mm by default, or m)"
                    },
                    "angular_tolerance_deg": {
                        "type": "number",
                        "description": "Optional maximum angular deflection between adjacent segments in degrees (deg)"
                    },
                    "max_edge_length": {
                        "type": "number",
                        "description": "Optional maximum polygon edge length in active length_unit (mm by default, or m)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 21. query_part_geometry
        ToolDefinition {
            name: "query_part_geometry".to_string(),
            description: "Inspects detailed 3D geometry and topological named faces ('faces' registry) of a part, with optional semantic filtering via 'face_selector' or 'where'. Units: bounding box, dimensions, center_of_mass, face centroids, sample_points, and radii in active length_unit ('mm' by default, or 'm'); surface_area and face areas in mm^2 or m^2; volume in mm^3 or m^3; mass in kg. Example: {\"part_id\": \"bracket_1\", \"where\": {\"kind\": \"plane\"}}. Common errors: PART_NOT_FOUND, FACE_NOT_FOUND (when face_selector matches no faces; returns available_faces in error.details), AMBIGUOUS_FACE_SELECTOR. Next step: use the returned face names (e.g. 'cap_bottom', 'left', 'hole_wall:feat_1') in 'run_fea_analysis' or 'transform_part'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Identifier of the CAD part to inspect"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "face_selector": {
                        "description": "Optional face selector to filter the returned 'faces' list (string face name/alias, {'face': name}, {'face_id': id}, {'faces': [...]}, or {'where': {'kind', 'radius', 'tolerance', 'normal', 'axis', 'near', 'closest', 'origin_feature', 'role', 'min_area', 'max_area'}})"
                    },
                    "where": {
                        "type": "object",
                        "description": "Optional geometric/topological filter shorthand for 'faces' (same as face_selector.where)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 22. boolean_union
        ToolDefinition {
            name: "boolean_union".to_string(),
            description: "Performs a CSG boolean union combining the 3D solid geometry of 'tool_part_id' into 'target_part_id'. Units: resulting volume in active length_unit^3 (mm^3 or m^3) and mass in kg. Example: {\"target_part_id\": \"flange_base\", \"tool_part_id\": \"boss_cyl\"}. Common errors: PART_NOT_FOUND, EMPTY_GEOMETRY, CSG_BOOLEAN_ERROR. Next step: always call 'validate_mesh' on 'target_part_id' to verify watertightness.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "target_part_id": {
                        "type": "string",
                        "description": "ID of the target part that receives the union operation"
                    },
                    "tool_part_id": {
                        "type": "string",
                        "description": "ID of the tool part whose geometry will be united with the target part"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "keep_tool": {
                        "type": "boolean",
                        "description": "If false, deletes 'tool_part_id' from the scene after the boolean (default: true)"
                    },
                    "new_part_id": {
                        "type": "string",
                        "description": "Optional non-empty output part ID to keep 'target_part_id' unmodified"
                    }
                },
                "required": ["target_part_id", "tool_part_id"]
            }),
        },
        // 23. boolean_intersection
        ToolDefinition {
            name: "boolean_intersection".to_string(),
            description: "Performs a CSG boolean intersection keeping only the overlapping 3D solid volume between 'target_part_id' and 'tool_part_id'. Units: resulting volume in active length_unit^3 (mm^3 or m^3) and mass in kg. Example: {\"target_part_id\": \"stock_block\", \"tool_part_id\": \"envelope_sphere\"}. Common errors: PART_NOT_FOUND, EMPTY_GEOMETRY, CSG_BOOLEAN_ERROR. Next step: always call 'validate_mesh' on 'target_part_id' to verify the resulting mesh.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "target_part_id": {
                        "type": "string",
                        "description": "ID of the target part that receives the intersection operation"
                    },
                    "tool_part_id": {
                        "type": "string",
                        "description": "ID of the tool part whose geometry will be intersected with the target part"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "keep_tool": {
                        "type": "boolean",
                        "description": "If false, deletes 'tool_part_id' from the scene after the boolean (default: true)"
                    },
                    "new_part_id": {
                        "type": "string",
                        "description": "Optional non-empty output part ID to keep 'target_part_id' unmodified"
                    }
                },
                "required": ["target_part_id", "tool_part_id"]
            }),
        },
        // 24. transform_part
        ToolDefinition {
            name: "transform_part".to_string(),
            description: "Applies translation, Euler RPY rotation, dimensionless scaling, or named-face alignment ('pivot_face', 'align_face') to a part's parametric DAG. Units: translation [x, y, z] and align_face.target_point [x, y, z] in active length_unit ('mm' by default, or 'm'); rotation_deg [rx, ry, rz] in degrees (deg); scale [sx, sy, sz] dimensionless. Example: {\"part_id\": \"bracket_1\", \"translation\": [10.0, 0.0, 5.0], \"rotation_deg\": [0.0, 0.0, 90.0], \"scale\": [1.0, 1.0, 1.0]}. Common errors: PART_NOT_FOUND, FACE_NOT_FOUND, INVALID_ARGUMENT (zero scale factor). Next step: call 'query_part_geometry' to verify updated bounding box and face centroids.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Identifier of the part to transform"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "translation": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Translation vector [x, y, z] in active length_unit (mm by default, or m; default: [0, 0, 0])"
                    },
                    "rotation_deg": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Euler rotation angles [roll_x, pitch_y, yaw_z] in degrees (deg, default: [0, 0, 0])"
                    },
                    "scale": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Dimensionless scaling factors [sx, sy, sz] along primary axes (default: [1, 1, 1])"
                    },
                    "pivot_face": {
                        "description": "Optional face selector (name/alias or selector object) whose centroid is used as the rotation/scaling pivot point"
                    },
                    "align_face": {
                        "type": "object",
                        "properties": {
                            "face": {
                                "description": "Face selector (name/alias or selector object) to align"
                            },
                            "target_point": {
                                "type": "array",
                                "items": { "type": "number" },
                                "minItems": 3,
                                "maxItems": 3,
                                "description": "Target point [x, y, z] in active length_unit (mm by default, or m) where the selected face's centroid should be placed"
                            }
                        },
                        "description": "Optional face alignment directive that translates the part so the selected face's centroid lands on target_point"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 25. define_material
        ToolDefinition {
            name: "define_material".to_string(),
            description: "Registers a custom engineering material into the session material registry for mass, linear/nonlinear FEA, contact, and fracture calculations. Units: young_modulus_gpa in Gigapascals (GPa, > 0), poisson_ratio dimensionless in (0.0, 0.5), yield_strength_mpa in Megapascals (MPa, > 0), density_kg_m3 in kilograms per cubic meter (kg/m^3, > 0); optional Phase 5 constitutive parameters: ultimate_strength_mpa in MPa or ultimate_strength_pa in Pascals (Pa, >= yield_strength), hardening_modulus_gpa in GPa or hardening_modulus_pa in Pascals (Pa, >= 0), fracture_strain dimensionless (> 0), fracture_energy_j_m2 in J/m^2 (> 0), friction_coeff dimensionless (>= 0), failure_mode ('ductile' | 'brittle'). Example: {\"id\": \"carbon_fiber_t700\", \"name\": \"Carbon Fiber T700\", \"young_modulus_gpa\": 150.0, \"poisson_ratio\": 0.28, \"yield_strength_mpa\": 600.0, \"density_kg_m3\": 1550.0, \"ultimate_strength_mpa\": 900.0, \"hardening_modulus_gpa\": 2.5}. Common errors: INVALID_ARGUMENT (empty id, E <= 0, nu outside (0, 0.5), yield <= 0, density <= 0, ultimate < yield, hardening < 0, fracture_strain <= 0, fracture_energy_j_m2 <= 0, friction_coeff < 0, or unknown failure_mode). Next step: call 'create_part' referencing the new material 'id'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "id": {
                        "type": "string",
                        "description": "Unique identifier for the engineering material (e.g. 'carbon_fiber_t700')"
                    },
                    "name": {
                        "type": "string",
                        "description": "Optional human-readable display name or description of the material"
                    },
                    "young_modulus_gpa": {
                        "type": "number",
                        "description": "Young's modulus of elasticity in Gigapascals (GPa, must be > 0)"
                    },
                    "poisson_ratio": {
                        "type": "number",
                        "description": "Poisson's ratio (dimensionless, must be between 0.0 and 0.5)"
                    },
                    "yield_strength_mpa": {
                        "type": "number",
                        "description": "Yield strength in Megapascals (MPa, must be > 0)"
                    },
                    "density_kg_m3": {
                        "type": "number",
                        "description": "Mass density in kilograms per cubic meter (kg/m³, must be > 0)"
                    },
                    "ultimate_strength_pa": {
                        "type": "number",
                        "description": "Optional ultimate tensile strength σ_u in Pascals (Pa, must satisfy σ_u >= σ_y)"
                    },
                    "ultimate_strength_mpa": {
                        "type": "number",
                        "description": "Optional ultimate tensile strength σ_u in Megapascals (MPa, must satisfy σ_u >= σ_y)"
                    },
                    "hardening_modulus_pa": {
                        "type": "number",
                        "description": "Optional isotropic linear hardening modulus H in Pascals (Pa, must be >= 0; takes precedence over hardening_modulus_gpa if both are supplied)"
                    },
                    "hardening_modulus_gpa": {
                        "type": "number",
                        "description": "Optional isotropic linear hardening modulus H in Gigapascals (GPa, must be >= 0; converted to Pa via * 1e9 when hardening_modulus_pa is omitted)"
                    },
                    "fracture_strain": {
                        "type": "number",
                        "description": "Optional critical equivalent plastic strain to fracture ε_f (dimensionless, must be > 0)"
                    },
                    "fracture_energy_j_m2": {
                        "type": "number",
                        "description": "Optional specific fracture energy G_f in J/m² (must be > 0)"
                    },
                    "friction_coeff": {
                        "type": "number",
                        "description": "Optional dry Coulomb friction coefficient μ (dimensionless, must be >= 0)"
                    },
                    "failure_mode": {
                        "type": "string",
                        "enum": ["ductile", "brittle"],
                        "description": "Optional constitutive failure mode ('ductile' or 'brittle', default 'ductile')"
                    }
                },
                "required": [
                    "id",
                    "young_modulus_gpa",
                    "poisson_ratio",
                    "yield_strength_mpa",
                    "density_kg_m3"
                ]
            }),
        },
        // 26. batch_cad_operations
        ToolDefinition {
            name: "batch_cad_operations".to_string(),
            description: "Executes a pipeline of MCP CAD operations atomically (rolls back on error). Supports step aliases ('as'), '$alias.field' / '$prev.field' / '$0.field' / '$alias.faces[role=top].name' / '${alias.id}_v2' refs, 'vars', 'response_mode' ('full'|'summary'|'last_only'), and 'post_check' (validate_mesh, query_geometry, check_requirements, scene_summary, capture_viewport). Example: {\"vars\":{\"w\":100},\"operations\":[{\"as\":\"p\",\"tool\":\"create_part\",\"params\":{\"part_id\":\"b1\",\"name\":\"B\",\"material\":\"aluminum_6061_t6\"}},{\"tool\":\"add_feature_primitive\",\"params\":{\"part_id\":\"$p.part_id\",\"primitive_type\":\"box\",\"width\":\"$w\",\"height\":20,\"depth\":20}}],\"response_mode\":\"summary\",\"post_check\":{\"validate_mesh\":true}}.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "operations": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "properties": {
                                "tool": {
                                    "type": "string",
                                    "description": "MCP tool name"
                                },
                                "params": {
                                    "type": "object",
                                    "description": "Tool arguments (supports $ref and ${...} substitution)"
                                },
                                "as": {
                                    "type": "string",
                                    "description": "Bind step result as $<alias> for later steps"
                                }
                            },
                            "required": ["tool", "params"]
                        },
                        "description": "Sequential pipeline operations"
                    },
                    "vars": {
                        "type": "object",
                        "description": "Initial variables ($vars.<k> or $<k>)"
                    },
                    "response_mode": {
                        "type": "string",
                        "enum": ["full", "summary", "last_only"],
                        "description": "Output verbosity (default 'full')"
                    },
                    "post_check": {
                        "type": "object",
                        "properties": {
                            "part_ids": { "type": "array", "items": { "type": "string" } },
                            "validate_mesh": { "type": "boolean" },
                            "query_geometry": { "type": ["boolean", "object"] },
                            "check_requirements": { "type": "boolean" },
                            "scene_summary": { "type": "boolean" },
                            "capture_viewport": { "type": ["boolean", "object"] }
                        },
                        "description": "Auto-inspect/render touched parts after operations"
                    }
                },
                "required": ["operations"]
            }),
        },
        // 27. validate_mesh
        ToolDefinition {
            name: "validate_mesh".to_string(),
            description: "Performs topological and geometric diagnostics on a part's mesh (watertightness, manifoldness, outward winding, Euler characteristic, genus, sliver triangles, T-junctions, and 3D self-intersections). In default mode (strict_slivers: false), micro-slivers on complex flutes/threads report as non-fatal warnings while solid status remains PASS (is_valid_solid: true, fea_ready: true). Set strict_slivers: true for strict primitive verification. Units: expected_genus is a dimensionless integer. Example: {\"part_id\": \"bracket_1\", \"expected_genus\": 1}. Common errors: PART_NOT_FOUND, EMPTY_GEOMETRY, MESH_INVALID. Next step: if status is PASS (fea_ready: true), call 'query_part_geometry' and 'run_fea_analysis'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Identifier of the part to validate"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "expected_genus": {
                        "type": "integer",
                        "description": "Optional expected topological genus g = (2 - chi) / 2 (dimensionless integer, e.g. 0 for sphere/box, 1 for torus/through-hole)"
                    },
                    "strict_slivers": {
                        "type": "boolean",
                        "description": "Optional strict sliver quality gate enforcement (default: false). When false, sliver micro-triangles report as warnings with status 'PASS'. When true, slivers cause status 'FAIL'."
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 28. optimize_feature_tree
        ToolDefinition {
            name: "optimize_feature_tree".to_string(),
            description: "Runs the Cost-Based CAD Query Optimizer (CBO) on a part's FeatureTree (DAG), applying algebraic CSG rewrite rules (R1-R5), AABB dead-operation culling, and coaxial revolve reduction (R4) while verifying volumetric (<= 1%) and topological equivalence. Units: reported volume in active length_unit^3 (mm^3 or m^3) and execution cost in milliseconds (ms). Example: {\"part_id\": \"bushing_1\", \"apply\": true}. Common errors: PART_NOT_FOUND, CAD_EVALUATION_ERROR. Next step: call 'validate_mesh' or 'get_feature_tree' to inspect the simplified DAG.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Identifier of the part whose FeatureTree (DAG) should be optimized"
                    },
                    "apply": {
                        "type": "boolean",
                        "description": "Whether to apply the optimal physical execution plan to the part's DAG and rebuild its mesh (default: true)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 29. set_units
        ToolDefinition {
            name: "set_units".to_string(),
            description: "Sets the active linear length unit ('mm' or 'm') for the MCP session. Units: length_unit selects millimeters ('mm', default) or meters ('m') for all linear inputs/outputs, while force (N), moment (N*m), stress (MPa), Young's modulus (GPa), mass (kg), and angles (deg) remain invariant. Example: {\"length_unit\": \"mm\"}. Common errors: INVALID_ARGUMENT (unsupported unit string outside 'mm' or 'm'). Next step: call 'create_part' or 'get_scene_summary'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Linear dimension unit for the session: 'mm' (millimeters, default) or 'm' (meters)"
                    }
                },
                "required": ["length_unit"]
            }),
        },
        // 30. save_project
        ToolDefinition {
            name: "save_project".to_string(),
            description: "Saves the complete CAD/CAE engine state (parts with parametric DAG histories, custom materials, physics joints with motors, engineering requirements, active length_unit, and cached FEA/physics/coupled simulation results) to a versioned JSON project file (schema_version='1.0.0'). Units: file_size_bytes is reported in bytes (dimensionless integer); internal DAG parameters are stored in SI meters (m). Example: {\"path\": \"./output/assembly.json\", \"project_name\": \"Gearbox Assembly\"}. Common errors: INVALID_ARGUMENT (empty path), IO_ERROR (filesystem write failure). Next step: call 'load_project' to restore the project in a future session.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "path": {
                        "type": "string",
                        "description": "Filesystem destination path for the project JSON file (e.g. './output/my_assembly.json')"
                    },
                    "project_name": {
                        "type": "string",
                        "description": "Optional human-readable project title or description (default: 'MCP-CAD Project')"
                    },
                    "include_simulation_data": {
                        "type": "boolean",
                        "description": "Whether to embed cached FEA reports/meshes, physics telemetry, and coupled simulation frames (default: true)"
                    }
                },
                "required": ["path"]
            }),
        },
        // 31. load_project
        ToolDefinition {
            name: "load_project".to_string(),
            description: "Atomically loads a CAD/CAE project from a versioned JSON file (schema_version='1.0.0'), rebuilding 3D meshes from parametric DAGs and restoring materials, joints, requirements, length_unit, and cached FEA/physics/coupled simulation results. Units: returned part volumes use the project's length_unit^3 (mm^3 or m^3) and masses use kilograms (kg). Example: {\"path\": \"./output/assembly.json\"}. Common errors: PROJECT_SCHEMA_MISMATCH (unsupported schema_version), IO_ERROR (missing file), JSON_ERROR (corrupted JSON; preserves existing session state). Next step: call 'get_scene_summary' or 'check_requirements' to inspect the loaded assembly.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "path": {
                        "type": "string",
                        "description": "Filesystem path to the project JSON file to load"
                    }
                },
                "required": ["path"]
            }),
        },
        // 32. set_requirements
        ToolDefinition {
            name: "set_requirements".to_string(),
            description: "Declares engineering design requirements for a specific CAD part ('part_id') or the entire scene ('scope': 'scene'), optionally enabling 'auto_check': true so mutating tools automatically append 'requirements_status'. Units: bbox_max and bbox_min 'dims' [dx, dy, dz] are in active length_unit ('mm' by default, or 'm'); mass_max 'kg' in kilograms (kg); min_safety_factor 'value' is dimensionless (> 0); expected_genus and mechanism_dof 'expected' are dimensionless integers. Example: {\"part_id\": \"bracket_1\", \"auto_check\": true, \"requirements\": [{\"id\": \"req_bbox\", \"type\": \"bbox_max\", \"dims\": [120.0, 40.0, 30.0]}, {\"id\": \"req_mass\", \"type\": \"mass_max\", \"kg\": 0.5}, {\"id\": \"req_mesh\", \"type\": \"mesh_valid\"}, {\"id\": \"req_fos\", \"type\": \"min_safety_factor\", \"value\": 2.0}]}. Common errors: INVALID_ARGUMENT (unknown requirement type, negative dims/kg/value, or missing required fields). Next step: build or modify geometry and call 'check_requirements'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID to attach requirements to (omit when scope='scene')"
                    },
                    "scope": {
                        "type": "string",
                        "enum": ["part", "scene"],
                        "description": "Requirement target scope: 'part' (requires part_id) or 'scene' (assembly-wide)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit) for bbox_max and bbox_min dimensions"
                    },
                    "auto_check": {
                        "type": "boolean",
                        "description": "If true, mutating CAD operations automatically append requirements_status and failed_requirements to their JSON output"
                    },
                    "requirements": {
                        "type": "array",
                        "description": "Array of engineering requirement specifications",
                        "items": {
                            "type": "object",
                            "properties": {
                                "id": {
                                    "type": "string",
                                    "description": "Optional unique requirement identifier (e.g. 'req_bbox_1'; auto-generated if omitted)"
                                },
                                "type": {
                                    "type": "string",
                                    "enum": [
                                        "bbox_max",
                                        "bbox_min",
                                        "mass_max",
                                        "mesh_valid",
                                        "min_safety_factor",
                                        "no_interference",
                                        "mechanism_dof"
                                    ],
                                    "description": "Requirement category"
                                },
                                "dims": {
                                    "type": "array",
                                    "items": { "type": "number" },
                                    "minItems": 3,
                                    "maxItems": 3,
                                    "description": "Bounding box dimensions [dx, dy, dz] in active length_unit (mm by default, or m) for bbox_max / bbox_min"
                                },
                                "kg": {
                                    "type": "number",
                                    "description": "Maximum allowed mass in kilograms (kg) for mass_max"
                                },
                                "expected_genus": {
                                    "type": "integer",
                                    "description": "Optional expected topological genus (dimensionless integer) for mesh_valid"
                                },
                                "value": {
                                    "type": "number",
                                    "description": "Minimum required Factor of Safety (dimensionless > 0) for min_safety_factor"
                                },
                                "fea_case": {
                                    "type": "string",
                                    "description": "Optional FEA load case identifier for min_safety_factor"
                                },
                                "pairs": {
                                    "type": "array",
                                    "items": {
                                        "type": "array",
                                        "items": { "type": "string" },
                                        "minItems": 2,
                                        "maxItems": 2
                                    },
                                    "description": "Optional pairs of part IDs [[part_a, part_b], ...] for no_interference"
                                },
                                "expected": {
                                    "type": "integer",
                                    "description": "Expected mechanism degrees of freedom (dimensionless integer DOF count) for mechanism_dof"
                                }
                            },
                            "required": ["type"]
                        }
                    }
                },
                "required": ["requirements"]
            }),
        },
        // 33. check_requirements
        ToolDefinition {
            name: "check_requirements".to_string(),
            description: "Evaluates registered engineering requirements for a part ('part_id') or the entire scene, returning status ('PASS', 'FAIL', 'STALE', 'NOT_AVAILABLE'), measured values, targets, margins, and remediation hints. Units: bounding box dimensions and margins in active length_unit ('mm' by default, or 'm'), mass in kilograms (kg), Factor of Safety dimensionless, stresses in MPa. Example: {\"part_id\": \"bracket_1\"}. Common errors: INVALID_ARGUMENT (invalid length_unit override). Next step: if any requirement is 'STALE', call 'run_fea_analysis'; if 'FAIL', adjust geometry via 'modify_feature'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Optional part ID to filter requirement checks to a single part (if omitted, evaluates all part and scene requirements)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit) for reported bounding box dimensions and margins"
                    }
                }
            }),
        },
        // 34. get_scene_summary
        ToolDefinition {
            name: "get_scene_summary".to_string(),
            description: "Returns a compact text and JSON overview of the entire CAD/CAE scene for an agent entering a new context: project units, all parts (id, name, material, bounding box, volume, mass, mesh validity status, latest FEA FoS/verdict/staleness), kinematic joints, and declared requirements with their status. Units: bounding boxes and joint anchors in active length_unit ('mm' by default, or 'm'), volume in mm^3 or m^3, mass in kg, FEA stress in MPa, displacement in mm, FoS dimensionless. Example: {}. Common errors: INVALID_ARGUMENT (invalid length_unit override). Next step: call 'query_part_geometry' on a specific part, 'run_fea_analysis' if FEA is STALE, or 'create_part' if the scene is empty.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 35. get_part_load_cases (P3-T6)
        ToolDefinition {
            name: "get_part_load_cases".to_string(),
            description: "Extracts dynamic or quasi-static load cases acting ON a part from the most recent physics simulation, expressed in the part's local coordinate system (ready for FEA boundary conditions). Units: anchor_local and center_of_mass_local in active length_unit ('mm' by default, or 'm'); reaction force in Newtons (N); reaction torque in Newton-meters (N*m); mass in kilograms (kg); linear_acceleration in m/s^2; angular_acceleration in rad/s^2; timestamps in seconds (s). Example: {\"part_id\": \"beam_1\", \"select\": \"peak_force\"}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (run_physics_simulation has not been executed yet, or invalid select value). Next step: pass the extracted reaction forces and fixed joint anchors to 'run_fea_analysis'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID (or 'ground') for which to extract connected joint reaction forces and inertial loads"
                    },
                    "select": {
                        "description": "Timestep selection mode: 'peak_force' (default, instant of maximum joint reaction force in N), 'peak_torque' (instant of maximum joint reaction torque in N*m), or a non-negative timestamp in seconds (s, e.g. 0.5)",
                        "oneOf": [
                            {
                                "type": "string",
                                "enum": ["peak_force", "peak_torque"],
                                "description": "Peak selection mode ('peak_force' in N or 'peak_torque' in N*m)"
                            },
                            {
                                "type": "number",
                                "description": "Specific simulation timestamp in seconds (s, >= 0)"
                            }
                        ]
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm') for anchor_local and center_of_mass_local"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 36. run_fea_from_simulation (P3-T7)
        ToolDefinition {
            name: "run_fea_from_simulation".to_string(),
            description: "Runs 3D Finite Element Analysis (FEA) on a part using joint reaction forces, torques, and D'Alembert inertial accelerations (-m*a) extracted from the most recent physics simulation, automatically applying a 6-DOF 3-2-1 minimal kinematic support (inertial relief) and distributing joint forces and torque couples over matched named CAD faces or within load_radius of each joint anchor. Units: load_radius in active length_unit ('mm' by default, or 'm'); select timestamp in seconds (s); returned stresses in MPa; displacements in mm; reaction forces in N; torques in N*m; element_order is dimensionless (1 or 2). Example: {\"part_id\": \"beam_1\", \"select\": \"peak_force\", \"mesh_density\": \"medium\"}. Common errors: PART_NOT_FOUND, MESH_INVALID, INVALID_ARGUMENT (run_physics_simulation has not been executed yet, invalid select, or non-positive load_radius). Next step: inspect 'safety_factor', 'diagnostics.equilibrium_error_pct', and 'source', or call 'get_fea_heatmap_image'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target deformable CAD part ID to analyze under simulation loads"
                    },
                    "select": {
                        "description": "Timestep selection mode: 'peak_force' (default, instant of maximum joint reaction force in N), 'peak_torque' (instant of maximum joint reaction torque in N*m), or a non-negative timestamp in seconds (s, e.g. 0.5)",
                        "oneOf": [
                            {
                                "type": "string",
                                "enum": ["peak_force", "peak_torque"],
                                "description": "Peak selection mode ('peak_force' in N or 'peak_torque' in N*m)"
                            },
                            {
                                "type": "number",
                                "description": "Specific simulation timestamp in seconds (s, >= 0)"
                            }
                        ]
                    },
                    "load_radius": {
                        "type": "number",
                        "description": "Optional radius around each joint's anchor_local in active length_unit ('mm' by default, or 'm', > 0) for distributing joint forces and torque couples when not bound to a named CAD face"
                    },
                    "mesh_density": {
                        "type": "string",
                        "enum": ["coarse", "medium", "fine"],
                        "description": "Tetrahedral mesh density preset ('coarse', 'medium', 'fine', default: 'medium')"
                    },
                    "element_order": {
                        "type": "integer",
                        "enum": [1, 2],
                        "description": "Finite element polynomial order (dimensionless integer): 1 for linear 4-node tetrahedra (TET4) or 2 for quadratic 10-node tetrahedra (TET10, default: 2)"
                    },
                    "accuracy_mode": {
                        "type": "string",
                        "enum": ["fast", "standard", "high"],
                        "description": "Meshing accuracy preset: 'fast' (voxel grid), 'standard' (boundary-conforming snapped mesh), or 'high' (boundary-conforming curved TET10 with local refinement around stress concentrators and joint anchors)"
                    },
                    "convergence_study": {
                        "type": "boolean",
                        "description": "If true, automatically runs a multi-level mesh convergence study (default: false)"
                    },
                    "levels": {
                        "type": "array",
                        "description": "Optional mesh density sequence for convergence_study (e.g. ['coarse', 'medium', 'fine'])",
                        "items": {
                            "type": "string"
                        }
                    },
                    "max_seconds": {
                        "type": "number",
                        "description": "Optional wall-clock timeout in seconds (s, >= 0) for convergence_study"
                    },
                    "fea_case": {
                        "type": "string",
                        "description": "Optional load-case identifier (e.g. 'sim_peak') to store results for check_requirements"
                    },
                    "joint_faces": {
                        "type": "object",
                        "description": "Optional map of joint_id -> face_selector to explicitly bind specific joints to named CAD faces"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 37. check_gear_strength
        ToolDefinition {
            name: "check_gear_strength".to_string(),
            description: "Performs rapid analytical verification of spur gear tooth bending strength (Lewis equation with Barth dynamic velocity factor Kv) and surface contact durability / pitting resistance (Hertzian contact theory / AGMA / ISO 6336). Units: module and face width in active length_unit ('mm' by default, or 'm'), torque in N*m, speed in RPM, power in W or kW, stresses and material strengths in MPa, Young's modulus ('youngs_modulus_gpa') in GPa, Poisson's ratio ('poissons_ratio') dimensionless in (-1.0, 0.5), pressure angle in degrees in (0.0, 90.0). Can evaluate an existing spur gear in the scene via 'part_id' or standalone parametric inputs ('module', 'teeth', 'face_width', 'torque'). Returns tooth bending stress, bending safety factor, contact stress, contact safety factor, pitch diameters, pitch line velocity, and engineering warnings (undercutting z < 17, narrow or excessive face width ratio b/m). Example: {\"module\": 3.0, \"teeth\": 20, \"face_width\": 30.0, \"torque\": 100.0, \"material\": \"steel_structural_aisi1020\"}. Common errors: PART_NOT_FOUND, UNKNOWN_MATERIAL, INVALID_ARGUMENT (missing required gear parameters, non-positive module/face_width/torque/power/yield_strength_mpa/allowable_bending_stress_mpa/allowable_contact_stress_mpa/youngs_modulus_gpa, poissons_ratio outside (-1.0, 0.5), pressure_angle_deg outside (0.0, 90.0), teeth/mating_teeth < 3, unknown manufacturing_method, or invalid parameter types). Next step: adjust module, face_width, or material if safety factor < 1.5, or run 'analyze_mechanism' and 'run_physics_simulation' on the gear assembly.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Optional ID of an existing gear part in the scene to extract default module, teeth, face width, and material from"
                    },
                    "module": {
                        "type": "number",
                        "description": "Gear module m in active length_unit ('mm' by default, or 'm')"
                    },
                    "teeth": {
                        "type": "integer",
                        "description": "Number of gear teeth z (dimensionless integer >= 3)"
                    },
                    "face_width": {
                        "type": "number",
                        "description": "Gear face width b along Z in active length_unit ('mm' by default, or 'm')"
                    },
                    "pressure_angle_deg": {
                        "type": "number",
                        "description": "Tooth pressure angle in degrees in (0.0, 90.0) (default: 20.0)"
                    },
                    "torque": {
                        "type": "number",
                        "description": "Transmitted mechanical torque in Newton-meters (N*m, > 0)"
                    },
                    "power_watts": {
                        "type": "number",
                        "description": "Transmitted power in Watts (W, > 0, equivalent to N*m/s; used with speed_rpm to calculate torque if torque is omitted)"
                    },
                    "power_kw": {
                        "type": "number",
                        "description": "Transmitted power in Kilowatts (kW, > 0, 1000 W; alternative to power_watts)"
                    },
                    "speed_rpm": {
                        "type": "number",
                        "description": "Rotational speed in RPM (revolutions per minute, rad/s * 30/pi; used for pitch line velocity and Barth dynamic factor Kv)"
                    },
                    "material": {
                        "type": "string",
                        "description": "Gear material identifier from registry or alias (e.g. 'steel_structural_aisi1020', 'steel_high_strength_4140', 'brass_c360'). Unregistered custom names require explicit 'yield_strength_mpa'/'allowable_bending_stress_mpa', 'youngs_modulus_gpa', and 'poissons_ratio'"
                    },
                    "allowable_bending_stress_mpa": {
                        "type": "number",
                        "description": "Allowable tooth bending stress in MPa (> 0; overrides material yield strength for safety factor)"
                    },
                    "yield_strength_mpa": {
                        "type": "number",
                        "description": "Material yield strength in MPa override (> 0)"
                    },
                    "youngs_modulus_gpa": {
                        "type": "number",
                        "description": "Optional material Young's modulus E override in GPa (> 0; alias 'young_modulus_gpa' also accepted). Required together with 'poissons_ratio' and 'yield_strength_mpa'/'allowable_bending_stress_mpa' when passing an unregistered custom 'material' identifier"
                    },
                    "poissons_ratio": {
                        "type": "number",
                        "description": "Optional material Poisson's ratio override (dimensionless in (-1.0, 0.5); alias 'poisson_ratio' also accepted). Required together with 'youngs_modulus_gpa' and 'yield_strength_mpa'/'allowable_bending_stress_mpa' when passing an unregistered custom 'material' identifier"
                    },
                    "manufacturing_method": {
                        "type": "string",
                        "enum": ["commercial_cut", "precision_ground", "static"],
                        "description": "Manufacturing process for Barth dynamic velocity factor Kv: 'commercial_cut' (milled/cut, default), 'precision_ground' (hobbed/ground), or 'static'"
                    },
                    "mating_teeth": {
                        "type": "integer",
                        "description": "Number of teeth z2 of the mating gear (dimensionless integer >= 3; defaults to evaluated gear teeth if omitted)"
                    },
                    "mating_material": {
                        "type": "string",
                        "description": "Material identifier for the mating gear (defaults to primary gear material if omitted)"
                    },
                    "allowable_contact_stress_mpa": {
                        "type": "number",
                        "description": "Allowable surface contact / pitting endurance stress in MPa (> 0)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 38. analyze_mechanism
        ToolDefinition {
            name: "analyze_mechanism".to_string(),
            description: "Analyzes mechanism mobility, degrees of freedom (DOF), redundant/overconstrained constraints (including 'redundant_joint_ids'), active travel 'limits' stops ('joints_at_limits'), and floating/unconnected parts using both the Chebychev-Grübler-Kutzbach formula and SVD rank decomposition of the linearized constraint Jacobian. Units: DOF counts, constraint counts, Jacobian dimensions/rank, singular values, and rank_tolerance are dimensionless; 'joints_at_limits' reports 'deg' for revolute joints and active 'length_unit' ('mm' by default, or 'm') for prismatic joints. Example: {\"part_ids\": [\"crank\", \"coupler\", \"rocker\"]}. Common errors: PART_NOT_FOUND (unknown part_id in part_ids), INVALID_ARGUMENT (non-positive rank_tolerance or invalid part_ids array). Next step: review warnings (e.g. DOF=0 locking, DOF>1 without motors, active limits boundaries, or floating/unconnected parts), inspect 'redundant_joint_ids', add missing joints via 'create_joint', or evaluate 'mechanism_dof' requirements via 'check_requirements'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_ids": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional subset of part IDs (plus implicit 'ground'/'world') to include in the mechanism analysis; defaults to all parts in the scene"
                    },
                    "rank_tolerance": {
                        "type": "number",
                        "description": "Optional dimensionless SVD singular-value cutoff threshold (> 0) for numerical Jacobian rank determination; defaults to max(rows, cols) * max(s_max, 1.0) * 1e-7"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit) used for prismatic 'joints_at_limits' values"
                    }
                }
            }),
        },
        // 39. check_interference
        ToolDefinition {
            name: "check_interference".to_string(),
            description: "Performs static multi-body geometric interference and clearance analysis across all or selected part pairs using broad-phase AABB overlap filtering and narrow-phase CSG Boolean intersection ('csg_intersection') plus exact Euclidean mesh distance queries. Prefer 'ignore_joint_types': ['gear'] (and optional 'penetration_tolerance' or 'ignore_pairs') over blunt 'ignore_adjacent': true so adjacent structural links (e.g. revolute arms) are still checked; if 'ignore_adjacent': true is used, skipped non-gear pairs are still audited in 'skipped_adjacent_interferences' and 'warnings'. Units: clearance, penetration_depth, and penetration_tolerance use active length_unit ('mm' by default, or 'm'; plus _m in meters); intersection_volume uses active length_unit^3 (mm^3 or m^3; plus intersection_volume_m3 in m^3). Example: {\"ignore_joint_types\": [\"gear\"], \"penetration_tolerance\": 0.1}. Common errors: PART_NOT_FOUND (unknown part_id in part_ids, pairs, or ignore_pairs), INVALID_ARGUMENT (pairing a part with itself, unsupported joint type, or negative penetration_tolerance). Next step: if intersects is true, adjust part positions with 'transform_part' or dimensions with 'modify_feature', or run 'sweep_joint' to inspect interference along a joint trajectory.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_ids": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional subset of part IDs to check for pairwise interference; defaults to all parts in the scene"
                    },
                    "ignore_adjacent": {
                        "type": "boolean",
                        "description": "If true, skips ALL part pairs directly connected by any registered kinematic joint (default: false; prefer 'ignore_joint_types': ['gear'] so revolute/prismatic/fixed links are not blindly skipped; skipped non-gear pairs are still audited in 'skipped_adjacent_interferences')"
                    },
                    "ignore_joint_types": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional list of joint types to skip when checking adjacent pairs (e.g. ['gear'] skips nominal gear tooth meshes while still checking revolute, prismatic, spherical, and fixed links)"
                    },
                    "ignore_pairs": {
                        "type": "array",
                        "items": { "type": "array" },
                        "description": "Optional explicit list of part pairs [[part_a, part_b], ...] to exclude from interference checks"
                    },
                    "penetration_tolerance": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Optional penetration depth tolerance (>= 0) in active length_unit (mm or m; default 0). Overlaps with penetration_depth <= penetration_tolerance are marked 'within_tolerance': true instead of failing"
                    },
                    "pairs": {
                        "type": "array",
                        "items": {
                            "type": "array",
                            "items": { "type": "string" },
                            "minItems": 2,
                            "maxItems": 2
                        },
                        "description": "Optional explicit list of part pairs [[part_a, part_b], ...] to evaluate instead of all combinations"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 40. sweep_joint
        ToolDefinition {
            name: "sweep_joint".to_string(),
            description: "Sweeps a 'revolute' or 'prismatic' joint across the range [from, to] in 'steps' discrete intervals (0..=steps), solving closed kinematic loop constraints iteratively (four-bar linkages, slider-cranks, geared loops) when present and evaluating multi-body interference, minimum clearance, and geometric lockup ('lockup_step', 'lockup_value') without mutating the scene state. Units: for 'revolute' joints, 'from', 'to', 'first_collision_value', 'lockup_value', and 'safe_travel_range' are in degrees ('deg' by default, or 'rad' when angle_unit='rad'); for 'prismatic' joints, they are in active length_unit ('mm' by default, or 'm'). Clearances and penetration depths are reported in active length_unit ('mm' or 'm'). Example: {\"joint_id\": \"j_hinge\", \"from\": 0.0, \"to\": 90.0, \"steps\": 90}. Common errors: JOINT_NOT_FOUND, INVALID_JOINT_CONFIGURATION (joint is fixed, spherical, or gear), INVALID_ARGUMENT (steps < 1 or non-finite range). Next step: inspect 'first_collision_value', 'lockup_value', 'min_clearance', and 'margin_to_collision', then update joint limits or part geometry.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_id": {
                        "type": "string",
                        "description": "Identifier of the revolute or prismatic joint to sweep"
                    },
                    "from": {
                        "type": "number",
                        "description": "Starting joint coordinate (angle in deg/rad for revolute joints; displacement in active length_unit mm/m for prismatic joints)"
                    },
                    "to": {
                        "type": "number",
                        "description": "Ending joint coordinate (angle in deg/rad for revolute joints; displacement in active length_unit mm/m for prismatic joints)"
                    },
                    "steps": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 10000,
                        "description": "Number of discrete sweep intervals between 'from' and 'to' (dimensionless integer, evaluates steps + 1 configurations)"
                    },
                    "ignore_adjacent": {
                        "type": "boolean",
                        "description": "If true, skips ALL part pairs directly connected by a registered kinematic joint (default: false; prefer 'ignore_joint_types': ['gear'] so adjacent structural links are still checked)"
                    },
                    "ignore_joint_types": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional list of joint types to skip when checking adjacent pairs along the sweep (e.g. ['gear'])"
                    },
                    "ignore_pairs": {
                        "type": "array",
                        "items": { "type": "array" },
                        "description": "Optional explicit list of part pairs [[part_a, part_b], ...] to exclude from interference checks during the sweep"
                    },
                    "penetration_tolerance": {
                        "type": "number",
                        "minimum": 0.0,
                        "description": "Optional penetration depth tolerance (>= 0) in active length_unit (mm or m; default 0)"
                    },
                    "angle_unit": {
                        "type": "string",
                        "enum": ["deg", "rad"],
                        "description": "Angular unit for 'from' and 'to' on revolute joints ('deg' by default, or 'rad')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                },
                "required": ["joint_id", "from", "to", "steps"]
            }),
        },
        // 41. apply_recipe
        ToolDefinition {
            name: "apply_recipe".to_string(),
            description: "Applies a named parametric engineering recipe ('flanged_bushing', 'stepped_shaft', 'gear_transmission', or 'coil_spring') to atomically build verified watertight CAD parts and (for assemblies) coupled f64 DAE kinematic joints with transactional rollback on error. Units: linear parameters use active length_unit ('mm' by default, or 'm'), angles in deg, angular velocity in rad/s, torque in N*m, counts/ratios are dimensionless. Example: {\"recipe\": \"coil_spring\", \"params\": {\"helix_radius\": 17.5, \"wire_radius\": 2.5, \"pitch\": 12.0, \"active_coils\": 5}}. Common errors: INVALID_ARGUMENT (unknown recipe or invalid parameter invariants), PART_ALREADY_EXISTS (target part_id already exists), GEOMETRY_ERROR (mesh validation failed). Next step: call 'validate_mesh', 'query_part_geometry', 'run_fea_analysis', or (for gear_transmission) 'analyze_mechanism' and 'run_physics_simulation'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "recipe": {
                        "type": "string",
                        "enum": ["flanged_bushing", "stepped_shaft", "gear_transmission", "coil_spring"],
                        "description": "Named engineering recipe to build ('flanged_bushing', 'stepped_shaft', 'gear_transmission', or 'coil_spring')"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    },
                    "params": {
                        "type": "object",
                        "description": "Recipe-specific parameter overrides in active length_unit (omitted fields use sensible engineering defaults)",
                        "properties": {
                            "length_unit": {
                                "type": "string",
                                "enum": ["mm", "m"],
                                "description": "Optional per-call length unit override inside params ('mm' or 'm')"
                            },
                            "part_id": {
                                "type": "string",
                                "description": "Target part ID for single-part recipes (default: recipe name)"
                            },
                            "name": {
                                "type": "string",
                                "description": "Human-readable part name for single-part recipes"
                            },
                            "material": {
                                "type": "string",
                                "description": "Engineering material ID (default: 'steel_structural_aisi1020' or 'steel_high_strength_4140' for shaft)"
                            },
                            "is_fixed": {
                                "type": "boolean",
                                "description": "Whether the created single part is fixed in physics_world (default: false)"
                            },
                            "sleeve_outer_diameter": {
                                "type": "number",
                                "description": "Outer sleeve diameter of flanged_bushing in active length_unit (default: 30 mm)"
                            },
                            "sleeve_length": {
                                "type": "number",
                                "description": "Total axial sleeve length of flanged_bushing in active length_unit (default: 50 mm)"
                            },
                            "bore_diameter": {
                                "type": "number",
                                "description": "Central axial bore diameter in active length_unit (default: 16 mm for flanged_bushing, <=10 mm for gear_transmission)"
                            },
                            "flange_diameter": {
                                "type": "number",
                                "description": "Flange outer diameter of flanged_bushing in active length_unit (default: 64 mm)"
                            },
                            "flange_thickness": {
                                "type": "number",
                                "description": "Flange axial thickness of flanged_bushing in active length_unit (default: 10 mm)"
                            },
                            "flange_position": {
                                "type": "string",
                                "enum": ["bottom", "top", "center"],
                                "description": "Axial flange placement along sleeve ('bottom', 'top', or 'center'; default: 'bottom')"
                            },
                            "pcd_diameter": {
                                "type": "number",
                                "description": "Bolt circle diameter (PCD) on flange in active length_unit (default: 48 mm)"
                            },
                            "bolt_holes_count": {
                                "type": "integer",
                                "description": "Number of flange bolt holes (dimensionless count in 0..=24; default: 4)"
                            },
                            "bolt_hole_diameter": {
                                "type": "number",
                                "description": "Diameter of each flange bolt hole in active length_unit (default: 6.6 mm)"
                            },
                            "steps": {
                                "type": "array",
                                "description": "Ordered cylindrical shaft sections [{diameter, length}] for stepped_shaft",
                                "items": {
                                    "type": "object",
                                    "properties": {
                                        "diameter": {
                                            "type": "number",
                                            "description": "Step outer diameter in active length_unit (> 0)"
                                        },
                                        "length": {
                                            "type": "number",
                                            "description": "Step axial length in active length_unit (> 0)"
                                        }
                                    },
                                    "required": ["diameter", "length"]
                                }
                            },
                            "keyway_step_index": {
                                "type": "integer",
                                "description": "Zero-based index into 'steps' receiving the external keyway slot (dimensionless; default: 0)"
                            },
                            "keyway_width": {
                                "type": "number",
                                "description": "External keyway width in active length_unit"
                            },
                            "keyway_depth": {
                                "type": "number",
                                "description": "Radial keyway depth from step outer cylinder in active length_unit"
                            },
                            "keyway_length": {
                                "type": "number",
                                "description": "Axial keyway slot length in active length_unit (< step length)"
                            },
                            "id_prefix": {
                                "type": "string",
                                "description": "Identifier prefix for gear_transmission parts and joints (default: 'gear_tx')"
                            },
                            "frame_id": {
                                "type": "string",
                                "description": "Override part ID for fixed baseplate frame in gear_transmission"
                            },
                            "pinion_id": {
                                "type": "string",
                                "description": "Override part ID for pinion gear in gear_transmission"
                            },
                            "gear_id": {
                                "type": "string",
                                "description": "Override part ID for driven gear in gear_transmission"
                            },
                            "frame_material": {
                                "type": "string",
                                "description": "Optional material ID for the baseplate frame (defaults to 'material')"
                            },
                            "module": {
                                "type": "number",
                                "description": "Spur gear tooth module m in active length_unit (default: 2.0 mm)"
                            },
                            "teeth_pinion": {
                                "type": "integer",
                                "description": "Number of teeth on the pinion (dimensionless count in 8..=200; default: 20)"
                            },
                            "teeth_gear": {
                                "type": "integer",
                                "description": "Number of teeth on the driven gear (dimensionless count in 8..=200; default: 40)"
                            },
                            "face_width": {
                                "type": "number",
                                "description": "Gear face width in active length_unit (default: 15 mm)"
                            },
                            "pressure_angle_deg": {
                                "type": "number",
                                "description": "Involute pressure angle in deg (10..=35; default: 20.0)"
                            },
                            "frame_thickness": {
                                "type": "number",
                                "description": "Baseplate frame thickness in active length_unit (default: 12 mm)"
                            },
                            "frame_clearance": {
                                "type": "number",
                                "description": "Axial clearance between gears and baseplate in active length_unit (default: 4 mm)"
                            },
                            "motor_velocity_rad_s": {
                                "type": "number",
                                "description": "Optional target angular velocity for the pinion revolute motor in rad/s"
                            },
                            "motor_max_torque_nm": {
                                "type": "number",
                                "description": "Optional maximum torque for the pinion motor in N*m (default: 100.0)"
                            },
                            "helix_radius": {
                                "type": "number",
                                "description": "Mean coil radius for coil_spring in active length_unit (default: 17.5 mm)"
                            },
                            "mean_diameter": {
                                "type": "number",
                                "description": "Mean coil diameter (2 * helix_radius) for coil_spring in active length_unit (default: 35.0 mm)"
                            },
                            "wire_radius": {
                                "type": "number",
                                "description": "Circular wire radius for coil_spring in active length_unit (default: 2.5 mm)"
                            },
                            "wire_diameter": {
                                "type": "number",
                                "description": "Circular wire diameter (2 * wire_radius) for coil_spring in active length_unit (default: 5.0 mm)"
                            },
                            "pitch": {
                                "type": "number",
                                "description": "Axial pitch between adjacent coils for coil_spring in active length_unit (default: 12.0 mm)"
                            },
                            "active_coils": {
                                "type": "number",
                                "description": "Number of active helical turns for coil_spring (dimensionless > 0; default: 5.0)"
                            },
                            "free_length": {
                                "type": "number",
                                "description": "Total axial free length for coil_spring in active length_unit (default: 60.0 mm)"
                            },
                            "is_right_hand": {
                                "type": "boolean",
                                "description": "Handedness for coil_spring: true for right-hand (default), false for left-hand"
                            }
                        }
                    }
                },
                "required": ["recipe"]
            }),
        },
        // 42. bake_coupled_simulation
        ToolDefinition {
            name: "bake_coupled_simulation".to_string(),
            description: "Runs, monitors, or cancels a server-side coupled implicit HHT-alpha (f64, unconditionally stable, CFL-free) dynamic FEA + contact + plasticity + fracture simulation bake across a full multi-frame timeline, caching compact per-frame deformation/stress/damage/fragment/hub_reactions fields incrementally and streaming real-time progress + ETA over SSE (/api/coupled-sim/events and /sse) and .mcp_live/coupled_sim_progress.json. IMPORTANT AGENT RULES: (1) Always simulate the full multi-frame event in a SINGLE 'bake' call (e.g. duration_s: 0.02..0.2 with dt_ms: 1.0..5.0 producing 10–50+ frames) — NEVER run 1-frame simulations in a loop; (2) Always use accuracy_level='standard' by default (especially with multi-body contact or gears), because 'high' and 'ultra' (TET10) can take 30–90+ seconds just for the first Newton-Raphson step; (3) At startup, Frame 0 (t=0) is cached immediately so frames_cached=1 while step_count=0 — this is normal while step 1 solves, do NOT cancel prematurely; (4) Both action='bake' and action='status' wait up to wait_timeout_ms (default 30000 ms, up to 120000 ms) for FULL simulation completion by default (not waking after 1 frame unless wait_for_new_frame=true). Automatically extracts active PhysicsWorld joints and motors (Revolute, Prismatic, Fixed, Gear) into dynamic RBE2 hub couplings. Units: duration_s in seconds (s); dt_ms, dt_min_ms, dt_max_ms, initial_overlap_ramp_ms, wait_timeout_ms in milliseconds (ms); output_fps in frames per second (1/s); hht_alpha in [-0.3, 0.0], face_split_normal_alignment in [0.0, 1.0], contact_friction >= 0, and crack_self_contact_friction >= 0 (dimensionless); fixed_faces[].tolerance, loads[].tolerance, and crack_max_penetration_tol in active length_unit ('mm' by default, or 'm'); forces in Newtons (N); initial_velocities in m/s; gravity in m/s^2; output stresses in MPa, displacements in mm, crack self-penetration in meters (m), energies in J. Example: {\"action\": \"bake\", \"accuracy_level\": \"standard\", \"part_ids\": [\"beam_1\"], \"duration_s\": 0.02, \"dt_ms\": 1.0, \"fixed_faces\": [{\"part_id\": \"beam_1\", \"face\": \"min_x\"}], \"loads\": [{\"part_id\": \"beam_1\", \"face\": \"max_x\", \"force\": [0.0, -500.0, 0.0]}], \"wait_timeout_ms\": 30000}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (invalid accuracy_level, hht_alpha outside [-0.3, 0.0], non-positive duration_s, invalid initial_overlap_mode, non-positive initial_overlap_ramp_ms, invalid fracture_topology_mode, face_split_normal_alignment outside [0.0, 1.0], non-positive crack_max_penetration_tol, or negative crack_self_contact_friction), JOB_NOT_FOUND (unknown job_id for status/cancel), FEA_ERROR. Next step: if status is 'running', call 'bake_coupled_simulation' with {\"action\": \"status\", \"job_id\": ..., \"wait_timeout_ms\": 30000} to wait until status='completed', then inspect frames via 'query_simulation_frame'.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["bake", "status", "cancel"],
                        "description": "Operation mode: 'bake' starts a new multi-frame implicit HHT-alpha coupled pre-bake and waits up to wait_timeout_ms (default 30000 ms) for completion, 'status' waits up to wait_timeout_ms (default 30000 ms, max 120000 ms) until the job finishes (or next frame if wait_for_new_frame=true), 'cancel' stops a running bake job"
                    },
                    "job_id": {
                        "type": "string",
                        "description": "Target bake job ID for action='status' or action='cancel' (defaults to the most recent job)"
                    },
                    "wait_timeout_ms": {
                        "type": "integer",
                        "description": "Bounded wait window in milliseconds (ms, default: 30000 ms, max: 120000 ms) to wait for full simulation completion on action='bake' (when async_mode is omitted) or on action='status' (pass 0 on status for an immediate non-blocking snapshot)"
                    },
                    "wait_for_new_frame": {
                        "type": "boolean",
                        "description": "For action='status': if false (default), waits until the entire simulation finishes or wait_timeout_ms expires; if true, returns early as soon as at least 1 new frame is cached"
                    },
                    "accuracy_level": {
                        "type": "string",
                        "enum": ["standard", "high", "ultra"],
                        "description": "Accuracy preset controlling mesh resolution and element order: ALWAYS prefer 'standard' (TET4 coarse, fast convergence) for multi-body contact/mechanisms; 'high' (boundary-snapped medium) and 'ultra' (curved TET10) require 30-90+ seconds per Newton step on contact assemblies"
                    },
                    "part_ids": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Optional list of CAD part IDs to include in the coupled simulation (defaults to all non-empty parts in the scene)"
                    },
                    "duration_s": {
                        "type": "number",
                        "description": "Total physical duration to simulate in seconds (s, default: 0.02; configure full multi-frame duration in one call rather than running 1 frame at a time)"
                    },
                    "dt_ms": {
                        "type": "number",
                        "description": "Initial adaptive HHT-alpha time step in milliseconds (ms, unrestricted by explicit CFL limit)"
                    },
                    "dt_min_ms": {
                        "type": "number",
                        "description": "Minimum adaptive bisection time step floor in milliseconds (ms)"
                    },
                    "dt_max_ms": {
                        "type": "number",
                        "description": "Maximum adaptive time step cap in milliseconds (ms)"
                    },
                    "output_fps": {
                        "type": "number",
                        "description": "Target cached timeline frame rate in frames per second (dimensionless Hz / 1/second)"
                    },
                    "max_frames": {
                        "type": "integer",
                        "description": "Maximum number of cached timeline frames stored on the server (dimensionless integer, 1..5000)"
                    },
                    "hht_alpha": {
                        "type": "number",
                        "description": "Hilber-Hughes-Taylor algorithmic damping parameter alpha in [-0.3, 0.0] (dimensionless; 0.0 is exact energy-conserving Newmark, -0.05 is default)"
                    },
                    "mass_matrix": {
                        "type": "string",
                        "enum": ["consistent", "lumped"],
                        "description": "Mass matrix formulation: 'consistent' (full integral M) or 'lumped' (strictly positive diagonal / HRZ lumping)"
                    },
                    "linear_solver": {
                        "type": "string",
                        "enum": ["auto", "ldlt", "ic_pcg", "ssor_pcg", "jacobi_pcg"],
                        "description": "Sparse linear solver backend: 'auto' (RCM LDL^T direct for small/medium systems, IC(0)-PCG for large), 'ldlt', 'ic_pcg', 'ssor_pcg', or 'jacobi_pcg'"
                    },
                    "mesh_density": {
                        "type": "string",
                        "enum": ["coarse", "medium", "fine"],
                        "description": "Optional override for tetrahedral mesh density ('coarse', 'medium', or 'fine')"
                    },
                    "enable_plasticity": {
                        "type": "boolean",
                        "description": "Enable J2 von Mises elastoplastic radial return mapping (default: true)"
                    },
                    "enable_fracture": {
                        "type": "boolean",
                        "description": "Enable local continuum damage, element erosion (or FaceSplitting), and detached fragment extraction (default: true)"
                    },
                    "fracture_topology_mode": {
                        "type": "string",
                        "enum": ["element_erosion", "face_splitting"],
                        "description": "Topological fracture mode when enable_fracture is true: 'element_erosion' (default, removes failed elements with D >= D_erode) or 'face_splitting' (severs aligned interior faces across crack banks with zero eroded mass and unilateral crack self-contact; 'face_splitting' automatically applies light Rayleigh damping c_M = 60 1/s, c_K = 2e-5 s to keep the crack open/close cycle convergent)"
                    },
                    "face_split_normal_alignment": {
                        "type": "number",
                        "description": "Minimum alignment |n_face . n_1| in [0.0, 1.0] required to split an interior face in fracture_topology_mode='face_splitting' (dimensionless, default: 0.35)"
                    },
                    "crack_max_penetration_tol": {
                        "type": "number",
                        "description": "Maximum allowable unilateral crack-bank self-penetration tolerance in active length_unit ('mm' by default, or 'm'; > 0, default: 0.01 mm = 1e-5 m) for fracture_topology_mode='face_splitting'"
                    },
                    "crack_self_contact_friction": {
                        "type": "number",
                        "description": "Coulomb dry friction coefficient mu >= 0 between opposing split crack banks in fracture_topology_mode='face_splitting' (dimensionless, default: 0.0)"
                    },
                    "enable_contact": {
                        "type": "boolean",
                        "description": "Enable pairwise deformable-to-deformable contact with Coulomb friction when multiple parts are simulated (default: true)"
                    },
                    "use_physics_joints": {
                        "type": "boolean",
                        "description": "Automatically extract active PhysicsWorld joints and motors (Revolute, Prismatic, Fixed, Gear) as dynamic HHT-alpha hub couplings (default: true)"
                    },
                    "corotated": {
                        "type": "boolean",
                        "description": "Enable Co-Rotated FEM finite-rotation kinematics F = R*U (default: true)"
                    },
                    "contact_friction": {
                        "type": "number",
                        "description": "Coulomb dry friction coefficient mu >= 0 for deformable contact pairs (dimensionless, default: 0.2)"
                    },
                    "initial_overlap_mode": {
                        "type": "string",
                        "enum": ["offset", "ramp_in", "strict"],
                        "description": "Policy for handling initial geometric contact overlap (g0 < 0) at t=0: 'offset' (default, suppresses non-physical t=0 penalty shock via monotonic initial gap offset), 'ramp_in' (smoothly resolves initial interference over initial_overlap_ramp_ms via a C2 cosine ramp for press/shrink fits), or 'strict' (unmodified t=0 penalty evaluation)"
                    },
                    "initial_overlap_ramp_ms": {
                        "type": "number",
                        "description": "Ramp-in duration in milliseconds (ms, > 0) over which initial contact overlap is smoothly resolved when initial_overlap_mode='ramp_in' (defaults to max(2*dt_ms, 0.1*duration_s*1000) ms)"
                    },
                    "gravity": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Uniform gravitational acceleration vector [gx, gy, gz] in m/s^2 (m/s per second, default: [0, 0, 0])"
                    },
                    "fixed_faces": {
                        "type": "array",
                        "description": "List of fixed support faces: strings like 'min_x' or 'cap_bottom', or objects {\"part_id\": \"...\", \"face\": \"min_x|max_x|min_y|max_y|min_z|max_z|cap_bottom|...\", \"tolerance\": ...} where optional positive tolerance is in active length_unit ('mm' by default, or 'm')"
                    },
                    "loads": {
                        "type": "array",
                        "description": "List of external force loads: objects {\"part_id\": \"...\", \"face\": \"max_x|cap_top|...\", \"force\": [fx, fy, fz], \"tolerance\": ...} where force is in Newtons (N) and optional positive tolerance is in active length_unit ('mm' by default, or 'm')"
                    },
                    "initial_velocities": {
                        "description": "Optional uniform initial velocity per part in m/s as object {\"part_id\": [vx, vy, vz]} or array [{\"part_id\": \"...\", \"velocity\": [vx, vy, vz]}]"
                    },
                    "force_curve": {
                        "type": "object",
                        "description": "Optional time modulation for external loads: {\"type\": \"constant|ramp|pulse|sine\", \"amplitude\": 1.0, \"duration_s\": ..., \"start_s\": ..., \"end_s\": ..., \"frequency_hz\": ..., \"phase_rad\": ...}",
                        "properties": {
                            "type": {
                                "type": "string",
                                "enum": ["constant", "ramp", "pulse", "sine"],
                                "description": "Time modulation profile (default: 'constant')"
                            },
                            "amplitude": {
                                "type": "number",
                                "description": "dimensionless scale factor (default: 1.0)"
                            },
                            "duration_s": {
                                "type": "number",
                                "description": "Ramp rise duration in seconds (s, > 0; required when type='ramp')"
                            },
                            "start_s": {
                                "type": "number",
                                "description": "Pulse start time in seconds (s, default: 0.0)"
                            },
                            "end_s": {
                                "type": "number",
                                "description": "Pulse end time in seconds (s, > start_s; required when type='pulse')"
                            },
                            "frequency_hz": {
                                "type": "number",
                                "description": "Sine frequency in Hz (> 0; required when type='sine')"
                            },
                            "phase_rad": {
                                "type": "number",
                                "description": "Sine phase offset in radians (dimensionless, default: 0.0)"
                            }
                        }
                    },
                    "async_mode": {
                        "type": "boolean",
                        "description": "If true, runs the bake in a background worker thread and returns job_id immediately for SSE streaming and cancellation; if false, blocks until completion; if omitted, waits up to wait_timeout_ms (default 30000 ms, max 120000 ms) for full completion and returns status='running' with progress/ETA if still solving"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 43. query_simulation_frame
        ToolDefinition {
            name: "query_simulation_frame".to_string(),
            description: "Queries a compact cached frame from an active (streaming) or completed coupled dynamic HHT-alpha simulation by frame_index or nearest time_s, returning deformed nodal coordinates x(t) = X + u(t), active exterior FEM surface triangle meshes (surface_positions_m, surface_reference_positions_m, surface_indices, surface_node_indices reflecting eroded/detached cavities), displacements, von Mises stress, equivalent plastic strain, continuum damage D, eroded elements, FaceSplitting crack telemetry (fracture_topology_mode, split_face_count, max_crack_self_penetration_m, crack_self_contact_force_n), detached rigid fragments with synchronized poses and local-space FEM triangle geometry, contact forces, and energy balance. Works on already-computed frames even while the simulation status is still 'running'. Units: time_s and dt_used_s in seconds (s); deformed_positions and fragment positions in active length_unit ('mm' by default, or 'm'); surface_positions_m, surface_reference_positions_m, position_m, max_crack_self_penetration_m, and fragment mesh vertices_m in meters (m); displacements in mm; stresses in MPa; plastic strain, damage D, and split_face_count dimensionless; forces and crack_self_contact_force_n in Newtons (N); velocities in m/s and rad/s; energies in Joules (dimensionless/J). Example: {\"frame_index\": 10, \"include_mesh_fields\": true, \"include_fragment_meshes\": true}. Common errors: SIMULATION_NOT_FOUND (run bake_coupled_simulation first), FRAME_OUT_OF_RANGE, PART_NOT_FOUND, INVALID_ARGUMENT. Next step: scrub additional frame indices for timeline playback or fetch cached fragment geometry once via GET /api/coupled-sim/fragments/:sim_id.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "simulation_id": {
                        "type": "string",
                        "description": "Optional cached or currently running simulation ID returned by bake_coupled_simulation (defaults to the most recent simulation)"
                    },
                    "frame_index": {
                        "type": "integer",
                        "description": "Zero-based timeline frame index to retrieve (dimensionless integer; defaults to the latest solved frame if neither frame_index nor time_s is supplied)"
                    },
                    "time_s": {
                        "type": "number",
                        "description": "Target physical simulation timestamp in seconds (s); selects the nearest cached frame when frame_index is omitted"
                    },
                    "part_id": {
                        "type": "string",
                        "description": "Optional part ID filter to return field arrays only for a single part"
                    },
                    "include_mesh_fields": {
                        "type": "boolean",
                        "description": "If true (default), includes per-node deformed_positions, displacements_mm, nodal_von_mises_mpa, nodal_equiv_plastic_strain, nodal_damage, and active exterior FEM surface mesh arrays (surface_positions_m, surface_reference_positions_m, surface_indices, surface_node_indices); set false for lightweight scalar summary"
                    },
                    "include_fragment_meshes": {
                        "type": "boolean",
                        "description": "If true (defaults to include_mesh_fields), embeds each detached fragment's local-space triangle mesh (vertices_m, normals, indices) inside detached_fragments; set false when the client fetches fragment meshes once via GET /api/coupled-sim/fragments/:sim_id"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override for coordinates ('mm' or 'm'; defaults to session length_unit)"
                    }
                }
            }),
        },
        // 44. sculpt_stroke
        ToolDefinition {
            name: "sculpt_stroke".to_string(),
            description: "Applies an organic digital sculpting brush stroke (standard, clay_buildup, inflate, smooth, flatten, crease, move, snake_hook) with XYZ/radial symmetry and optional Dynamic Topology (Dyntopo) local adaptive edge split/collapse/flip remeshing to a part's parametric FeatureTree. Units: brush 'radius' (or 'radius_mm'), 'dyntopo_constant_detail' (or 'dyntopo_constant_mm'), and point positions/deltas are in active length_unit ('mm' by default, or 'm'; 'radius_mm' and 'dyntopo_constant_mm' are always in mm); strength, ratios, split/collapse factors, radial_count, and surface normals are dimensionless. Example: {\"part_id\": \"clay_1\", \"brush\": \"clay_buildup\", \"radius_mm\": 12.0, \"strength\": 0.6, \"symmetry_x\": true, \"dyntopo_enabled\": true, \"points\": [{\"position\": [16.0, 0.0, 31.0], \"normal\": [0.46, 0.0, 0.88], \"delta\": [1.5, 0.0, 3.0]}]}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (empty/non-string part_id, unknown brush/falloff/mode, non-positive radius, strength outside [0.0, 2.0], radial_count outside 1..=32, non-positive dyntopo ratios/factors, or any supplied non-null argument / points[i].position|normal|delta element with an invalid JSON type), CAD_EVALUATION_ERROR. Next step: call 'validate_mesh' to verify watertight manifoldness, 'subdivide_mesh' to refine globally, or 'export_stl' to export.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID to sculpt"
                    },
                    "brush": {
                        "type": "string",
                        "enum": ["standard", "clay_buildup", "inflate", "smooth", "flatten", "crease", "pinch", "move", "grab", "snake_hook"],
                        "description": "Organic sculpt brush mode (default 'standard')"
                    },
                    "radius": {
                        "type": "number",
                        "description": "Brush radius in active length_unit (mm by default, or m)"
                    },
                    "radius_mm": {
                        "type": "number",
                        "description": "Optional explicit brush radius always expressed in millimeters (mm, default 12.0 when neither radius nor radius_mm is given)"
                    },
                    "strength": {
                        "type": "number",
                        "description": "Normalized brush intensity in [0.0, 2.0] (dimensionless, default 0.55)"
                    },
                    "invert": {
                        "type": "boolean",
                        "description": "Inverts displacement direction (ZSub carve instead of ZAdd buildup, default false)"
                    },
                    "falloff": {
                        "type": "string",
                        "enum": ["smooth", "linear", "sharp", "plateau"],
                        "description": "Radial brush attenuation profile (default 'smooth')"
                    },
                    "symmetry_x": {
                        "type": "boolean",
                        "description": "Mirror stroke across YZ plane (X=0, default false)"
                    },
                    "symmetry_y": {
                        "type": "boolean",
                        "description": "Mirror stroke across XZ plane (Y=0, default false)"
                    },
                    "symmetry_z": {
                        "type": "boolean",
                        "description": "Mirror stroke across XY plane (Z=0, default false)"
                    },
                    "radial_count": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 32,
                        "description": "Radial symmetry sector count around axis (dimensionless integer in 1..=32, default 1)"
                    },
                    "auto_subdivide": {
                        "type": "boolean",
                        "description": "Pre-refine coarse triangles inside brush footprint before Dyntopo (default true)"
                    },
                    "dyntopo_enabled": {
                        "type": "boolean",
                        "description": "Enable local Dynamic Topology edge split/collapse/flip remeshing during stroke (default true)"
                    },
                    "dyntopo_mode": {
                        "type": "string",
                        "enum": ["relative", "constant"],
                        "description": "Dyntopo detail sizing mode: 'relative' to brush radius or 'constant' world edge target (default 'relative')"
                    },
                    "dyntopo_detail_ratio": {
                        "type": "number",
                        "description": "Relative target edge length factor relative to brush radius (dimensionless > 0, default 0.22)"
                    },
                    "dyntopo_constant_detail": {
                        "type": "number",
                        "description": "Constant Dyntopo target edge length in active length_unit (mm by default, or m)"
                    },
                    "dyntopo_constant_mm": {
                        "type": "number",
                        "description": "Optional constant Dyntopo target edge length always in millimeters (mm, default 1.8)"
                    },
                    "dyntopo_split_factor": {
                        "type": "number",
                        "description": "Upper edge length split multiplier for Dyntopo remeshing (dimensionless, default 1.48)"
                    },
                    "dyntopo_collapse_factor": {
                        "type": "number",
                        "description": "Lower edge length collapse multiplier for Dyntopo remeshing (dimensionless, default 0.48)"
                    },
                    "points": {
                        "type": "array",
                        "description": "Ordered stroke samples [{position, normal, delta}]; defaults to a single top-center stamp if omitted",
                        "items": {
                            "type": "object",
                            "properties": {
                                "position": {
                                    "type": "array",
                                    "items": { "type": "number" },
                                    "minItems": 3,
                                    "maxItems": 3,
                                    "description": "Sample hit coordinates [x, y, z] in active length_unit (mm by default, or m)"
                                },
                                "normal": {
                                    "type": "array",
                                    "items": { "type": "number" },
                                    "minItems": 3,
                                    "maxItems": 3,
                                    "description": "Unit surface normal [nx, ny, nz] at sample (dimensionless)"
                                },
                                "delta": {
                                    "type": "array",
                                    "items": { "type": "number" },
                                    "minItems": 3,
                                    "maxItems": 3,
                                    "description": "Optional drag displacement vector [dx, dy, dz] in active length_unit (mm by default, or m)"
                                }
                            },
                            "required": ["position"]
                        }
                    },
                    "project_to_surface": {
                        "type": "boolean",
                        "description": "Snap stroke points onto closest mesh surface and auto-sample surface normals (default false)"
                    },
                    "ray_direction": {
                        "type": "array",
                        "items": { "type": "number" },
                        "minItems": 3,
                        "maxItems": 3,
                        "description": "Optional projection ray direction [dx,dy,dz] (e.g. [0,1,0] from front view) to snap points onto first surface hit"
                    },
                    "masks": {
                        "type": "array",
                        "items": { "type": "object" },
                        "description": "Optional mask shapes [{type:'sphere'|'box', center|min|max, radius?, feather?, invert?}]"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override ('mm' or 'm'; defaults to session length_unit)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 45. subdivide_mesh
        ToolDefinition {
            name: "subdivide_mesh".to_string(),
            description: "Applies global watertight 1-to-4 edge-midpoint subdivision with optional Taubin volume-preserving smoothing to a CAD or sculpting part in the parametric FeatureTree. Units: linear bounding box and volume in active length_unit ('mm' by default, or 'm'); iterations and smooth_factor are dimensionless. Example: {\"part_id\": \"clay_1\", \"iterations\": 1, \"smooth_factor\": 0.12}. Common errors: PART_NOT_FOUND, INVALID_ARGUMENT (empty/non-string part_id, iterations not an integer in 1..=3, smooth_factor not a number in [0.0, 1.0]), CAD_EVALUATION_ERROR. Next step: apply 'sculpt_stroke' on the higher-resolution surface or 'validate_mesh' to verify topology.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": {
                        "type": "string",
                        "description": "Target part ID to subdivide"
                    },
                    "iterations": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 3,
                        "description": "Number of 1-to-4 subdivision passes in 1..=3 (dimensionless integer, default 1)"
                    },
                    "smooth_factor": {
                        "type": "number",
                        "description": "Taubin volume-preserving smoothing strength in [0.0, 1.0] (dimensionless, default 0.12)"
                    },
                    "length_unit": {
                        "type": "string",
                        "enum": ["mm", "m"],
                        "description": "Optional per-call length unit override for returned bounding_box and volume ('mm' or 'm'; defaults to session length_unit)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 64. raycast_surface
        ToolDefinition {
            name: "raycast_surface".to_string(),
            description: "Queries exact 3D surface positions and normals via rays, closest points, or viewport screen UVs/pixels. Units: mm|m. Example: {}. Common errors: PART_NOT_FOUND. Next step: sculpt_stroke.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "direction": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "rays": { "type": "array", "items": { "type": "object" } },
                    "point": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "closest_points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 } },
                    "screen_points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 } },
                    "pixels": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 } },
                    "camera_preset": { "type": "string", "enum": ["isometric", "iso", "front", "back", "left", "right", "top", "bottom"] },
                    "camera_orbit": { "type": "object" },
                    "width": { "type": "integer", "minimum": 1, "maximum": 4096 },
                    "height": { "type": "integer", "minimum": 1, "maximum": 4096 },
                    "all_hits": { "type": "boolean" },
                    "max_distance": { "type": "number" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id"]
            }),
        },
        // 65. remesh_mesh
        ToolDefinition {
            name: "remesh_mesh".to_string(),
            description: "Watertight Surface-Nets Voxel Remesher that merges overlapping solids and eliminates slivers. Units: mm|m. Example: {}. Common errors: PART_NOT_FOUND. Next step: validate_mesh.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "voxel_size": { "type": "number" },
                    "smooth_iterations": { "type": "integer", "minimum": 0, "maximum": 20 },
                    "reproject_strength": { "type": "number", "minimum": 0.0, "maximum": 1.0 },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id"]
            }),
        },
        // 46. manage_feature
        ToolDefinition {
            name: "manage_feature".to_string(),
            description: "Deletes, suppresses, or unsuppresses a node in a part's FeatureTree with transactional rollback on rebuild failure and FEA STALE invalidation.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string", "description": "Target part ID" },
                    "feature_id": { "type": "string", "description": "UUID of the feature node" },
                    "action": { "type": "string", "enum": ["delete", "suppress", "unsuppress"], "description": "Operation to perform on the feature node" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"], "description": "Optional per-call length unit override" }
                },
                "required": ["part_id", "feature_id", "action"]
            }),
        },
        // 47. update_part
        ToolDefinition {
            name: "update_part".to_string(),
            description: "Updates a part's name, engineering material (bumping revision and syncing mass/inertia), fixed state, or visual display color in 1 call (updating color does not invalidate FEA). Units: none for name/color/is_fixed; material properties in registry units (kg/m^3, GPa, MPa). Example: {\"part_id\": \"bracket_1\", \"color\": \"#E53935\"}. Common errors: PART_NOT_FOUND, UNKNOWN_MATERIAL, INVALID_ARGUMENT. Next step: call 'capture_viewport' or 'export_3mf'/'export_glb' to inspect or export colored parts.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string", "description": "Target part ID" },
                    "name": { "type": "string", "description": "Optional new non-empty label" },
                    "material": { "type": "string", "description": "Optional material ID or alias from registry" },
                    "is_fixed": { "type": "boolean", "description": "Optional static fixation state in physics" },
                    "color": {
                        "type": ["string", "array", "null"],
                        "description": "Optional visual color override (#RRGGBB, #RRGGBBAA, #RGB, named color like 'red'/'blue'/'gold', or [r,g,b]/[r,g,b,a] in [0,1]); pass null, '', 'default', or 'reset' to clear back to the material default color"
                    },
                    "collider_type": {
                        "type": ["string", "null"],
                        "description": "Physics collider override ('auto'|'trimesh'|'convex_hull'|'compound'|'cube'|'sphere'|'cylinder'|null)"
                    }
                },
                "required": ["part_id"]
            }),
        },
        // 48. clone_part
        ToolDefinition {
            name: "clone_part".to_string(),
            description: "Deeply clones an existing part (DAG, material, color, mesh) with optional translation, rotation, fixed flag, color override, and requirements copy.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "source_part_id": { "type": "string", "description": "Source part ID to clone" },
                    "new_part_id": { "type": "string", "description": "Optional unique destination part ID" },
                    "name": { "type": "string", "description": "Optional new part label" },
                    "translation": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Optional [x,y,z] offset in active length_unit" },
                    "rotation_deg": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Optional [rx,ry,rz] rotation in degrees" },
                    "is_fixed": { "type": "boolean", "description": "Optional override for is_fixed" },
                    "color": { "type": ["string", "array", "null"], "description": "Optional visual color override for the cloned part (inherits source part color if omitted; pass null/'reset' to clear)" },
                    "copy_requirements": { "type": "boolean", "description": "Copy per-part design requirements (default false)" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"], "description": "Optional length unit override" }
                },
                "required": ["source_part_id"]
            }),
        },
        // 49. manage_joint
        ToolDefinition {
            name: "manage_joint".to_string(),
            description: "Deletes, enables/disables (clutch engagement), or modifies parameters (anchors, axes, limits, ratio, teeth, enabled, contacts_enabled, contact_exclusion_radius) of an existing kinematic joint while preserving attached motors.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_id": { "type": "string", "description": "Target joint ID" },
                    "action": { "type": "string", "enum": ["delete", "modify", "enable", "disable"], "description": "Joint management action" },
                    "params": { "type": "object", "description": "Joint params: anchor_a/b, axis/a/b, limits, limits_unit, ratio, teeth_a/b, enabled, contacts_enabled, contact_exclusion_radius (mm|m)" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"], "description": "Optional length unit override" }
                },
                "required": ["joint_id", "action"]
            }),
        },
        // 50. reset_physics_state
        ToolDefinition {
            name: "reset_physics_state".to_string(),
            description: "Resets physics body poses, velocities, solver accumulators, and simulation clock to t=0 while keeping parts, joints, and motor settings.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {}
            }),
        },
        // 51. clear_scene
        ToolDefinition {
            name: "clear_scene".to_string(),
            description: "Clears all parts, joints, FEA results, coupled simulations, and requirements for a clean start.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "clear_custom_materials": { "type": "boolean", "description": "Also reset custom materials (default false)" },
                    "reset_units": { "type": "boolean", "description": "Reset active length_unit to 'mm' (default false)" }
                }
            }),
        },
        // 52. extrude_sketch
        ToolDefinition {
            name: "extrude_sketch".to_string(),
            description: "Extrudes (add, cut, or intersect) a 2D polygon or curve profile with optional holes, per-vertex fillets, draft, twist, or through_all on a principal, datum, or face plane.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "profile": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }, "minItems": 3 },
                    "segments": { "type": "array", "items": { "type": "object" } },
                    "holes": { "type": "array", "items": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }, "minItems": 3 } },
                    "hole_segments": { "type": "array", "items": { "type": "array", "items": { "type": "object" } } },
                    "depth": { "type": "number", "exclusiveMinimum": 0.0 },
                    "plane": { "description": "'xy'|'xz'|'yz' or {kind:'offset_principal'|'custom'|'datum_ref'|'face_ref', ...}" },
                    "operation": { "type": "string", "enum": ["add", "cut", "intersect"] },
                    "through_all": { "type": "boolean" },
                    "draft_angle_deg": { "type": "number" },
                    "twist_deg": { "type": "number" },
                    "corner_fillet_radius": { "type": "number", "minimum": 0.0 },
                    "vertex_fillets": { "type": "array", "items": { "type": "object" } },
                    "centered": { "type": "boolean" },
                    "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "rotation_deg": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id"]
            }),
        },
        // 52b. define_datum
        ToolDefinition {
            name: "define_datum".to_string(),
            description: "Creates or updates a named 3D datum plane or axis (offset_principal, three_points, from_face, from_datum/angled, origin_normal) for sketch planes.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "name": { "type": "string" },
                    "kind": { "type": "string", "enum": ["plane", "axis"] },
                    "method": { "type": "string", "enum": ["auto", "offset_principal", "three_points", "from_face", "from_datum", "angled", "origin_normal"] },
                    "base": { "type": "string", "enum": ["xy", "xz", "yz"] },
                    "source_datum": { "type": "string" },
                    "face": { "type": "string" },
                    "offset": { "type": "number" },
                    "angle_deg": { "type": "number" },
                    "datum_axis": { "type": "string" },
                    "axis_origin": { "type": "array" },
                    "axis_direction": { "type": "array" },
                    "origin": { "type": "array" },
                    "normal": { "type": "array" },
                    "direction": { "type": "array" },
                    "u_axis": { "type": "array" },
                    "points": { "type": "array" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "name"]
            }),
        },
        // 52c. loft_profiles
        ToolDefinition {
            name: "loft_profiles".to_string(),
            description: "Lofts 2+ planar 2D sections into a 3D solid with spline interpolation, seam alignment, guide curves, or hollow wall_thickness.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "sections": {
                        "type": "array",
                        "minItems": 2,
                        "items": {
                            "type": "object",
                            "properties": {
                                "profile": {
                                    "type": "array",
                                    "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                                    "description": "2D boundary points [[u,v],...] in mm|m"
                                },
                                "segments": {
                                    "type": "array",
                                    "items": { "type": "object" },
                                    "description": "2D curve segments (line|arc|circle|bezier|naca) in mm|m"
                                },
                                "holes": {
                                    "type": "array",
                                    "description": "Inner hole loops [[[u,v],...]] in mm|m"
                                },
                                "hole_segments": {
                                    "type": "array",
                                    "description": "Inner hole curve segment loops in mm|m"
                                },
                                "plane": {
                                    "description": "Section plane: 'xy'|'xz'|'yz' or {base|datum|face, offset}|{origin, normal, u_axis} in mm|m"
                                },
                                "z_offset": { "type": "number", "description": "Z offset on XY plane in mm|m" },
                                "offset": { "type": "number", "description": "Plane offset in mm|m" },
                                "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Custom plane origin [x,y,z] in mm|m" },
                                "normal": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Custom plane normal [nx,ny,nz] (dimensionless)" },
                                "u_axis": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Custom plane U axis [ux,uy,uz] (dimensionless)" },
                                "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Section center offset [x,y,z] in mm|m" },
                                "corner_fillet_radius": { "type": "number", "minimum": 0.0, "description": "Uniform corner fillet radius in mm|m" },
                                "vertex_fillets": { "type": "array", "items": { "type": "object" }, "description": "Per-vertex fillets [{vertex_index, radius}] in mm|m" },
                                "twist_deg": { "type": "number", "description": "In-plane rotation in deg" },
                                "scale": { "type": "number", "description": "In-plane uniform scale factor (dimensionless)" },
                                "pivot": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2, "description": "2D pivot [u,v] in mm|m" }
                            }
                        }
                    },
                    "guide_curves": { "type": "array", "items": { "type": "array" } },
                    "interpolation": { "type": "string", "enum": ["linear", "smooth_spline"] },
                    "seam_alignment": { "type": "string", "enum": ["auto_min_twist", "fixed_index"] },
                    "wall_thickness": { "type": "number", "minimum": 0.0, "description": "Hollow wall thickness in mm|m" },
                    "u_samples": { "type": "integer", "minimum": 8, "description": "Circumferential samples (dimensionless)" },
                    "v_substeps": { "type": "integer", "minimum": 1, "description": "Longitudinal subdivisions (dimensionless)" },
                    "closed_caps": { "type": "boolean", "description": "Keep sharp boundary caps (default true)" },
                    "operation": { "type": "string", "enum": ["add", "cut", "intersect"] },
                    "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Position [x,y,z] in mm|m" },
                    "rotation_deg": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Rotation [rx,ry,rz] in deg" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "sections"]
            }),
        },
        // 52d. sweep_profile
        ToolDefinition {
            name: "sweep_profile".to_string(),
            description: "Sweeps a closed 2D profile (+ optional holes) along a 3D spline, polyline, or helix using RMF/Frenet/fixed_up orientation with twist and taper.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "profile": {
                        "type": "array",
                        "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                        "description": "2D boundary points [[u,v],...] in mm|m"
                    },
                    "segments": { "type": "array", "items": { "type": "object" } },
                    "holes": { "type": "array" },
                    "hole_segments": { "type": "array" },
                    "corner_fillet_radius": { "type": "number", "minimum": 0.0, "description": "Corner fillet radius in mm|m" },
                    "vertex_fillets": { "type": "array", "items": { "type": "object" }, "description": "Per-vertex fillets [{vertex_index, radius}] in mm|m" },
                    "path": {
                        "type": "object",
                        "properties": {
                            "kind": { "type": "string", "enum": ["polyline", "spline", "helix"] },
                            "points": {
                                "type": "array",
                                "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                                "description": "3D path points [[x,y,z],...] in mm|m"
                            },
                            "radius": { "type": "number", "description": "Helix radius in mm|m" },
                            "pitch": { "type": "number", "description": "Helix pitch in mm|m" },
                            "turns": { "type": "number", "description": "Helix turns (dimensionless)" },
                            "center": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Helix center [x,y,z] in mm|m" },
                            "axis": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Helix axis [ax,ay,az] (dimensionless)" },
                            "is_right_hand": { "type": "boolean" }
                        }
                    },
                    "orientation": { "description": "'rmf'|'frenet'|{kind:'fixed_up',up:[x,y,z]}" },
                    "twist_deg": { "type": "number", "description": "Total twist along sweep in deg" },
                    "scale_end": { "type": "number", "exclusiveMinimum": 0.0, "description": "End scale factor (dimensionless)" },
                    "scale_points": {
                        "type": "array",
                        "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                        "description": "Piecewise-linear [s, scale] taper pairs (dimensionless)"
                    },
                    "path_segments": { "type": "integer", "minimum": 4, "description": "Path sample segments (dimensionless)" },
                    "operation": { "type": "string", "enum": ["add", "cut", "intersect"] },
                    "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Position [x,y,z] in mm|m" },
                    "rotation_deg": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Rotation [rx,ry,rz] in deg" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "path"]
            }),
        },
        // 52e. modify_body_shape
        ToolDefinition {
            name: "modify_body_shape".to_string(),
            description: "Applies mold draft ('draft'), structural rib ('rib'), parametric surface thicken ('thicken'), or half-space plane cut ('split_body').".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "action": { "type": "string", "enum": ["draft", "rib", "thicken", "split_body"] },
                    "faces": { "type": "array", "items": { "type": "string" } },
                    "angle_deg": { "type": "number" },
                    "neutral_origin": { "type": "array" },
                    "pull_direction": { "type": "array" },
                    "path_2d": { "type": "array" },
                    "plane": { "description": "'xy'|'xz'|'yz'|obj" },
                    "thickness": { "type": "number" },
                    "depth": { "type": "number" },
                    "draft_angle_deg": { "type": "number" },
                    "points_grid": { "type": "array" },
                    "thickness_grid": { "type": "array" },
                    "symmetric": { "type": "boolean" },
                    "plane_origin": { "type": "array" },
                    "plane_normal": { "type": "array" },
                    "keep": { "type": "string", "enum": ["positive", "negative"] },
                    "operation": { "type": "string", "enum": ["add", "cut", "intersect"] },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "action"]
            }),
        },
        // 53. linear_pattern
        ToolDefinition {
            name: "linear_pattern".to_string(),
            description: "Creates a 1D or 2D linear pattern of a feature node or the entire solid part.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "feature_id": { "type": "string" },
                    "direction": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "count": { "type": "integer", "minimum": 2 },
                    "spacing": { "type": "number", "exclusiveMinimum": 0.0 },
                    "direction_2": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "count_2": { "type": "integer", "minimum": 2 },
                    "spacing_2": { "type": "number", "exclusiveMinimum": 0.0 },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "direction", "count", "spacing"]
            }),
        },
        // 54. circular_pattern
        ToolDefinition {
            name: "circular_pattern".to_string(),
            description: "Creates a circular array of a feature node or the entire solid part around an axis.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "feature_id": { "type": "string" },
                    "axis_origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "axis_direction": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "count": { "type": "integer", "minimum": 2 },
                    "total_angle_deg": { "type": "number" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "count"]
            }),
        },
        // 55. mirror_part
        ToolDefinition {
            name: "mirror_part".to_string(),
            description: "Mirrors a part across a coordinate or custom plane, preserving outward normals (optionally keeping original or writing to new_part_id).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "plane": { "description": "Mirror plane: 'xy'|'xz'|'yz' or {origin, normal}" },
                    "new_part_id": { "type": "string" },
                    "keep_original": { "type": "boolean" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "plane"]
            }),
        },
        // 56. mate_parts
        ToolDefinition {
            name: "mate_parts".to_string(),
            description: "Aligns two assembly parts face-to-face ('coincident' with optional offset/flush) or axis-to-axis ('concentric').".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "moving_part_id": { "type": "string" },
                    "moving_face": { "description": "Named face or selector object on moving_part_id" },
                    "target_part_id": { "type": "string" },
                    "target_face": { "description": "Named face or selector object on target_part_id" },
                    "mate_type": { "type": "string", "enum": ["coincident", "concentric"] },
                    "flush": { "type": "boolean" },
                    "offset": { "type": "number" },
                    "axial_offset": { "type": "number" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["moving_part_id", "moving_face", "target_part_id", "target_face"]
            }),
        },
        // 57. measure_distance
        ToolDefinition {
            name: "measure_distance".to_string(),
            description: "Measures exact minimum surface distance, centroid distance, normal angle, and coaxiality between two parts or selected faces.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_a": { "type": "string" },
                    "face_a": { "description": "Optional face selector on part_a" },
                    "part_b": { "type": "string" },
                    "face_b": { "description": "Optional face selector on part_b" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_a", "part_b"]
            }),
        },
        // 58. fillet_edges
        ToolDefinition {
            name: "fillet_edges".to_string(),
            description: "Fillets sharp convex or concave edges on a part (optionally filtered by face_a/face_b) preserving watertightness and FEA convergence.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "radius": { "type": "number" },
                    "radius_start": { "type": "number" },
                    "radius_end": { "type": "number" },
                    "radius_points": { "type": "array" },
                    "face_a": { "type": "string" },
                    "face_b": { "type": "string" },
                    "segments": { "type": "integer", "minimum": 2 },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id"]
            }),
        },
        // 59. chamfer_edges
        ToolDefinition {
            name: "chamfer_edges".to_string(),
            description: "Chamfers sharp edges on a part (optionally filtered by face_a/face_b) with watertight planar bevels.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "distance": { "type": "number", "exclusiveMinimum": 0.0 },
                    "face_a": { "type": "string", "description": "Optional face filter A" },
                    "face_b": { "type": "string", "description": "Optional face filter B" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "distance"]
            }),
        },
        // 60. shell_part
        ToolDefinition {
            name: "shell_part".to_string(),
            description: "Hollows out a solid part leaving uniform wall_thickness with specified open_faces removed.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "wall_thickness": { "type": "number", "exclusiveMinimum": 0.0 },
                    "open_faces": { "type": "array", "items": { "type": "string" }, "description": "Faces to open" },
                    "length_unit": { "type": "string", "enum": ["mm", "m"] }
                },
                "required": ["part_id", "wall_thickness"]
            }),
        },
        // 61. export_step
        ToolDefinition {
            name: "export_step".to_string(),
            description: "Exports analytical B-Rep CAD part(s) as ISO 10303-21 AP214 STEP in engineering millimeters (or faceted planar B-Rep when allow_faceted_fallback is true). Units: mm (ISO 10303-21 AP214 STEP always exports in engineering millimeters). Example: {\"part_id\": \"housing_1\", \"filepath\": \"housing.step\", \"allow_faceted_fallback\": true}. Common errors: BREP_BOOLEAN_ERROR, INVALID_ARGUMENT (filepath outside workspace sandbox or non-analytical mesh ops without allow_faceted_fallback). Next step: inspect the exported .step file in external CAD software or use export_3mf/export_stl for mesh-only workflows.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "part_ids": { "type": "array", "items": { "type": "string" } },
                    "filepath": { "type": "string", "description": "Destination .step path within workspace sandbox (or MCP_CAD_ALLOWED_OUTPUT_DIRS)" },
                    "allow_faceted_fallback": { "type": "boolean", "description": "If true, falls back to faceted planar B-Rep STEP when a part contains non-analytical features (twist, loft, sweep, curve_tube, fillet, boolean mesh). Default false." }
                },
                "required": ["filepath"]
            }),
        },
        // 62. export_3mf
        ToolDefinition {
            name: "export_3mf".to_string(),
            description: "Exports part(s) or full assembly as a 3MF container (millimeter unit, part names, material colors).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "part_ids": { "type": "array", "items": { "type": "string" } },
                    "filepath": { "type": "string", "description": "Destination .3mf path within workspace sandbox (or MCP_CAD_ALLOWED_OUTPUT_DIRS)" }
                },
                "required": ["filepath"]
            }),
        },
        // 63. export_glb
        ToolDefinition {
            name: "export_glb".to_string(),
            description: "Exports part(s) or full assembly as a binary glTF 2.0 (.glb) file with PBR materials.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "part_id": { "type": "string" },
                    "part_ids": { "type": "array", "items": { "type": "string" } },
                    "filepath": { "type": "string", "description": "Destination .glb path within workspace sandbox (or MCP_CAD_ALLOWED_OUTPUT_DIRS)" },
                    "glb_unit": { "type": "string", "enum": ["m", "mm"] }
                },
                "required": ["filepath"]
            }),
        },
    ]
}

/// Dispatches an MCP tool call using `SharedState` so long-running solvers (`run_fea_analysis`,
/// `bake_coupled_simulation`) do not hold the global `EngineState` lock during solve/wait (`BUG-04`).
pub fn dispatch_tool_shared(
    name: &str,
    args: &Value,
    state: &SharedState,
) -> Result<ToolCallResult, ServerError> {
    match name {
        "run_fea_analysis" => {
            let res = fea::run_fea_analysis_shared(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "bake_coupled_simulation" => {
            let res = coupled_sim::bake_coupled_simulation_shared(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "query_simulation_frame" => {
            let (unit, manager) = {
                let guard = state.read();
                (guard.resolve_length_unit(args)?, std::sync::Arc::clone(&guard.coupled_sim))
            };
            let res = coupled_sim::query_cached_frame_from_manager(args, &manager, unit)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        _ => {
            let mut engine = state.write();
            dispatch_tool(name, args, &mut engine)
        }
    }
}

/// Dispatches an MCP tool call by name to the appropriate handler.
pub fn dispatch_tool(
    name: &str,
    args: &Value,
    state: &mut EngineState,
) -> Result<ToolCallResult, ServerError> {
    match name {
        "set_units" => {
            let res = cad::set_units(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "create_part" => {
            let res = cad::create_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "list_parts" => {
            let res = cad::list_parts(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "delete_part" => {
            let res = cad::delete_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "add_feature_primitive" => {
            let res = cad::add_feature_primitive(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "cut_hole" => {
            let res = cad::cut_hole(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "modify_feature" => {
            let res = cad::modify_feature(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "get_feature_tree" => {
            let res = cad::get_feature_tree(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "cut_helical_groove" => {
            let res = cad::cut_helical_groove(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "boolean_difference" => {
            let res = cad::boolean_difference(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "create_joint" => {
            let res = physics::create_joint(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "set_joint_motor" => {
            let res = physics::set_joint_motor(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "run_physics_simulation" => {
            let res = physics::run_physics_simulation(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "get_part_load_cases" => {
            let res = physics::get_part_load_cases(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "run_fea_analysis" => {
            let res = fea::run_fea_analysis(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "run_fea_from_simulation" => {
            let res = fea::run_fea_from_simulation(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "get_fea_heatmap_image" => {
            let res = fea::get_fea_heatmap_image(args, state)?;
            let b64 = res.get("image_base64").and_then(|v| v.as_str()).unwrap_or("").to_string();
            ToolCallResult::image_and_json(&res, b64).map_err(ServerError::Json)
        }
        "capture_viewport" => {
            let res = render::capture_viewport(args, state)?;
            let b64 = res.get("image_base64").and_then(|v| v.as_str()).unwrap_or("").to_string();
            ToolCallResult::image_and_json(&res, b64).map_err(ServerError::Json)
        }
        "export_stl" => {
            let res = cad::export_stl(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "tessellate_part" => {
            let res = cad::tessellate_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "import_stl" => {
            let res = cad::import_stl(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "get_simulation_metrics_json" => {
            let res = metrics::get_simulation_metrics_json(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "open_preview_window" => {
            let res = render::open_preview_window(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "query_part_geometry" => {
            let res = cad::query_part_geometry(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "boolean_union" => {
            let res = cad::boolean_union(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "boolean_intersection" => {
            let res = cad::boolean_intersection(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "transform_part" => {
            let res = cad::transform_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "define_material" => {
            let res = cad::define_material(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "batch_cad_operations" => batch::batch_cad_operations_tool(args, state),
        "validate_mesh" => {
            let res = cad::validate_mesh_tool(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "optimize_feature_tree" => {
            let res = cad::optimize_feature_tree(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "save_project" => {
            let res = project::save_project(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "load_project" => {
            let res = project::load_project(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "set_requirements" => {
            let res = requirements::set_requirements(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "check_requirements" => {
            let res = requirements::check_requirements(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "get_scene_summary" => {
            let res = metrics::get_scene_summary(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "check_gear_strength" => {
            let res = cad::check_gear_strength(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "analyze_mechanism" => {
            let res = physics::analyze_mechanism(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "check_interference" => {
            let res = physics::check_interference(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "sweep_joint" => {
            let res = physics::sweep_joint(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "apply_recipe" => {
            let res = recipes::apply_recipe(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "bake_coupled_simulation" => {
            let res = coupled_sim::bake_coupled_simulation(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "query_simulation_frame" => {
            let res = coupled_sim::query_simulation_frame(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "sculpt_stroke" => {
            let res = cad::sculpt_stroke(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "subdivide_mesh" => {
            let res = cad::subdivide_mesh(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "raycast_surface" => {
            let res = cad::raycast_surface(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "remesh_mesh" => {
            let res = cad::remesh_mesh(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "manage_feature" => {
            let res = cad::manage_feature(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "update_part" => {
            let res = cad::update_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "clone_part" => {
            let res = cad::clone_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "manage_joint" => {
            let res = physics::manage_joint(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "reset_physics_state" => {
            let res = physics::reset_physics_state(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "clear_scene" => {
            let res = project::clear_scene(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "extrude_sketch" => {
            let res = modeling::extrude_sketch(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "define_datum" => {
            let res = modeling::define_datum(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "loft_profiles" => {
            let res = modeling::loft_profiles(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "sweep_profile" => {
            let res = modeling::sweep_profile(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "modify_body_shape" => {
            let res = modeling::modify_body_shape(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "linear_pattern" => {
            let res = modeling::linear_pattern(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "circular_pattern" => {
            let res = modeling::circular_pattern(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "mirror_part" => {
            let res = modeling::mirror_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "mate_parts" => {
            let res = assembly::mate_parts(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "measure_distance" => {
            let res = assembly::measure_distance(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "fillet_edges" => {
            let res = modeling::fillet_edges(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "chamfer_edges" => {
            let res = modeling::chamfer_edges(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "shell_part" => {
            let res = modeling::shell_part(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "export_step" => {
            let res = export_ops::export_step(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "export_3mf" => {
            let res = export_ops::export_3mf(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        "export_glb" => {
            let res = export_ops::export_glb(args, state)?;
            ToolCallResult::json(&res).map_err(ServerError::Json)
        }
        other => Err(ServerError::ToolNotFound(other.to_string())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_opt02_tools_list_compact_budget_and_profiles() {
        let full = list_tools_for_profile(ToolProfile::Full);
        let json_bytes = serde_json::to_vec(&full).expect("serialize full tools/list");
        assert!(
            json_bytes.len() <= 52_000,
            "Expected compacted tools/list <= 52000 bytes, got {} bytes across {} tools",
            json_bytes.len(),
            full.len()
        );
        let eng = list_tools_for_profile(ToolProfile::Engineering);
        let basic = list_tools_for_profile(ToolProfile::CadBasic);
        assert!(eng.len() < full.len());
        assert!(basic.len() < eng.len());
        assert!(!eng.iter().any(|t| t.name == "sculpt_stroke"));
        assert!(!basic.iter().any(|t| t.name == "run_fea_analysis"));
    }

    #[test]
    fn test_bake_coupled_simulation_schema_documents_force_curve_and_named_faces() {
        let tools = list_tools();
        let bake = tools
            .iter()
            .find(|t| t.name == "bake_coupled_simulation")
            .expect("bake_coupled_simulation tool must exist");
        let props = bake.input_schema["properties"]
            .as_object()
            .expect("properties object");

        let fc = props.get("force_curve").expect("force_curve property");
        assert_eq!(fc["type"], json!("object"));
        assert!(fc["description"]
            .as_str()
            .is_some_and(|d| d.contains("ramp") && d.contains("duration_s")));
        let fc_props = fc["properties"]
            .as_object()
            .expect("force_curve.properties must be populated");
        for key in [
            "type",
            "amplitude",
            "duration_s",
            "start_s",
            "end_s",
            "frequency_hz",
            "phase_rad",
        ] {
            assert!(fc_props.contains_key(key), "missing force_curve.{key}");
        }
        assert_eq!(
            fc_props["type"]["enum"],
            json!(["constant", "ramp", "pulse", "sine"])
        );
        assert_eq!(fc_props["frequency_hz"]["description"], json!("Hz"));

        for key in ["fixed_faces", "loads"] {
            let desc = props[key]["description"]
                .as_str()
                .expect("description must exist");
            assert!(
                desc.contains("cap_bottom"),
                "{key} description must mention named faces: {desc}"
            );
        }
    }

    #[test]
    fn test_stage2b_loft_sweep_and_primitive_schemas_and_api_docs() {
        let tools = list_tools();

        let prim = tools
            .iter()
            .find(|t| t.name == "add_feature_primitive")
            .expect("add_feature_primitive must exist");
        let prim_params = prim.input_schema["properties"]["params"]["properties"]
            .as_object()
            .expect("add_feature_primitive.params.properties");
        assert_eq!(
            prim_params["operation"]["enum"],
            json!(["add", "cut", "intersect"])
        );
        assert_eq!(
            prim_params["cap_style"]["enum"],
            json!(["hemisphere", "flat"])
        );

        let loft = tools
            .iter()
            .find(|t| t.name == "loft_profiles")
            .expect("loft_profiles must exist");
        let loft_props = loft.input_schema["properties"]
            .as_object()
            .expect("loft_profiles.properties");
        assert_eq!(loft_props["closed_caps"]["type"], json!("boolean"));
        let sec_props = loft_props["sections"]["items"]["properties"]
            .as_object()
            .expect("loft_profiles.sections.items.properties");
        for key in [
            "profile",
            "segments",
            "holes",
            "hole_segments",
            "plane",
            "z_offset",
            "offset",
            "origin",
            "normal",
            "u_axis",
            "position",
            "corner_fillet_radius",
            "vertex_fillets",
            "twist_deg",
            "scale",
            "pivot",
        ] {
            assert!(sec_props.contains_key(key), "missing sections[].{key}");
        }

        let sweep = tools
            .iter()
            .find(|t| t.name == "sweep_profile")
            .expect("sweep_profile must exist");
        let sweep_props = sweep.input_schema["properties"]
            .as_object()
            .expect("sweep_profile.properties");
        assert!(sweep_props.contains_key("scale_points"));
        assert_eq!(
            sweep_props["scale_points"]["description"],
            json!("dimensionless")
        );
        let path_props = sweep_props["path"]["properties"]
            .as_object()
            .expect("sweep_profile.path.properties");
        assert_eq!(
            path_props["kind"]["enum"],
            json!(["polyline", "spline", "helix"])
        );
        for key in [
            "kind",
            "points",
            "radius",
            "pitch",
            "turns",
            "center",
            "axis",
            "is_right_hand",
        ] {
            assert!(path_props.contains_key(key), "missing path.{key}");
        }

        let md = render_api_reference_markdown();
        assert!(md.contains("`sections[].profile`"));
        assert!(md.contains("`sections[].twist_deg`"));
        assert!(md.contains("`path.kind`"));
        assert!(md.contains("(enum: add, cut, intersect)"));
        assert!(md.contains("(enum: polyline, spline, helix)"));
    }

    #[test]
    fn test_stage3b_export_step_schema_and_docs() {
        let all = build_all_tools();
        let raw_step = all
            .iter()
            .find(|t| t.name == "export_step")
            .expect("export_step must exist");
        for section in ["Units:", "Common errors:", "Next step:", "Example:"] {
            assert!(
                raw_step.description.contains(section),
                "export_step description missing '{section}'"
            );
        }
        let fallback_prop = &raw_step.input_schema["properties"]["allow_faceted_fallback"];
        assert_eq!(fallback_prop["type"], json!("boolean"));
        assert!(fallback_prop["description"]
            .as_str()
            .is_some_and(|d| d.contains("faceted planar B-Rep STEP")));

        let compact = list_tools();
        let compact_step = compact
            .iter()
            .find(|t| t.name == "export_step")
            .expect("compacted export_step must exist");
        assert_eq!(
            compact_step.input_schema["properties"]["allow_faceted_fallback"]["type"],
            json!("boolean")
        );

        let md = render_api_reference_markdown();
        assert!(md.contains("`allow_faceted_fallback`"));
    }
}
