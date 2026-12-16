//! MCP JSON-RPC 2.0 protocol structures and request dispatching.

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::state::SharedState;
use crate::tools::{dispatch_tool_shared, list_tools_for_profile};

/// MCP JSON-RPC 2.0 Request envelope.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JsonRpcRequest {
    pub jsonrpc: String,
    #[serde(default)]
    pub id: Option<Value>,
    pub method: String,
    #[serde(default)]
    pub params: Option<Value>,
}

/// MCP JSON-RPC 2.0 Response envelope.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JsonRpcResponse {
    pub jsonrpc: String,
    pub id: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<JsonRpcError>,
}

impl JsonRpcResponse {
    pub fn success(id: Option<Value>, result: Value) -> Self {
        Self {
            jsonrpc: "2.0".to_string(),
            id,
            result: Some(result),
            error: None,
        }
    }

    pub fn error(id: Option<Value>, error: JsonRpcError) -> Self {
        Self {
            jsonrpc: "2.0".to_string(),
            id,
            result: None,
            error: Some(error),
        }
    }
}

/// JSON-RPC 2.0 standard error payload.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JsonRpcError {
    pub code: i64,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub data: Option<Value>,
}

impl JsonRpcError {
    pub fn parse_error(msg: impl Into<String>) -> Self {
        Self {
            code: -32700,
            message: msg.into(),
            data: None,
        }
    }

    pub fn invalid_request(msg: impl Into<String>) -> Self {
        Self {
            code: -32600,
            message: msg.into(),
            data: None,
        }
    }

    pub fn method_not_found(msg: impl Into<String>) -> Self {
        Self {
            code: -32601,
            message: msg.into(),
            data: None,
        }
    }

    pub fn invalid_params(msg: impl Into<String>) -> Self {
        Self {
            code: -32602,
            message: msg.into(),
            data: None,
        }
    }

    pub fn internal_error(msg: impl Into<String>) -> Self {
        Self {
            code: -32603,
            message: msg.into(),
            data: None,
        }
    }
}

/// Tool definition matching the Model Context Protocol specification.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolDefinition {
    pub name: String,
    pub description: String,
    #[serde(rename = "inputSchema")]
    pub input_schema: Value,
}

/// Content element returned by an MCP tool invocation.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum ToolContent {
    #[serde(rename = "text")]
    Text { text: String },
    #[serde(rename = "image")]
    Image {
        data: String,
        #[serde(rename = "mimeType")]
        mime_type: String,
    },
}

/// Full result payload of an MCP `tools/call` response.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolCallResult {
    pub content: Vec<ToolContent>,
    #[serde(rename = "isError", skip_serializing_if = "Option::is_none")]
    pub is_error: Option<bool>,
}

impl ToolCallResult {
    pub fn text(text: impl Into<String>) -> Self {
        Self {
            content: vec![ToolContent::Text { text: text.into() }],
            is_error: None,
        }
    }

    pub fn json<T: Serialize>(value: &T) -> Result<Self, serde_json::Error> {
        let text = serde_json::to_string_pretty(value)?;
        Ok(Self::text(text))
    }

    pub fn image_and_json<T: Serialize>(value: &T, base64_png: String) -> Result<Self, serde_json::Error> {
        let text = serde_json::to_string_pretty(value)?;
        let mut content = vec![ToolContent::Text { text }];
        if !base64_png.is_empty() {
            content.push(ToolContent::Image {
                data: base64_png,
                mime_type: "image/png".to_string(),
            });
        }
        Ok(Self {
            content,
            is_error: None,
        })
    }

    pub fn error(message: impl Into<String>) -> Self {
        Self {
            content: vec![ToolContent::Text {
                text: message.into(),
            }],
            is_error: Some(true),
        }
    }
}

/// Concise agent operating instructions returned in the MCP `initialize` response (`instructions` field).
/// Summarizes `docs/AGENT_GUIDE.md` (~1550 chars).
pub const AGENT_INSTRUCTIONS: &str = "\
MCP-CAD Guide (docs/AGENT_GUIDE.md, SKILL.md): DO NOT read crates/ — contracts are in tool schemas.
1. PRIMITIVES (Z-up, [0,0,0], [-height/2, +height/2]):
- box: X[-w/2,+w/2], Y[-h/2,+h/2], Z[-d/2,+d/2]
- cylinder: r, Z[-h/2,+h/2]; cone: radius_bottom(-h/2)..radius_top(+h/2)
- sphere, revolve([[r,z]]/Z), polygon_prism, spur_gear, wheel_rim, helix/coil_spring, sculpt_clay_sphere/sculpt_bust_blank
- extrude_sketch: 2D profile+holes+corner_fillet_radius (xy|xz|yz); linear_pattern/circular_pattern/mirror_part; fillet_edges/chamfer_edges/shell_part
2. DAG & ASSEMBLY:
- 1st add_feature_primitive=base; next=auto csg_union; cut_hole/cut_helical_groove=auto csg_difference.
- CRUD: manage_feature(delete|suppress|unsuppress), update_part, clone_part, manage_joint, clear_scene.
- Assembly: mate_parts(coincident|concentric), measure_distance, create_joint, reset_physics_state; apply_recipe(flanged_bushing|stepped_shaft|gear_transmission|coil_spring).
3. UNITS, VIEW & SIM:
- length_unit='mm' (N, N*m, MPa, GPa, kg, deg; export_stl/import_stl default stl_unit='mm'; STEP/3MF='mm').
- Physics gravity=[0,0,-9.81] m/s^2; FEA defaults to standard TET10 (part_id or part_ids+tied_contacts).
- capture_viewport/get_fea_heatmap_image: 6 views+iso, camera_orbit, multiview_2x2, clip_plane, show_annotations; open_preview_window(--stl).
- Cycle: get_scene_summary -> set_requirements(auto_check:true) -> batch_cad_operations(as/$ref/vars/response_mode/post_check) -> validate_mesh -> query_part_geometry -> run_fea_analysis -> save_project.
- Edit bumps revision (FEA STALE); run_physics_simulation/bake_coupled_simulation run full duration; errors: isError=true JSON.";

/// Dispatches an MCP request and returns the optional JSON-RPC response.
pub async fn handle_request(req: JsonRpcRequest, state: &SharedState) -> Option<JsonRpcResponse> {
    let id = req.id.clone();
    let is_notification = id.is_none();

    match req.method.as_str() {
        "initialize" => {
            let (length_unit, units) = {
                let engine = state.read();
                (
                    engine.length_unit.as_str(),
                    engine.length_unit.units_metadata(),
                )
            };
            let result = json!({
                "protocolVersion": "2024-11-05",
                "capabilities": {
                    "tools": {}
                },
                "serverInfo": {
                    "name": "mcp-cad-engine",
                    "version": "0.1.0"
                },
                "instructions": AGENT_INSTRUCTIONS,
                "length_unit": length_unit,
                "units": units
            });
            Some(JsonRpcResponse::success(id, result))
        }
        "notifications/initialized" => {
            if is_notification {
                None
            } else {
                Some(JsonRpcResponse::success(id, json!({})))
            }
        }
        "ping" => Some(JsonRpcResponse::success(id, json!({}))),
        "tools/list" => {
            let profile = state.read().tool_profile;
            let tools = list_tools_for_profile(profile);
            Some(JsonRpcResponse::success(id, json!({ "tools": tools })))
        }
        "tools/call" => {
            let params = req.params.unwrap_or(Value::Null);
            let tool_name = params.get("name").and_then(|v| v.as_str());
            let arguments = params.get("arguments").cloned().unwrap_or(json!({}));

            let tool_name = match tool_name {
                Some(name) => name,
                None => {
                    return Some(JsonRpcResponse::error(
                        id,
                        JsonRpcError::invalid_params("Missing tool 'name' in arguments"),
                    ));
                }
            };

            let tool_name_owned = tool_name.to_string();
            let arguments_bg = arguments.clone();
            let state_bg = std::sync::Arc::clone(state);
            let tool_result = match tokio::task::spawn_blocking(move || {
                let t0 = std::time::Instant::now();
                let call_res = dispatch_tool_shared(&tool_name_owned, &arguments_bg, &state_bg);
                let is_err = call_res.is_err();
                let result = match call_res {
                    Ok(res) => res,
                    Err(err) => {
                        let mut existing_parts: Vec<String> = {
                            let engine = state_bg.read();
                            engine.parts.keys().cloned().collect()
                        };
                        existing_parts.sort();
                        let error_body = err.to_error_body_with_parts(Some(&existing_parts));
                        ToolCallResult::error(error_body.to_json_string())
                    }
                };
                if crate::live_sync::should_publish_for_tool(&tool_name_owned) {
                    let duration_ms = t0.elapsed().as_secs_f64() * 1000.0;
                    let mut engine = state_bg.write();
                    crate::live_sync::publish_live_snapshot(
                        &mut engine,
                        &tool_name_owned,
                        &arguments_bg,
                        is_err,
                        duration_ms,
                        "mcp-cad-server",
                    );
                }
                result
            })
            .await
            {
                Ok(res) => res,
                Err(join_err) => {
                    return Some(JsonRpcResponse::error(
                        id,
                        JsonRpcError::internal_error(format!(
                            "Tool execution task panicked or was cancelled: {join_err}"
                        )),
                    ));
                }
            };

            let res_value = match serde_json::to_value(&tool_result) {
                Ok(v) => v,
                Err(e) => {
                    return Some(JsonRpcResponse::error(
                        id,
                        JsonRpcError::internal_error(format!("Failed to serialize tool result: {e}")),
                    ));
                }
            };

            Some(JsonRpcResponse::success(id, res_value))
        }
        other => {
            if is_notification {
                None
            } else {
                Some(JsonRpcResponse::error(
                    id,
                    JsonRpcError::method_not_found(format!("Unknown MCP method: '{other}'")),
                ))
            }
        }
    }
}

/// Parses a raw JSON-RPC string, dispatches the request, and returns an optional JSON-RPC response.
pub async fn handle_message(raw_json: &str, state: &SharedState) -> Option<JsonRpcResponse> {
    let req: JsonRpcRequest = match serde_json::from_str(raw_json) {
        Ok(r) => r,
        Err(e) => {
            return Some(JsonRpcResponse::error(
                None,
                JsonRpcError::parse_error(format!("JSON parse error: {e}")),
            ));
        }
    };

    handle_request(req, state).await
}
