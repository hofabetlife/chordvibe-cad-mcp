//! End-to-End and contract verification tests for the MCP-CAD server.

use base64::Engine;
use serde_json::{json, Value};
use std::collections::HashSet;

use mcp_cad_server::protocol::handle_message;
use mcp_cad_server::state::EngineState;

const PNG_MAGIC: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];

/// Helper to send a JSON-RPC message to the engine state and parse response.
async fn rpc_call(state: &mcp_cad_server::SharedState, req: Value) -> Value {
    let req_str = req.to_string();
    let resp = handle_message(&req_str, state)
        .await
        .expect("Expected a JSON-RPC response");
    serde_json::to_value(&resp).expect("Failed to serialize response")
}

/// Asserts that a `tools/call` response conforms to the MCP tool error contract:
/// top-level JSON-RPC `error` is absent/null, `result.isError == true`, and
/// `result.content[0].text` contains a non-empty error message.
fn assert_tool_error(resp: &Value) -> &str {
    assert!(
        resp.get("error").is_none() || resp["error"].is_null(),
        "Tool error must not use top-level JSON-RPC 'error' field, got: {resp}"
    );
    assert_eq!(
        resp["result"]["isError"],
        json!(true),
        "Expected result.isError == true for tool execution error, got: {resp}"
    );
    let text = resp["result"]["content"]
        .as_array()
        .and_then(|arr| arr.first())
        .and_then(|c| c.get("text"))
        .and_then(|v| v.as_str())
        .unwrap_or("");
    assert!(
        !text.trim().is_empty(),
        "Expected non-empty error message in result.content[0].text, got: {resp}"
    );
    let parsed: Value = serde_json::from_str(text)
        .unwrap_or_else(|e| panic!("Error message in content[0].text must be valid JSON: {e}, text: {text}"));
    assert!(
        parsed.get("error").is_some(),
        "Structured error must contain 'error' object: {text}"
    );
    assert!(
        parsed["error"].get("code").and_then(|c| c.as_str()).is_some(),
        "Structured error must contain non-empty 'error.code': {text}"
    );
    assert!(
        parsed["error"].get("message").and_then(|m| m.as_str()).is_some(),
        "Structured error must contain non-empty 'error.message': {text}"
    );
    text
}

/// Parses `result.content[0].text` of a successful MCP tool call response into JSON `Value`.
fn parse_content(resp: &Value) -> Value {
    assert!(
        resp.get("error").is_none() || resp["error"].is_null(),
        "Expected successful tool response without JSON-RPC error, got: {resp}"
    );
    assert!(
        resp["result"].get("isError").is_none() || resp["result"]["isError"] == json!(false),
        "Expected successful tool response (isError != true), got: {resp}"
    );
    let text = resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or_else(|| panic!("Expected string in result.content[0].text, got: {resp}"));
    serde_json::from_str(text)
        .unwrap_or_else(|e| panic!("Failed to parse JSON in result.content[0].text: {e}, text: {text}"))
}

/// Asserts a tool error and deserializes the structured `ErrorEnvelope`.
fn parse_error_envelope(resp: &Value) -> mcp_cad_server::ErrorEnvelope {
    let text = assert_tool_error(resp);
    serde_json::from_str(text).expect("Failed to deserialize ErrorEnvelope")
}

#[tokio::test]
async fn test_mcp_initialize() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let init_req = json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": {
            "protocolVersion": "2024-11-05",
            "capabilities": {},
            "clientInfo": {
                "name": "antigravity-test-client",
                "version": "1.0.0"
            }
        }
    });

    let resp = rpc_call(&state, init_req).await;
    assert_eq!(resp["jsonrpc"], "2.0");
    assert_eq!(resp["id"], 1);

    let result = &resp["result"];
    assert_eq!(result["protocolVersion"], "2024-11-05");
    assert_eq!(result["serverInfo"]["name"], "mcp-cad-engine");
    assert_eq!(result["serverInfo"]["version"], "0.1.0");
    assert_eq!(result["length_unit"], "mm");
    assert_eq!(result["units"]["length"], "mm");
    assert_eq!(result["units"]["stress_output"], "MPa");
    assert!(result["capabilities"]["tools"].is_object());
    let instructions = result["instructions"]
        .as_str()
        .expect("initialize response must include 'instructions' string");
    assert!(
        instructions.contains("docs/AGENT_GUIDE.md") && instructions.contains("get_scene_summary"),
        "initialize.instructions must reference docs/AGENT_GUIDE.md and get_scene_summary"
    );
}

#[tokio::test]
async fn test_mcp_tools_list() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let list_req = json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/list"
    });

    let resp = rpc_call(&state, list_req.clone()).await;
    assert_eq!(resp["id"], 2);

    let tools = resp["result"]["tools"]
        .as_array()
        .expect("tools must be an array");

    // Must declare all 69 tools
    assert_eq!(tools.len(), 69, "Server must expose exactly 69 MCP tools");

    let expected_tools = [
        "create_part",
        "list_parts",
        "delete_part",
        "add_feature_primitive",
        "cut_hole",
        "modify_feature",
        "get_feature_tree",
        "cut_helical_groove",
        "boolean_difference",
        "create_joint",
        "set_joint_motor",
        "run_physics_simulation",
        "run_fea_analysis",
        "get_fea_heatmap_image",
        "capture_viewport",
        "export_stl",
        "get_simulation_metrics_json",
        "open_preview_window",
        "import_stl",
        "tessellate_part",
        "query_part_geometry",
        "boolean_union",
        "boolean_intersection",
        "transform_part",
        "define_material",
        "batch_cad_operations",
        "validate_mesh",
        "optimize_feature_tree",
        "set_units",
        "save_project",
        "load_project",
        "set_requirements",
        "check_requirements",
        "get_scene_summary",
        "get_part_load_cases",
        "run_fea_from_simulation",
        "check_gear_strength",
        "analyze_mechanism",
        "check_interference",
        "sweep_joint",
        "apply_recipe",
        "bake_coupled_simulation",
        "query_simulation_frame",
        "sculpt_stroke",
        "subdivide_mesh",
        "manage_feature",
        "update_part",
        "clone_part",
        "manage_joint",
        "reset_physics_state",
        "clear_scene",
        "extrude_sketch",
        "linear_pattern",
        "circular_pattern",
        "mirror_part",
        "mate_parts",
        "measure_distance",
        "fillet_edges",
        "chamfer_edges",
        "shell_part",
        "export_step",
        "export_3mf",
        "export_glb",
    ];

    let mut found_names = HashSet::new();

    for tool in tools {
        let name = tool["name"].as_str().expect("Tool must have a name");
        found_names.insert(name.to_string());

        let desc = tool["description"].as_str().unwrap_or("");
        assert!(!desc.is_empty(), "Tool '{name}' must have a non-empty description");

        let schema = &tool["inputSchema"];
        assert_eq!(
            schema["type"], "object",
            "Tool '{name}' inputSchema must be of type 'object'"
        );
        assert!(
            schema["properties"].is_object(),
            "Tool '{name}' inputSchema must have 'properties'"
        );
    }

    for expected in expected_tools {
        assert!(
            found_names.contains(expected),
            "Expected tool '{expected}' was not found in tools/list"
        );
    }
}

#[tokio::test]
async fn test_mcp_e2e_engineering_workflow() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a structural aluminum part
    let create_req = json!({
        "jsonrpc": "2.0",
        "id": 10,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Cantilever Arm",
                "material": "aluminum_6061_t6"
            }
        }
    });

    let resp = rpc_call(&state, create_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let data: Value = serde_json::from_str(text).unwrap();
    let part_id = data["part_id"].as_str().unwrap().to_string();
    assert!(part_id.starts_with("part-"));

    // 2. Add box primitive (1000mm x 100mm x 100mm beam)
    let add_prim_req = json!({
        "jsonrpc": "2.0",
        "id": 11,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "box",
                "params": {
                    "width": 1000.0,
                    "height": 100.0,
                    "depth": 100.0
                }
            }
        }
    });

    let resp = rpc_call(&state, add_prim_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let data: Value = serde_json::from_str(text).unwrap();
    let feature_id = data["feature_id"].as_str().unwrap().to_string();
    assert!(!feature_id.is_empty());

    // 3. Verify DAG history
    let tree_req = json!({
        "jsonrpc": "2.0",
        "id": 12,
        "method": "tools/call",
        "params": {
            "name": "get_feature_tree",
            "arguments": {
                "part_id": part_id
            }
        }
    });
    let resp = rpc_call(&state, tree_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let tree: Value = serde_json::from_str(text).unwrap();
    assert_eq!(tree["dag"].as_array().unwrap().len(), 1);

    // 4. Run FEA Analysis on the beam
    let fea_req = json!({
        "jsonrpc": "2.0",
        "id": 13,
        "method": "tools/call",
        "params": {
            "name": "run_fea_analysis",
            "arguments": {
                "part_id": part_id,
                "mesh_density": "coarse",
                "fixed_faces": ["min_x"],
                "applied_force": {
                    "position": [1000.0, 50.0, 50.0],
                    "force_vector": [0.0, -1000.0, 0.0]
                }
            }
        }
    });
    let resp = rpc_call(&state, fea_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let fea: Value = serde_json::from_str(text).unwrap();

    let von_mises = fea["max_von_mises_mpa"].as_f64().unwrap();
    let fos = fea["safety_factor"].as_f64().unwrap();
    let disp_mm = fea["max_displacement_mm"].as_f64().unwrap();
    let status = fea["status"].as_str().unwrap();

    assert!(von_mises > 0.0, "Stress must be positive");
    assert!(fos > 0.0, "Factor of safety must be positive");
    assert!(disp_mm > 0.0, "Displacement must be positive");
    assert!(status == "PASS" || status == "FAIL");

    // 5. Capture 3D viewport
    let capture_req = json!({
        "jsonrpc": "2.0",
        "id": 14,
        "method": "tools/call",
        "params": {
            "name": "capture_viewport",
            "arguments": {
                "camera_preset": "isometric",
                "width": 640,
                "height": 480
            }
        }
    });
    let resp = rpc_call(&state, capture_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let view: Value = serde_json::from_str(text).unwrap();
    let b64 = view["image_base64"].as_str().unwrap();
    assert!(!b64.is_empty(), "Viewport base64 image must not be empty");

    let png_bytes = base64::prelude::BASE64_STANDARD.decode(b64).unwrap();
    assert_eq!(&png_bytes[0..8], &PNG_MAGIC, "Must be valid PNG signature");

    // 6. Capture FEA heatmap image
    let heatmap_req = json!({
        "jsonrpc": "2.0",
        "id": 15,
        "method": "tools/call",
        "params": {
            "name": "get_fea_heatmap_image",
            "arguments": {
                "part_id": part_id,
                "camera_preset": "front",
                "width": 640,
                "height": 480
            }
        }
    });
    let resp = rpc_call(&state, heatmap_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let heatmap: Value = serde_json::from_str(text).unwrap();
    let heat_b64 = heatmap["image_base64"].as_str().unwrap();
    assert!(!heat_b64.is_empty());
    let heat_bytes = base64::prelude::BASE64_STANDARD.decode(heat_b64).unwrap();
    assert_eq!(&heat_bytes[0..8], &PNG_MAGIC);
    assert!(heatmap["colormap_legend"].is_object());

    // 7. Export to binary STL file
    let tmp_dir = std::env::temp_dir();
    let stl_path = tmp_dir.join(format!("test_beam_{}.stl", uuid::Uuid::new_v4()));
    let stl_path_str = stl_path.to_str().unwrap().to_string();

    let export_req = json!({
        "jsonrpc": "2.0",
        "id": 16,
        "method": "tools/call",
        "params": {
            "name": "export_stl",
            "arguments": {
                "part_id": part_id,
                "filepath": stl_path_str,
                "binary": true
            }
        }
    });
    let resp = rpc_call(&state, export_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let export_data: Value = serde_json::from_str(text).unwrap();
    assert!(export_data["triangles_count"].as_u64().unwrap() > 0);

    // Verify STL file exists on disk
    assert!(stl_path.exists(), "STL file must be created on disk");
    let file_len = std::fs::metadata(&stl_path).unwrap().len();
    assert!(file_len > 84, "Binary STL file must exceed header size");
    let _ = std::fs::remove_file(&stl_path);

    // 8. Modify feature dimensions
    let mod_req = json!({
        "jsonrpc": "2.0",
        "id": 17,
        "method": "tools/call",
        "params": {
            "name": "modify_feature",
            "arguments": {
                "part_id": part_id,
                "feature_id": feature_id,
                "params": {
                    "width": 1500.0,
                    "height": 100.0,
                    "depth": 100.0
                }
            }
        }
    });
    let resp = rpc_call(&state, mod_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let mod_res: Value = serde_json::from_str(text).unwrap();
    assert_eq!(mod_res["status"], "updated");

    // 9. Cut hole
    let cut_req = json!({
        "jsonrpc": "2.0",
        "id": 18,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": part_id,
                "position": [500.0, 0.0, 0.0],
                "normal": [0.0, 1.0, 0.0],
                "radius": 20.0,
                "depth": 200.0
            }
        }
    });
    let resp = rpc_call(&state, cut_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let cut_res: Value = serde_json::from_str(text).unwrap();
    assert!(!cut_res["feature_id"].as_str().unwrap().is_empty());

    // 10. List parts
    let list_req = json!({
        "jsonrpc": "2.0",
        "id": 19,
        "method": "tools/call",
        "params": {
            "name": "list_parts",
            "arguments": {}
        }
    });
    let resp = rpc_call(&state, list_req.clone()).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let parts_list: Value = serde_json::from_str(text).unwrap();
    assert_eq!(parts_list["parts"].as_array().unwrap().len(), 1);

    // 11. Simulation metrics JSON
    let metrics_req = json!({
        "jsonrpc": "2.0",
        "id": 20,
        "method": "tools/call",
        "params": {
            "name": "get_simulation_metrics_json",
            "arguments": {}
        }
    });
    let resp = rpc_call(&state, metrics_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let metrics: Value = serde_json::from_str(text).unwrap();
    assert!(metrics["current_metrics"]["parts"].is_array());

    // 12. Delete part
    let del_req = json!({
        "jsonrpc": "2.0",
        "id": 21,
        "method": "tools/call",
        "params": {
            "name": "delete_part",
            "arguments": {
                "part_id": part_id
            }
        }
    });
    let resp = rpc_call(&state, del_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let del_res: Value = serde_json::from_str(text).unwrap();
    assert_eq!(del_res["status"], "deleted");
}

#[tokio::test]
async fn test_mcp_physics_and_joints() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // Create Base Part
    let resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 30,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Base Anchor",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let p_base: Value = serde_json::from_str(text).unwrap();
    let base_id = p_base["part_id"].as_str().unwrap().to_string();

    // Add box to base
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 31,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": base_id,
                    "primitive_type": "box",
                    "params": { "width": 500.0, "height": 500.0, "depth": 500.0 }
                }
            }
        }),
    )
    .await;

    // Create Rotor Part
    let resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 32,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Rotor Link",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let p_rotor: Value = serde_json::from_str(text).unwrap();
    let rotor_id = p_rotor["part_id"].as_str().unwrap().to_string();

    // Add cylinder to rotor
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 33,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": rotor_id,
                    "primitive_type": "cylinder",
                    "params": { "radius": 100.0, "height": 800.0 }
                }
            }
        }),
    )
    .await;

    // Create revolute joint between base and rotor
    let resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 34,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_type": "revolute",
                    "part_a": base_id,
                    "part_b": rotor_id,
                    "anchor_a": [0.0, 250.0, 0.0],
                    "anchor_b": [0.0, -400.0, 0.0],
                    "axis": [0.0, 1.0, 0.0]
                }
            }
        }),
    )
    .await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let j_data: Value = serde_json::from_str(text).unwrap();
    let joint_id = j_data["joint_id"].as_str().unwrap().to_string();
    assert!(joint_id.starts_with("joint-"));

    // Set motor on revolute joint
    let resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 35,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": 5.0,
                    "max_force": 100.0
                }
            }
        }),
    )
    .await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let motor_res: Value = serde_json::from_str(text).unwrap();
    assert_eq!(motor_res["status"], "motor_active");

    // Run physics simulation for 0.5 seconds
    let resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 36,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.5,
                    "step_size_ms": 16.6667
                }
            }
        }),
    )
    .await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let sim: Value = serde_json::from_str(text).unwrap();
    assert_eq!(sim["success"], true);
    assert!(sim["steps_simulated"].as_u64().unwrap() > 0);
    assert!(sim["trajectory_summary"].is_object());
}

#[tokio::test]
async fn test_mcp_sse_endpoints() {
    use axum::body::Body;
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let (app, _) = mcp_cad_server::sse::build_router(state);

    // Test POST /message
    let req_body = json!({
        "jsonrpc": "2.0",
        "id": 42,
        "method": "ping"
    });

    let request = Request::builder()
        .method("POST")
        .uri("/message")
        .header("content-type", "application/json")
        .body(Body::from(req_body.to_string()))
        .unwrap();

    let response = app.clone().oneshot(request).await.unwrap();
    assert_eq!(response.status(), StatusCode::OK);

    let body_bytes = axum::body::to_bytes(response.into_body(), usize::MAX)
        .await
        .unwrap();
    let body_json: Value = serde_json::from_slice(&body_bytes).unwrap();
    assert_eq!(body_json["jsonrpc"], "2.0");
    assert_eq!(body_json["id"], 42);
    assert_eq!(body_json["result"], json!({}));

    // Test GET /sse endpoint connects
    let sse_request = Request::builder()
        .method("GET")
        .uri("/sse")
        .body(Body::empty())
        .unwrap();

    let sse_response = app.oneshot(sse_request).await.unwrap();
    assert_eq!(sse_response.status(), StatusCode::OK);
    let content_type = sse_response.headers().get("content-type").unwrap();
    assert!(content_type.to_str().unwrap().contains("text/event-stream"));
}

#[tokio::test]
async fn test_mcp_open_preview_window() {
    struct PreviewTestCleanup {
        output_dir_existed: bool,
        stl_paths: Vec<std::path::PathBuf>,
    }

    impl Drop for PreviewTestCleanup {
        fn drop(&mut self) {
            for path in &self.stl_paths {
                let _ = std::fs::remove_file(path);
            }
            if !self.output_dir_existed {
                let _ = std::fs::remove_dir("./output");
            }
        }
    }

    let output_dir_existed = std::path::Path::new("./output").exists();
    let mut cleanup = PreviewTestCleanup {
        output_dir_existed,
        stl_paths: Vec::new(),
    };

    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Empty scene must return status = "empty" (P2-T37)
    let empty_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 100,
            "method": "tools/call",
            "params": {
                "name": "open_preview_window",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_eq!(empty_resp["id"], 100);
    let empty_val = parse_content(&empty_resp);
    assert_eq!(empty_val["status"], "empty");
    assert!(
        !empty_val["message"].as_str().unwrap_or("").is_empty(),
        "Expected informative message for empty preview scene"
    );

    // 2. Part without features also has empty geometry -> status = "empty"
    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 101,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Preview Test Box",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    let part_id = parse_content(&create_resp)["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let empty_part_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 102,
            "method": "tools/call",
            "params": {
                "name": "open_preview_window",
                "arguments": { "part_id": part_id }
            }
        }),
    )
    .await;
    let empty_part_val = parse_content(&empty_part_resp);
    assert_eq!(empty_part_val["status"], "empty");

    // 3. With geometry and MCP_CAD_DISABLE_GUI_SPAWN=1, exports preview STL and returns "headless"
    let add_box_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 103,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": part_id,
                    "primitive_type": "box",
                    "params": {
                        "width": 20.0,
                        "height": 10.0,
                        "depth": 10.0
                    }
                }
            }
        }),
    )
    .await;
    let _ = parse_content(&add_box_resp);

    for (req_id, args) in [
        (104, json!({ "part_id": part_id })),
        (105, json!({})),
    ] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {
                    "name": "open_preview_window",
                    "arguments": args
                }
            }),
        )
        .await;
        assert_eq!(resp["id"], req_id);
        let val = parse_content(&resp);
        assert_eq!(val["status"], "headless");

        let stl_path_str = val["stl_path"]
            .as_str()
            .expect("headless open_preview_window response must include 'stl_path'");
        let stl_path = std::path::PathBuf::from(stl_path_str);
        cleanup.stl_paths.push(stl_path.clone());
        assert!(
            stl_path.exists(),
            "Preview STL file must exist at {}",
            stl_path.display()
        );
        let meta = std::fs::metadata(&stl_path).expect("Preview STL metadata must be readable");
        assert!(
            meta.len() > 84,
            "Binary preview STL must contain triangles (>84 bytes), got {} bytes",
            meta.len()
        );
        assert!(
            val["message"]
                .as_str()
                .unwrap_or("")
                .contains("capture_viewport"),
            "Expected headless message to reference capture_viewport, got: {}",
            val["message"]
        );
    }
}

#[tokio::test]
async fn test_mcp_cone_and_helical_groove_and_boolean_difference() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a tool / drill part
    let create_drill_req = json!({
        "jsonrpc": "2.0",
        "id": 201,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Twist Drill",
                "material": "steel_structural_aisi1020"
            }
        }
    });
    let resp = rpc_call(&state, create_drill_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let data: Value = serde_json::from_str(text).unwrap();
    let drill_id = data["part_id"].as_str().unwrap().to_string();

    // 2. Add cylinder base (shank + body)
    let add_cyl_req = json!({
        "jsonrpc": "2.0",
        "id": 202,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": drill_id,
                "primitive_type": "cylinder",
                "params": {
                    "radius": 10.0,
                    "height": 100.0,
                    "segments": 32,
                    "position": [0.0, 0.0, 50.0]
                }
            }
        }
    });
    let resp = rpc_call(&state, add_cyl_req).await;
    assert_eq!(resp["id"], 202);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let cyl_data: Value = serde_json::from_str(text).unwrap();
    assert!(cyl_data["feature_id"].as_str().is_some());

    // 3. Add cone tip with position
    let add_cone_req = json!({
        "jsonrpc": "2.0",
        "id": 203,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": drill_id,
                "primitive_type": "cone",
                "params": {
                    "radius_bottom": 10.0,
                    "radius_top": 0.0,
                    "height": 20.0,
                    "segments": 32,
                    "position": [0.0, 0.0, 110.0]
                }
            }
        }
    });
    let resp = rpc_call(&state, add_cone_req).await;
    assert_eq!(resp["id"], 203);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let cone_data: Value = serde_json::from_str(text).unwrap();
    assert!(cone_data["feature_id"].as_str().is_some());

    // 4. Cut helical groove (flutes)
    let cut_helix_req = json!({
        "jsonrpc": "2.0",
        "id": 204,
        "method": "tools/call",
        "params": {
            "name": "cut_helical_groove",
            "arguments": {
                "part_id": drill_id,
                "helix_radius": 10.0,
                "groove_radius": 4.0,
                "pitch": 40.0,
                "height": 80.0,
                "start_z": 20.0,
                "starts": 2,
                "is_right_hand": true
            }
        }
    });
    let resp = rpc_call(&state, cut_helix_req).await;
    assert_eq!(resp["id"], 204);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let helix_data: Value = serde_json::from_str(text).unwrap();
    assert_eq!(helix_data["status"], "helical_groove_cut");
    assert!(helix_data["feature_id"].as_str().is_some());

    // 5. Test boolean difference: create a block and subtract the drill
    let create_block_req = json!({
        "jsonrpc": "2.0",
        "id": 205,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Machining Block",
                "material": "aluminum_6061_t6"
            }
        }
    });
    let resp = rpc_call(&state, create_block_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let block_data: Value = serde_json::from_str(text).unwrap();
    let block_id = block_data["part_id"].as_str().unwrap().to_string();

    let add_box_req = json!({
        "jsonrpc": "2.0",
        "id": 206,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": block_id,
                "primitive_type": "box",
                "params": {
                    "width": 100.0,
                    "height": 100.0,
                    "depth": 150.0,
                    "position": [0.0, 0.0, 50.0]
                }
            }
        }
    });
    let _ = rpc_call(&state, add_box_req).await;

    let bool_diff_req = json!({
        "jsonrpc": "2.0",
        "id": 207,
        "method": "tools/call",
        "params": {
            "name": "boolean_difference",
            "arguments": {
                "target_part_id": block_id,
                "tool_part_id": drill_id
            }
        }
    });
    let resp = rpc_call(&state, bool_diff_req).await;
    assert_eq!(resp["id"], 207);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let diff_data: Value = serde_json::from_str(text).unwrap();
    assert_eq!(diff_data["status"], "boolean_difference_applied");
    assert!(diff_data["feature_id"].as_str().is_some());

    // Check DAG feature tree of block has 2 features (box and boolean diff)
    let tree_req = json!({
        "jsonrpc": "2.0",
        "id": 208,
        "method": "tools/call",
        "params": {
            "name": "get_feature_tree",
            "arguments": {
                "part_id": block_id
            }
        }
    });
    let resp = rpc_call(&state, tree_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let tree: Value = serde_json::from_str(text).unwrap();
    assert_eq!(tree["dag"].as_array().unwrap().len(), 2);
}

#[tokio::test]
async fn test_mcp_polygon_prism_and_metric_thread() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create part for hex nut
    let create_req = json!({
        "jsonrpc": "2.0",
        "id": 301,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Hex Nut M10 DIN934",
                "material": "steel_structural_aisi1020"
            }
        }
    });
    let resp = rpc_call(&state, create_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let data: Value = serde_json::from_str(text).unwrap();
    let nut_id = data["part_id"].as_str().unwrap().to_string();

    // 2. Add polygon_prism primitive with DIN 934 chamfer
    let add_prism_req = json!({
        "jsonrpc": "2.0",
        "id": 302,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": nut_id,
                "primitive_type": "polygon_prism",
                "params": {
                    "sides": 6,
                    "width_across_flats": 16.0,
                    "height": 8.0,
                    "chamfer": 0.8
                }
            }
        }
    });
    let resp = rpc_call(&state, add_prism_req).await;
    assert_eq!(resp["id"], 302);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let prism_data: Value = serde_json::from_str(text).unwrap();
    let prism_feat_id = prism_data["feature_id"].as_str().unwrap().to_string();

    // 3. Cut tap hole through center
    let cut_hole_req = json!({
        "jsonrpc": "2.0",
        "id": 303,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": nut_id,
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 4.25,
                "depth": 10.0
            }
        }
    });
    let resp = rpc_call(&state, cut_hole_req).await;
    assert_eq!(resp["id"], 303);

    // 4. Cut internal metric 60-degree thread
    let cut_thread_req = json!({
        "jsonrpc": "2.0",
        "id": 304,
        "method": "tools/call",
        "params": {
            "name": "cut_helical_groove",
            "arguments": {
                "part_id": nut_id,
                "helix_radius": 4.25,
                "groove_radius": 0.85,
                "pitch": 1.5,
                "height": 8.0,
                "start_z": -4.0,
                "starts": 1,
                "is_right_hand": true,
                "profile_type": "metric_60"
            }
        }
    });
    let resp = rpc_call(&state, cut_thread_req).await;
    assert_eq!(resp["id"], 304);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let thread_data: Value = serde_json::from_str(text).unwrap();
    assert_eq!(thread_data["status"], "helical_groove_cut");

    // 5. Test modify_feature on polygon_prism
    let mod_req = json!({
        "jsonrpc": "2.0",
        "id": 305,
        "method": "tools/call",
        "params": {
            "name": "modify_feature",
            "arguments": {
                "part_id": nut_id,
                "feature_id": prism_feat_id,
                "params": {
                    "chamfer": 1.0
                }
            }
        }
    });
    let resp = rpc_call(&state, mod_req).await;
    assert_eq!(resp["id"], 305);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let mod_data: Value = serde_json::from_str(text).unwrap();
    assert_eq!(mod_data["status"], "updated");
}

#[tokio::test]
async fn test_mcp_spur_gear_and_keyway() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create part for transmission drive gear
    let create_req = json!({
        "jsonrpc": "2.0",
        "id": 401,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Transmission Drive Pinion",
                "material": "steel_structural_aisi1020"
            }
        }
    });
    let resp = rpc_call(&state, create_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let data: Value = serde_json::from_str(text).unwrap();
    let gear_part_id = data["part_id"].as_str().unwrap().to_string();

    // 2. Add spur_gear primitive with involute teeth, mounting hub, bore and DIN 6885 keyway
    let add_gear_req = json!({
        "jsonrpc": "2.0",
        "id": 402,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": gear_part_id,
                "primitive_type": "spur_gear",
                "params": {
                    "module": 2.0,
                    "teeth": 20,
                    "pressure_angle_deg": 20.0,
                    "face_width": 15.0,
                    "hub_diameter": 25.0,
                    "hub_length": 10.0,
                    "bore_diameter": 12.0,
                    "keyway_width": 4.0,
                    "keyway_depth": 1.8
                }
            }
        }
    });
    let resp = rpc_call(&state, add_gear_req).await;
    assert_eq!(resp["id"], 402);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let gear_data: Value = serde_json::from_str(text).unwrap();
    let gear_feat_id = gear_data["feature_id"].as_str().unwrap().to_string();

    // 3. Inspect part summary via list_parts
    let list_req = json!({
        "jsonrpc": "2.0",
        "id": 403,
        "method": "tools/call",
        "params": {
            "name": "list_parts",
            "arguments": {}
        }
    });
    let resp = rpc_call(&state, list_req.clone()).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data: Value = serde_json::from_str(text).unwrap();
    let parts_arr = list_data["parts"].as_array().unwrap();
    let gear_summary = parts_arr.iter().find(|p| p["id"] == gear_part_id).unwrap();
    let vol1 = gear_summary["volume"].as_f64().unwrap();
    assert!(vol1 > 0.0, "Spur gear volume must be positive: got {}", vol1);
    let dims = gear_summary["bounding_box_dimensions"].as_array().unwrap();
    let z_span = dims[2].as_f64().unwrap();
    // 15.0 mm face_width + 10.0 mm hub_length = 25.0 mm total axial length
    assert!((z_span - 25.0).abs() < 0.1, "Z dimension should be 25.0 mm, got {}", z_span);

    // 4. Modify spur_gear: increase teeth from 20 to 24
    let mod_req = json!({
        "jsonrpc": "2.0",
        "id": 404,
        "method": "tools/call",
        "params": {
            "name": "modify_feature",
            "arguments": {
                "part_id": gear_part_id,
                "feature_id": gear_feat_id,
                "params": {
                    "teeth": 24
                }
            }
        }
    });
    let resp = rpc_call(&state, mod_req).await;
    assert_eq!(resp["id"], 404);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let mod_data: Value = serde_json::from_str(text).unwrap();
    assert_eq!(mod_data["status"], "updated");

    // Check that volume increased with more teeth
    let resp = rpc_call(&state, list_req.clone()).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data2: Value = serde_json::from_str(text).unwrap();
    let gear_summary2 = list_data2["parts"].as_array().unwrap().iter().find(|p| p["id"] == gear_part_id).unwrap();
    let vol2 = gear_summary2["volume"].as_f64().unwrap();
    assert!(
        vol2 > vol1,
        "Volume after increasing teeth to 24 ({}) must exceed 20 teeth ({})",
        vol2,
        vol1
    );

    // 5. Test cut_hole with DIN 6885 keyway on a separate cylindrical hub part
    let create_hub_req = json!({
        "jsonrpc": "2.0",
        "id": 405,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Coupling Sleeve",
                "material": "aluminum_6061_t6"
            }
        }
    });
    let resp = rpc_call(&state, create_hub_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let hub_part_id = serde_json::from_str::<Value>(text).unwrap()["part_id"].as_str().unwrap().to_string();

    let add_cyl_req = json!({
        "jsonrpc": "2.0",
        "id": 406,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": hub_part_id,
                "primitive_type": "cylinder",
                "params": {
                    "radius": 25.0,
                    "height": 40.0
                }
            }
        }
    });
    let resp = rpc_call(&state, add_cyl_req).await;
    assert_eq!(resp["id"], 406);

    let cut_keyed_hole_req = json!({
        "jsonrpc": "2.0",
        "id": 407,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": hub_part_id,
                "position": [0.0, 0.0, 20.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 10.0,
                "depth": 45.0,
                "keyway_width": 6.0,
                "keyway_depth": 2.8
            }
        }
    });
    let resp = rpc_call(&state, cut_keyed_hole_req).await;
    assert_eq!(resp["id"], 407);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let cut_data: Value = serde_json::from_str(text).unwrap();
    assert!(!cut_data["feature_id"].as_str().unwrap().is_empty());
}

#[tokio::test]
async fn test_mcp_revolve_and_wheel_rim() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify schema in tools/list
    let list_tools_req = json!({
        "jsonrpc": "2.0",
        "id": 501,
        "method": "tools/list",
        "params": {}
    });
    let resp = rpc_call(&state, list_tools_req).await;
    let tools = resp["result"]["tools"].as_array().unwrap();
    let add_prim = tools.iter().find(|t| t["name"] == "add_feature_primitive").unwrap();
    let prim_enum = add_prim["inputSchema"]["properties"]["primitive_type"]["enum"].as_array().unwrap();
    assert!(prim_enum.iter().any(|v| v.as_str() == Some("revolve")));
    assert!(prim_enum.iter().any(|v| v.as_str() == Some("wheel_rim")));

    // 2. Test revolve primitive
    let create_part_req = json!({
        "jsonrpc": "2.0",
        "id": 502,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Shaft Collar",
                "material": "steel_structural_aisi1020"
            }
        }
    });
    let resp = rpc_call(&state, create_part_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let collar_part_id = serde_json::from_str::<Value>(text).unwrap()["part_id"].as_str().unwrap().to_string();

    let add_rev_req = json!({
        "jsonrpc": "2.0",
        "id": 503,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": collar_part_id,
                "primitive_type": "revolve",
                "params": {
                    "profile": [
                        [0.0, -50.0],
                        [30.0, -50.0],
                        [30.0, 50.0],
                        [0.0, 50.0]
                    ],
                    "angle_deg": 360.0,
                    "segments": 32
                }
            }
        }
    });
    let resp = rpc_call(&state, add_rev_req).await;
    assert_eq!(resp["id"], 503);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let rev_feat_id = serde_json::from_str::<Value>(text).unwrap()["feature_id"].as_str().unwrap().to_string();

    let list_req = json!({
        "jsonrpc": "2.0",
        "id": 504,
        "method": "tools/call",
        "params": {
            "name": "list_parts",
            "arguments": {}
        }
    });
    let resp = rpc_call(&state, list_req.clone()).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data: Value = serde_json::from_str(text).unwrap();
    let collar_summary = list_data["parts"].as_array().unwrap().iter().find(|p| p["id"] == collar_part_id).unwrap();
    let vol_full = collar_summary["volume"].as_f64().unwrap();
    assert!(vol_full > 0.0, "Revolve volume should be positive: got {}", vol_full);

    // Modify revolve to 180 degrees
    let mod_rev_req = json!({
        "jsonrpc": "2.0",
        "id": 505,
        "method": "tools/call",
        "params": {
            "name": "modify_feature",
            "arguments": {
                "part_id": collar_part_id,
                "feature_id": rev_feat_id,
                "params": {
                    "angle_deg": 180.0
                }
            }
        }
    });
    let resp = rpc_call(&state, mod_rev_req).await;
    assert_eq!(resp["id"], 505);

    let resp = rpc_call(&state, list_req.clone()).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data2: Value = serde_json::from_str(text).unwrap();
    let collar_summary2 = list_data2["parts"].as_array().unwrap().iter().find(|p| p["id"] == collar_part_id).unwrap();
    let vol_half = collar_summary2["volume"].as_f64().unwrap();
    assert!(
        (vol_half - vol_full * 0.5).abs() / (vol_full * 0.5) < 0.05,
        "180-deg revolve volume ({}) should be ~half of 360-deg ({})",
        vol_half,
        vol_full
    );

    // 3. Test wheel_rim primitive
    let create_wheel_req = json!({
        "jsonrpc": "2.0",
        "id": 506,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Forged Alloy Wheel",
                "material": "aluminum_6061_t6"
            }
        }
    });
    let resp = rpc_call(&state, create_wheel_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let wheel_part_id = serde_json::from_str::<Value>(text).unwrap()["part_id"].as_str().unwrap().to_string();

    let add_wheel_req = json!({
        "jsonrpc": "2.0",
        "id": 507,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": wheel_part_id,
                "primitive_type": "wheel_rim",
                "params": {
                    "rim_diameter": 457.2,
                    "rim_width": 203.2,
                    "flange_diameter": 490.0,
                    "hub_diameter": 160.0,
                    "hub_bore_diameter": 66.0,
                    "pcd_diameter": 114.3,
                    "bolt_holes_count": 5,
                    "bolt_hole_diameter": 14.0,
                    "spokes_count": 5,
                    "spoke_width": 28.0,
                    "spoke_thickness": 18.0,
                    "offset_et": 35.0
                }
            }
        }
    });
    let resp = rpc_call(&state, add_wheel_req).await;
    assert_eq!(resp["id"], 507);
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let wheel_feat_id = serde_json::from_str::<Value>(text).unwrap()["feature_id"].as_str().unwrap().to_string();

    let resp = rpc_call(&state, list_req.clone()).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data3: Value = serde_json::from_str(text).unwrap();
    let wheel_summary = list_data3["parts"].as_array().unwrap().iter().find(|p| p["id"] == wheel_part_id).unwrap();
    let vol_wheel = wheel_summary["volume"].as_f64().unwrap();
    let vol_wheel_m3 = wheel_summary["volume_m3"].as_f64().unwrap();
    assert!(vol_wheel_m3 > 0.001, "Wheel volume in m³ should be > 0.001: got {}", vol_wheel_m3);

    let dims = wheel_summary["bounding_box_dimensions"].as_array().unwrap();
    assert!((dims[2].as_f64().unwrap() - 203.2).abs() < 20.0);

    // Modify wheel rim: increase rim_width to 254.0 mm
    let mod_wheel_req = json!({
        "jsonrpc": "2.0",
        "id": 508,
        "method": "tools/call",
        "params": {
            "name": "modify_feature",
            "arguments": {
                "part_id": wheel_part_id,
                "feature_id": wheel_feat_id,
                "params": {
                    "rim_width": 254.0
                }
            }
        }
    });
    let resp = rpc_call(&state, mod_wheel_req).await;
    assert_eq!(resp["id"], 508);

    let resp = rpc_call(&state, list_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data4: Value = serde_json::from_str(text).unwrap();
    let wheel_summary2 = list_data4["parts"].as_array().unwrap().iter().find(|p| p["id"] == wheel_part_id).unwrap();
    let vol_wheel2 = wheel_summary2["volume"].as_f64().unwrap();
    assert!(
        vol_wheel2 > vol_wheel,
        "Wider wheel volume ({}) must exceed narrower wheel ({})",
        vol_wheel2,
        vol_wheel
    );
}

#[tokio::test]
async fn test_mcp_import_stl() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a part and export it to an STL file first
    let part_req = json!({
        "jsonrpc": "2.0",
        "id": 601,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "stl_source_part",
                "material": "aluminum_6061_t6"
            }
        }
    });
    let resp = rpc_call(&state, part_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let src_part_id = serde_json::from_str::<Value>(text).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let add_prim_req = json!({
        "jsonrpc": "2.0",
        "id": 602,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": src_part_id,
                "primitive_type": "box",
                "params": {
                    "width": 50.0,
                    "height": 30.0,
                    "depth": 20.0
                }
            }
        }
    });
    let _ = rpc_call(&state, add_prim_req).await;

    let tmp_dir = std::env::temp_dir();
    let stl_path = tmp_dir.join(format!("test_import_{}.stl", uuid::Uuid::new_v4().simple()));
    let stl_path_str = stl_path.to_str().unwrap().to_string();

    let export_req = json!({
        "jsonrpc": "2.0",
        "id": 603,
        "method": "tools/call",
        "params": {
            "name": "export_stl",
            "arguments": {
                "part_id": src_part_id,
                "filepath": stl_path_str.clone(),
                "binary": true
            }
        }
    });
    let _ = rpc_call(&state, export_req).await;
    assert!(stl_path.exists(), "Source STL must exist on disk");

    // 2. Import the STL via MCP import_stl tool
    let import_req = json!({
        "jsonrpc": "2.0",
        "id": 604,
        "method": "tools/call",
        "params": {
            "name": "import_stl",
            "arguments": {
                "filepath": stl_path_str,
                "name": "custom_imported_box",
                "material": "steel_structural_aisi1020"
            }
        }
    });
    let resp = rpc_call(&state, import_req).await;
    assert_eq!(resp["id"], 604);
    assert!(resp["error"].is_null());

    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let import_data: Value = serde_json::from_str(text).unwrap();

    let imported_part_id = import_data["part_id"].as_str().unwrap().to_string();
    assert_eq!(import_data["name"], "custom_imported_box");
    assert_eq!(import_data["status"], "stl_imported");
    assert_eq!(import_data["triangles_count"], 12);
    assert_eq!(import_data["vertices_count"], 36);
    assert!(import_data["bounding_box"].is_object());

    // 3. Verify the imported part appears in list_parts
    let list_req = json!({
        "jsonrpc": "2.0",
        "id": 605,
        "method": "tools/call",
        "params": {
            "name": "list_parts",
            "arguments": {}
        }
    });
    let resp = rpc_call(&state, list_req).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let list_data: Value = serde_json::from_str(text).unwrap();
    let found = list_data["parts"]
        .as_array()
        .unwrap()
        .iter()
        .any(|p| p["id"] == imported_part_id && p["name"] == "custom_imported_box");
    assert!(found, "Imported part must appear in list_parts");

    // Clean up
    let _ = std::fs::remove_file(&stl_path);
}

#[tokio::test]
async fn test_mcp_tessellation_and_stl_quality() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a part (cylinder bracket)
    let create_req = json!({
        "jsonrpc": "2.0",
        "id": 701,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "adaptive_cylinder",
                "material": "aluminum_6061_t6"
            }
        }
    });
    let resp = rpc_call(&state, create_req).await;
    let part_id = resp["result"]["content"][0]["text"]
        .as_str()
        .and_then(|s| serde_json::from_str::<Value>(s).ok())
        .and_then(|v| v["part_id"].as_str().map(|s| s.to_string()))
        .expect("part_id expected");

    // 2. Add a cylinder primitive (curved geometry benefits from adaptive tessellation)
    let add_cyl_req = json!({
        "jsonrpc": "2.0",
        "id": 702,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "cylinder",
                "params": {
                    "radius": 50.0,
                    "height": 200.0
                }
            }
        }
    });
    let _ = rpc_call(&state, add_cyl_req).await;

    // 3. Test tessellate_part with coarse quality
    let tess_coarse_req = json!({
        "jsonrpc": "2.0",
        "id": 703,
        "method": "tools/call",
        "params": {
            "name": "tessellate_part",
            "arguments": {
                "part_id": part_id,
                "quality": "coarse"
            }
        }
    });
    let resp = rpc_call(&state, tess_coarse_req).await;
    assert_eq!(resp["id"], 703);
    assert!(resp["error"].is_null());
    let coarse_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let coarse_tris = coarse_data["triangle_count"].as_u64().unwrap();
    let coarse_verts = coarse_data["vertex_count"].as_u64().unwrap();
    assert_eq!(coarse_data["quality_applied"], "coarse");
    assert!(coarse_tris > 0);
    assert!(coarse_verts > 0);
    assert!(coarse_data["volume"].as_f64().unwrap() > 0.0);

    // 4. Test tessellate_part with fine quality
    let tess_fine_req = json!({
        "jsonrpc": "2.0",
        "id": 704,
        "method": "tools/call",
        "params": {
            "name": "tessellate_part",
            "arguments": {
                "part_id": part_id,
                "quality": "fine"
            }
        }
    });
    let resp = rpc_call(&state, tess_fine_req).await;
    assert_eq!(resp["id"], 704);
    assert!(resp["error"].is_null());
    let fine_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let fine_tris = fine_data["triangle_count"].as_u64().unwrap();
    assert_eq!(fine_data["quality_applied"], "fine");
    assert!(
        fine_tris > coarse_tris,
        "Fine tessellation triangles ({fine_tris}) must exceed Coarse triangles ({coarse_tris})"
    );

    // 5. Test tessellate_part with custom chord tolerance
    let tess_custom_req = json!({
        "jsonrpc": "2.0",
        "id": 705,
        "method": "tools/call",
        "params": {
            "name": "tessellate_part",
            "arguments": {
                "part_id": part_id,
                "chord_tolerance": 0.005,
                "angular_tolerance_deg": 2.0
            }
        }
    });
    let resp = rpc_call(&state, tess_custom_req).await;
    assert_eq!(resp["id"], 705);
    assert!(resp["error"].is_null());
    let custom_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(custom_data["quality_applied"], "custom");
    let custom_tris = custom_data["triangle_count"].as_u64().unwrap();
    assert!(custom_tris >= fine_tris);

    // 6. Test export_stl with quality "coarse"
    let tmp_dir = std::env::temp_dir();
    let coarse_path = tmp_dir.join(format!("test_coarse_{}.stl", uuid::Uuid::new_v4().simple()));
    let coarse_path_str = coarse_path.to_str().unwrap().to_string();

    let export_coarse_req = json!({
        "jsonrpc": "2.0",
        "id": 706,
        "method": "tools/call",
        "params": {
            "name": "export_stl",
            "arguments": {
                "part_id": part_id,
                "filepath": coarse_path_str,
                "binary": true,
                "quality": "coarse"
            }
        }
    });
    let resp = rpc_call(&state, export_coarse_req).await;
    assert_eq!(resp["id"], 706);
    assert!(resp["error"].is_null());
    let exp_coarse_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let exp_coarse_tris = exp_coarse_data["triangles_count"].as_u64().unwrap();
    assert_eq!(exp_coarse_data["quality_applied"], "coarse");
    assert!(coarse_path.exists());
    let coarse_file_size = std::fs::metadata(&coarse_path).unwrap().len();

    // 7. Test export_stl with quality "fine"
    let fine_path = tmp_dir.join(format!("test_fine_{}.stl", uuid::Uuid::new_v4().simple()));
    let fine_path_str = fine_path.to_str().unwrap().to_string();

    let export_fine_req = json!({
        "jsonrpc": "2.0",
        "id": 707,
        "method": "tools/call",
        "params": {
            "name": "export_stl",
            "arguments": {
                "part_id": part_id,
                "filepath": fine_path_str,
                "binary": true,
                "quality": "fine"
            }
        }
    });
    let resp = rpc_call(&state, export_fine_req).await;
    assert_eq!(resp["id"], 707);
    assert!(resp["error"].is_null());
    let exp_fine_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let exp_fine_tris = exp_fine_data["triangles_count"].as_u64().unwrap();
    assert_eq!(exp_fine_data["quality_applied"], "fine");
    assert!(fine_path.exists());
    let fine_file_size = std::fs::metadata(&fine_path).unwrap().len();

    // Assert: polygon count and file size for Fine > Coarse
    assert!(
        exp_fine_tris > exp_coarse_tris,
        "Fine STL triangles ({exp_fine_tris}) must exceed Coarse STL triangles ({exp_coarse_tris})"
    );
    assert!(
        fine_file_size > coarse_file_size,
        "Fine STL file size ({fine_file_size} bytes) must exceed Coarse STL file size ({coarse_file_size} bytes)"
    );

    // Clean up temporary files
    let _ = std::fs::remove_file(&coarse_path);
    let _ = std::fs::remove_file(&fine_path);
}

#[tokio::test]
async fn test_mcp_query_part_geometry() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create part
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 801,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "box_inspect",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    assert_eq!(resp["id"], 801);
    let part_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let part_id = part_data["part_id"].as_str().unwrap();

    // 2. Add box: 10 x 20 x 30
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 802,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "box",
                "width": 10.0,
                "height": 20.0,
                "depth": 30.0
            }
        }
    })).await;
    assert_eq!(resp["id"], 802);

    // 3. Query geometry
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 803,
        "method": "tools/call",
        "params": {
            "name": "query_part_geometry",
            "arguments": {
                "part_id": part_id
            }
        }
    })).await;
    assert_eq!(resp["id"], 803);
    assert!(resp["error"].is_null());
    let geom: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();

    assert_eq!(geom["part_id"], part_id);
    assert!((geom["volume"].as_f64().unwrap() - 6000.0).abs() < 1e-3);
    assert!((geom["surface_area"].as_f64().unwrap() - 2200.0).abs() < 1e-3);
    assert_eq!(geom["faces_count"], 12);
    assert_eq!(geom["vertices_count"], 24);

    let dims = geom["bounding_box"]["dimensions"].as_array().unwrap();
    assert!((dims[0].as_f64().unwrap() - 10.0).abs() < 1e-4);
    assert!((dims[1].as_f64().unwrap() - 20.0).abs() < 1e-4);
    assert!((dims[2].as_f64().unwrap() - 30.0).abs() < 1e-4);

    let planar_faces = geom["detected_planar_faces"].as_array().unwrap();
    assert_eq!(planar_faces.len(), 6, "Box should have 6 detected planar faces");
}

#[tokio::test]
async fn test_mcp_boolean_union_and_intersection() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create target and tool parts
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 810,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "box_a",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let part_a = serde_json::from_str::<Value>(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"].as_str().unwrap().to_string();

    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 811,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "box_b",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let part_b = serde_json::from_str::<Value>(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"].as_str().unwrap().to_string();

    // Add box to Part A: 10 x 10 x 10 at [0, 0, 0]
    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 812,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_a,
                "primitive_type": "box",
                "width": 10.0,
                "height": 10.0,
                "depth": 10.0,
                "position": [0.0, 0.0, 0.0]
            }
        }
    })).await;

    // Add box to Part B: 10 x 10 x 10 at [5, 0, 0]
    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 813,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_b,
                "primitive_type": "box",
                "width": 10.0,
                "height": 10.0,
                "depth": 10.0,
                "position": [5.0, 0.0, 0.0]
            }
        }
    })).await;

    // Test boolean_union
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 814,
        "method": "tools/call",
        "params": {
            "name": "boolean_union",
            "arguments": {
                "target_part_id": part_a,
                "tool_part_id": part_b
            }
        }
    })).await;
    assert_eq!(resp["id"], 814);
    assert!(resp["error"].is_null());
    let union_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(union_data["status"], "union_applied");
    assert!(union_data["triangles_count"].as_u64().unwrap() > 0);

    // Test boolean_intersection
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 815,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "box_c",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let part_c = serde_json::from_str::<Value>(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"].as_str().unwrap().to_string();

    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 816,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "box_d",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let part_d = serde_json::from_str::<Value>(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"].as_str().unwrap().to_string();

    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 817,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_c,
                "primitive_type": "box",
                "width": 10.0,
                "height": 10.0,
                "depth": 10.0,
                "position": [0.0, 0.0, 0.0]
            }
        }
    })).await;

    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 818,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_d,
                "primitive_type": "box",
                "width": 10.0,
                "height": 10.0,
                "depth": 10.0,
                "position": [5.0, 0.0, 0.0]
            }
        }
    })).await;

    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 819,
        "method": "tools/call",
        "params": {
            "name": "boolean_intersection",
            "arguments": {
                "target_part_id": part_c,
                "tool_part_id": part_d
            }
        }
    })).await;
    assert_eq!(resp["id"], 819);
    assert!(resp["error"].is_null());
    let inter_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(inter_data["status"], "intersection_applied");
    assert!(inter_data["triangles_count"].as_u64().unwrap() > 0);

    // Test error: target == tool
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 820,
        "method": "tools/call",
        "params": {
            "name": "boolean_union",
            "arguments": {
                "target_part_id": part_c,
                "tool_part_id": part_c
            }
        }
    })).await;
    assert_tool_error(&resp);
}

#[tokio::test]
async fn test_mcp_transform_part() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create part & box
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 830,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "transform_target",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let part_id = serde_json::from_str::<Value>(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"].as_str().unwrap().to_string();

    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 831,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "box",
                "width": 2.0,
                "height": 4.0,
                "depth": 6.0
            }
        }
    })).await;

    // Original volume = 48
    // Transform: scale 2x on X, rotate 90 deg around Z, translate [10, 20, 30]
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 832,
        "method": "tools/call",
        "params": {
            "name": "transform_part",
            "arguments": {
                "part_id": part_id,
                "scale": [2.0, 1.0, 1.0],
                "rotation_deg": [0.0, 0.0, 90.0],
                "translation": [10.0, 20.0, 30.0]
            }
        }
    })).await;
    assert_eq!(resp["id"], 832);
    assert!(resp["error"].is_null());
    let trans_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(trans_data["status"], "transformed");
    // Volume after 2x scale: 48 * 2 = 96
    assert!((trans_data["volume"].as_f64().unwrap() - 96.0).abs() < 1e-3);

    let min = trans_data["bounding_box"]["min"].as_array().unwrap();
    let max = trans_data["bounding_box"]["max"].as_array().unwrap();
    let center_x = (min[0].as_f64().unwrap() + max[0].as_f64().unwrap()) / 2.0;
    let center_y = (min[1].as_f64().unwrap() + max[1].as_f64().unwrap()) / 2.0;
    let center_z = (min[2].as_f64().unwrap() + max[2].as_f64().unwrap()) / 2.0;
    assert!((center_x - 10.0).abs() < 1e-3);
    assert!((center_y - 20.0).abs() < 1e-3);
    assert!((center_z - 30.0).abs() < 1e-3);
}

#[tokio::test]
async fn test_mcp_define_material() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Register new custom material
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 840,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "carbon_fiber_t700",
                "name": "Toray T700 Carbon Fiber",
                "young_modulus_gpa": 230.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 2500.0,
                "density_kg_m3": 1780.0
            }
        }
    })).await;
    assert_eq!(resp["id"], 840);
    assert!(resp["error"].is_null());
    let mat_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(mat_data["status"], "material_registered");
    assert_eq!(mat_data["material_id"], "carbon_fiber_t700");
    assert!((mat_data["properties"]["young_modulus_pa"].as_f64().unwrap() - 230e9).abs() < 1.0);
    assert!((mat_data["properties"]["yield_strength_pa"].as_f64().unwrap() - 2500e6).abs() < 1.0);

    // 2. Create part using newly defined material
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 841,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "cf_bracket",
                "material": "carbon_fiber_t700"
            }
        }
    })).await;
    assert_eq!(resp["id"], 841);
    assert!(resp["error"].is_null());

    // 3. Validation: negative young's modulus
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 842,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "bad_mat",
                "young_modulus_gpa": -50.0,
                "poisson_ratio": 0.3,
                "yield_strength_mpa": 100.0,
                "density_kg_m3": 1000.0
            }
        }
    })).await;
    assert_tool_error(&resp);

    // 4. Validation: invalid Poisson ratio (>= 0.5)
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 843,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "bad_nu",
                "young_modulus_gpa": 100.0,
                "poisson_ratio": 0.55,
                "yield_strength_mpa": 100.0,
                "density_kg_m3": 1000.0
            }
        }
    })).await;
    assert_tool_error(&resp);

    // 5. P5-T1: Custom brittle material with explicit Phase 5 parameters
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 844,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "grey_cast_iron_en_gjl_250",
                "name": "Grey Cast Iron EN-GJL-250",
                "young_modulus_gpa": 105.0,
                "poisson_ratio": 0.26,
                "yield_strength_mpa": 220.0,
                "ultimate_strength_pa": 250e6,
                "hardening_modulus_pa": 0.0,
                "fracture_strain": 0.005,
                "fracture_energy_j_m2": 320.0,
                "friction_coeff": 0.19,
                "failure_mode": "brittle",
                "density_kg_m3": 7200.0
            }
        }
    })).await;
    assert_eq!(resp["id"], 844);
    assert!(resp["error"].is_null());
    let cast_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(cast_data["status"], "material_registered");
    assert_eq!(cast_data["properties"]["failure_mode"], "brittle");
    assert!((cast_data["properties"]["ultimate_strength_pa"].as_f64().unwrap() - 250e6).abs() < 1.0);
    assert!((cast_data["properties"]["fracture_energy_j_m2"].as_f64().unwrap() - 320.0).abs() < 1e-6);

    // 6. P5-T1: Validation rejects σ_u < σ_y
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 845,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "bad_uts",
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 400.0,
                "ultimate_strength_pa": 300e6,
                "density_kg_m3": 7850.0
            }
        }
    })).await;
    assert_tool_error(&resp);

    // 7. P5-T24: Register custom material with hardening_modulus_gpa and ultimate_strength_mpa
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 846,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "inconel_718_custom",
                "name": "Inconel 718 Custom",
                "young_modulus_gpa": 205.0,
                "poisson_ratio": 0.29,
                "yield_strength_mpa": 1035.0,
                "density_kg_m3": 8190.0,
                "ultimate_strength_mpa": 1240.0,
                "hardening_modulus_gpa": 2.4,
                "fracture_strain": 0.12,
                "fracture_energy_j_m2": 22000.0,
                "friction_coeff": 0.28,
                "failure_mode": "ductile"
            }
        }
    })).await;
    assert_eq!(resp["id"], 846);
    assert!(resp["error"].is_null());
    let inc_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(inc_data["status"], "material_registered");
    assert!((inc_data["properties"]["ultimate_strength_mpa"].as_f64().unwrap() - 1240.0).abs() < 1e-9);
    assert!((inc_data["properties"]["ultimate_strength_pa"].as_f64().unwrap() - 1240e6).abs() < 1.0);
    assert!((inc_data["properties"]["hardening_modulus_gpa"].as_f64().unwrap() - 2.4).abs() < 1e-9);
    assert!((inc_data["properties"]["hardening_modulus_pa"].as_f64().unwrap() - 2.4e9).abs() < 1.0);

    // 8. P5-T24: Validation rejects negative hardening_modulus_gpa
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 847,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "bad_hardening_gpa_rpc",
                "young_modulus_gpa": 200.0,
                "poisson_ratio": 0.30,
                "yield_strength_mpa": 400.0,
                "hardening_modulus_gpa": -1.5,
                "density_kg_m3": 7850.0
            }
        }
    })).await;
    assert_tool_error(&resp);

    // 9. P5-T60: Strict validation rejects non-null invalid types for optional Phase 5 fields and name
    let invalid_optional_cases = [
        ("name", json!(123)),
        ("name", json!("   ")),
        ("failure_mode", json!(123)),
        ("failure_mode", json!(true)),
        ("ultimate_strength_pa", json!("500e6")),
        ("ultimate_strength_mpa", json!(true)),
        ("hardening_modulus_pa", json!([])),
        ("hardening_modulus_gpa", json!("abc")),
        ("fracture_strain", json!(true)),
        ("fracture_energy_j_m2", json!({})),
        ("friction_coeff", json!("0.2")),
    ];
    for (idx, (field, bad_val)) in invalid_optional_cases.into_iter().enumerate() {
        let mut args = json!({
            "id": "p5_t60_invalid_rpc_mat",
            "young_modulus_gpa": 200.0,
            "poisson_ratio": 0.30,
            "yield_strength_mpa": 400.0,
            "density_kg_m3": 7850.0
        });
        args[field] = bad_val.clone();
        let resp = rpc_call(&state, json!({
            "jsonrpc": "2.0",
            "id": 848 + idx,
            "method": "tools/call",
            "params": {
                "name": "define_material",
                "arguments": args
            }
        })).await;
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT", "field={field} bad_val={bad_val}");
        assert_eq!(env.error.param.as_deref(), Some(field), "field={field} bad_val={bad_val}");
    }

    // Ensure rejected RPC calls did not register the material
    let bad_part_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 870,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "should_fail",
                "material": "p5_t60_invalid_rpc_mat"
            }
        }
    })).await;
    let bad_part_env = parse_error_envelope(&bad_part_resp);
    assert_eq!(bad_part_env.error.code, "UNKNOWN_MATERIAL");

    // 10. P5-T60: Explicit null optional parameters still fall back to defaults
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 871,
        "method": "tools/call",
        "params": {
            "name": "define_material",
            "arguments": {
                "id": "p5_t60_null_rpc_mat",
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
            }
        }
    })).await;
    let null_data = parse_content(&resp);
    assert_eq!(null_data["status"], "material_registered");
    assert_eq!(null_data["properties"]["name"], "p5_t60_null_rpc_mat");
    assert_eq!(null_data["properties"]["failure_mode"], "ductile");
}

#[tokio::test]
async fn test_mcp_batch_cad_operations() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Successful batch of 3 operations
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 850,
        "method": "tools/call",
        "params": {
            "name": "batch_cad_operations",
            "arguments": {
                "operations": [
                    {
                        "tool": "create_part",
                        "params": {
                            "part_id": "batch_part_1",
                            "name": "batch_part_1",
                            "material": "aluminum_6061_t6"
                        }
                    },
                    {
                        "tool": "add_feature_primitive",
                        "params": {
                            "part_id": "batch_part_1",
                            "primitive_type": "box",
                            "width": 5.0,
                            "height": 5.0,
                            "depth": 5.0
                        }
                    },
                    {
                        "tool": "query_part_geometry",
                        "params": {
                            "part_id": "batch_part_1"
                        }
                    }
                ]
            }
        }
    })).await;
    assert_eq!(resp["id"], 850);
    assert!(resp["error"].is_null());
    let batch_data: Value = serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(batch_data["success"], true);
    assert_eq!(batch_data["count"], 3);
    let results = batch_data["results"].as_array().unwrap();
    assert_eq!(results.len(), 3);
    assert!(results[1]["feature_id"].is_string());
    assert!((results[2]["volume"].as_f64().unwrap() - 125.0).abs() < 1e-3);

    // 2. Nested batch recursion prevention
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 851,
        "method": "tools/call",
        "params": {
            "name": "batch_cad_operations",
            "arguments": {
                "operations": [
                    {
                        "tool": "batch_cad_operations",
                        "params": { "operations": [] }
                    }
                ]
            }
        }
    })).await;
    let err_msg = assert_tool_error(&resp);
    assert!(err_msg.contains("Nested 'batch_cad_operations' is not permitted"));

    // 3. Operation failure reports step index
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 852,
        "method": "tools/call",
        "params": {
            "name": "batch_cad_operations",
            "arguments": {
                "operations": [
                    {
                        "tool": "create_part",
                        "params": {
                            "name": "valid_part",
                            "material": "steel_structural_aisi1020"
                        }
                    },
                    {
                        "tool": "query_part_geometry",
                        "params": { "part_id": "non_existent_part" }
                    }
                ]
            }
        }
    })).await;
    let err_msg = assert_tool_error(&resp);
    assert!(err_msg.contains("Batch operation at index 1"));
}

#[tokio::test]
async fn test_mcp_batch_pipeline_refs_response_modes_and_post_check() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Pipeline with `vars`, `as`, `$ref` (`$p.part_id`, `$g.faces[role=...].face_id`,
    //    `$prev.feature_id`, `${...}`), `response_mode: "summary"`, and `post_check`
    //    (validate_mesh + query_geometry + capture_viewport).
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 860,
        "method": "tools/call",
        "params": {
            "name": "batch_cad_operations",
            "arguments": {
                "vars": {
                    "box_w": 60.0,
                    "box_h": 20.0,
                    "box_d": 20.0,
                    "hole_r": 4.0
                },
                "operations": [
                    {
                        "as": "p",
                        "tool": "create_part",
                        "params": {
                            "part_id": "pipe_bracket",
                            "name": "Pipeline Bracket",
                            "material": "aluminum_6061_t6"
                        }
                    },
                    {
                        "tool": "add_feature_primitive",
                        "params": {
                            "part_id": "$p.part_id",
                            "primitive_type": "box",
                            "width": "$box_w",
                            "height": "$vars.box_h",
                            "depth": "$box_d"
                        }
                    },
                    {
                        "as": "hole",
                        "tool": "cut_hole",
                        "params": {
                            "part_id": "$p.part_id",
                            "position": [0.0, 0.0, 0.0],
                            "normal": [0.0, 0.0, 1.0],
                            "radius": "$hole_r",
                            "through": true
                        }
                    },
                    {
                        "as": "g",
                        "tool": "query_part_geometry",
                        "params": {
                            "part_id": "$0.part_id"
                        }
                    },
                    {
                        "tool": "update_part",
                        "params": {
                            "part_id": "$p.part_id",
                            "name": "${p.part_id}_${hole.feature_id}"
                        }
                    }
                ],
                "response_mode": "summary",
                "post_check": {
                    "validate_mesh": true,
                    "query_geometry": { "where": { "kind": "plane" } },
                    "scene_summary": true,
                    "capture_viewport": true
                }
            }
        }
    })).await;

    assert!(resp["error"].is_null(), "unexpected JSON-RPC error: {resp}");
    assert_ne!(resp["result"]["isError"], json!(true), "unexpected tool error: {resp}");

    let content = resp["result"]["content"].as_array().unwrap();
    assert_eq!(content.len(), 2, "expected text payload + attached PNG image");
    assert_eq!(content[1]["type"], "image");
    assert_eq!(content[1]["mimeType"], "image/png");
    assert!(!content[1]["data"].as_str().unwrap().is_empty());

    let payload: Value = serde_json::from_str(content[0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(payload["success"], true);
    assert_eq!(payload["response_mode"], "summary");
    assert_eq!(payload["count"], 5);
    let results = payload["results"].as_array().unwrap();
    assert_eq!(results.len(), 5);
    assert_eq!(results[0]["as"], "p");
    assert_eq!(results[3]["as"], "g");
    assert!(results[3]["detected_planar_faces"].is_null(), "summary mode strips heavy geometry blobs");
    assert!(results[4]["name"].as_str().unwrap().starts_with("pipe_bracket_"));

    let pc = &payload["post_check"];
    assert_eq!(pc["validation"]["pipe_bracket"]["status"], "PASS");
    assert!(pc["geometry"]["pipe_bracket"]["faces"].as_array().unwrap().len() >= 2);
    assert!(pc["scene_summary"]["parts_count"].as_u64().unwrap() >= 1);
    assert_eq!(pc["viewport"]["image_attached"], true);
    assert!(pc["viewport"]["image_base64"].is_null(), "base64 must not be duplicated in JSON text");

    // 2. Test `response_mode: "last_only"` and `$g.faces[role=top].face_id` / `$prev` resolution
    let resp2 = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 861,
        "method": "tools/call",
        "params": {
            "name": "batch_cad_operations",
            "arguments": {
                "operations": [
                    {
                        "as": "geom",
                        "tool": "query_part_geometry",
                        "params": { "part_id": "pipe_bracket" }
                    },
                    {
                        "tool": "run_fea_analysis",
                        "params": {
                            "part_id": "pipe_bracket",
                            "accuracy_mode": "fast",
                            "element_order": 1,
                            "fixed": [{ "face": "$prev.faces[role=left].name" }],
                            "loads": [{ "face": "$geom.faces[role=right].name", "force": [0.0, 0.0, -100.0] }]
                        }
                    }
                ],
                "response_mode": "last_only"
            }
        }
    })).await;
    assert_ne!(resp2["result"]["isError"], json!(true), "FEA pipeline failed: {resp2}");
    let p2: Value = serde_json::from_str(resp2["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(p2["response_mode"], "last_only");
    assert!(p2.get("results").is_none());
    assert!(p2["last_result"]["safety_factor"].as_f64().is_some());

    // 3. Broken `$ref` triggers full rollback
    let resp3 = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 862,
        "method": "tools/call",
        "params": {
            "name": "batch_cad_operations",
            "arguments": {
                "operations": [
                    {
                        "tool": "create_part",
                        "params": {
                            "part_id": "should_rollback",
                            "name": "Rollback",
                            "material": "aluminum_6061_t6"
                        }
                    },
                    {
                        "tool": "query_part_geometry",
                        "params": { "part_id": "$missing_alias.part_id" }
                    }
                ]
            }
        }
    })).await;
    let err_msg = assert_tool_error(&resp3);
    assert!(err_msg.contains("reference error"));
    assert!(!state.read().parts.contains_key("should_rollback"));
}

#[tokio::test]
async fn test_mcp_validate_mesh_and_debug_viewport_modes() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create part
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 901,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Diagnostic Box",
                "material": "aluminum_6061_t6"
            }
        }
    })).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let data: Value = serde_json::from_str(text).unwrap();
    let part_id = data["part_id"].as_str().unwrap().to_string();

    // 2. Add box primitive
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 902,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "box",
                "params": {
                    "width": 200.0,
                    "height": 200.0,
                    "depth": 200.0
                }
            }
        }
    })).await;
    assert_eq!(resp["id"], 902);

    // 3. Test validate_mesh tool call
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 903,
        "method": "tools/call",
        "params": {
            "name": "validate_mesh",
            "arguments": {
                "part_id": part_id,
                "expected_genus": 0
            }
        }
    })).await;
    assert_eq!(resp["id"], 903);
    let val_text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let val: Value = serde_json::from_str(val_text).unwrap();
    assert_eq!(val["status"], "PASS");
    assert_eq!(val["topology"]["is_watertight"], true);
    assert_eq!(val["topology"]["orientation_consistent"], true);
    assert_eq!(val["geometry"]["is_positive_volume"], true);
    assert_eq!(val["geometry"]["degenerate_triangles_count"], 0);

    // 4. Test query_part_geometry contains mesh_validation
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 904,
        "method": "tools/call",
        "params": {
            "name": "query_part_geometry",
            "arguments": {
                "part_id": part_id
            }
        }
    })).await;
    let q_text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let q_data: Value = serde_json::from_str(q_text).unwrap();
    assert!(q_data["mesh_validation"].is_object());
    assert_eq!(q_data["mesh_validation"]["status"], "PASS");

    // 5. Test capture_viewport with all debug_mode options
    let modes = ["wireframe", "normals", "backfaces", "boundary_edges", "flat_shading"];
    for (idx, mode) in modes.iter().enumerate() {
        let resp = rpc_call(&state, json!({
            "jsonrpc": "2.0",
            "id": 910 + idx,
            "method": "tools/call",
            "params": {
                "name": "capture_viewport",
                "arguments": {
                    "part_id": part_id,
                    "camera_preset": "isometric",
                    "debug_mode": mode,
                    "width": 320,
                    "height": 240
                }
            }
        })).await;

        let v_text = resp["result"]["content"][0]["text"].as_str().unwrap();
        let v_data: Value = serde_json::from_str(v_text).unwrap();
        let b64 = v_data["image_base64"].as_str().unwrap();
        assert!(!b64.is_empty(), "Base64 image for mode {} must not be empty", mode);
        let bytes = base64::prelude::BASE64_STANDARD.decode(b64).unwrap();
        assert_eq!(&bytes[0..8], &PNG_MAGIC, "PNG signature mismatch for mode {}", mode);
    }
}

#[tokio::test]
async fn test_mcp_optimize_feature_tree_cbo() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a coaxial bushing part (Cylinder + coaxial through CutHole + disjoint CutHole + sequential Transforms)
    let resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 950,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Precision Coaxial Bushing",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let text = resp["result"]["content"][0]["text"].as_str().unwrap();
    let part_id = serde_json::from_str::<Value>(text).unwrap()["part_id"].as_str().unwrap().to_string();

    // 2. Add cylinder primitive
    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 951,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "cylinder",
                "params": {
                    "radius": 40.0,
                    "height": 60.0,
                    "segments": 32
                }
            }
        }
    })).await;

    // 3. Cut coaxial central bore
    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 952,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": part_id,
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 20.0,
                "depth": 80.0
            }
        }
    })).await;

    // 4. Cut disjoint hole outside AABB (should be culled by R2)
    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 953,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": part_id,
                "position": [2000.0, 2000.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 10.0,
                "depth": 50.0
            }
        }
    })).await;

    // 5. Call optimize_feature_tree with apply: true
    let opt_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 954,
        "method": "tools/call",
        "params": {
            "name": "optimize_feature_tree",
            "arguments": {
                "part_id": part_id,
                "apply": true
            }
        }
    })).await;
    assert_eq!(opt_resp["id"], 954);
    let opt_text = opt_resp["result"]["content"][0]["text"].as_str().unwrap();
    let opt_data: Value = serde_json::from_str(opt_text).unwrap();

    assert_eq!(opt_data["status"], "optimized");
    assert_eq!(opt_data["applied"], true);
    assert_eq!(opt_data["logical_nodes_count"], 3);
    assert_eq!(opt_data["physical_nodes_count"], 1);
    assert!(opt_data["cost_reduction_pct"].as_f64().unwrap() > 0.0);
    assert!(opt_data["explain_analyze_text"].as_str().unwrap().contains("EXPLAIN (ANALYZE, COSTS, TOPOLOGY)"));
    assert_eq!(opt_data["equivalence_verification"]["passed"], true);
    assert!(opt_data["equivalence_verification"]["volume_delta_pct"].as_f64().unwrap() < 0.5);

    let rules = opt_data["applied_rules"].as_array().unwrap();
    assert!(rules.iter().any(|r| r.as_str() == Some("R2_AABB_DEAD_OP_CULLING")));
    assert!(rules.iter().any(|r| r.as_str() == Some("R4_COAXIAL_REVOLVE_REDUCTION")));
}

#[tokio::test]
async fn test_bug015_create_joint_and_create_part_schema_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();
    let list_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 960,
        "method": "tools/list",
        "params": {}
    })).await;

    let tools = list_resp["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 69, "tools/list must expose all 69 MCP tools");

    let create_part_tool = tools.iter().find(|t| t["name"] == "create_part").unwrap();
    assert!(
        create_part_tool["inputSchema"]["properties"]["is_fixed"].is_object(),
        "create_part inputSchema must document optional 'is_fixed' boolean property"
    );

    let create_joint_tool = tools.iter().find(|t| t["name"] == "create_joint").unwrap();
    let joint_enums = create_joint_tool["inputSchema"]["properties"]["joint_type"]["enum"]
        .as_array()
        .unwrap();
    assert!(
        joint_enums.iter().any(|e| e.as_str() == Some("gear")),
        "create_joint joint_type enum must include 'gear'"
    );
    assert!(create_joint_tool["inputSchema"]["properties"]["ratio"].is_object());
    assert!(create_joint_tool["inputSchema"]["properties"]["teeth_a"].is_object());
    assert!(create_joint_tool["inputSchema"]["properties"]["teeth_b"].is_object());

    // Verify revolute joint works with default anchor_a / anchor_b when omitted
    let p_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 961,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Rotor",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let p_id = serde_json::from_str::<Value>(p_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    // Add a cylinder primitive to give Rotor valid physical geometry
    let prim_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 9611,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": p_id,
                "primitive_type": "cylinder",
                "params": {
                    "radius": 50.0,
                    "height": 200.0
                }
            }
        }
    })).await;
    assert_ne!(
        prim_resp["result"]["isError"], true,
        "Adding primitive to Rotor must succeed: {:?}",
        prim_resp["result"]["content"]
    );

    let j_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 962,
        "method": "tools/call",
        "params": {
            "name": "create_joint",
            "arguments": {
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": p_id,
                "axis": [0.0, 0.0, 1.0]
            }
        }
    })).await;
    assert!(j_resp.get("error").is_none(), "create_joint should not produce JSON-RPC error");
    assert_ne!(
        j_resp["result"]["isError"], true,
        "create_joint should succeed and default anchor_a/anchor_b to [0,0,0]: {:?}",
        j_resp["result"]["content"]
    );
    let j_text = j_resp["result"]["content"][0]["text"].as_str().unwrap();
    let j_val: Value = serde_json::from_str(j_text).unwrap();
    let joint_id = j_val["joint_id"].as_str().expect("create_joint must return joint_id");
    assert!(joint_id.starts_with("joint-"), "joint_id must start with 'joint-' prefix");

    // Verify creating a joint on a part without geometry returns a clear tool execution error
    let empty_p_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 963,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "EmptyRotor",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let empty_p_id = serde_json::from_str::<Value>(empty_p_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let invalid_j_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 964,
        "method": "tools/call",
        "params": {
            "name": "create_joint",
            "arguments": {
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": empty_p_id,
                "axis": [0.0, 0.0, 1.0]
            }
        }
    })).await;
    let err_msg = assert_tool_error(&invalid_j_resp);
    assert!(
        err_msg.contains("no geometry") || err_msg.contains("empty"),
        "Error message must indicate that part has no geometry: {err_msg}"
    );

    // Verify creating a joint connecting part to itself returns tool execution error
    let self_j_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 965,
        "method": "tools/call",
        "params": {
            "name": "create_joint",
            "arguments": {
                "joint_type": "revolute",
                "part_a": p_id,
                "part_b": p_id,
                "axis": [0.0, 0.0, 1.0]
            }
        }
    })).await;
    assert_tool_error(&self_j_resp);
}

#[tokio::test]
async fn test_bug016_revolve_boundary_and_self_intersection_validation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();
    let p_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 970,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "RevolveValidationPart",
                "material": "aluminum_6061_t6"
            }
        }
    })).await;
    let part_id = serde_json::from_str::<Value>(p_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    // 1. Negative r coordinate (crossing rotation axis) must be rejected
    let neg_r_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 971,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "revolve",
                "params": {
                    "profile": [[-10.0, -20.0], [30.0, -20.0], [30.0, 20.0], [-10.0, 20.0]],
                    "angle_deg": 360.0
                }
            }
        }
    })).await;
    let neg_r_err = assert_tool_error(&neg_r_resp);
    assert!(
        neg_r_err.contains("cannot be negative"),
        "Revolve with r < 0 must explain negative r violation, got: {neg_r_err}"
    );

    // 2. Out-of-range angle_deg = 720 must be rejected
    let bad_angle_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 972,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "revolve",
                "params": {
                    "profile": [[10.0, -20.0], [30.0, -20.0], [30.0, 20.0], [10.0, 20.0]],
                    "angle_deg": 720.0
                }
            }
        }
    })).await;
    let bad_angle_err = assert_tool_error(&bad_angle_resp);
    assert!(
        bad_angle_err.contains("angle_deg"),
        "Revolve with angle_deg > 360 must explain angle_deg violation, got: {bad_angle_err}"
    );

    // 3. Self-intersecting figure-8 profile must be rejected
    let self_int_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 973,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": part_id,
                "primitive_type": "revolve",
                "params": {
                    "profile": [[10.0, -20.0], [40.0, 20.0], [10.0, 20.0], [40.0, -20.0]],
                    "angle_deg": 360.0
                }
            }
        }
    })).await;
    let self_int_err = assert_tool_error(&self_int_resp);
    assert!(
        self_int_err.contains("self-intersecting"),
        "Self-intersecting revolve profile must explain self-intersection, got: {self_int_err}"
    );
}

#[tokio::test]
async fn test_units_equivalence_mm_vs_m() {
    // Part 1: Created in default millimeters (200 x 20 x 20 mm cantilever beam with R=5 mm hole)
    let state_mm = EngineState::new().unwrap().into_shared();

    let p_mm_resp = rpc_call(&state_mm, json!({
        "jsonrpc": "2.0",
        "id": 1001,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Beam_MM",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let p_mm_data: Value = serde_json::from_str(p_mm_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(p_mm_data["length_unit"], "mm");
    assert_eq!(p_mm_data["units"]["length"], "mm");
    let pid_mm = p_mm_data["part_id"].as_str().unwrap().to_string();

    let add_mm_resp = rpc_call(&state_mm, json!({
        "jsonrpc": "2.0",
        "id": 1002,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": pid_mm,
                "primitive_type": "box",
                "width": 200.0,
                "height": 20.0,
                "depth": 20.0
            }
        }
    })).await;
    let add_mm_data: Value = serde_json::from_str(add_mm_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(add_mm_data["warnings"].as_array().unwrap().len(), 0);

    rpc_call(&state_mm, json!({
        "jsonrpc": "2.0",
        "id": 1003,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": pid_mm,
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 5.0,
                "depth": 30.0
            }
        }
    })).await;

    let q_mm_resp = rpc_call(&state_mm, json!({
        "jsonrpc": "2.0",
        "id": 1004,
        "method": "tools/call",
        "params": {
            "name": "query_part_geometry",
            "arguments": { "part_id": pid_mm }
        }
    })).await;
    let q_mm: Value = serde_json::from_str(q_mm_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(q_mm["length_unit"], "mm");
    assert_eq!(q_mm["units"]["volume"], "mm³");

    let fea_mm_resp = rpc_call(&state_mm, json!({
        "jsonrpc": "2.0",
        "id": 1005,
        "method": "tools/call",
        "params": {
            "name": "run_fea_analysis",
            "arguments": {
                "part_id": pid_mm,
                "mesh_density": "medium",
                "fixed_faces": ["min_x"],
                "applied_forces": [{
                    "position": [100.0, 0.0, 0.0],
                    "force_vector": [0.0, -500.0, 0.0]
                }]
            }
        }
    })).await;
    let fea_mm: Value = serde_json::from_str(fea_mm_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();

    // Part 2: Created in meters via set_units ("m") (0.2 x 0.02 x 0.02 m cantilever beam with R=0.005 m hole)
    let state_m = EngineState::new().unwrap().into_shared();
    let set_u_resp = rpc_call(&state_m, json!({
        "jsonrpc": "2.0",
        "id": 2000,
        "method": "tools/call",
        "params": {
            "name": "set_units",
            "arguments": { "length_unit": "m" }
        }
    })).await;
    let set_u_data: Value = serde_json::from_str(set_u_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(set_u_data["status"], "units_updated");
    assert_eq!(set_u_data["previous_length_unit"], "mm");
    assert_eq!(set_u_data["length_unit"], "m");
    assert_eq!(set_u_data["units"]["length"], "m");

    let p_m_resp = rpc_call(&state_m, json!({
        "jsonrpc": "2.0",
        "id": 2001,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": {
                "name": "Beam_M",
                "material": "steel_structural_aisi1020"
            }
        }
    })).await;
    let p_m_data: Value = serde_json::from_str(p_m_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(p_m_data["length_unit"], "m");
    let pid_m = p_m_data["part_id"].as_str().unwrap().to_string();

    rpc_call(&state_m, json!({
        "jsonrpc": "2.0",
        "id": 2002,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": pid_m,
                "primitive_type": "box",
                "width": 0.2,
                "height": 0.02,
                "depth": 0.02
            }
        }
    })).await;

    rpc_call(&state_m, json!({
        "jsonrpc": "2.0",
        "id": 2003,
        "method": "tools/call",
        "params": {
            "name": "cut_hole",
            "arguments": {
                "part_id": pid_m,
                "position": [0.0, 0.0, 0.0],
                "normal": [0.0, 0.0, 1.0],
                "radius": 0.005,
                "depth": 0.03
            }
        }
    })).await;

    let q_m_resp = rpc_call(&state_m, json!({
        "jsonrpc": "2.0",
        "id": 2004,
        "method": "tools/call",
        "params": {
            "name": "query_part_geometry",
            "arguments": { "part_id": pid_m }
        }
    })).await;
    let q_m: Value = serde_json::from_str(q_m_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(q_m["length_unit"], "m");
    assert_eq!(q_m["units"]["volume"], "m³");

    let fea_m_resp = rpc_call(&state_m, json!({
        "jsonrpc": "2.0",
        "id": 2005,
        "method": "tools/call",
        "params": {
            "name": "run_fea_analysis",
            "arguments": {
                "part_id": pid_m,
                "mesh_density": "medium",
                "fixed_faces": ["min_x"],
                "applied_forces": [{
                    "position": [0.1, 0.0, 0.0],
                    "force_vector": [0.0, -500.0, 0.0]
                }]
            }
        }
    })).await;
    let fea_m: Value = serde_json::from_str(fea_m_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();

    // Verify physical invariants match within 1e-6 relative error
    let vol_m3_from_mm = q_mm["volume_m3"].as_f64().unwrap();
    let vol_m3_from_m = q_m["volume_m3"].as_f64().unwrap();
    assert!(
        (vol_m3_from_mm - vol_m3_from_m).abs() / vol_m3_from_m < 1e-6,
        "SI volume_m3 must match: {} vs {}",
        vol_m3_from_mm,
        vol_m3_from_m
    );

    let mass_mm = q_mm["mass_kg"].as_f64().unwrap();
    let mass_m = q_m["mass_kg"].as_f64().unwrap();
    assert!(
        (mass_mm - mass_m).abs() / mass_m < 1e-6,
        "Mass in kg must match: {} vs {}",
        mass_mm,
        mass_m
    );

    let vm_mm = fea_mm["max_von_mises_mpa"].as_f64().unwrap();
    let vm_m = fea_m["max_von_mises_mpa"].as_f64().unwrap();
    assert!(
        (vm_mm - vm_m).abs() / vm_m < 1e-6,
        "FEA max_von_mises_mpa must match: {} vs {}",
        vm_mm,
        vm_m
    );

    let disp_mm = fea_mm["max_displacement_mm"].as_f64().unwrap();
    let disp_m = fea_m["max_displacement_mm"].as_f64().unwrap();
    assert!(
        (disp_mm - disp_m).abs() / disp_m < 1e-6,
        "FEA max_displacement_mm must match: {} vs {}",
        disp_mm,
        disp_m
    );

    let sf_mm = fea_mm["safety_factor"].as_f64().unwrap();
    let sf_m = fea_m["safety_factor"].as_f64().unwrap();
    assert!(
        (sf_mm - sf_m).abs() / sf_m < 1e-6,
        "FEA safety_factor must match: {} vs {}",
        sf_mm,
        sf_m
    );
}

#[tokio::test]
async fn test_units_scale_sanity_warnings_20m_and_micro() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Create a part with a 20-meter dimension (20_000 mm in default "mm" mode) -> SCALE_TOO_LARGE
    let p1_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3001,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": { "name": "GiantPart", "material": "aluminum_6061_t6" }
        }
    })).await;
    let p1_id = serde_json::from_str::<Value>(p1_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let giant_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3002,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": p1_id,
                "primitive_type": "box",
                "width": 20000.0,
                "height": 100.0,
                "depth": 100.0
            }
        }
    })).await;
    let giant_data: Value = serde_json::from_str(giant_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let giant_warnings = giant_data["warnings"].as_array().expect("warnings array must be present");
    assert!(
        giant_warnings.iter().any(|w| w.as_str().unwrap_or("").contains("SCALE_TOO_LARGE")),
        "Expected SCALE_TOO_LARGE warning for 20-meter box, got: {:?}",
        giant_warnings
    );

    // 2. Create a normal 100 mm part and scale it by 200x via transform_part -> 20 meters -> SCALE_TOO_LARGE
    let p2_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3003,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": { "name": "ScaledGiantPart", "material": "aluminum_6061_t6" }
        }
    })).await;
    let p2_id = serde_json::from_str::<Value>(p2_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3004,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": p2_id,
                "primitive_type": "box",
                "width": 100.0,
                "height": 100.0,
                "depth": 100.0
            }
        }
    })).await;

    let trans_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3005,
        "method": "tools/call",
        "params": {
            "name": "transform_part",
            "arguments": {
                "part_id": p2_id,
                "scale": [200.0, 1.0, 1.0]
            }
        }
    })).await;
    let trans_data: Value = serde_json::from_str(trans_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let trans_warnings = trans_data["warnings"].as_array().expect("warnings array must be present on transform_part");
    assert!(
        trans_warnings.iter().any(|w| w.as_str().unwrap_or("").contains("SCALE_TOO_LARGE")),
        "Expected SCALE_TOO_LARGE warning after scaling to 20 meters, got: {:?}",
        trans_warnings
    );

    // 3. Create a part with accidental meter values (0.05 mm < 0.1 mm) in "mm" mode -> SCALE_TOO_SMALL
    let p3_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3006,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": { "name": "MicroPart", "material": "aluminum_6061_t6" }
        }
    })).await;
    let p3_id = serde_json::from_str::<Value>(p3_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let micro_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3007,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": p3_id,
                "primitive_type": "box",
                "width": 0.05,
                "height": 0.05,
                "depth": 0.05
            }
        }
    })).await;
    let micro_data: Value = serde_json::from_str(micro_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let micro_warnings = micro_data["warnings"].as_array().expect("warnings array must be present");
    assert!(
        micro_warnings.iter().any(|w| w.as_str().unwrap_or("").contains("SCALE_TOO_SMALL")),
        "Expected SCALE_TOO_SMALL warning for 0.05 mm box, got: {:?}",
        micro_warnings
    );

    // 4. Create a wheel_rim with rim_diameter < 150 mm (e.g. 145 mm = 0.145 m < 0.15 m) -> WHEEL_RIM_SCALE
    let p4_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3008,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": { "name": "TinyWheel", "material": "aluminum_6061_t6" }
        }
    })).await;
    let p4_id = serde_json::from_str::<Value>(p4_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let wheel_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 3009,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": p4_id,
                "primitive_type": "wheel_rim",
                "params": {
                    "rim_diameter": 145.0,
                    "rim_width": 60.0
                }
            }
        }
    })).await;
    let wheel_data: Value = serde_json::from_str(wheel_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    let wheel_warnings = wheel_data["warnings"].as_array().expect("warnings array must be present");
    assert!(
        wheel_warnings.iter().any(|w| w.as_str().unwrap_or("").contains("WHEEL_RIM_SCALE")),
        "Expected WHEEL_RIM_SCALE warning for 145 mm wheel rim, got: {:?}",
        wheel_warnings
    );
}

#[tokio::test]
async fn test_structured_error_contract_and_part_not_found_hint() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Initially scene has no parts: PART_NOT_FOUND hint indicates no parts exist
    let resp_empty = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 1001,
        "method": "tools/call",
        "params": {
            "name": "query_part_geometry",
            "arguments": { "part_id": "non_existent_part" }
        }
    })).await;
    let err_text = assert_tool_error(&resp_empty);
    let err_json: Value = serde_json::from_str(err_text).unwrap();
    assert_eq!(err_json["error"]["code"], "PART_NOT_FOUND");
    assert_eq!(err_json["error"]["param"], "part_id");
    assert_eq!(err_json["error"]["retryable"], false);
    assert_eq!(err_json["error"]["details"]["part_id"], "non_existent_part");
    assert_eq!(err_json["error"]["details"]["available_parts"], json!([]));
    assert!(err_json["error"]["hint"].as_str().unwrap().contains("No parts currently exist"));

    // 2. Create parts: 'bracket' and 'motor_mount'
    let p1_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 1002,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": { "name": "bracket", "material": "aluminum_6061_t6" }
        }
    })).await;
    let p1_id = serde_json::from_str::<Value>(p1_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let p2_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 1003,
        "method": "tools/call",
        "params": {
            "name": "create_part",
            "arguments": { "name": "motor_mount", "material": "steel_structural_aisi1020" }
        }
    })).await;
    let p2_id = serde_json::from_str::<Value>(p2_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    // 3. Now PART_NOT_FOUND lists existing parts in hint and details.available_parts
    let resp_with_parts = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 1004,
        "method": "tools/call",
        "params": {
            "name": "query_part_geometry",
            "arguments": { "part_id": "shaft_rod" }
        }
    })).await;
    let err_text = assert_tool_error(&resp_with_parts);
    let err_json: Value = serde_json::from_str(err_text).unwrap();
    assert_eq!(err_json["error"]["code"], "PART_NOT_FOUND");
    assert_eq!(err_json["error"]["param"], "part_id");
    let hint = err_json["error"]["hint"].as_str().unwrap();
    assert!(hint.contains(&p1_id), "Hint must list available parts: {hint}");
    assert!(hint.contains(&p2_id), "Hint must list available parts: {hint}");
    let avail = err_json["error"]["details"]["available_parts"].as_array().unwrap();
    assert!(avail.iter().any(|p| p == &p1_id));
    assert!(avail.iter().any(|p| p == &p2_id));

    // 4. Invalid primitive_type provides supported_primitives list
    let bad_prim_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 1005,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": "bracket",
                "primitive_type": "hyperboloid",
                "params": {}
            }
        }
    })).await;
    let bad_prim_text = assert_tool_error(&bad_prim_resp);
    let bad_prim_json: Value = serde_json::from_str(bad_prim_text).unwrap();
    assert_eq!(bad_prim_json["error"]["code"], "INVALID_PRIMITIVE_TYPE");
    assert_eq!(bad_prim_json["error"]["param"], "primitive_type");
    let supp = bad_prim_json["error"]["details"]["supported_primitives"].as_array().unwrap();
    assert!(supp.iter().any(|p| p == "box"));
    assert!(supp.iter().any(|p| p == "cylinder"));

    // 5. Missing required argument identifies param
    let missing_arg_resp = rpc_call(&state, json!({
        "jsonrpc": "2.0",
        "id": 1006,
        "method": "tools/call",
        "params": {
            "name": "add_feature_primitive",
            "arguments": {
                "part_id": "bracket",
                "primitive_type": "box",
                "params": { "height": 10.0, "depth": 10.0 }
            }
        }
    })).await;
    let missing_text = assert_tool_error(&missing_arg_resp);
    let missing_json: Value = serde_json::from_str(missing_text).unwrap();
    assert_eq!(missing_json["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(missing_json["error"]["param"], "width");
}

#[tokio::test]
async fn test_project_save_and_load_mcp_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify save_project and load_project are in tools/list
    let list_tools_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1100,
            "method": "tools/list",
            "params": {}
        }),
    )
    .await;
    let tools = list_tools_resp["result"]["tools"].as_array().unwrap();
    assert!(tools.iter().any(|t| t["name"] == "save_project"));
    assert!(tools.iter().any(|t| t["name"] == "load_project"));

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"].as_str().expect("content[0].text must be a string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 2. Define custom material
    let def_mat_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1101,
            "method": "tools/call",
            "params": {
                "name": "define_material",
                "arguments": {
                    "id": "inconel_718",
                    "name": "Inconel 718 Superalloy",
                    "young_modulus_gpa": 211.0,
                    "poisson_ratio": 0.29,
                    "yield_strength_mpa": 1100.0,
                    "density_kg_m3": 8190.0
                }
            }
        }),
    )
    .await;
    let def_mat_data = parse_content(&def_mat_resp);
    assert_eq!(def_mat_data["status"], "material_registered");

    // 3. Create part A (Base in inconel_718)
    let p_a_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1102,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Base Mount",
                    "material": "inconel_718",
                    "part_id": "mount_base",
                    "is_fixed": true
                }
            }
        }),
    )
    .await;
    assert!(p_a_resp.get("error").is_none());

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1103,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "mount_base",
                    "primitive_type": "box",
                    "params": {
                        "width": 80.0,
                        "height": 15.0,
                        "depth": 40.0
                    }
                }
            }
        }),
    )
    .await;

    // 4. Create part B (Link in aluminum_6061_t6)
    let p_b_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1104,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Link Arm",
                    "material": "aluminum_6061_t6",
                    "part_id": "arm_link",
                    "is_fixed": false
                }
            }
        }),
    )
    .await;
    assert!(p_b_resp.get("error").is_none());

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1105,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "arm_link",
                    "primitive_type": "cylinder",
                    "params": {
                        "radius": 8.0,
                        "height": 50.0
                    }
                }
            }
        }),
    )
    .await;

    // 5. Connect with revolute joint and configure motor
    let joint_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1106,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "part_a": "mount_base",
                    "part_b": "arm_link",
                    "joint_type": "revolute",
                    "anchor_a": [0.0, 15.0, 0.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [0.0, 1.0, 0.0]
                }
            }
        }),
    )
    .await;
    let joint_data = parse_content(&joint_resp);
    let joint_id = joint_data["joint_id"].as_str().unwrap().to_string();

    let motor_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1107,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": 12.5,
                    "max_force": 120.0
                }
            }
        }),
    )
    .await;
    let motor_data = parse_content(&motor_resp);
    assert_eq!(motor_data["status"], "motor_active");

    let temp_dir = std::env::temp_dir().join(format!("mcpcad_mcp_test_{}", uuid::Uuid::new_v4()));
    let project_path = temp_dir.join("mcp_project.json");
    let path_str = project_path.to_str().unwrap();

    // 6. Save project via MCP
    let save_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1108,
            "method": "tools/call",
            "params": {
                "name": "save_project",
                "arguments": {
                    "path": path_str,
                    "project_name": "MCP Assembly Test"
                }
            }
        }),
    )
    .await;
    let save_data = parse_content(&save_resp);
    assert_eq!(save_data["status"], "saved");
    assert_eq!(save_data["parts_count"], 2);
    assert_eq!(save_data["joints_count"], 1);
    assert!(save_data["materials_count"].as_u64().unwrap() >= 1);

    // 7. Verify fresh session loads cleanly
    let fresh_state = EngineState::new()
        .expect("Fresh state init")
        .into_shared();

    let load_resp = rpc_call(
        &fresh_state,
        json!({
            "jsonrpc": "2.0",
            "id": 1109,
            "method": "tools/call",
            "params": {
                "name": "load_project",
                "arguments": {
                    "path": path_str
                }
            }
        }),
    )
    .await;
    let load_data = parse_content(&load_resp);
    assert_eq!(load_data["status"], "loaded");
    assert_eq!(load_data["parts_count"], 2);
    assert_eq!(load_data["joints_count"], 1);

    // 8. Call list_parts on restored state to verify volumes and masses
    let list_parts_resp = rpc_call(
        &fresh_state,
        json!({
            "jsonrpc": "2.0",
            "id": 1110,
            "method": "tools/call",
            "params": {
                "name": "list_parts",
                "arguments": {}
            }
        }),
    )
    .await;
    let list_parts_data = parse_content(&list_parts_resp);
    let loaded_parts = list_parts_data["parts"].as_array().unwrap();
    assert_eq!(loaded_parts.len(), 2);

    let mount = loaded_parts.iter().find(|p| p["name"] == "Base Mount").unwrap();
    assert_eq!(mount["material"], "inconel_718");
    let arm = loaded_parts.iter().find(|p| p["name"] == "Link Arm").unwrap();
    assert_eq!(arm["material"], "aluminum_6061_t6");

    // 9. Negative test: Corrupted file
    let corrupt_path = temp_dir.join("corrupt.json");
    std::fs::write(&corrupt_path, "not a valid json").unwrap();

    let corrupt_resp = rpc_call(
        &fresh_state,
        json!({
            "jsonrpc": "2.0",
            "id": 1111,
            "method": "tools/call",
            "params": {
                "name": "load_project",
                "arguments": {
                    "path": corrupt_path.to_str().unwrap()
                }
            }
        }),
    )
    .await;
    let corrupt_text = assert_tool_error(&corrupt_resp);
    let corrupt_err: Value = serde_json::from_str(corrupt_text).unwrap();
    assert_eq!(corrupt_err["error"]["code"], "JSON_ERROR");

    // Clean up
    let _ = std::fs::remove_dir_all(temp_dir);
}

#[tokio::test]
async fn test_mcp_p2_t6_named_faces_query_and_selector() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a cylinder part in default mm units (radius = 15 mm, height = 40 mm)
    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1201,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Cyl_Pin",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    let part_id = parse_content(&create_resp)["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let add_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1202,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": part_id,
                    "primitive_type": "cylinder",
                    "params": {
                        "radius": 15.0,
                        "height": 40.0,
                        "segments": 64
                    }
                }
            }
        }),
    )
    .await;
    let feat_id = parse_content(&add_resp)["feature_id"]
        .as_str()
        .unwrap()
        .to_string();

    // 2. Query part geometry in mm
    let query_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1203,
            "method": "tools/call",
            "params": {
                "name": "query_part_geometry",
                "arguments": {
                    "part_id": part_id
                }
            }
        }),
    )
    .await;
    let q_mm = parse_content(&query_mm_resp);
    let faces_mm = q_mm["faces"].as_array().expect("faces array must be present");
    assert_eq!(faces_mm.len(), 3, "Cylinder must have 3 topological faces");

    let side_mm = faces_mm
        .iter()
        .find(|f| f["role"] == "side")
        .expect("side face must exist");
    assert_eq!(side_mm["kind"], "cylinder");
    assert_eq!(side_mm["origin_feature"], feat_id);
    assert!((side_mm["radius"].as_f64().unwrap() - 15.0).abs() < 1e-6);
    assert!(
        side_mm["area"].as_f64().unwrap() > side_mm["area_m2"].as_f64().unwrap() * 1e5,
        "area in mm^2 must be 1e6 * area_m2"
    );

    let top_mm = faces_mm
        .iter()
        .find(|f| f["role"] == "cap_top")
        .expect("cap_top face must exist");
    assert_eq!(top_mm["kind"], "plane");
    assert!((top_mm["centroid"][2].as_f64().unwrap() - 20.0).abs() < 1e-6);

    // 3. Query with length_unit = "m" override
    let query_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1204,
            "method": "tools/call",
            "params": {
                "name": "query_part_geometry",
                "arguments": {
                    "part_id": part_id,
                    "length_unit": "m",
                    "face_selector": {
                        "where": {
                            "kind": "cylindrical",
                            "radius": 0.015,
                            "tolerance": 0.001
                        }
                    }
                }
            }
        }),
    )
    .await;
    let q_m = parse_content(&query_m_resp);
    let faces_m = q_m["faces"].as_array().unwrap();
    assert_eq!(faces_m.len(), 1);
    assert_eq!(faces_m[0]["role"], "side");
    assert!((faces_m[0]["radius"].as_f64().unwrap() - 0.015).abs() < 1e-9);

    // 4. Query with unknown face name returns structured FACE_NOT_FOUND
    let err_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1205,
            "method": "tools/call",
            "params": {
                "name": "query_part_geometry",
                "arguments": {
                    "part_id": part_id,
                    "face_selector": "non_existent_face"
                }
            }
        }),
    )
    .await;
    let err_text = assert_tool_error(&err_resp);
    let err_json: Value = serde_json::from_str(err_text).unwrap();
    assert_eq!(err_json["error"]["code"], "FACE_NOT_FOUND");
}

#[tokio::test]
async fn test_mcp_p2_t7_csg_and_cut_hole_named_faces() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Create a plate box (100x80x20 mm) and cut a cylindrical through-hole (r=15 mm)
    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1301,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "PerfPlate",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    let part_id = parse_content(&create_resp)["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1302,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": part_id,
                    "primitive_type": "box",
                    "params": {
                        "width": 100.0,
                        "height": 80.0,
                        "depth": 20.0
                    }
                }
            }
        }),
    )
    .await;

    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1303,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": part_id,
                    "position": [0.0, 0.0, -15.0],
                    "normal": [0.0, 0.0, 1.0],
                    "radius": 15.0,
                    "depth": 30.0
                }
            }
        }),
    )
    .await;
    let hole_feat_id = parse_content(&hole_resp)["feature_id"]
        .as_str()
        .unwrap()
        .to_string();

    // 2. Query hole_wall:* via wildcard selector
    let query_hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1304,
            "method": "tools/call",
            "params": {
                "name": "query_part_geometry",
                "arguments": {
                    "part_id": part_id,
                    "face_selector": "hole_wall:*"
                }
            }
        }),
    )
    .await;
    let q_hole = parse_content(&query_hole_resp);
    let hole_faces = q_hole["faces"].as_array().unwrap();
    assert_eq!(hole_faces.len(), 1, "Must find exactly 1 hole_wall face");
    assert_eq!(hole_faces[0]["name"], "hole_wall:feat_1");
    assert_eq!(hole_faces[0]["kind"], "cylinder");
    assert_eq!(hole_faces[0]["origin_feature"], hole_feat_id);
    assert!((hole_faces[0]["radius"].as_f64().unwrap() - 15.0).abs() < 1e-6);

    let expected_wall_area_mm2 = 2.0 * std::f64::consts::PI * 15.0 * 20.0;
    let actual_wall_area_mm2 = hole_faces[0]["area"].as_f64().unwrap();
    assert!(
        ((actual_wall_area_mm2 - expected_wall_area_mm2) / expected_wall_area_mm2).abs() < 0.01,
        "Hole wall area {actual_wall_area_mm2} mm^2 must match 2*pi*r*h = {expected_wall_area_mm2} mm^2 within 1%"
    );

    // 3. Verify all 6 original box faces survive and top/bottom lost pi*r^2
    let query_all_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1305,
            "method": "tools/call",
            "params": {
                "name": "query_part_geometry",
                "arguments": {
                    "part_id": part_id
                }
            }
        }),
    )
    .await;
    let all_faces = parse_content(&query_all_resp)["faces"]
        .as_array()
        .unwrap()
        .clone();
    assert_eq!(
        all_faces.len(),
        7,
        "Box minus through-hole must have 6 box faces + 1 hole_wall face"
    );
    let top_face = all_faces
        .iter()
        .find(|f| f["role"] == "top")
        .expect("top face must survive");
    let expected_top_area_mm2 = 100.0 * 80.0 - std::f64::consts::PI * 15.0 * 15.0;
    let actual_top_area_mm2 = top_face["area"].as_f64().unwrap();
    assert!(
        ((actual_top_area_mm2 - expected_top_area_mm2) / expected_top_area_mm2).abs() < 0.01,
        "Top face area {actual_top_area_mm2} mm^2 must match W*H - pi*r^2 = {expected_top_area_mm2} mm^2 within 1%"
    );

    // 4. Test transform_part with align_face (shifts bottom face to z = 0)
    let transform_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1306,
            "method": "tools/call",
            "params": {
                "name": "transform_part",
                "arguments": {
                    "part_id": part_id,
                    "align_face": {
                        "face": "bottom",
                        "target_point": [0.0, 0.0, 0.0]
                    }
                }
            }
        }),
    )
    .await;
    let t_json = parse_content(&transform_resp);
    assert_eq!(t_json["status"], "transformed");
    let bbox_min_z = t_json["bounding_box"]["min"][2].as_f64().unwrap();
    assert!(
        bbox_min_z.abs() < 1e-4,
        "Bottom face aligned to z=0 should make bbox.min.z = 0 (got {bbox_min_z})"
    );
}

#[tokio::test]
async fn test_mcp_p2_t8_fea_named_faces_fixed_and_loads() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Cylindrical shaft: fix cap_bottom, apply axial force on cap_top
    let create_cyl = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1401,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "P2T8_Shaft",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    let cyl_id = parse_content(&create_cyl)["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1402,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": cyl_id,
                    "primitive_type": "cylinder",
                    "params": {
                        "radius": 25.0,
                        "height": 250.0,
                        "segments": 48
                    }
                }
            }
        }),
    )
    .await;

    let fea_cyl_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1403,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": cyl_id,
                    "mesh_density": "medium",
                    "fixed": [{"face": "cap_bottom"}],
                    "loads": [{"face": "cap_top", "force": [0.0, 0.0, 50000.0]}]
                }
            }
        }),
    )
    .await;
    let fea_cyl = parse_content(&fea_cyl_resp);
    assert_eq!(fea_cyl["status"], "PASS");
    let disp_mm = fea_cyl["max_displacement_mm"].as_f64().unwrap();
    // Analytical delta = F * L / (E * A) = 50000 * 0.25 / (205e9 * pi * 0.025^2) = 0.031055 mm
    let expected_disp_mm = 0.031055;
    let disp_rel_err = (disp_mm - expected_disp_mm).abs() / expected_disp_mm;
    assert!(
        disp_rel_err < 0.05,
        "Cylinder axial displacement {disp_mm} mm must match analytical {expected_disp_mm} mm within 5%"
    );

    // 2. Perforated bracket: fix 'left', apply bearing force and pressure on 'hole_wall'
    let create_plate = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1404,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "P2T8_Bracket",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    let plate_id = parse_content(&create_plate)["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1405,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": plate_id,
                    "primitive_type": "box",
                    "params": {
                        "width": 100.0,
                        "height": 80.0,
                        "depth": 20.0
                    }
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1406,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": plate_id,
                    "position": [0.0, 0.0, -15.0],
                    "normal": [0.0, 0.0, 1.0],
                    "radius": 15.0,
                    "depth": 30.0
                }
            }
        }),
    )
    .await;

    let fea_hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1407,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": plate_id,
                    "mesh_density": "coarse",
                    "fixed": [{"face": "left"}],
                    "loads": [
                        {"face": "hole_wall", "force": [10000.0, 0.0, 0.0]},
                        {"where": {"role": "hole_wall"}, "pressure": 15.0}
                    ]
                }
            }
        }),
    )
    .await;
    let fea_hole = parse_content(&fea_hole_resp);
    assert!(fea_hole["max_von_mises_mpa"].as_f64().unwrap() > 0.0);
    assert!(fea_hole["max_displacement_mm"].as_f64().unwrap() > 0.0);

    // 3. Structured error FACE_NOT_FOUND when referencing a non-existent face
    let not_found_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1408,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": plate_id,
                    "fixed": [{"face": "nonexistent_flange_face"}],
                    "loads": [{"face": "hole_wall", "force": [1000.0, 0.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let nf_env = parse_error_envelope(&not_found_resp);
    assert_eq!(nf_env.error.code, "FACE_NOT_FOUND");
    assert!(
        nf_env.error.details["available_faces"].is_array(),
        "FACE_NOT_FOUND error details must list available_faces"
    );

    // 4. Structured error AMBIGUOUS_FACE_SELECTOR when two holes exist and unqualified 'hole_wall' is used
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1409,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": plate_id,
                    "position": [30.0, 0.0, -15.0],
                    "normal": [0.0, 0.0, 1.0],
                    "radius": 8.0,
                    "depth": 30.0
                }
            }
        }),
    )
    .await;

    let ambig_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1410,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": plate_id,
                    "fixed": [{"face": "left"}],
                    "loads": [{"face": "hole_wall", "force": [1000.0, 0.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let ambig_env = parse_error_envelope(&ambig_resp);
    assert_eq!(ambig_env.error.code, "AMBIGUOUS_FACE_SELECTOR");
}

#[tokio::test]
async fn test_mcp_p2_t9_requirements_and_auto_check() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Create a part (aluminum_6061_t6, density = 2700 kg/m^3)
    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1501,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "P2T9_Bracket",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    let create_json = parse_content(&create_resp);
    let part_id = create_json["part_id"].as_str().unwrap().to_string();
    assert_eq!(create_json["revision"], 0);

    // 2. Add a 100 x 50 x 20 mm box -> volume = 1e-4 m^3, mass = 0.27 kg, revision = 1
    let add_box_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1502,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": part_id,
                    "primitive_type": "box",
                    "params": {
                        "width": 100.0,
                        "height": 50.0,
                        "depth": 20.0
                    }
                }
            }
        }),
    )
    .await;
    let add_box_json = parse_content(&add_box_resp);
    let box_feat_id = add_box_json["feature_id"].as_str().unwrap().to_string();
    assert_eq!(add_box_json["revision"], 1);
    assert!(
        add_box_json.get("requirements_status").is_none(),
        "auto_check is false by default so requirements_status should not be present yet"
    );

    // 3. Set part requirements with auto_check = true
    let set_req_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1503,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": part_id,
                    "auto_check": true,
                    "requirements": [
                        {
                            "id": "req_bbox_max",
                            "type": "bbox_max",
                            "dims": [120.0, 60.0, 25.0]
                        },
                        {
                            "id": "req_bbox_min",
                            "type": "bbox_min",
                            "dims": [80.0, 40.0, 15.0]
                        },
                        {
                            "id": "req_mass",
                            "type": "mass_max",
                            "kg": 0.50
                        },
                        {
                            "id": "req_mesh",
                            "type": "mesh_valid",
                            "expected_genus": 0
                        },
                        {
                            "id": "req_fos",
                            "type": "min_safety_factor",
                            "value": 2.0,
                            "fea_case": "cantilever_tip"
                        }
                    ]
                }
            }
        }),
    )
    .await;
    let set_req_json = parse_content(&set_req_resp);
    assert_eq!(set_req_json["status"], "requirements_set");
    assert_eq!(set_req_json["auto_check"], true);
    assert_eq!(set_req_json["requirements_count"], 5);

    // Also set scene-level requirements: no_interference (NOT_AVAILABLE until P3-T10)
    // and mechanism_dof (active since P3-T9 -> evaluates free body DOF=6 != expected=1 -> FAIL)
    let set_scene_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1504,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "scope": "scene",
                    "requirements": [
                        {
                            "id": "req_interf",
                            "type": "no_interference",
                            "pairs": [[part_id, "other_part"]]
                        },
                        {
                            "id": "req_dof",
                            "type": "mechanism_dof",
                            "expected": 1
                        }
                    ]
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&set_scene_resp)["status"], "requirements_set");

    // 4. Check all requirements (before FEA is run -> min_safety_factor is STALE, req_dof is FAIL for free body 6 != 1)
    let check_1_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1505,
            "method": "tools/call",
            "params": {
                "name": "check_requirements",
                "arguments": {}
            }
        }),
    )
    .await;
    let check_1 = parse_content(&check_1_resp);
    assert_eq!(check_1["summary"]["passed"], 4);
    assert_eq!(check_1["summary"]["failed"], 1);
    assert_eq!(check_1["summary"]["stale"], 1);
    assert_eq!(check_1["summary"]["not_available"], 1);
    assert_eq!(check_1["status"], "FAIL");

    let reqs_1 = check_1["requirements"].as_array().unwrap();
    let fos_1 = reqs_1.iter().find(|r| r["id"] == "req_fos").unwrap();
    assert_eq!(fos_1["status"], "STALE");
    assert!(fos_1["hint"].as_str().unwrap().contains("run_fea_analysis"));

    let interf_1 = reqs_1.iter().find(|r| r["id"] == "req_interf").unwrap();
    assert_eq!(interf_1["status"], "NOT_AVAILABLE");
    let dof_1 = reqs_1.iter().find(|r| r["id"] == "req_dof").unwrap();
    assert_eq!(dof_1["status"], "FAIL");
    assert_eq!(dof_1["measured"], 6);

    // 5. Run FEA analysis with fea_case = "cantilever_tip"
    let fea_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1506,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fea_case": "cantilever_tip",
                    "mesh_density": "coarse",
                    "fixed": [{"face": "left"}],
                    "loads": [{"face": "right", "force": [0.0, -200.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let fea_json = parse_content(&fea_resp);
    assert_eq!(fea_json["part_revision"], 1);
    assert_eq!(fea_json["fea_case"], "cantilever_tip");
    assert!(fea_json["safety_factor"].as_f64().unwrap() > 2.0);

    // 6. Now check_requirements for part_id -> all 5 part requirements PASS!
    let check_2_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1507,
            "method": "tools/call",
            "params": {
                "name": "check_requirements",
                "arguments": {
                    "part_id": part_id
                }
            }
        }),
    )
    .await;
    let check_2 = parse_content(&check_2_resp);
    assert_eq!(check_2["status"], "PASS");
    assert_eq!(check_2["summary"]["passed"], 5);
    assert_eq!(check_2["summary"]["failed"], 0);
    assert_eq!(check_2["summary"]["stale"], 0);

    // Also verify check_requirements with length_unit = "m" reports bbox in meters
    let check_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1508,
            "method": "tools/call",
            "params": {
                "name": "check_requirements",
                "arguments": {
                    "part_id": part_id,
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    let check_m = parse_content(&check_m_resp);
    let bbox_max_m = check_m["requirements"]
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["id"] == "req_bbox_max")
        .unwrap();
    assert!((bbox_max_m["measured"][0].as_f64().unwrap() - 0.100).abs() < 1e-6);
    assert!((bbox_max_m["target"][0].as_f64().unwrap() - 0.120).abs() < 1e-6);

    // 7. Modify feature to 200 x 100 x 40 mm -> violates bbox_max AND mass_max (mass = 2.16 kg > 0.50 kg),
    // and increments revision to 2 so FEA requirement becomes STALE!
    // Because auto_check = true, modify_feature response must include requirements_status and failed_requirements!
    let mod_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1509,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": part_id,
                    "feature_id": box_feat_id,
                    "params": {
                        "width": 200.0,
                        "height": 100.0,
                        "depth": 40.0
                    }
                }
            }
        }),
    )
    .await;
    let mod_json = parse_content(&mod_resp);
    assert_eq!(mod_json["revision"], 2);
    assert!(
        mod_json["requirements_status"].is_object(),
        "modify_feature must include requirements_status when auto_check=true"
    );
    assert_eq!(mod_json["requirements_status"]["passed"], 2); // bbox_min, mesh_valid
    assert_eq!(mod_json["requirements_status"]["failed"], 3); // bbox_max, mass_max, mechanism_dof
    assert_eq!(mod_json["requirements_status"]["stale"], 1);  // min_safety_factor (part revision 2 != fea revision 1)
    let failed_reqs = mod_json["failed_requirements"]
        .as_array()
        .expect("failed_requirements must be present");
    assert_eq!(failed_reqs.len(), 3);
    assert!(failed_reqs.iter().any(|r| r["id"] == "req_bbox_max" && r["status"] == "FAIL"));
    assert!(failed_reqs.iter().any(|r| r["id"] == "req_mass" && r["status"] == "FAIL"));
    assert!(failed_reqs.iter().any(|r| r["id"] == "req_dof" && r["status"] == "FAIL"));

    // 8. Cut a through-hole -> genus becomes 1, so mesh_valid {expected_genus: 0} also FAILS!
    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1510,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": part_id,
                    "position": [0.0, 0.0, -30.0],
                    "normal": [0.0, 0.0, 1.0],
                    "radius": 10.0,
                    "depth": 60.0
                }
            }
        }),
    )
    .await;
    let hole_json = parse_content(&hole_resp);
    assert_eq!(hole_json["revision"], 3);
    assert_eq!(hole_json["requirements_status"]["failed"], 4); // bbox_max, mass_max, mesh_valid (genus=1 != 0), mechanism_dof
    let hole_failed = hole_json["failed_requirements"].as_array().unwrap();
    assert!(hole_failed.iter().any(|r| r["id"] == "req_mesh" && r["status"] == "FAIL"));

    // 9. Save and load project -> verify requirements and part revision persist across sessions
    let temp_dir = std::env::temp_dir().join(format!("mcpcad_p2t9_{}", uuid::Uuid::new_v4()));
    let proj_path = temp_dir.join("p2t9_project.json");
    let proj_path_str = proj_path.to_str().unwrap();

    let save_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1511,
            "method": "tools/call",
            "params": {
                "name": "save_project",
                "arguments": {
                    "path": proj_path_str
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&save_resp)["status"], "saved");

    let fresh_state = EngineState::new().unwrap().into_shared();
    let load_resp = rpc_call(
        &fresh_state,
        json!({
            "jsonrpc": "2.0",
            "id": 1512,
            "method": "tools/call",
            "params": {
                "name": "load_project",
                "arguments": {
                    "path": proj_path_str
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&load_resp)["status"], "loaded");

    let check_loaded_resp = rpc_call(
        &fresh_state,
        json!({
            "jsonrpc": "2.0",
            "id": 1513,
            "method": "tools/call",
            "params": {
                "name": "check_requirements",
                "arguments": {}
            }
        }),
    )
    .await;
    let check_loaded = parse_content(&check_loaded_resp);
    assert_eq!(check_loaded["auto_check"], true);
    assert_eq!(check_loaded["summary"]["total"], 7);
    assert_eq!(check_loaded["summary"]["failed"], 4);
    assert_eq!(check_loaded["summary"]["stale"], 1);
    assert_eq!(check_loaded["summary"]["not_available"], 1);

    // 10. Negative test: invalid requirement type returns structured INVALID_ARGUMENT
    let bad_req_resp = rpc_call(
        &fresh_state,
        json!({
            "jsonrpc": "2.0",
            "id": 1514,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": part_id,
                    "requirements": [
                        { "type": "unknown_thermal_limit", "max_temp_c": 100.0 }
                    ]
                }
            }
        }),
    )
    .await;
    let bad_env = parse_error_envelope(&bad_req_resp);
    assert_eq!(bad_env.error.code, "INVALID_ARGUMENT");
    assert_eq!(bad_env.error.param.as_deref(), Some("requirements"));
    assert!(bad_env.error.details["supported_requirement_types"].is_array());

    let _ = std::fs::remove_dir_all(temp_dir);
}

/// Recursively verifies that every numeric/integer property or numeric array in a JSON Schema
/// has a non-empty `description` explicitly specifying a unit (or `dimensionless`).
fn assert_numeric_schema_fields_have_units(tool_name: &str, path: &str, schema: &Value) {
    let unit_keywords = [
        "length_unit",
        "mm",
        "m/s",
        "rad/s",
        "deg",
        "degree",
        "MPa",
        "GPa",
        "pascal",
        "N*m",
        "N·m",
        "Newton",
        "(N)",
        "kg",
        "px",
        "pixel",
        "second",
        "(s)",
        "(ms)",
        "millisecond",
        "watt",
        "kw",
        "rpm",
        "hz",
        "j/m²",
        "j/m^2",
        "dimensionless",
    ];

    if let Some(props) = schema.get("properties").and_then(|v| v.as_object()) {
        for (prop_name, prop_schema) in props {
            let full_path = if path.is_empty() {
                prop_name.clone()
            } else {
                format!("{path}.{prop_name}")
            };

            let prop_type = prop_schema.get("type").and_then(|v| v.as_str()).unwrap_or("");
            let is_numeric_array = prop_type == "array"
                && prop_schema
                    .get("items")
                    .map(|items| {
                        items.get("type").and_then(|t| t.as_str()) == Some("number")
                            || items.get("type").and_then(|t| t.as_str()) == Some("integer")
                            || items
                                .get("items")
                                .and_then(|inner| inner.get("type"))
                                .and_then(|t| t.as_str())
                                == Some("number")
                    })
                    .unwrap_or(false);

            if prop_type == "number" || prop_type == "integer" || is_numeric_array {
                let desc = prop_schema
                    .get("description")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                assert!(
                    !desc.is_empty(),
                    "Tool '{tool_name}' numeric field '{full_path}' is missing a description"
                );
                let desc_lower = desc.to_ascii_lowercase();
                let has_unit = unit_keywords
                    .iter()
                    .any(|kw| desc_lower.contains(&kw.to_ascii_lowercase()));
                assert!(
                    has_unit,
                    "Tool '{tool_name}' numeric field '{full_path}' description does not specify a unit (or 'dimensionless'): '{desc}'"
                );
            }

            // Recurse into nested object properties or array item object properties
            if prop_schema.get("properties").is_some() {
                assert_numeric_schema_fields_have_units(tool_name, &full_path, prop_schema);
            }
            if let Some(items) = prop_schema.get("items") {
                if items.get("properties").is_some() {
                    assert_numeric_schema_fields_have_units(
                        tool_name,
                        &format!("{full_path}[]"),
                        items,
                    );
                }
            }
        }
    }
}

#[tokio::test]
async fn test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify initialize.instructions contract
    let init_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1601,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": { "name": "p2-t10-test", "version": "1.0.0" }
            }
        }),
    )
    .await;

    let instructions = init_resp["result"]["instructions"]
        .as_str()
        .expect("initialize result must contain 'instructions'");
    let char_count = instructions.chars().count();
    assert!(
        (800..=1650).contains(&char_count),
        "initialize.instructions should be ~1500 chars (got {char_count} chars)"
    );
    for required_topic in [
        "docs/AGENT_GUIDE.md",
        "get_scene_summary",
        "length_unit",
        "set_requirements",
        "auto_check",
        "batch_cad_operations",
        "validate_mesh",
        "run_fea_analysis",
        "query_part_geometry",
        "STALE",
        "isError",
        // P2-T39 geometric & workflow invariants
        "SKILL.md",
        "crates/",
        "[-height/2, +height/2]",
        "csg_union",
        "csg_difference",
        "radius_bottom",
        "radius_top",
        "cut_helical_groove",
        "capture_viewport",
        "open_preview_window",
    ] {
        assert!(
            instructions.contains(required_topic),
            "initialize.instructions must mention '{required_topic}'"
        );
    }

    // Verify docs/AGENT_GUIDE.md exists and is concise (<= 2 pages / <= 160 lines)
    let guide_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("docs/AGENT_GUIDE.md");
    let guide_text = std::fs::read_to_string(&guide_path)
        .expect("docs/AGENT_GUIDE.md must exist in repository");
    let guide_lines = guide_text.lines().count();
    assert!(
        (40..=160).contains(&guide_lines),
        "docs/AGENT_GUIDE.md must be concise (<= 2 pages, got {guide_lines} lines)"
    );
    assert!(guide_text.contains("batch_cad_operations"));
    assert!(guide_text.contains("validate_mesh"));
    assert!(guide_text.contains("set_requirements"));
    assert!(guide_text.contains("run_fea_analysis"));
    assert!(guide_text.contains("get_scene_summary"));

    // 2. Verify all 34 tools (including all 28 original tools) have 'Example', units, common errors,
    //    next step in description, and every numeric schema field specifies its unit.
    let list_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1602,
            "method": "tools/list"
        }),
    )
    .await;
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools must be an array");
    assert_eq!(tools.len(), 69);

    for tool in tools {
        let name = tool["name"].as_str().unwrap();
        let desc = tool["description"].as_str().unwrap();

        assert!(
            desc.contains("Example"),
            "Tool '{name}' description must contain substring 'Example': '{desc}'"
        );
        assert!(
            desc.contains("Units:"),
            "Tool '{name}' description must document 'Units:': '{desc}'"
        );
        assert!(
            desc.contains("Common errors:"),
            "Tool '{name}' description must document 'Common errors:': '{desc}'"
        );
        assert!(
            desc.contains("Next step:"),
            "Tool '{name}' description must document 'Next step:': '{desc}'"
        );

        assert_numeric_schema_fields_have_units(name, "", &tool["inputSchema"]);

        // P2-T39 tool description invariants
        if name == "add_feature_primitive" {
            for kw in ["[-height/2, +height/2]", "csg_union", "radius_bottom"] {
                assert!(
                    desc.contains(kw),
                    "Tool '{name}' description must mention '{kw}'"
                );
            }
        } else if name == "open_preview_window" {
            assert!(
                desc.contains("--stl"),
                "Tool '{name}' description must mention '--stl'"
            );
        } else if name == "validate_mesh" {
            assert!(
                desc.contains("strict_slivers"),
                "Tool '{name}' description must mention 'strict_slivers'"
            );
        } else if name == "create_part" {
            let mat_desc = tool["inputSchema"]["properties"]["material"]["description"]
                .as_str()
                .expect("create_part.material must have description");
            let reg = mcp_cad_core::MaterialRegistry::new();
            assert_eq!(reg.len(), 10);
            for mat in reg.list() {
                assert!(
                    desc.contains(&mat.name),
                    "create_part description must list canonical material '{}': '{desc}'",
                    mat.name
                );
                assert!(
                    mat_desc.contains(&mat.name),
                    "create_part material schema description must list canonical material '{}': '{mat_desc}'",
                    mat.name
                );
            }
            assert!(
                !desc.contains("steel_structural_aisi1020 / steel_1045"),
                "create_part description must not treat steel_1045 as an alias of steel_structural_aisi1020"
            );
        } else if name == "define_material" {
            // P5-T24: top-level description must document all Phase 5 constitutive parameters & hardening_modulus_gpa
            for kw in [
                "ultimate_strength_mpa",
                "ultimate_strength_pa",
                "hardening_modulus_gpa",
                "hardening_modulus_pa",
                "fracture_strain",
                "fracture_energy_j_m2",
                "friction_coeff",
                "failure_mode",
            ] {
                assert!(
                    desc.contains(kw),
                    "define_material description must document Phase 5 parameter '{kw}': '{desc}'"
                );
            }
            let h_gpa_desc = tool["inputSchema"]["properties"]["hardening_modulus_gpa"]["description"]
                .as_str()
                .expect("define_material inputSchema must expose hardening_modulus_gpa with description");
            assert!(
                h_gpa_desc.contains("GPa"),
                "define_material.hardening_modulus_gpa description must specify GPa: '{h_gpa_desc}'"
            );
        } else if name == "check_gear_strength" {
            // P5-T25: inputSchema and description must document youngs_modulus_gpa (GPa) and poissons_ratio ((-1.0, 0.5))
            for kw in ["youngs_modulus_gpa", "poissons_ratio", "GPa", "dimensionless", "(-1.0, 0.5)"] {
                assert!(
                    desc.contains(kw),
                    "check_gear_strength description must document '{kw}': '{desc}'"
                );
            }
            let e_prop = tool["inputSchema"]["properties"]
                .get("youngs_modulus_gpa")
                .expect("check_gear_strength inputSchema must expose youngs_modulus_gpa");
            assert_eq!(e_prop["type"].as_str(), Some("number"));
            let e_desc = e_prop["description"]
                .as_str()
                .expect("check_gear_strength.youngs_modulus_gpa must have description");
            assert!(
                e_desc.contains("GPa"),
                "check_gear_strength.youngs_modulus_gpa description must specify GPa: '{e_desc}'"
            );

            let nu_prop = tool["inputSchema"]["properties"]
                .get("poissons_ratio")
                .expect("check_gear_strength inputSchema must expose poissons_ratio");
            assert_eq!(nu_prop["type"].as_str(), Some("number"));
            let nu_desc = nu_prop["description"]
                .as_str()
                .expect("check_gear_strength.poissons_ratio must have description");
            assert!(
                nu_desc.contains("dimensionless") && nu_desc.contains("(-1.0, 0.5)"),
                "check_gear_strength.poissons_ratio description must specify dimensionless and (-1.0, 0.5): '{nu_desc}'"
            );
        }
    }
}

#[tokio::test]
async fn test_mcp_p2_t10_get_scene_summary_two_parts() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 0. Empty scene summary check
    let empty_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1610,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    let empty_summary = parse_content(&empty_resp);
    assert_eq!(empty_summary["parts_count"], 0);
    assert_eq!(empty_summary["joints_count"], 0);
    assert_eq!(empty_summary["length_unit"], "mm");
    assert!(empty_summary["summary_text"]
        .as_str()
        .unwrap()
        .contains("Parts (0):"));

    // 1. Create two parts and build geometry via batch_cad_operations
    let batch_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1611,
            "method": "tools/call",
            "params": {
                "name": "batch_cad_operations",
                "arguments": {
                    "operations": [
                        {
                            "tool": "create_part",
                            "params": {
                                "part_id": "base_bracket",
                                "name": "Base Bracket",
                                "material": "aluminum_6061_t6",
                                "is_fixed": true
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "base_bracket",
                                "primitive_type": "box",
                                "params": {
                                    "width": 100.0,
                                    "height": 20.0,
                                    "depth": 20.0
                                }
                            }
                        },
                        {
                            "tool": "create_part",
                            "params": {
                                "part_id": "rotor_arm",
                                "name": "Rotor Arm",
                                "material": "steel_structural_aisi1020",
                                "is_fixed": false
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "rotor_arm",
                                "primitive_type": "cylinder",
                                "params": {
                                    "radius": 10.0,
                                    "height": 50.0,
                                    "position": [50.0, 0.0, 25.0]
                                }
                            }
                        }
                    ]
                }
            }
        }),
    )
    .await;
    let batch_json = parse_content(&batch_resp);
    assert_eq!(batch_json["completed_steps"], 4);

    // Get box feature_id on base_bracket for later modification
    let tree_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1612,
            "method": "tools/call",
            "params": {
                "name": "get_feature_tree",
                "arguments": { "part_id": "base_bracket" }
            }
        }),
    )
    .await;
    let box_feat_id = parse_content(&tree_resp)["dag"][0]["id"]
        .as_str()
        .unwrap()
        .to_string();

    // 2. Declare engineering requirements on base_bracket with auto_check: true
    let req_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1613,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": "base_bracket",
                    "auto_check": true,
                    "requirements": [
                        { "id": "req_bbox", "type": "bbox_max", "dims": [120.0, 30.0, 30.0] },
                        { "id": "req_mass", "type": "mass_max", "kg": 0.25 },
                        { "id": "req_mesh", "type": "mesh_valid" },
                        { "id": "req_fos", "type": "min_safety_factor", "value": 2.0, "fea_case": "tip_load" }
                    ]
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&req_resp)["status"], "requirements_set");

    // 3. Create a revolute joint connecting base_bracket and rotor_arm, and set a motor
    let joint_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1614,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_type": "revolute",
                    "part_a": "base_bracket",
                    "part_b": "rotor_arm",
                    "anchor_a": [50.0, 0.0, 10.0],
                    "anchor_b": [0.0, 0.0, -25.0],
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;
    let joint_id = parse_content(&joint_resp)["joint_id"]
        .as_str()
        .unwrap()
        .to_string();

    let motor_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1615,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": 5.0,
                    "max_force": 25.0
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&motor_resp)["status"], "motor_active");

    // 4. Run FEA analysis on base_bracket
    let fea_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1616,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": "base_bracket",
                    "fea_case": "tip_load",
                    "mesh_density": "coarse",
                    "fixed": [{ "face": "left" }],
                    "loads": [{ "face": "right", "force": [0.0, -200.0, 0.0] }]
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&fea_resp)["verdict"], "PASS");

    // 5. Call get_scene_summary and verify all fields and compact text for the 2-part scene
    let sum_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1617,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    let summary = parse_content(&sum_resp);

    assert_eq!(summary["length_unit"], "mm");
    assert_eq!(summary["units"]["length"], "mm");
    assert_eq!(summary["parts_count"], 2);
    assert_eq!(summary["joints_count"], 1);

    let parts = summary["parts"].as_array().unwrap();
    assert_eq!(parts.len(), 2);
    assert_eq!(parts[0]["part_id"], "base_bracket");
    assert_eq!(parts[0]["name"], "Base Bracket");
    assert_eq!(parts[0]["is_fixed"], true);
    assert_eq!(parts[0]["mesh_valid"], true);
    assert_eq!(parts[0]["mesh_status"], "PASS");
    assert!((parts[0]["dimensions"][0].as_f64().unwrap() - 100.0).abs() < 1e-4);
    assert!((parts[0]["volume"].as_f64().unwrap() - 40_000.0).abs() < 1.0);
    assert!(parts[0]["mass_kg"].as_f64().unwrap() > 0.10);
    assert_eq!(parts[0]["last_fea"]["verdict"], "PASS");
    assert_eq!(parts[0]["last_fea"]["stale"], false);
    assert_eq!(parts[0]["last_fea"]["status"], "FRESH");
    assert!(parts[0]["last_fea"]["factor_of_safety"].as_f64().unwrap() > 2.0);

    assert_eq!(parts[1]["part_id"], "rotor_arm");
    assert_eq!(parts[1]["name"], "Rotor Arm");
    assert_eq!(parts[1]["is_fixed"], false);
    assert_eq!(parts[1]["mesh_valid"], true);
    assert!(parts[1]["last_fea"].is_null());

    let joints = summary["joints"].as_array().unwrap();
    assert_eq!(joints.len(), 1);
    assert_eq!(joints[0]["joint_id"], joint_id);
    assert_eq!(joints[0]["joint_type"], "revolute");
    assert_eq!(joints[0]["part_a"], "base_bracket");
    assert_eq!(joints[0]["part_b"], "rotor_arm");
    assert_eq!(joints[0]["has_motor"], true);
    assert_eq!(joints[0]["motor"]["target_velocity"], 5.0);

    assert_eq!(summary["requirements"]["status"], "PASS");
    assert_eq!(summary["requirements"]["auto_check"], true);
    assert_eq!(summary["requirements"]["total"], 4);
    assert_eq!(summary["requirements"]["passed"], 4);
    assert_eq!(summary["requirements"]["failed"], 0);
    assert_eq!(summary["requirements"]["stale"], 0);

    let text = summary["summary_text"].as_str().unwrap();
    assert!(text.contains("base_bracket"));
    assert!(text.contains("rotor_arm"));
    assert!(text.contains("FEA(verdict=PASS"));
    assert!(text.contains("status=FRESH"));
    assert!(text.contains(&joint_id));
    assert!(text.contains("Requirements (4, auto_check=true, status=PASS"));

    // 6. Modify base_bracket geometry -> bumps revision -> verify get_scene_summary reports FEA as STALE
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1618,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": "base_bracket",
                    "feature_id": box_feat_id,
                    "params": {
                        "width": 110.0,
                        "height": 20.0,
                        "depth": 20.0
                    }
                }
            }
        }),
    )
    .await;

    let sum_after_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1619,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": { "length_unit": "m" }
            }
        }),
    )
    .await;
    let sum_after = parse_content(&sum_after_resp);
    assert_eq!(sum_after["length_unit"], "m");
    let p0_after = &sum_after["parts"][0];
    assert!((p0_after["dimensions"][0].as_f64().unwrap() - 0.110).abs() < 1e-6);
    assert_eq!(p0_after["last_fea"]["stale"], true);
    assert_eq!(p0_after["last_fea"]["status"], "STALE");
    assert_eq!(sum_after["requirements"]["status"], "STALE");
    assert_eq!(sum_after["requirements"]["stale"], 1);
    assert!(sum_after["summary_text"]
        .as_str()
        .unwrap()
        .contains("status=STALE"));
}

#[tokio::test]
async fn test_mcp_p2_t11_set_joint_motor_numeric_validation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("content[0].text must be a string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 1. Create a part with cylinder geometry and a revolute joint to ground
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1701,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Drive Shaft",
                    "part_id": "drive_shaft",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1702,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "drive_shaft",
                    "primitive_type": "cylinder",
                    "params": { "radius": 12.0, "height": 40.0 }
                }
            }
        }),
    )
    .await;

    let joint_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1703,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_type": "revolute",
                    "part_a": "ground",
                    "part_b": "drive_shaft",
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;
    let joint_id = parse_content(&joint_resp)["joint_id"]
        .as_str()
        .unwrap()
        .to_string();

    // 2. Negative max_force (-10.0) -> must return structured INVALID_ARGUMENT on param 'max_force'
    let neg_force_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1704,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": 10.0,
                    "max_force": -10.0
                }
            }
        }),
    )
    .await;
    let neg_err_str = assert_tool_error(&neg_force_resp);
    let neg_err_json: Value = serde_json::from_str(neg_err_str).unwrap();
    assert_eq!(neg_err_json["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(neg_err_json["error"]["param"], "max_force");
    assert!(neg_err_json["error"]["message"]
        .as_str()
        .unwrap()
        .contains("non-negative"));

    // 3. Astronomical / overflowing target_velocity (1e100 > 1e30 safe f64 DAE limit) -> INVALID_ARGUMENT on 'target_velocity'
    let inf_vel_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1705,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": 1.0e100,
                    "max_force": 50.0
                }
            }
        }),
    )
    .await;
    let inf_vel_str = assert_tool_error(&inf_vel_resp);
    let inf_vel_json: Value = serde_json::from_str(inf_vel_str).unwrap();
    assert_eq!(inf_vel_json["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(inf_vel_json["error"]["param"], "target_velocity");
    assert!(inf_vel_json["error"]["message"]
        .as_str()
        .unwrap()
        .contains("finite"));

    // 4. Astronomical / overflowing max_force (1e100 > 1e30 safe f64 DAE limit) -> INVALID_ARGUMENT on 'max_force'
    let inf_force_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1706,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": 10.0,
                    "max_force": 1.0e100
                }
            }
        }),
    )
    .await;
    let inf_force_str = assert_tool_error(&inf_force_resp);
    let inf_force_json: Value = serde_json::from_str(inf_force_str).unwrap();
    assert_eq!(inf_force_json["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(inf_force_json["error"]["param"], "max_force");
    assert!(inf_force_json["error"]["message"]
        .as_str()
        .unwrap()
        .contains("finite"));

    // 5. Non-numeric string "NaN" for target_velocity and max_force -> INVALID_ARGUMENT
    let nan_vel_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1707,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": "NaN",
                    "max_force": 50.0
                }
            }
        }),
    )
    .await;
    let nan_vel_str = assert_tool_error(&nan_vel_resp);
    let nan_vel_json: Value = serde_json::from_str(nan_vel_str).unwrap();
    assert_eq!(nan_vel_json["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(nan_vel_json["error"]["param"], "target_velocity");

    // 6. Valid boundary values: max_force = 0.0 and negative target_velocity = -8.0 -> succeeds
    let valid_zero_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1708,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": joint_id,
                    "target_velocity": -8.0,
                    "max_force": 0.0
                }
            }
        }),
    )
    .await;
    assert_ne!(valid_zero_resp["result"]["isError"], json!(true));
    assert_eq!(parse_content(&valid_zero_resp)["status"], "motor_active");
}

#[tokio::test]
async fn test_mcp_p2_t12_batch_physics_rollback_and_fixed_part_preservation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("content[0].text must be a string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 1. Create a fixed base part (`is_fixed: true`) and a movable cutter/weight part (`is_fixed: false`)
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1801,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Fixed Anchor Block",
                    "part_id": "fixed_anchor",
                    "material": "steel_structural_aisi1020",
                    "is_fixed": true
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1802,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "fixed_anchor",
                    "primitive_type": "box",
                    "params": { "width": 80.0, "height": 40.0, "depth": 40.0 }
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1803,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Cutter & Dynamic Weight",
                    "part_id": "dyn_weight",
                    "material": "aluminum_6061_t6",
                    "is_fixed": false
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1804,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "dyn_weight",
                    "primitive_type": "box",
                    "params": { "width": 20.0, "height": 20.0, "depth": 20.0, "position": [10.0, 0.0, 0.0] }
                }
            }
        }),
    )
    .await;

    // 2. Apply boolean_difference, boolean_union, boolean_intersection, transform_part, and optimize_feature_tree
    //    on `fixed_anchor` (`is_fixed: true`) and verify it stays fixed in `physics_world`.
    for (req_id, tool_name, args) in [
        (
            1805,
            "boolean_difference",
            json!({ "target_part_id": "fixed_anchor", "tool_part_id": "dyn_weight" }),
        ),
        (
            1806,
            "boolean_union",
            json!({ "target_part_id": "fixed_anchor", "tool_part_id": "dyn_weight" }),
        ),
        (
            1807,
            "boolean_intersection",
            json!({ "target_part_id": "fixed_anchor", "tool_part_id": "dyn_weight" }),
        ),
        (
            1808,
            "transform_part",
            json!({ "part_id": "fixed_anchor", "translation": [0.0, 10.0, 0.0] }),
        ),
        (
            1809,
            "optimize_feature_tree",
            json!({ "part_id": "fixed_anchor", "apply": true }),
        ),
    ] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {
                    "name": tool_name,
                    "arguments": args
                }
            }),
        )
        .await;
        assert_ne!(
            resp["result"]["isError"],
            json!(true),
            "{tool_name} failed unexpectedly: {resp}"
        );
        let guard = state.read();
        assert!(
            guard.physics_world.has_part("fixed_anchor"),
            "{tool_name} must register 'fixed_anchor' in physics_world"
        );
        assert!(
            !guard.physics_world.is_part_dynamic("fixed_anchor").unwrap(),
            "{tool_name} must preserve !part.is_fixed (is_dynamic == false) for fixed_anchor"
        );
    }

    // 3. Create a revolute joint before running a failing `batch_cad_operations`
    let joint_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1810,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_type": "revolute",
                    "part_a": "fixed_anchor",
                    "part_b": "dyn_weight",
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(joint_resp["result"]["isError"], json!(true));
    let saved_joint_id = parse_content(&joint_resp)["joint_id"]
        .as_str()
        .unwrap()
        .to_string();

    // 4. Execute `batch_cad_operations` that modifies `physics_world` (deletes `dyn_weight`, creates
    //    `batch_temp` + joint) and then fails on the last step -> verify `physics_world` is rolled back!
    let batch_fail_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1811,
            "method": "tools/call",
            "params": {
                "name": "batch_cad_operations",
                "arguments": {
                    "operations": [
                        {
                            "tool": "delete_part",
                            "params": { "part_id": "dyn_weight" }
                        },
                        {
                            "tool": "create_part",
                            "params": {
                                "name": "Batch Temp Part",
                                "part_id": "batch_temp",
                                "material": "aluminum_6061_t6"
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "batch_temp",
                                "primitive_type": "cylinder",
                                "params": { "radius": 8.0, "height": 20.0 }
                            }
                        },
                        {
                            "tool": "create_joint",
                            "params": {
                                "joint_type": "revolute",
                                "part_a": "ground",
                                "part_b": "batch_temp",
                                "axis": [0.0, 0.0, 1.0]
                            }
                        },
                        {
                            "tool": "delete_part",
                            "params": { "part_id": "missing_part_causes_rollback" }
                        }
                    ]
                }
            }
        }),
    )
    .await;
    let _ = assert_tool_error(&batch_fail_resp);

    // Check `get_scene_summary` and `physics_world`: `dyn_weight` and `saved_joint_id` must still exist,
    // and `batch_temp` must not exist in either `parts` or `physics_world`.
    {
        let guard = state.read();
        assert!(guard.parts.contains_key("dyn_weight"));
        assert!(!guard.parts.contains_key("batch_temp"));
        assert!(guard.physics_world.has_part("dyn_weight"));
        assert!(!guard.physics_world.has_part("batch_temp"));
        assert_eq!(guard.physics_world.joints().len(), 1);
        assert!(guard.physics_world.joints().contains_key(&saved_joint_id));
    }

    // 5. Run physics simulation and verify `fixed_anchor` stays completely stationary under gravity
    let sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1812,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.25,
                    "step_size_ms": 16.6667
                }
            }
        }),
    )
    .await;
    assert_ne!(sim_resp["result"]["isError"], json!(true));
    let sim_json = parse_content(&sim_resp);
    let fixed_samples = sim_json["trajectory_summary"]["fixed_anchor"]["samples"]
        .as_array()
        .expect("fixed_anchor trajectory samples");
    let first_pos = &fixed_samples.first().unwrap()["position"];
    let last_pos = &fixed_samples.last().unwrap()["position"];
    for axis in 0..3 {
        let delta = (last_pos[axis].as_f64().unwrap() - first_pos[axis].as_f64().unwrap()).abs();
        assert!(
            delta < 1e-9,
            "Fixed part 'fixed_anchor' must not move under gravity (axis {axis} delta = {delta})"
        );
    }
}

#[tokio::test]
async fn test_mcp_p2_t13_custom_joint_id_through_hole_and_aliases() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("Expected content[0].text string");
        serde_json::from_str(text).expect("Expected valid JSON in content[0].text")
    };

    // 1. Create part with material alias 'steel_4140' and add polygon_prism with 'outer_radius' + 'chamfer_radius'
    let cp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1901,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "M10 Hex Nut",
                    "part_id": "nut_p2_t13",
                    "material": "steel_4140"
                }
            }
        }),
    )
    .await;
    assert_ne!(cp_resp["result"]["isError"], json!(true));

    let prism_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1902,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "nut_p2_t13",
                    "primitive_type": "polygon_prism",
                    "params": {
                        "sides": 6,
                        "outer_radius": 9.8,
                        "height": 8.0,
                        "chamfer_radius": 0.8
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(prism_resp["result"]["isError"], json!(true));

    // 2. Cut through-hole from z = 0 with 'through': true (no 'depth')
    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1903,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": "nut_p2_t13",
                    "position": [0.0, 0.0, 0.0],
                    "normal": [0.0, 0.0, -1.0],
                    "radius": 4.25,
                    "through": true
                }
            }
        }),
    )
    .await;
    assert_ne!(hole_resp["result"]["isError"], json!(true));

    let val_nut_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1904,
            "method": "tools/call",
            "params": {
                "name": "validate_mesh",
                "arguments": {
                    "part_id": "nut_p2_t13",
                    "expected_genus": 1
                }
            }
        }),
    )
    .await;
    assert_ne!(val_nut_resp["result"]["isError"], json!(true));
    let val_nut = parse_content(&val_nut_resp);
    assert_eq!(val_nut["status"], "PASS");
    assert_eq!(val_nut["topology"]["is_watertight"], true);
    assert_eq!(val_nut["topology"]["genus"].as_f64().unwrap().round() as i32, 1);

    // 3. Create annular bushing via revolve with 2-point profile + inner_radius and 'brass_c36000' alias
    let cp_bushing = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1905,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Annular Bushing",
                    "part_id": "bushing_p2_t13",
                    "material": "brass_c36000"
                }
            }
        }),
    )
    .await;
    assert_ne!(cp_bushing["result"]["isError"], json!(true));

    let rev_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1906,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "bushing_p2_t13",
                    "primitive_type": "revolve",
                    "params": {
                        "profile": [[35.0, -40.0], [35.0, 40.0]],
                        "inner_radius": 15.0,
                        "angle_deg": 360.0
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(rev_resp["result"]["isError"], json!(true));

    let val_bushing_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1907,
            "method": "tools/call",
            "params": {
                "name": "validate_mesh",
                "arguments": {
                    "part_id": "bushing_p2_t13",
                    "expected_genus": 1
                }
            }
        }),
    )
    .await;
    assert_ne!(val_bushing_resp["result"]["isError"], json!(true));
    let val_bushing = parse_content(&val_bushing_resp);
    assert_eq!(val_bushing["status"], "PASS");
    assert_eq!(val_bushing["topology"]["genus"].as_f64().unwrap().round() as i32, 1);

    // 4. Create joint with custom 'joint_id' and actuate it via set_joint_motor
    let j_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1908,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_bushing_drive",
                    "joint_type": "revolute",
                    "part_a": "ground",
                    "part_b": "bushing_p2_t13",
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(j_resp["result"]["isError"], json!(true));
    let j_json = parse_content(&j_resp);
    assert_eq!(j_json["joint_id"], "j_bushing_drive");

    let motor_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1909,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": "j_bushing_drive",
                    "target_velocity": std::f64::consts::TAU,
                    "max_force": 200.0
                }
            }
        }),
    )
    .await;
    assert_ne!(motor_resp["result"]["isError"], json!(true));
    let motor_json = parse_content(&motor_resp);
    assert_eq!(motor_json["status"], "motor_active");
}

#[tokio::test]
async fn test_mcp_p2_t15_small_wheel_rim_and_prismatic_motor_and_revolute_limits() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Small wheel_rim (rim_diameter = 100 mm = 0.10 m < 0.14 m) must not panic and must pass validate_mesh
    let p_wheel = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1950,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "rc_wheel_100mm",
                    "name": "RC Wheel 100mm",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    assert_ne!(p_wheel["result"]["isError"], json!(true));

    let add_wheel = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1951,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "rc_wheel_100mm",
                    "primitive_type": "wheel_rim",
                    "params": {
                        "rim_diameter": 100.0,
                        "rim_width": 45.0,
                        "bolt_holes_count": 5,
                        "spokes_count": 5
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(add_wheel["result"]["isError"], json!(true));
    let wheel_json = parse_content(&add_wheel);
    assert!(
        wheel_json["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w.as_str().unwrap_or("").contains("WHEEL_RIM_SCALE")),
        "Expected WHEEL_RIM_SCALE warning on 100 mm wheel rim"
    );

    let val_wheel = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1952,
            "method": "tools/call",
            "params": {
                "name": "validate_mesh",
                "arguments": {
                    "part_id": "rc_wheel_100mm",
                    "expected_genus": 11
                }
            }
        }),
    )
    .await;
    assert_ne!(val_wheel["result"]["isError"], json!(true));
    let val_wheel_json = parse_content(&val_wheel);
    assert_eq!(val_wheel_json["status"], "PASS");

    // 2. Prismatic joint + set_joint_motor + step_simulation + revolute limits validation
    for (id, pid, is_fixed, pos_z) in [
        (1953, "rail_base", true, 0.0),
        (1954, "slider_block", false, 50.0),
    ] {
        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": id,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": pid,
                        "name": pid,
                        "material": "structural_steel",
                        "is_fixed": is_fixed
                    }
                }
            }),
        )
        .await;
        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": id + 10,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "box",
                        "params": {
                            "width": 40.0,
                            "height": 40.0,
                            "depth": 40.0,
                            "position": [0.0, 0.0, pos_z]
                        }
                    }
                }
            }),
        )
        .await;
    }

    // Malformed limits (wrong length) must return INVALID_ARGUMENT
    let bad_limits = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1955,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_type": "revolute",
                    "part_a": "rail_base",
                    "part_b": "slider_block",
                    "limits": [-45.0]
                }
            }
        }),
    )
    .await;
    let bad_limits_err: Value = serde_json::from_str(assert_tool_error(&bad_limits)).unwrap();
    assert_eq!(bad_limits_err["error"]["code"], "INVALID_ARGUMENT");

    // Valid prismatic joint with limits [-500, 500] mm
    let pris_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1956,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_linear_actuator",
                    "joint_type": "prismatic",
                    "part_a": "rail_base",
                    "part_b": "slider_block",
                    "anchor_a": [0.0, 0.0, 50.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [1.0, 0.0, 0.0],
                    "limits": [-500.0, 500.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(pris_resp["result"]["isError"], json!(true));

    let motor_pris = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1957,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": "j_linear_actuator",
                    "target_velocity": 200.0,
                    "max_force": 500.0
                }
            }
        }),
    )
    .await;
    assert_ne!(motor_pris["result"]["isError"], json!(true));

    let sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1958,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.5,
                    "step_size_ms": 10.0
                }
            }
        }),
    )
    .await;
    assert_ne!(sim_resp["result"]["isError"], json!(true));
    let sim_json = parse_content(&sim_resp);
    let slider_samples = sim_json["trajectory_summary"]["slider_block"]["samples"]
        .as_array()
        .unwrap();
    let final_x = slider_samples.last().unwrap()["position"][0]
        .as_f64()
        .unwrap();
    assert!(
        final_x > 50.0,
        "Expected slider_block to translate > 50 mm along +X under prismatic motor, got {final_x} mm"
    );

    // Also verify revolute joint with degree limits [-45, 45]
    let rev_lim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 1959,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_rev_limited",
                    "joint_type": "revolute",
                    "part_a": "rail_base",
                    "part_b": "rc_wheel_100mm",
                    "axis": [0.0, 0.0, 1.0],
                    "limits": [-45.0, 45.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(rev_lim_resp["result"]["isError"], json!(true));
}

#[tokio::test]
async fn test_mcp_p2_t16_fea_strict_fixed_faces_and_applied_forces_validation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();


    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2001,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "CantileverBeam",
                    "material": "steel_1045"
                }
            }
        }),
    )
    .await;
    assert_ne!(create_resp["result"]["isError"], json!(true));
    let part_id = parse_content(&create_resp)["part_id"]
        .as_str()
        .unwrap()
        .to_string();

    let add_prim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2002,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": &part_id,
                    "primitive_type": "box",
                    "params": {"width": 100.0, "height": 20.0, "depth": 20.0}
                }
            }
        }),
    )
    .await;
    assert_ne!(add_prim_resp["result"]["isError"], json!(true));


    // 1. Typo in fixed_faces ("min_z ") must return FACE_NOT_FOUND
    let bad_fixed = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2002,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fixed_faces": ["min_z "],
                    "applied_forces": [{"position": [50.0, 0.0, 0.0], "force_vector": [0.0, -500.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let bad_fixed_err: Value = serde_json::from_str(assert_tool_error(&bad_fixed)).unwrap();
    assert_eq!(bad_fixed_err["error"]["code"], "FACE_NOT_FOUND");

    // 2. Empty fixed_faces ([]) must return FEA_UNCONSTRAINED
    let empty_fixed = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2003,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fixed_faces": [],
                    "applied_forces": [{"position": [50.0, 0.0, 0.0], "force_vector": [0.0, -500.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let empty_fixed_err: Value = serde_json::from_str(assert_tool_error(&empty_fixed)).unwrap();
    assert_eq!(empty_fixed_err["error"]["code"], "FEA_UNCONSTRAINED");
    assert_eq!(empty_fixed_err["error"]["param"], "fixed_faces");

    // 3. Empty applied_forces ([]) must return FEA_NO_LOADS
    let empty_forces = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2004,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fixed_faces": ["min_x"],
                    "applied_forces": []
                }
            }
        }),
    )
    .await;
    let empty_forces_err: Value = serde_json::from_str(assert_tool_error(&empty_forces)).unwrap();
    assert_eq!(empty_forces_err["error"]["code"], "FEA_NO_LOADS");
    assert_eq!(empty_forces_err["error"]["param"], "applied_forces");

    // 4. applied_forces entry missing force / force_vector must return FEA_NO_LOADS
    let missing_force = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2005,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fixed_faces": ["min_x"],
                    "applied_forces": [{"position": [50.0, 0.0, 0.0], "wrong_key": [0.0, -500.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let missing_force_err: Value = serde_json::from_str(assert_tool_error(&missing_force)).unwrap();
    assert_eq!(missing_force_err["error"]["code"], "FEA_NO_LOADS");

    // 5. applied_forces entry with 2-element position must return INVALID_ARGUMENT
    let bad_pos = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2006,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fixed_faces": ["min_x"],
                    "applied_forces": [{"position": [50.0, 0.0], "force_vector": [0.0, -500.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    let bad_pos_err: Value = serde_json::from_str(assert_tool_error(&bad_pos)).unwrap();
    assert_eq!(bad_pos_err["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(bad_pos_err["error"]["param"], "position");


    // 6. Valid fixed_faces + applied_forces with face_id string name ("max_x") succeeds
    let valid_fea = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2007,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": part_id,
                    "fixed_faces": ["min_x"],
                    "applied_forces": [{"face_id": "max_x", "force": [0.0, -500.0, 0.0]}]
                }
            }
        }),
    )
    .await;
    assert_ne!(valid_fea["result"]["isError"], json!(true));
    let fea_json = parse_content(&valid_fea);
    assert!(
        fea_json["max_von_mises_mpa"].as_f64().unwrap() > 0.0,
        "Expected positive von Mises stress for valid cantilever load"
    );
}

#[tokio::test]
async fn test_mcp_p2_t17_joint_motor_transactionality_and_gear_motor_rejection() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create two parts with cylinder geometry
    for (idx, p_id) in [(2101, "shaft_a"), (2102, "shaft_b")] {
        let c_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": idx,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": p_id,
                        "name": p_id,
                        "material": "steel_1045"
                    }
                }
            }),
        )
        .await;
        assert_ne!(c_resp["result"]["isError"], json!(true));

        let p_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": idx + 10,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": p_id,
                        "primitive_type": "cylinder",
                        "params": { "radius": 15.0, "height": 40.0 }
                    }
                }
            }),
        )
        .await;
        assert_ne!(p_resp["result"]["isError"], json!(true));
    }

    // 2. Create spherical, fixed, and gear joints and attempt set_joint_motor on each
    for (idx, j_id, j_type) in [
        (2120, "j_sph_1", "spherical"),
        (2121, "j_fix_1", "fixed"),
        (2122, "j_gear_1", "gear"),
    ] {
        let j_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": idx,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": {
                        "joint_id": j_id,
                        "joint_type": j_type,
                        "part_a": "shaft_a",
                        "part_b": "shaft_b",
                        "ratio": 0.5
                    }
                }
            }),
        )
        .await;
        assert_ne!(j_resp["result"]["isError"], json!(true));

        let m_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": idx + 10,
                "method": "tools/call",
                "params": {
                    "name": "set_joint_motor",
                    "arguments": {
                        "joint_id": j_id,
                        "target_velocity": 8.0,
                        "max_force": 40.0
                    }
                }
            }),
        )
        .await;
        let err_env = parse_error_envelope(&m_resp);
        assert_eq!(err_env.error.code, "INVALID_JOINT_CONFIGURATION");
        assert_eq!(err_env.error.param.as_deref(), Some("joint_id"));
    }

    // 3. Verify get_scene_summary shows has_motor == false for all 3 joints
    let sum_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2140,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    let sum_json = parse_content(&sum_resp);
    let joints = sum_json["joints"].as_array().unwrap();
    assert_eq!(joints.len(), 3);
    for j in joints {
        assert_eq!(
            j["has_motor"], false,
            "Failed set_joint_motor must not leave has_motor=true on {}",
            j["joint_id"]
        );
        assert!(j["motor"].is_null());
    }

    // 4. Verify save_project and load_project roundtrip succeeds cleanly
    let temp_dir = std::env::temp_dir().join(format!("mcpcad_contract_p2t17_{}", uuid::Uuid::new_v4()));
    let proj_path = temp_dir.join("scene.json");
    let proj_path_str = proj_path.to_str().unwrap();

    let save_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2141,
            "method": "tools/call",
            "params": {
                "name": "save_project",
                "arguments": { "path": proj_path_str }
            }
        }),
    )
    .await;
    assert_ne!(save_resp["result"]["isError"], json!(true));

    let load_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2142,
            "method": "tools/call",
            "params": {
                "name": "load_project",
                "arguments": { "path": proj_path_str }
            }
        }),
    )
    .await;
    assert_ne!(
        load_resp["result"]["isError"],
        json!(true),
        "load_project must succeed after failed set_joint_motor calls"
    );
    assert_eq!(parse_content(&load_resp)["joints_count"], 3);

    // 5. Verify that a hand-crafted project file with a motor on a Gear joint is rejected by load_project
    //    and leaves the existing session state untouched
    let mut raw_proj: Value =
        serde_json::from_str(&std::fs::read_to_string(&proj_path).unwrap()).unwrap();
    for j in raw_proj["joints"].as_array_mut().unwrap() {
        if j["id"] == "j_gear_1" {
            j["motor"] = json!({
                "target_velocity": 5.0,
                "max_force": 20.0
            });
        }
    }
    let bad_gear_path = temp_dir.join("bad_gear_motor.json");
    std::fs::write(&bad_gear_path, serde_json::to_string_pretty(&raw_proj).unwrap()).unwrap();

    let bad_load_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2143,
            "method": "tools/call",
            "params": {
                "name": "load_project",
                "arguments": { "path": bad_gear_path.to_str().unwrap() }
            }
        }),
    )
    .await;
    let bad_load_err = parse_error_envelope(&bad_load_resp);
    assert_eq!(bad_load_err.error.code, "INVALID_JOINT_CONFIGURATION");
    assert_eq!(bad_load_err.error.param.as_deref(), Some("joint_id"));

    let _ = std::fs::remove_dir_all(temp_dir);
}

#[tokio::test]
async fn test_mcp_p2_t18_preserve_joints_on_csg_transform_and_update_collider_on_feature_edits() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create parts: drive_wheel, follower_wheel, and csg_tool
    for (req_id, p_id) in [
        (2201, "drive_wheel"),
        (2202, "follower_wheel"),
        (2203, "csg_tool"),
    ] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": p_id,
                        "name": p_id,
                        "material": "steel_1045"
                    }
                }
            }),
        )
        .await;
        assert_ne!(resp["result"]["isError"], json!(true));
    }

    let fw_prim = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2204,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "follower_wheel",
                    "primitive_type": "cylinder",
                    "params": { "radius": 20.0, "height": 30.0 }
                }
            }
        }),
    )
    .await;
    assert_ne!(fw_prim["result"]["isError"], json!(true));
    let fw_feat_id = parse_content(&fw_prim)["feature_id"]
        .as_str()
        .unwrap()
        .to_string();

    for (req_id, p_id, r, h) in [(2205, "drive_wheel", 30.0, 30.0), (2206, "csg_tool", 10.0, 40.0)]
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": p_id,
                        "primitive_type": "cylinder",
                        "params": { "radius": r, "height": h }
                    }
                }
            }),
        )
        .await;
        assert_ne!(resp["result"]["isError"], json!(true));
    }

    // 2. Create revolute joint (with active motor) and gear joint BEFORE modifying geometry
    let j1 = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2210,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_drive_rev",
                    "joint_type": "revolute",
                    "part_a": "ground",
                    "part_b": "drive_wheel",
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(j1["result"]["isError"], json!(true));

    let m1 = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2211,
            "method": "tools/call",
            "params": {
                "name": "set_joint_motor",
                "arguments": {
                    "joint_id": "j_drive_rev",
                    "target_velocity": 8.0,
                    "max_force": 500.0
                }
            }
        }),
    )
    .await;
    assert_ne!(m1["result"]["isError"], json!(true));

    let j2 = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2212,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_couple",
                    "joint_type": "gear",
                    "part_a": "drive_wheel",
                    "part_b": "follower_wheel",
                    "ratio": 0.5
                }
            }
        }),
    )
    .await;
    assert_ne!(j2["result"]["isError"], json!(true));

    // 3. Apply CSG operations, transform_part, and optimize_feature_tree to drive_wheel
    for (req_id, tool_name, args) in [
        (
            2220,
            "boolean_difference",
            json!({ "target_part_id": "drive_wheel", "tool_part_id": "csg_tool" }),
        ),
        (
            2221,
            "boolean_union",
            json!({ "target_part_id": "drive_wheel", "tool_part_id": "csg_tool" }),
        ),
        (
            2222,
            "transform_part",
            json!({ "part_id": "drive_wheel", "translation": [0.0, 0.0, 5.0] }),
        ),
        (
            2223,
            "optimize_feature_tree",
            json!({ "part_id": "drive_wheel", "apply": true }),
        ),
    ] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {
                    "name": tool_name,
                    "arguments": args
                }
            }),
        )
        .await;
        assert_ne!(
            resp["result"]["isError"],
            json!(true),
            "{tool_name} failed: {resp}"
        );
    }

    // 4. Apply modify_feature, add_feature_primitive, cut_hole, and tessellate_part to follower_wheel
    let mod_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2230,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": "follower_wheel",
                    "feature_id": fw_feat_id,
                    "params": { "radius": 45.0, "height": 30.0 }
                }
            }
        }),
    )
    .await;
    assert_ne!(mod_resp["result"]["isError"], json!(true));

    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2231,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": "follower_wheel",
                    "position": [0.0, 0.0, 0.0],
                    "normal": [0.0, 0.0, 1.0],
                    "radius": 8.0,
                    "through": true
                }
            }
        }),
    )
    .await;
    assert_ne!(hole_resp["result"]["isError"], json!(true));

    let tess_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2232,
            "method": "tools/call",
            "params": {
                "name": "tessellate_part",
                "arguments": {
                    "part_id": "follower_wheel",
                    "quality": "fine"
                }
            }
        }),
    )
    .await;
    assert_ne!(tess_resp["result"]["isError"], json!(true));

    // Verify collider AABB for follower_wheel in physics_world was updated to R=45 mm (span 0.09 m)
    {
        let guard = state.read();
        let (f_min, f_max) = guard
            .physics_world
            .part_collider_aabb("follower_wheel")
            .unwrap();
        assert!(
            (f_max[0] - f_min[0] - 0.09).abs() < 0.005,
            "follower_wheel collider X span must be ~0.09 m after modify_feature, got [{}, {}]",
            f_min[0],
            f_max[0]
        );
        assert_eq!(guard.physics_world.joints().len(), 2);
    }

    // 5. Verify get_scene_summary still lists both joints with j_drive_rev motor active
    let sum_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2240,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    let sum_json = parse_content(&sum_resp);
    assert_eq!(sum_json["joints_count"], 2);

    // 6. Run physics simulation and verify both drive_wheel and follower_wheel rotate via the preserved joints
    let sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2241,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.2,
                    "step_size_ms": 10.0
                }
            }
        }),
    )
    .await;
    assert_ne!(sim_resp["result"]["isError"], json!(true));
    let sim_json = parse_content(&sim_resp);
    assert!(sim_json["peak_joint_forces"]["j_drive_rev"].is_number());
    let drive_samples = sim_json["trajectory_summary"]["drive_wheel"]["samples"]
        .as_array()
        .unwrap();
    let follower_samples = sim_json["trajectory_summary"]["follower_wheel"]["samples"]
        .as_array()
        .unwrap();
    let drive_wz = drive_samples.last().unwrap()["angular_velocity"][2]
        .as_f64()
        .unwrap();
    let follower_wz = follower_samples.last().unwrap()["angular_velocity"][2]
        .as_f64()
        .unwrap();
    assert!(
        drive_wz.abs() > 1.0,
        "drive_wheel should rotate via preserved revolute motor, got wz={drive_wz}"
    );
    assert!(
        (follower_wz + 0.5 * drive_wz).abs() < 0.2,
        "follower_wheel wz ({follower_wz}) should equal -0.5 * drive_wheel wz ({drive_wz}) via preserved gear constraint"
    );
}

#[tokio::test]
async fn test_mcp_p2_t19_modify_feature_transactional_rollback_and_helical_groove_start_z() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list schema for `cut_helical_groove` does not require `start_z`
    let list_tools_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2300,
            "method": "tools/list",
            "params": {}
        }),
    )
    .await;
    let tools = list_tools_resp["result"]["tools"].as_array().unwrap();
    let groove_tool = tools
        .iter()
        .find(|t| t["name"] == "cut_helical_groove")
        .expect("cut_helical_groove tool must exist");
    let req_fields = groove_tool["inputSchema"]["required"].as_array().unwrap();
    assert!(
        !req_fields.contains(&json!("start_z")),
        "cut_helical_groove inputSchema.required must not include 'start_z': {req_fields:?}"
    );

    // 2. Run T08 M10x1.5 hex nut workflow in SI meters (`set_units` = "m") WITHOUT passing `start_z`
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2301,
            "method": "tools/call",
            "params": {
                "name": "set_units",
                "arguments": { "length_unit": "m" }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2302,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "nut_m10",
                    "name": "M10x1.5 Hex Nut",
                    "material": "steel_4140"
                }
            }
        }),
    )
    .await;

    let prism_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2303,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "nut_m10",
                    "primitive_type": "polygon_prism",
                    "params": {
                        "sides": 6,
                        "outer_radius": 0.0098,
                        "height": 0.008,
                        "chamfer_radius": 0.0008
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(prism_resp["result"]["isError"], json!(true));
    let prism_feat_id = parse_content(&prism_resp)["feature_id"]
        .as_str()
        .unwrap()
        .to_string();

    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2304,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": "nut_m10",
                    "position": [0.0, 0.0, 0.0],
                    "normal": [0.0, 0.0, -1.0],
                    "radius": 0.00425,
                    "through": true
                }
            }
        }),
    )
    .await;
    assert_ne!(hole_resp["result"]["isError"], json!(true));

    let groove_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2305,
            "method": "tools/call",
            "params": {
                "name": "cut_helical_groove",
                "arguments": {
                    "part_id": "nut_m10",
                    "helix_radius": 0.005,
                    "groove_radius": 0.00075,
                    "pitch": 0.0015,
                    "height": 0.008,
                    "starts": 1,
                    "profile_type": "metric_60"
                }
            }
        }),
    )
    .await;
    assert_ne!(
        groove_resp["result"]["isError"],
        json!(true),
        "cut_helical_groove failed: {groove_resp}"
    );
    let groove_json = parse_content(&groove_resp);
    let start_z = groove_json["start_z"].as_f64().unwrap();
    assert!(
        (start_z - (-0.004)).abs() < 1e-6,
        "Expected auto-aligned start_z == -0.004 m, got {start_z}"
    );

    // 3. Snapshot mesh volume and feature tree before attempting invalid modify_feature calls
    let val_before = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2306,
                "method": "tools/call",
                "params": {
                    "name": "validate_mesh",
                    "arguments": { "part_id": "nut_m10" }
                }
            }),
        )
        .await,
    );
    let vol_before = val_before["volume_m3"].as_f64().unwrap();
    assert!(vol_before > 0.0);
    let tree_before = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2307,
                "method": "tools/call",
                "params": {
                    "name": "get_feature_tree",
                    "arguments": { "part_id": "nut_m10" }
                }
            }),
        )
        .await,
    );

    // 4. Attempt invalid modify_feature (negative height) -> must return isError: true and roll back
    let bad_mod_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2308,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": "nut_m10",
                    "feature_id": prism_feat_id,
                    "params": {
                        "height": -0.01
                    }
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_mod_resp["result"]["isError"], json!(true));

    // 5. Verify mesh volume and feature tree are completely unchanged after rollback
    let val_after = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2309,
                "method": "tools/call",
                "params": {
                    "name": "validate_mesh",
                    "arguments": { "part_id": "nut_m10" }
                }
            }),
        )
        .await,
    );
    let vol_after = val_after["volume_m3"].as_f64().unwrap();
    assert!((vol_after - vol_before).abs() < 1e-12);

    let tree_after = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2310,
                "method": "tools/call",
                "params": {
                    "name": "get_feature_tree",
                    "arguments": { "part_id": "nut_m10" }
                }
            }),
        )
        .await,
    );
    assert_eq!(tree_after["dag"], tree_before["dag"]);
}

/// P2-T21: `modify_feature` on `AddWheelRim` forwards `wheel_rim_diameter_m` to `check_scale_sanity`
/// (`WHEEL_RIM_SCALE` warning when `rim_diameter < 150 mm`), and `get_scene_summary` outputs joint
/// `limits` (in `deg` for `revolute` and in active `length_unit` for `prismatic`), `limits_unit`,
/// `axis`, and `ratio` in both JSON `joints` and `summary_text`.
#[tokio::test]
async fn test_mcp_p2_t21_modify_feature_wheel_rim_scale_warning_and_scene_summary_limits() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create wheel rim part (400 mm diameter -> no WHEEL_RIM_SCALE warning)
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2401,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "rim_a",
                    "name": "Wheel Rim A",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;

    let add_rim = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2402,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "rim_a",
                        "primitive_type": "wheel_rim",
                        "rim_diameter": 400.0,
                        "rim_width": 200.0,
                        "hub_diameter": 120.0,
                        "spokes": 5
                    }
                }
            }),
        )
        .await,
    );
    let rim_feat_id = add_rim["feature_id"].as_str().unwrap().to_string();
    assert!(
        !add_rim["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w.as_str().is_some_and(|s| s.contains("WHEEL_RIM_SCALE")))
    );

    // 2. Modify wheel rim diameter down to 120 mm (< 150 mm) -> must trigger WHEEL_RIM_SCALE
    let mod_rim = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2403,
                "method": "tools/call",
                "params": {
                    "name": "modify_feature",
                    "arguments": {
                        "part_id": "rim_a",
                        "feature_id": rim_feat_id,
                        "parameters": {
                            "rim_diameter": 120.0,
                            "rim_width": 60.0,
                            "hub_diameter": 40.0
                        }
                    }
                }
            }),
        )
        .await,
    );
    let warnings = mod_rim["warnings"].as_array().unwrap();
    assert!(
        warnings
            .iter()
            .any(|w| w.as_str().is_some_and(|s| s.contains("WHEEL_RIM_SCALE"))),
        "Expected WHEEL_RIM_SCALE warning when modifying rim_diameter to 120 mm, got: {warnings:?}"
    );

    // 3. Create second part and attach Revolute + Prismatic joints with limits
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2404,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "hub_b",
                    "name": "Hub Carrier B",
                    "material": "steel_4140",
                    "is_fixed": true
                }
            }
        }),
    )
    .await;
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2405,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "hub_b",
                    "primitive_type": "box",
                    "width": 100.0,
                    "height": 100.0,
                    "depth": 100.0
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2406,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_rev",
                    "part_a": "hub_b",
                    "part_b": "rim_a",
                    "joint_type": "revolute",
                    "anchor_a": [0.0, 0.0, 50.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [0.0, 0.0, 1.0],
                    "limits": [-30.0, 60.0]
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2407,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_prism",
                    "part_a": "hub_b",
                    "part_b": "rim_a",
                    "joint_type": "prismatic",
                    "anchor_a": [10.0, 0.0, 0.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [1.0, 0.0, 0.0],
                    "limits": [-15.0, 45.0]
                }
            }
        }),
    )
    .await;

    // 4. Inspect get_scene_summary in mm (default) and m (per-call override)
    let summary_mm = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2408,
                "method": "tools/call",
                "params": {
                    "name": "get_scene_summary",
                    "arguments": {}
                }
            }),
        )
        .await,
    );
    let joints_mm = summary_mm["joints"].as_array().unwrap();
    let j_rev_mm = joints_mm.iter().find(|j| j["joint_id"] == "j_rev").unwrap();
    assert_eq!(j_rev_mm["limits_unit"], "deg");
    let rev_lim = j_rev_mm["limits"].as_array().unwrap();
    assert!((rev_lim[0].as_f64().unwrap() - (-30.0)).abs() < 1e-6);
    assert!((rev_lim[1].as_f64().unwrap() - 60.0).abs() < 1e-6);

    let j_prism_mm = joints_mm
        .iter()
        .find(|j| j["joint_id"] == "j_prism")
        .unwrap();
    assert_eq!(j_prism_mm["limits_unit"], "mm");
    let prism_lim_mm = j_prism_mm["limits"].as_array().unwrap();
    assert!((prism_lim_mm[0].as_f64().unwrap() - (-15.0)).abs() < 1e-6);
    assert!((prism_lim_mm[1].as_f64().unwrap() - 45.0).abs() < 1e-6);

    let text_mm = summary_mm["summary_text"].as_str().unwrap();
    assert!(
        text_mm.contains("limits=[-30.00, 60.00] deg"),
        "summary_text in mm should include revolute limits in deg, got:\n{text_mm}"
    );
    assert!(
        text_mm.contains("limits=[-15.00, 45.00] mm"),
        "summary_text in mm should include prismatic limits in mm, got:\n{text_mm}"
    );

    let summary_m = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2409,
                "method": "tools/call",
                "params": {
                    "name": "get_scene_summary",
                    "arguments": { "length_unit": "m" }
                }
            }),
        )
        .await,
    );
    let joints_m = summary_m["joints"].as_array().unwrap();
    let j_prism_m = joints_m
        .iter()
        .find(|j| j["joint_id"] == "j_prism")
        .unwrap();
    assert_eq!(j_prism_m["limits_unit"], "m");
    let prism_lim_m = j_prism_m["limits"].as_array().unwrap();
    assert!((prism_lim_m[0].as_f64().unwrap() - (-0.015)).abs() < 1e-8);
    assert!((prism_lim_m[1].as_f64().unwrap() - 0.045).abs() < 1e-8);
    let text_m = summary_m["summary_text"].as_str().unwrap();
    assert!(
        text_m.contains("limits=[-0.0150, 0.0450] m"),
        "summary_text in m should include prismatic limits in m, got:\n{text_m}"
    );
}

#[tokio::test]
async fn test_mcp_p2_t22_gear_joint_and_simulation_step_validation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create two test parts
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2501,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Gear Driver",
                    "part_id": "g_driver",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2502,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "g_driver",
                    "primitive_type": "cylinder",
                    "params": { "radius": 25.0, "height": 10.0 }
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2503,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Gear Driven",
                    "part_id": "g_driven",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2504,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "g_driven",
                    "primitive_type": "cylinder",
                    "params": { "radius": 50.0, "height": 10.0 }
                }
            }
        }),
    )
    .await;

    // 2. Validate gear ratio == 0.0 returns INVALID_ARGUMENT with param "ratio"
    let resp_zero_ratio = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2505,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_bad_ratio",
                    "joint_type": "gear",
                    "part_a": "g_driver",
                    "part_b": "g_driven",
                    "ratio": 0.0
                }
            }
        }),
    )
    .await;
    let err_ratio = parse_error_envelope(&resp_zero_ratio);
    assert_eq!(err_ratio.error.code, "INVALID_ARGUMENT");
    assert_eq!(err_ratio.error.param.as_deref(), Some("ratio"));

    // 3. Validate teeth_a <= 0 returns INVALID_ARGUMENT with param "teeth_a"
    let resp_teeth_a = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2506,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_bad_teeth_a",
                    "joint_type": "gear",
                    "part_a": "g_driver",
                    "part_b": "g_driven",
                    "teeth_a": 0,
                    "teeth_b": 40
                }
            }
        }),
    )
    .await;
    let err_teeth_a = parse_error_envelope(&resp_teeth_a);
    assert_eq!(err_teeth_a.error.code, "INVALID_ARGUMENT");
    assert_eq!(err_teeth_a.error.param.as_deref(), Some("teeth_a"));

    // 4. Validate teeth_b <= 0 returns INVALID_ARGUMENT with param "teeth_b"
    let resp_teeth_b = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2507,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_bad_teeth_b",
                    "joint_type": "gear",
                    "part_a": "g_driver",
                    "part_b": "g_driven",
                    "teeth_a": 20,
                    "teeth_b": -5
                }
            }
        }),
    )
    .await;
    let err_teeth_b = parse_error_envelope(&resp_teeth_b);
    assert_eq!(err_teeth_b.error.code, "INVALID_ARGUMENT");
    assert_eq!(err_teeth_b.error.param.as_deref(), Some("teeth_b"));

    // 5. Validate zero vector axis_a returns INVALID_ARGUMENT with param "axis_a"
    let resp_axis_a = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2508,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_bad_axis_a",
                    "joint_type": "gear",
                    "part_a": "g_driver",
                    "part_b": "g_driven",
                    "ratio": 2.0,
                    "axis_a": [0.0, 0.0, 0.0]
                }
            }
        }),
    )
    .await;
    let err_axis_a = parse_error_envelope(&resp_axis_a);
    assert_eq!(err_axis_a.error.code, "INVALID_ARGUMENT");
    assert_eq!(err_axis_a.error.param.as_deref(), Some("axis_a"));

    // 6. Validate zero vector axis_b returns INVALID_ARGUMENT with param "axis_b"
    let resp_axis_b = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2509,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_bad_axis_b",
                    "joint_type": "gear",
                    "part_a": "g_driver",
                    "part_b": "g_driven",
                    "ratio": 2.0,
                    "axis_b": [0.0, 0.0, 0.0]
                }
            }
        }),
    )
    .await;
    let err_axis_b = parse_error_envelope(&resp_axis_b);
    assert_eq!(err_axis_b.error.code, "INVALID_ARGUMENT");
    assert_eq!(err_axis_b.error.param.as_deref(), Some("axis_b"));

    // 7. Valid gear joint creation with teeth_a and teeth_b
    let resp_valid_gear = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2510,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_valid",
                    "joint_type": "gear",
                    "part_a": "g_driver",
                    "part_b": "g_driven",
                    "teeth_a": 20,
                    "teeth_b": 40
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_valid_gear["result"]["isError"], json!(true));
    let valid_joint_json = parse_content(&resp_valid_gear);
    assert_eq!(valid_joint_json["joint_id"], "j_gear_valid");

    // 8. Validate step_size_ms <= 0 in run_physics_simulation
    let resp_sim_bad_step = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2511,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.1,
                    "step_size_ms": 0.0
                }
            }
        }),
    )
    .await;
    let err_sim_step = parse_error_envelope(&resp_sim_bad_step);
    assert_eq!(err_sim_step.error.code, "INVALID_ARGUMENT");
    assert_eq!(err_sim_step.error.param.as_deref(), Some("step_size_ms"));

    // 9. Valid simulation with valid step_size_ms
    let resp_sim_ok = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2512,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.05,
                    "step_size_ms": 10.0
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_sim_ok["result"]["isError"], json!(true));
    let sim_ok_json = parse_content(&resp_sim_ok);
    assert!(sim_ok_json["steps_simulated"].as_u64().unwrap() > 0);
}

#[tokio::test]
async fn test_mcp_p2_t23_reserved_ids_and_ground_normalization() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Rejection of create_part with reserved IDs (case-insensitive)
    for res_id in &["ground", "world", "GROUND", "World"] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2601,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": res_id,
                        "name": "My Anchor",
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await;
        let err = parse_error_envelope(&resp);
        assert_eq!(err.error.code, "INVALID_ARGUMENT");
        assert_eq!(err.error.param.as_deref(), Some("part_id"));
        assert!(err.error.hint.as_deref().unwrap().contains("reserved static anchors"));
    }

    // 2. Rejection of delete_part with reserved IDs
    for res_id in &["ground", "world", "GROUND", "World"] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2602,
                "method": "tools/call",
                "params": {
                    "name": "delete_part",
                    "arguments": {
                        "part_id": res_id
                    }
                }
            }),
        )
        .await;
        let err = parse_error_envelope(&resp);
        assert_eq!(err.error.code, "INVALID_ARGUMENT");
        assert_eq!(err.error.param.as_deref(), Some("part_id"));
        assert!(err.error.hint.as_deref().unwrap().contains("cannot be deleted"));
    }

    // 3. Create a valid part and add geometry
    let resp_create = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2603,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "pendulum_arm",
                    "name": "Pendulum Arm",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_create["result"]["isError"], json!(true));

    let resp_geom = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2604,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "pendulum_arm",
                    "primitive_type": "box",
                    "params": {
                        "width": 10.0,
                        "height": 50.0,
                        "depth": 10.0
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_geom["result"]["isError"], json!(true));

    // 4. create_joint with uppercase "GROUND" as part_a
    let resp_joint_ground = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2605,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_revolute_ground",
                    "joint_type": "revolute",
                    "part_a": "GROUND",
                    "part_b": "pendulum_arm",
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_joint_ground["result"]["isError"], json!(true), "Connecting to 'GROUND' must succeed");
    let j_ground_res = parse_content(&resp_joint_ground);
    assert_eq!(j_ground_res["joint_id"], "j_revolute_ground");

    // 5. create_joint with mixed-case "World" as part_b
    let resp_create2 = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2606,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "slider_block",
                    "name": "Slider Block",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_create2["result"]["isError"], json!(true));

    let resp_geom2 = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2607,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "slider_block",
                    "primitive_type": "box",
                    "params": {
                        "width": 20.0,
                        "height": 20.0,
                        "depth": 20.0
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_geom2["result"]["isError"], json!(true));

    let resp_joint_world = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2608,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_prismatic_world",
                    "joint_type": "prismatic",
                    "part_a": "slider_block",
                    "part_b": "World",
                    "axis": [1.0, 0.0, 0.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(resp_joint_world["result"]["isError"], json!(true), "Connecting to 'World' must succeed");
    let j_world_res = parse_content(&resp_joint_world);
    assert_eq!(j_world_res["joint_id"], "j_prismatic_world");

    // 6. Verify get_scene_summary shows normalized joints and correct joint limits/types
    let resp_summary = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2609,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_ne!(resp_summary["result"]["isError"], json!(true));
    let summary_json = parse_content(&resp_summary);
    let joints_arr = summary_json["joints"].as_array().unwrap();
    assert_eq!(joints_arr.len(), 2);
    let j0 = joints_arr.iter().find(|j| j["joint_id"] == "j_revolute_ground").unwrap();
    assert_eq!(j0["part_a"], "ground");
    let j1 = joints_arr.iter().find(|j| j["joint_id"] == "j_prismatic_world").unwrap();
    assert_eq!(j1["part_b"], "world");
}

#[tokio::test]
async fn test_mcp_p2_t24_export_stl_and_tessellate_part_do_not_stale_fea() {
    let state = EngineState::new().unwrap().into_shared();

    // 1. Create part and add a cylinder feature (evaluated at default "medium" tessellation -> revision = 1)
    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2701,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "name": "Load Pin",
                    "material": "steel_4140"
                }
            }
        }),
    )
    .await;
    assert_ne!(create_resp["result"]["isError"], json!(true));

    let add_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2702,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "primitive_type": "cylinder",
                    "params": {
                        "radius": 15.0,
                        "height": 80.0
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(add_resp["result"]["isError"], json!(true));
    let add_json = parse_content(&add_resp);
    let feat_id = add_json["feature_id"].as_str().unwrap().to_string();
    assert_eq!(add_json["revision"], 1);

    // 2. Declare min_safety_factor requirement with auto_check: true
    let req_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2703,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": "pin_p2t24",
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
                }
            }
        }),
    )
    .await;
    assert_ne!(req_resp["result"]["isError"], json!(true));

    // 3. Run FEA analysis -> records fea_revision = 1
    let fea_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2704,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "mesh_density": "coarse",
                    "fixed": [{"face": "cap_bottom"}],
                    "loads": [{"face": "cap_top", "force": [0.0, 0.0, 500.0]}]
                }
            }
        }),
    )
    .await;
    assert_ne!(fea_resp["result"]["isError"], json!(true));
    let fea_json = parse_content(&fea_resp);
    assert_eq!(fea_json["part_revision"], 1);

    // 4. Export STL (default quality = "fine", which re-tessellates the cached "medium" mesh)
    //    and call tessellate_part ("coarse", then "fine").
    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p2t24_contract_{}", uuid::Uuid::new_v4().simple()));
    let stl_path = tmp_dir.join("pin_p2t24.stl");
    let stl_path_str = stl_path.to_str().unwrap().to_string();

    let exp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2705,
            "method": "tools/call",
            "params": {
                "name": "export_stl",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "filepath": stl_path_str
                }
            }
        }),
    )
    .await;
    assert_ne!(exp_resp["result"]["isError"], json!(true));
    let exp_json = parse_content(&exp_resp);
    assert_eq!(exp_json["quality_applied"], "fine");
    assert_eq!(exp_json["revision"], 1, "export_stl must not increment part.revision");
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let tess_coarse_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2706,
            "method": "tools/call",
            "params": {
                "name": "tessellate_part",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "quality": "coarse"
                }
            }
        }),
    )
    .await;
    assert_ne!(tess_coarse_resp["result"]["isError"], json!(true));
    assert_eq!(parse_content(&tess_coarse_resp)["revision"], 1);

    let tess_fine_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2707,
            "method": "tools/call",
            "params": {
                "name": "tessellate_part",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "quality": "fine"
                }
            }
        }),
    )
    .await;
    assert_ne!(tess_fine_resp["result"]["isError"], json!(true));
    assert_eq!(parse_content(&tess_fine_resp)["revision"], 1);

    // 5. Verify check_requirements and get_scene_summary STILL report PASS / FRESH (not STALE!)
    let check_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2708,
            "method": "tools/call",
            "params": {
                "name": "check_requirements",
                "arguments": {
                    "part_id": "pin_p2t24"
                }
            }
        }),
    )
    .await;
    assert_ne!(check_resp["result"]["isError"], json!(true));
    let check_json = parse_content(&check_resp);
    assert_eq!(
        check_json["status"], "PASS",
        "min_safety_factor must remain PASS after export_stl and tessellate_part, got: {check_json}"
    );
    assert_eq!(check_json["stale"], 0);
    assert_eq!(check_json["passed"], 2);

    let sum_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2709,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_ne!(sum_resp["result"]["isError"], json!(true));
    let sum_json = parse_content(&sum_resp);
    assert_eq!(sum_json["parts"][0]["revision"], 1);
    assert_eq!(sum_json["parts"][0]["last_fea"]["stale"], false);
    assert_eq!(sum_json["parts"][0]["last_fea"]["status"], "FRESH");
    assert_eq!(sum_json["requirements"]["status"], "PASS");
    assert_eq!(sum_json["requirements"]["stale"], 0);

    // 6. Now modify parametric geometry -> revision increments to 2 and FEA becomes STALE
    let mod_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2710,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": "pin_p2t24",
                    "feature_id": feat_id,
                    "params": {
                        "radius": 18.0,
                        "height": 80.0
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(mod_resp["result"]["isError"], json!(true));
    let mod_json = parse_content(&mod_resp);
    assert_eq!(mod_json["revision"], 2);
    assert_eq!(mod_json["requirements_status"]["status"], "STALE");
    assert_eq!(mod_json["requirements_status"]["stale"], 1);
}

#[tokio::test]
async fn test_mcp_p2_t26_boolean_ops_metadata_and_load_project_joint_details() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create target and tool parts
    for (part_id, width, pos_x) in [("base_p2t26", 20.0, 0.0), ("cutter_p2t26", 10.0, 10.0)] {
        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2801,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": part_id,
                        "name": part_id,
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await;

        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 2802,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": part_id,
                        "primitive_type": "box",
                        "params": {
                            "width": width,
                            "height": 10.0,
                            "depth": 10.0,
                            "position": [pos_x, 0.0, 0.0]
                        }
                    }
                }
            }),
        )
        .await;
    }

    // 2. Call boolean_difference with per-call length_unit="m"
    // base_p2t26 spans [-10..10] x [-5..5] x [-5..5] (2000 mm^3), cutter_p2t26 spans [5..15] x [-5..5] x [-5..5] (1000 mm^3)
    // Overlap is [5..10] x [-5..5] x [-5..5] = 500 mm^3 -> difference is 1500 mm^3 = 1.5e-6 m^3
    let diff_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2803,
            "method": "tools/call",
            "params": {
                "name": "boolean_difference",
                "arguments": {
                    "target_part_id": "base_p2t26",
                    "tool_part_id": "cutter_p2t26",
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(diff_resp["result"]["isError"], json!(true));
    let diff_json = parse_content(&diff_resp);
    assert_eq!(diff_json["part_id"], "base_p2t26");
    assert_eq!(diff_json["target_part_id"], "base_p2t26");
    assert_eq!(diff_json["revision"], 2);
    assert_eq!(diff_json["length_unit"], "m");
    assert_eq!(diff_json["units"]["volume"], "m³");
    assert!(diff_json["vertices_count"].as_u64().unwrap() > 0);
    assert!(diff_json["triangles_count"].as_u64().unwrap() > 0);
    let diff_vol_m3 = diff_json["volume"].as_f64().unwrap();
    assert!((diff_vol_m3 - 1.5e-6).abs() < 1e-7, "Expected 1.5e-6 m^3, got {diff_vol_m3}");
    assert!((diff_json["volume_m3"].as_f64().unwrap() - 1.5e-6).abs() < 1e-7);
    let diff_dims_m = diff_json["bounding_box"]["dimensions"].as_array().unwrap();
    assert!((diff_dims_m[0].as_f64().unwrap() - 0.015).abs() < 1e-4);
    assert!(diff_json["warnings"].as_array().unwrap().is_empty());

    // 3. Call boolean_union in default session unit ("mm") -> [-10..15] x [-5..5] x [-5..5] = 2500 mm^3
    let union_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2804,
            "method": "tools/call",
            "params": {
                "name": "boolean_union",
                "arguments": {
                    "target_part_id": "base_p2t26",
                    "tool_part_id": "cutter_p2t26"
                }
            }
        }),
    )
    .await;
    assert_ne!(union_resp["result"]["isError"], json!(true));
    let union_json = parse_content(&union_resp);
    assert_eq!(union_json["part_id"], "base_p2t26");
    assert_eq!(union_json["target_part_id"], "base_p2t26");
    assert_eq!(union_json["revision"], 3);
    assert_eq!(union_json["length_unit"], "mm");
    assert_eq!(union_json["units"]["volume"], "mm³");
    let union_vol_mm3 = union_json["volume"].as_f64().unwrap();
    assert!((union_vol_mm3 - 2500.0).abs() < 5.0, "Expected 2500 mm^3, got {union_vol_mm3}");
    let union_dims_mm = union_json["bounding_box"]["dimensions"].as_array().unwrap();
    assert!((union_dims_mm[0].as_f64().unwrap() - 25.0).abs() < 0.1);
    assert!(union_json["warnings"].as_array().unwrap().is_empty());

    // 4. Call boolean_intersection -> overlap with cutter_p2t26 is [5..15] x [-5..5] x [-5..5] = 1000 mm^3
    let inter_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2805,
            "method": "tools/call",
            "params": {
                "name": "boolean_intersection",
                "arguments": {
                    "target_part_id": "base_p2t26",
                    "tool_part_id": "cutter_p2t26"
                }
            }
        }),
    )
    .await;
    assert_ne!(inter_resp["result"]["isError"], json!(true));
    let inter_json = parse_content(&inter_resp);
    assert_eq!(inter_json["part_id"], "base_p2t26");
    assert_eq!(inter_json["target_part_id"], "base_p2t26");
    assert_eq!(inter_json["revision"], 4);
    assert_eq!(inter_json["length_unit"], "mm");
    let inter_vol_mm3 = inter_json["volume"].as_f64().unwrap();
    assert!((inter_vol_mm3 - 1000.0).abs() < 5.0, "Expected 1000 mm^3, got {inter_vol_mm3}");
    assert!(inter_json["warnings"].as_array().unwrap().is_empty());

    // 5. Create revolute joint with limits [-30, 60] deg, prismatic joint with limits [-5, 15] mm, and gear joint with ratio -2.0
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2806,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_rev_p2t26",
                    "joint_type": "revolute",
                    "part_a": "ground",
                    "part_b": "base_p2t26",
                    "anchor_a": [0.0, 0.0, 0.0],
                    "anchor_b": [5.0, 0.0, 0.0],
                    "axis": [0.0, 0.0, 1.0],
                    "limits": [-30.0, 60.0]
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2807,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_prism_p2t26",
                    "joint_type": "prismatic",
                    "part_a": "base_p2t26",
                    "part_b": "cutter_p2t26",
                    "anchor_a": [10.0, 0.0, 0.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [1.0, 0.0, 0.0],
                    "limits": [-5.0, 15.0]
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2808,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_p2t26",
                    "joint_type": "gear",
                    "part_a": "base_p2t26",
                    "part_b": "cutter_p2t26",
                    "axis": [0.0, 0.0, 1.0],
                    "ratio": -2.0
                }
            }
        }),
    )
    .await;

    // 6. Save and reload project, then verify load_project returns limits, limits_unit, axis, and ratio
    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p2t26_contract_{}", uuid::Uuid::new_v4()));
    let proj_path = tmp_dir.join("p2_t26_project.json");
    let proj_path_str = proj_path.to_str().unwrap();

    let save_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2809,
            "method": "tools/call",
            "params": {
                "name": "save_project",
                "arguments": {
                    "path": proj_path_str,
                    "project_name": "P2-T26 Contract Test"
                }
            }
        }),
    )
    .await;
    assert_ne!(save_resp["result"]["isError"], json!(true));

    let load_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2810,
            "method": "tools/call",
            "params": {
                "name": "load_project",
                "arguments": {
                    "path": proj_path_str
                }
            }
        }),
    )
    .await;
    let _ = std::fs::remove_dir_all(&tmp_dir);
    assert_ne!(load_resp["result"]["isError"], json!(true));
    let load_json = parse_content(&load_resp);
    let joints = load_json["joints"].as_array().expect("joints array in load_project");
    assert_eq!(joints.len(), 3);

    // Sorted by joint_id: j_gear_p2t26, j_prism_p2t26, j_rev_p2t26
    assert_eq!(joints[0]["joint_id"], "j_gear_p2t26");
    assert_eq!(joints[0]["joint_type"], "gear");
    assert_eq!(joints[0]["axis"], json!([0.0, 0.0, 1.0]));
    assert_eq!(joints[0]["ratio"], -2.0);
    assert!(joints[0]["limits"].is_null());

    assert_eq!(joints[1]["joint_id"], "j_prism_p2t26");
    assert_eq!(joints[1]["joint_type"], "prismatic");
    assert_eq!(joints[1]["axis"], json!([1.0, 0.0, 0.0]));
    assert_eq!(joints[1]["limits_unit"], "mm");
    let prism_lim = joints[1]["limits"].as_array().unwrap();
    assert!((prism_lim[0].as_f64().unwrap() - (-5.0)).abs() < 1e-6);
    assert!((prism_lim[1].as_f64().unwrap() - 15.0).abs() < 1e-6);

    assert_eq!(joints[2]["joint_id"], "j_rev_p2t26");
    assert_eq!(joints[2]["joint_type"], "revolute");
    assert_eq!(joints[2]["axis"], json!([0.0, 0.0, 1.0]));
    assert_eq!(joints[2]["limits_unit"], "deg");
    let rev_lim = joints[2]["limits"].as_array().unwrap();
    assert!((rev_lim[0].as_f64().unwrap() - (-30.0)).abs() < 1e-6);
    assert!((rev_lim[1].as_f64().unwrap() - 60.0).abs() < 1e-6);
}

#[tokio::test]
async fn test_mcp_p2_t27_simulation_metrics_fea_staleness_and_optimize_feature_tree_revision() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("Expected content[0].text string");
        serde_json::from_str(text).expect("Expected valid JSON in content[0].text")
    };

    // 1. Create a part and add a 100 x 20 x 20 mm box (revision = 1)
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2901,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "beam_p2t27",
                    "name": "Beam P2-T27",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2902,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "beam_p2t27",
                    "primitive_type": "box",
                    "params": { "width": 100.0, "height": 20.0, "depth": 20.0 }
                }
            }
        }),
    )
    .await;

    // 2. Declare a min_safety_factor requirement and run FEA analysis
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2903,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": "beam_p2t27",
                    "auto_check": true,
                    "requirements": [
                        { "id": "req_fos", "type": "min_safety_factor", "value": 1.2 }
                    ]
                }
            }
        }),
    )
    .await;

    let fea_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2904,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": "beam_p2t27",
                    "fixed_faces": ["min_x"],
                    "applied_forces": [
                        { "face": "max_x", "force_vector": [0.0, -200.0, 0.0] }
                    ],
                    "mesh_density": "coarse"
                }
            }
        }),
    )
    .await;
    assert_ne!(fea_resp["result"]["isError"], json!(true));

    // 3. Call optimize_feature_tree(apply: true, length_unit: "m") when no rules apply:
    //    must keep revision == 1 and keep FEA fresh (requirements_status.status == "PASS", stale == 0)
    let opt_noop_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2905,
            "method": "tools/call",
            "params": {
                "name": "optimize_feature_tree",
                "arguments": {
                    "part_id": "beam_p2t27",
                    "apply": true,
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(opt_noop_resp["result"]["isError"], json!(true));
    let opt_noop = parse_content(&opt_noop_resp);
    assert!(opt_noop["applied_rules"].as_array().unwrap().is_empty());
    assert_eq!(opt_noop["revision"], 1);
    assert_eq!(opt_noop["length_unit"], "m");
    assert_eq!(opt_noop["units"]["volume"], "m³");
    assert!((opt_noop["volume"].as_f64().unwrap() - 4.0e-5).abs() < 1e-8);
    assert_eq!(opt_noop["requirements_status"]["status"], "PASS");
    assert_eq!(opt_noop["requirements_status"]["stale"], 0);

    // 4. Verify get_simulation_metrics_json with length_unit override ("m") and fresh FEA fields
    let metrics_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2906,
            "method": "tools/call",
            "params": {
                "name": "get_simulation_metrics_json",
                "arguments": {
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(metrics_m_resp["result"]["isError"], json!(true));
    let metrics_m = parse_content(&metrics_m_resp);
    assert_eq!(metrics_m["length_unit"], "m");
    assert_eq!(metrics_m["current_metrics"]["length_unit"], "m");
    let part_m = &metrics_m["current_metrics"]["parts"][0];
    assert!((part_m["bounding_box_dimensions"][0].as_f64().unwrap() - 0.1).abs() < 1e-6);
    assert!((part_m["volume"].as_f64().unwrap() - 4.0e-5).abs() < 1e-8);
    let fea_m = &metrics_m["current_metrics"]["fea_reports"][0];
    assert_eq!(fea_m["part_id"], "beam_p2t27");
    assert_eq!(fea_m["fea_revision"], 1);
    assert_eq!(fea_m["part_revision"], 1);
    assert_eq!(fea_m["stale"], false);
    assert_eq!(fea_m["is_stale"], false);
    assert_eq!(fea_m["status"], "FRESH");

    // 5. Modify geometry (transform_part) -> revision bumps to 2, FEA becomes STALE in get_simulation_metrics_json
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2907,
            "method": "tools/call",
            "params": {
                "name": "transform_part",
                "arguments": {
                    "part_id": "beam_p2t27",
                    "translation": [5.0, 0.0, 0.0]
                }
            }
        }),
    )
    .await;

    let metrics_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 2908,
            "method": "tools/call",
            "params": {
                "name": "get_simulation_metrics_json",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_ne!(metrics_mm_resp["result"]["isError"], json!(true));
    let metrics_mm = parse_content(&metrics_mm_resp);
    assert_eq!(metrics_mm["length_unit"], "mm");
    let fea_mm = &metrics_mm["current_metrics"]["fea_reports"][0];
    assert_eq!(fea_mm["fea_revision"], 1);
    assert_eq!(fea_mm["part_revision"], 2);
    assert_eq!(fea_mm["stale"], true);
    assert_eq!(fea_mm["is_stale"], true);
    assert_eq!(fea_mm["status"], "STALE");
}

#[tokio::test]
async fn test_mcp_p2_t29_list_parts_length_unit_override_and_scene_summary_gear_axes() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("Expected content[0].text string");
        serde_json::from_str(text).expect("Expected valid JSON in content[0].text")
    };

    // 1. Create two gear parts (`gear_pinion` and `gear_wheel`) in default session unit ("mm")
    for (req_id, pid, name, pos_x, r_mm) in [
        (3001, "gear_pinion", "Pinion Gear", 0.0, 20.0),
        (3002, "gear_wheel", "Wheel Gear", 60.0, 40.0),
    ] {
        let cp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": pid,
                        "name": name,
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await;
        assert_ne!(cp["result"]["isError"], json!(true));

        let add = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": req_id + 10,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "cylinder",
                        "params": {
                            "radius": r_mm,
                            "height": 15.0,
                            "position": [pos_x, 0.0, 0.0]
                        }
                    }
                }
            }),
        )
        .await;
        assert_ne!(add["result"]["isError"], json!(true));
    }

    // 2. Call list_parts in default session unit ("mm") and with per-call override ("m")
    let list_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3020,
            "method": "tools/call",
            "params": {
                "name": "list_parts",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_ne!(list_mm_resp["result"]["isError"], json!(true));
    let list_mm = parse_content(&list_mm_resp);
    assert_eq!(list_mm["length_unit"], "mm");
    assert_eq!(list_mm["units"]["length"], "mm");
    assert_eq!(list_mm["units"]["volume"], "mm³");
    assert_eq!(list_mm["parts_count"], 2);
    let parts_mm = list_mm["parts"].as_array().unwrap();
    assert_eq!(parts_mm[0]["part_id"], "gear_pinion");
    assert_eq!(parts_mm[1]["part_id"], "gear_wheel");
    assert!((parts_mm[0]["bounding_box_dimensions"][0].as_f64().unwrap() - 40.0).abs() < 1e-4);
    assert!((parts_mm[1]["bounding_box_dimensions"][0].as_f64().unwrap() - 80.0).abs() < 1e-4);

    let list_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3021,
            "method": "tools/call",
            "params": {
                "name": "list_parts",
                "arguments": { "length_unit": "m" }
            }
        }),
    )
    .await;
    assert_ne!(list_m_resp["result"]["isError"], json!(true));
    let list_m = parse_content(&list_m_resp);
    assert_eq!(list_m["length_unit"], "m");
    assert_eq!(list_m["units"]["length"], "m");
    assert_eq!(list_m["units"]["volume"], "m³");
    assert_eq!(list_m["parts_count"], 2);
    let parts_m = list_m["parts"].as_array().unwrap();
    assert_eq!(parts_m[0]["part_id"], "gear_pinion");
    assert_eq!(parts_m[0]["length_unit"], "m");
    assert!((parts_m[0]["bounding_box_dimensions"][0].as_f64().unwrap() - 0.04).abs() < 1e-6);
    assert!((parts_m[1]["bounding_box_dimensions"][0].as_f64().unwrap() - 0.08).abs() < 1e-6);
    assert!(
        (parts_m[0]["volume"].as_f64().unwrap() - parts_m[0]["volume_m3"].as_f64().unwrap()).abs()
            < 1e-12
    );

    // Invalid length_unit in list_parts must return structured INVALID_ARGUMENT on 'length_unit'
    let list_bad_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3022,
            "method": "tools/call",
            "params": {
                "name": "list_parts",
                "arguments": { "length_unit": "ft" }
            }
        }),
    )
    .await;
    let bad_err: Value = serde_json::from_str(assert_tool_error(&list_bad_resp)).unwrap();
    assert_eq!(bad_err["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(bad_err["error"]["param"], "length_unit");

    // 3. Create a gear joint between gear_pinion and gear_wheel with distinct axis_a and axis_b
    let gear_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3023,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_gear_p2t29",
                    "joint_type": "gear",
                    "part_a": "gear_pinion",
                    "part_b": "gear_wheel",
                    "ratio": -0.5,
                    "axis_a": [0.0, 0.0, 1.0],
                    "axis_b": [0.0, 1.0, 0.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(gear_resp["result"]["isError"], json!(true));

    // 4. Call get_scene_summary and verify gear joint exposes axis, axis_a, axis_b, and ratio
    let sum_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3024,
            "method": "tools/call",
            "params": {
                "name": "get_scene_summary",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_ne!(sum_resp["result"]["isError"], json!(true));
    let sum = parse_content(&sum_resp);
    assert_eq!(sum["joints_count"], 1);
    let gj = &sum["joints"][0];
    assert_eq!(gj["joint_id"], "j_gear_p2t29");
    assert_eq!(gj["joint_type"], "gear");
    assert_eq!(gj["part_a"], "gear_pinion");
    assert_eq!(gj["part_b"], "gear_wheel");
    assert_eq!(gj["axis"], json!([0.0, 0.0, 1.0]));
    assert_eq!(gj["axis_a"], json!([0.0, 0.0, 1.0]));
    assert_eq!(gj["axis_b"], json!([0.0, 1.0, 0.0]));
    assert!((gj["ratio"].as_f64().unwrap() - (-0.5)).abs() < 1e-6);
    assert!(sum["summary_text"]
        .as_str()
        .unwrap()
        .contains("ratio=-0.500, axis_a=[0.00, 0.00, 1.00], axis_b=[0.00, 1.00, 0.00]"));
}

#[tokio::test]
async fn test_mcp_p2_t30_import_stl_contract_and_auto_check_length_unit() {
    let state = EngineState::new()
        .expect("EngineState init")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"].as_str().expect("content[0].text must be string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 1. Create a box part and export it to an STL file
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3030,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Source Export Box",
                    "part_id": "box_src_p2t30",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3031,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "box_src_p2t30",
                    "primitive_type": "box",
                    "params": { "width": 80.0, "height": 40.0, "depth": 20.0 }
                }
            }
        }),
    )
    .await;

    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p2t30_contract_{}", uuid::Uuid::new_v4().simple()));
    let stl_path = tmp_dir.join("contract_box.stl");
    let exp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3032,
            "method": "tools/call",
            "params": {
                "name": "export_stl",
                "arguments": {
                    "part_id": "box_src_p2t30",
                    "file_path": stl_path.to_str().unwrap(),
                    "binary": true
                }
            }
        }),
    )
    .await;
    assert_ne!(exp_resp["result"]["isError"], json!(true));
    assert!(stl_path.exists());

    // 2. Call import_stl via JSON-RPC using `file_path`, `part_id`, `is_fixed: true`
    let imp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3033,
            "method": "tools/call",
            "params": {
                "name": "import_stl",
                "arguments": {
                    "file_path": stl_path.to_str().unwrap(),
                    "part_id": "imported_box_fixed",
                    "name": "Imported Fixed Plate",
                    "material": "aluminum_6061_t6",
                    "is_fixed": true
                }
            }
        }),
    )
    .await;
    assert_ne!(imp_resp["result"]["isError"], json!(true));
    let imp_data = parse_content(&imp_resp);
    assert_eq!(imp_data["part_id"], "imported_box_fixed");
    assert_eq!(imp_data["name"], "Imported Fixed Plate");
    assert_eq!(imp_data["is_fixed"], true);
    assert_eq!(imp_data["status"], "stl_imported");
    assert_eq!(imp_data["revision"], 1);
    assert_eq!(imp_data["triangles_count"], 12);
    assert_eq!(imp_data["vertices_count"], 36);
    assert_eq!(imp_data["length_unit"], "mm");
    assert_eq!(imp_data["units"]["length"], "mm");

    // Check bounding_box.dimensions, volume, volume_m3, mass_kg
    let dims = imp_data["bounding_box"]["dimensions"].as_array().unwrap();
    assert!((dims[0].as_f64().unwrap() - 80.0).abs() < 1e-4);
    assert!((dims[1].as_f64().unwrap() - 40.0).abs() < 1e-4);
    assert!((dims[2].as_f64().unwrap() - 20.0).abs() < 1e-4);
    assert!((imp_data["volume"].as_f64().unwrap() - 64_000.0).abs() < 1.0);
    assert!((imp_data["volume_m3"].as_f64().unwrap() - 6.4e-5).abs() < 1e-9);
    assert!(imp_data["mass_kg"].as_f64().unwrap() > 0.15);

    // 3. Declare requirements on box_src_p2t30 with auto_check: true
    let set_req_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3034,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": "box_src_p2t30",
                    "auto_check": true,
                    "requirements": [
                        { "id": "req_box_max", "type": "bbox_max", "dims": [100.0, 50.0, 30.0] }
                    ]
                }
            }
        }),
    )
    .await;
    assert_ne!(set_req_resp["result"]["isError"], json!(true));

    // 4. Transform box_src_p2t30 with length_unit = "m" override; verify auto-checked requirements report measured in meters
    let xform_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3035,
            "method": "tools/call",
            "params": {
                "name": "transform_part",
                "arguments": {
                    "part_id": "box_src_p2t30",
                    "translation": [0.01, 0.0, 0.0],
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(xform_resp["result"]["isError"], json!(true));
    let xform_data = parse_content(&xform_resp);
    assert_eq!(xform_data["length_unit"], "m");
    assert!(xform_data["requirements_status"].is_object());
    let req0 = &xform_data["requirements_status"]["requirements"][0];
    assert_eq!(req0["id"], "req_box_max");
    assert_eq!(req0["status"], "PASS");
    let meas = req0["measured"].as_array().unwrap();
    // In meters: 0.08, 0.04, 0.02
    assert!((meas[0].as_f64().unwrap() - 0.08).abs() < 1e-6);
    assert!((meas[1].as_f64().unwrap() - 0.04).abs() < 1e-6);
    assert!((meas[2].as_f64().unwrap() - 0.02).abs() < 1e-6);

    // 5. Test duplicate part_id returns PART_ALREADY_EXISTS with param="part_id"
    let dup_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3036,
            "method": "tools/call",
            "params": {
                "name": "import_stl",
                "arguments": {
                    "file_path": stl_path.to_str().unwrap(),
                    "part_id": "imported_box_fixed"
                }
            }
        }),
    )
    .await;
    assert_eq!(dup_resp["result"]["isError"], json!(true));
    let dup_err_str = dup_resp["result"]["content"][0]["text"].as_str().unwrap();
    let dup_err: Value = serde_json::from_str(dup_err_str).unwrap();
    assert_eq!(dup_err["error"]["code"], "PART_ALREADY_EXISTS");
    assert_eq!(dup_err["error"]["param"], "part_id");

    // 6. Test reserved ID "ground" returns INVALID_ARGUMENT with param="part_id"
    let res_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3037,
            "method": "tools/call",
            "params": {
                "name": "import_stl",
                "arguments": {
                    "file_path": stl_path.to_str().unwrap(),
                    "part_id": "world"
                }
            }
        }),
    )
    .await;
    assert_eq!(res_resp["result"]["isError"], json!(true));
    let res_err_str = res_resp["result"]["content"][0]["text"].as_str().unwrap();
    let res_err: Value = serde_json::from_str(res_err_str).unwrap();
    assert_eq!(res_err["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(res_err["error"]["param"], "part_id");

    let _ = std::fs::remove_dir_all(tmp_dir);
}

#[tokio::test]
async fn test_mcp_p2_t32_feature_tree_validate_mesh_and_metrics_gravity_scaling() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("Expected content[0].text string");
        serde_json::from_str(text).expect("Expected valid JSON in content[0].text")
    };

    // 1. Verify schema for get_feature_tree and validate_mesh contains length_unit
    let tools_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3200,
            "method": "tools/list",
            "params": {}
        }),
    )
    .await;
    assert_ne!(tools_resp["result"]["isError"], json!(true));
    let tools = tools_resp["result"]["tools"].as_array().unwrap();

    let tree_tool = tools
        .iter()
        .find(|t| t["name"] == "get_feature_tree")
        .expect("get_feature_tree tool definition not found");
    assert!(
        tree_tool["inputSchema"]["properties"]["length_unit"].is_object(),
        "get_feature_tree inputSchema must have length_unit property"
    );

    let val_tool = tools
        .iter()
        .find(|t| t["name"] == "validate_mesh")
        .expect("validate_mesh tool definition not found");
    assert!(
        val_tool["inputSchema"]["properties"]["length_unit"].is_object(),
        "validate_mesh inputSchema must have length_unit property"
    );

    // 2. Create a test part
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3201,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "bracket_p2t32",
                    "name": "Bracket P2T32",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3202,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "bracket_p2t32",
                    "primitive_type": "box",
                    "params": { "width": 50.0, "height": 30.0, "depth": 20.0 }
                }
            }
        }),
    )
    .await;

    // 3. Test get_feature_tree metadata (part_id, revision, features_count)
    let tree_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3203,
            "method": "tools/call",
            "params": {
                "name": "get_feature_tree",
                "arguments": {
                    "part_id": "bracket_p2t32"
                }
            }
        }),
    )
    .await;
    assert_ne!(tree_resp["result"]["isError"], json!(true));
    let tree_data = parse_content(&tree_resp);
    assert_eq!(tree_data["part_id"], "bracket_p2t32");
    assert_eq!(tree_data["revision"], 1);
    assert_eq!(tree_data["features_count"], 1);
    assert_eq!(tree_data["length_unit"], "mm");

    // 4. Test validate_mesh metadata (part_id, revision, volume, volume_m3)
    let val_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3204,
            "method": "tools/call",
            "params": {
                "name": "validate_mesh",
                "arguments": {
                    "part_id": "bracket_p2t32"
                }
            }
        }),
    )
    .await;
    assert_ne!(val_resp["result"]["isError"], json!(true));
    let val_data = parse_content(&val_resp);
    assert_eq!(val_data["part_id"], "bracket_p2t32");
    assert_eq!(val_data["revision"], 1);
    assert_eq!(val_data["length_unit"], "mm");
    assert_eq!(val_data["status"], "PASS");
    assert!((val_data["volume"].as_f64().unwrap() - 30_000.0).abs() < 1e-3);
    assert!((val_data["volume_m3"].as_f64().unwrap() - 3.0e-5).abs() < 1e-9);

    // 5. Test get_simulation_metrics_json with default mm -> gravity in mm/s² and joints_count
    let metrics_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3205,
            "method": "tools/call",
            "params": {
                "name": "get_simulation_metrics_json",
                "arguments": {}
            }
        }),
    )
    .await;
    assert_ne!(metrics_mm_resp["result"]["isError"], json!(true));
    let metrics_mm = parse_content(&metrics_mm_resp);
    assert_eq!(metrics_mm["length_unit"], "mm");
    assert_eq!(metrics_mm["current_metrics"]["joints_count"], 0);
    assert_eq!(metrics_mm["current_metrics"]["physics"]["joints_count"], 0);
    assert_eq!(
        metrics_mm["current_metrics"]["physics"]["gravity"][2].as_f64().unwrap(),
        -9810.0
    );
    assert_eq!(
        metrics_mm["current_metrics"]["physics"]["gravity_m_s2"][2].as_f64().unwrap(),
        -9.81
    );

    // 6. Test get_simulation_metrics_json with length_unit = "m" -> gravity in m/s²
    let metrics_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3206,
            "method": "tools/call",
            "params": {
                "name": "get_simulation_metrics_json",
                "arguments": {
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(metrics_m_resp["result"]["isError"], json!(true));
    let metrics_m = parse_content(&metrics_m_resp);
    assert_eq!(metrics_m["length_unit"], "m");
    assert_eq!(
        metrics_m["current_metrics"]["physics"]["gravity"][2].as_f64().unwrap(),
        -9.81
    );
    assert_eq!(
        metrics_m["current_metrics"]["physics"]["gravity_m_s2"][2].as_f64().unwrap(),
        -9.81
    );
}

#[tokio::test]
async fn test_mcp_p2_t33_transform_and_csg_on_imported_stl_part() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("Expected content[0].text string");
        serde_json::from_str(text).expect("Expected valid JSON in content[0].text")
    };

    // 1. Create a base box part (60 x 40 x 20 mm) and export to STL
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3301,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "base_for_stl",
                    "name": "Base For STL",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3302,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "base_for_stl",
                    "primitive_type": "box",
                    "params": { "width": 60.0, "height": 40.0, "depth": 20.0 }
                }
            }
        }),
    )
    .await;

    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_contract_p2t33_{}", uuid::Uuid::new_v4()));
    let stl_path = tmp_dir.join("p2t33_contract.stl");

    let exp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3303,
            "method": "tools/call",
            "params": {
                "name": "export_stl",
                "arguments": {
                    "part_id": "base_for_stl",
                    "filepath": stl_path.to_str().unwrap(),
                    "binary": true
                }
            }
        }),
    )
    .await;
    assert_ne!(exp_resp["result"]["isError"], json!(true));

    // 2. Import the STL as `imported_block`
    let imp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3304,
            "method": "tools/call",
            "params": {
                "name": "import_stl",
                "arguments": {
                    "filepath": stl_path.to_str().unwrap(),
                    "part_id": "imported_block",
                    "name": "Imported Block"
                }
            }
        }),
    )
    .await;
    assert_ne!(imp_resp["result"]["isError"], json!(true));
    let imp_data = parse_content(&imp_resp);
    assert_eq!(imp_data["part_id"], "imported_block");
    assert_eq!(imp_data["revision"], 1);
    assert!((imp_data["volume"].as_f64().unwrap() - 48_000.0).abs() < 1e-1);

    // 3. Call transform_part on `imported_block` (must succeed without CAD_EVALUATION_ERROR)
    let tr_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3305,
            "method": "tools/call",
            "params": {
                "name": "transform_part",
                "arguments": {
                    "part_id": "imported_block",
                    "translation": [50.0, -30.0, 10.0],
                    "scale": [1.5, 1.5, 1.5]
                }
            }
        }),
    )
    .await;
    assert_ne!(
        tr_resp["result"]["isError"],
        json!(true),
        "transform_part on imported_block failed: {:?}",
        tr_resp
    );
    let tr_data = parse_content(&tr_resp);
    assert_eq!(tr_data["part_id"], "imported_block");
    assert_eq!(tr_data["status"], "transformed");
    assert_eq!(tr_data["revision"], 2);
    // 48,000 * 1.5^3 = 162,000 mm^3
    assert!((tr_data["volume"].as_f64().unwrap() - 162_000.0).abs() < 1.0);
    let dims = tr_data["bounding_box"]["dimensions"].as_array().unwrap();
    assert!((dims[0].as_f64().unwrap() - 90.0).abs() < 1e-3);
    assert!((dims[1].as_f64().unwrap() - 60.0).abs() < 1e-3);
    assert!((dims[2].as_f64().unwrap() - 30.0).abs() < 1e-3);

    // 4. Cut a hole through the transformed imported STL part to verify subsequent DAG ops work
    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3306,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": "imported_block",
                    "position": [50.0, -30.0, 10.0],
                    "normal": [0.0, 0.0, 1.0],
                    "radius": 5.0,
                    "through": true
                }
            }
        }),
    )
    .await;
    assert_ne!(
        hole_resp["result"]["isError"],
        json!(true),
        "cut_hole on transformed imported_block failed: {:?}",
        hole_resp
    );
    let hole_data = parse_content(&hole_resp);
    assert_eq!(hole_data["revision"], 3);

    // 5. Verify get_feature_tree has 3 nodes (ImportedMesh -> Transform -> CutHole)
    let tree_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3307,
            "method": "tools/call",
            "params": {
                "name": "get_feature_tree",
                "arguments": {
                    "part_id": "imported_block"
                }
            }
        }),
    )
    .await;
    assert_ne!(tree_resp["result"]["isError"], json!(true));
    let tree_data = parse_content(&tree_resp);
    assert_eq!(tree_data["features_count"], 3);
    assert_eq!(tree_data["revision"], 3);

    let _ = std::fs::remove_dir_all(tmp_dir);
}

#[tokio::test]
async fn test_mcp_p2_t34_get_feature_tree_mesh_operands_scaling() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create target box (40 x 40 x 20 mm) and tool cylinder (r=10 mm, h=30 mm)
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3401,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "target_b",
                    "name": "Target Box",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3402,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "target_b",
                    "primitive_type": "box",
                    "params": { "width": 40.0, "height": 40.0, "depth": 20.0 }
                }
            }
        }),
    )
    .await;

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3403,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "tool_c",
                    "name": "Tool Cylinder",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3404,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "tool_c",
                    "primitive_type": "cylinder",
                    "params": { "radius": 10.0, "height": 30.0, "segments": 24 }
                }
            }
        }),
    )
    .await;

    // 2. Perform boolean_difference (adds BooleanDifferenceMesh node)
    let diff_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3405,
            "method": "tools/call",
            "params": {
                "name": "boolean_difference",
                "arguments": {
                    "target_part_id": "target_b",
                    "tool_part_id": "tool_c"
                }
            }
        }),
    )
    .await;
    assert_ne!(diff_resp["result"]["isError"], json!(true));

    // 3. Call get_feature_tree in "mm" and in "m"
    let tree_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3406,
            "method": "tools/call",
            "params": {
                "name": "get_feature_tree",
                "arguments": {
                    "part_id": "target_b",
                    "length_unit": "mm"
                }
            }
        }),
    )
    .await;
    let tree_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3407,
            "method": "tools/call",
            "params": {
                "name": "get_feature_tree",
                "arguments": {
                    "part_id": "target_b",
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    let tree_mm = parse_content(&tree_mm_resp);
    let tree_m = parse_content(&tree_m_resp);

    let tool_mesh_mm = &tree_mm["dag"][1]["op"]["BooleanDifferenceMesh"]["tool_mesh"];
    let tool_mesh_m = &tree_m["dag"][1]["op"]["BooleanDifferenceMesh"]["tool_mesh"];

    let max_z_mm = tool_mesh_mm["vertices"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v["position"][2].as_f64().unwrap())
        .fold(f64::NEG_INFINITY, f64::max);
    let max_z_m = tool_mesh_m["vertices"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v["position"][2].as_f64().unwrap())
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((max_z_mm - 15.0).abs() < 1e-6);
    assert!((max_z_m - 0.015).abs() < 1e-9);

    let faces_mm = tool_mesh_mm["faces"].as_array().unwrap();
    let faces_m = tool_mesh_m["faces"].as_array().unwrap();
    assert!(!faces_mm.is_empty());
    for (f_mm, f_m) in faces_mm.iter().zip(faces_m.iter()) {
        let area_mm = f_mm["area"].as_f64().unwrap();
        let area_m = f_m["area"].as_f64().unwrap();
        assert!((area_mm - area_m * 1e6).abs() < 1e-3);
        if let (Some(r_mm), Some(r_m)) = (f_mm["radius"].as_f64(), f_m["radius"].as_f64()) {
            assert!((r_mm - 10.0).abs() < 1e-6);
            assert!((r_m - 0.01).abs() < 1e-9);
        }
    }
}

#[tokio::test]
async fn test_mcp_p2_t35_feature_mutation_tools_part_id_depth_and_feature_id() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create part
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3501,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "bushing_p2t35",
                    "name": "Bushing P2T35",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    // 2. add_feature_primitive -> verify part_id, primitive_type, feature_id, revision, bounding_box, volume
    let add_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3502,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "bushing_p2t35",
                    "primitive_type": "cylinder",
                    "params": { "radius": 25.0, "height": 50.0, "segments": 32 }
                }
            }
        }),
    )
    .await;
    assert_ne!(add_resp["result"]["isError"], json!(true));
    let add_data = parse_content(&add_resp);
    assert_eq!(add_data["part_id"], "bushing_p2t35");
    assert_eq!(add_data["primitive_type"], "cylinder");
    assert_eq!(add_data["revision"], 1);
    let cyl_feat_id = add_data["feature_id"].as_str().unwrap().to_string();
    assert!((add_data["bounding_box"]["dimensions"][2].as_f64().unwrap() - 50.0).abs() < 1e-6);
    assert!(add_data["volume"].as_f64().unwrap() > 0.0);

    // 3. modify_feature -> verify part_id, feature_id, revision, bounding_box, volume
    let mod_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3503,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": "bushing_p2t35",
                    "feature_id": cyl_feat_id,
                    "params": { "height": 60.0 }
                }
            }
        }),
    )
    .await;
    assert_ne!(mod_resp["result"]["isError"], json!(true));
    let mod_data = parse_content(&mod_resp);
    assert_eq!(mod_data["part_id"], "bushing_p2t35");
    assert_eq!(mod_data["feature_id"], cyl_feat_id);
    assert_eq!(mod_data["revision"], 2);
    assert!((mod_data["bounding_box"]["dimensions"][2].as_f64().unwrap() - 60.0).abs() < 1e-6);

    // 4. cut_hole (through: true) -> verify part_id, depth, depth_m, through, bounding_box, volume
    let hole_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3504,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": "bushing_p2t35",
                    "position": [0.0, 0.0, 30.0],
                    "normal": [0.0, 0.0, -1.0],
                    "radius": 10.0,
                    "through": true
                }
            }
        }),
    )
    .await;
    assert_ne!(hole_resp["result"]["isError"], json!(true));
    let hole_data = parse_content(&hole_resp);
    assert_eq!(hole_data["part_id"], "bushing_p2t35");
    assert_eq!(hole_data["revision"], 3);
    assert_eq!(hole_data["through"], true);
    assert!((hole_data["depth"].as_f64().unwrap() - 60.0).abs() < 1e-6);
    assert!((hole_data["depth_m"].as_f64().unwrap() - 0.06).abs() < 1e-9);
    assert!(hole_data["bounding_box"]["dimensions"].is_array());

    // 5. cut_helical_groove -> verify part_id, feature_id, revision, start_z, bounding_box, volume
    let groove_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3505,
            "method": "tools/call",
            "params": {
                "name": "cut_helical_groove",
                "arguments": {
                    "part_id": "bushing_p2t35",
                    "helix_radius": 25.0,
                    "groove_radius": 1.0,
                    "pitch": 12.0,
                    "height": 30.0
                }
            }
        }),
    )
    .await;
    assert_ne!(groove_resp["result"]["isError"], json!(true));
    let groove_data = parse_content(&groove_resp);
    assert_eq!(groove_data["part_id"], "bushing_p2t35");
    assert!(groove_data["feature_id"].as_str().is_some());
    assert_eq!(groove_data["revision"], 4);
    assert!((groove_data["start_z"].as_f64().unwrap() - (-30.0)).abs() < 1e-6);
    assert!(groove_data["bounding_box"]["dimensions"].is_array());
    assert!(groove_data["volume"].as_f64().unwrap() > 0.0);
}

#[tokio::test]
async fn test_mcp_p2_t36_optimize_feature_tree_dag_scaling_delete_part_id_and_gravity_f64() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a part and add coaxial cylinder + hole features in default "mm"
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3601,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "sleeve_p2t36",
                    "name": "Sleeve P2-T36",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3602,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "sleeve_p2t36",
                    "primitive_type": "cylinder",
                    "params": {
                        "radius": 28.0,
                        "height": 60.0
                    }
                }
            }
        }),
    )
    .await;

    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3603,
            "method": "tools/call",
            "params": {
                "name": "cut_hole",
                "arguments": {
                    "part_id": "sleeve_p2t36",
                    "position": [0.0, 0.0, 30.0],
                    "normal": [0.0, 0.0, -1.0],
                    "radius": 14.0,
                    "depth": 60.0
                }
            }
        }),
    )
    .await;

    // 2. Call optimize_feature_tree with apply: false (default length_unit: "mm")
    let opt_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3604,
            "method": "tools/call",
            "params": {
                "name": "optimize_feature_tree",
                "arguments": {
                    "part_id": "sleeve_p2t36",
                    "apply": false
                }
            }
        }),
    )
    .await;
    assert_ne!(opt_mm_resp["result"]["isError"], json!(true));
    let opt_mm = parse_content(&opt_mm_resp);
    assert_eq!(opt_mm["length_unit"], "mm");
    assert!((opt_mm["logical_plan"]["dag"][0]["op"]["AddCylinder"]["radius"].as_f64().unwrap() - 28.0).abs() < 1e-6);
    assert!((opt_mm["logical_plan"]["dag"][0]["op"]["AddCylinder"]["height"].as_f64().unwrap() - 60.0).abs() < 1e-6);
    assert!((opt_mm["logical_plan"]["dag"][1]["op"]["CutHole"]["radius"].as_f64().unwrap() - 14.0).abs() < 1e-6);
    assert!((opt_mm["logical_plan"]["dag"][1]["op"]["CutHole"]["depth"].as_f64().unwrap() - 60.0).abs() < 1e-6);
    assert!((opt_mm["physical_plan"]["dag"][0]["op"]["AddRevolve"]["profile"][0][0].as_f64().unwrap() - 14.0).abs() < 1e-6);
    assert!((opt_mm["candidate_plans"][0]["dag"][0]["op"]["AddCylinder"]["radius"].as_f64().unwrap() - 28.0).abs() < 1e-6);

    // 3. Call optimize_feature_tree with length_unit: "m" and apply: true
    let opt_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3605,
            "method": "tools/call",
            "params": {
                "name": "optimize_feature_tree",
                "arguments": {
                    "part_id": "sleeve_p2t36",
                    "apply": true,
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(opt_m_resp["result"]["isError"], json!(true));
    let opt_m = parse_content(&opt_m_resp);
    assert_eq!(opt_m["length_unit"], "m");
    assert!((opt_m["logical_plan"]["dag"][0]["op"]["AddCylinder"]["radius"].as_f64().unwrap() - 0.028).abs() < 1e-9);
    assert!((opt_m["physical_plan"]["dag"][0]["op"]["AddRevolve"]["profile"][0][0].as_f64().unwrap() - 0.014).abs() < 1e-9);

    // 4. Verify get_simulation_metrics_json returns exact f64 gravity (-9810.0 in mm/s^2, -9.81 in m/s^2)
    let sim_mm_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3606,
            "method": "tools/call",
            "params": {
                "name": "get_simulation_metrics_json",
                "arguments": {
                    "length_unit": "mm"
                }
            }
        }),
    )
    .await;
    assert_ne!(sim_mm_resp["result"]["isError"], json!(true));
    let sim_mm = parse_content(&sim_mm_resp);
    assert_eq!(sim_mm["current_metrics"]["physics"]["gravity"][2].as_f64().unwrap(), -9810.0);
    assert_eq!(sim_mm["current_metrics"]["physics"]["gravity_m_s2"][2].as_f64().unwrap(), -9.81);

    // 5. Verify delete_part returns status, part_id, and deleted_part_id
    let del_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3607,
            "method": "tools/call",
            "params": {
                "name": "delete_part",
                "arguments": {
                    "part_id": "sleeve_p2t36"
                }
            }
        }),
    )
    .await;
    assert_ne!(del_resp["result"]["isError"], json!(true));
    let del_data = parse_content(&del_resp);
    assert_eq!(del_data["status"], "deleted");
    assert_eq!(del_data["part_id"], "sleeve_p2t36");
    assert_eq!(del_data["deleted_part_id"], "sleeve_p2t36");
}

#[tokio::test]
async fn test_mcp_p3_t6_get_part_load_cases_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a fixed wall (`is_fixed: true`) and a horizontal cantilever beam (`L = 200 mm` along +X)
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3701,
            "method": "tools/call",
            "params": {
                "name": "batch_cad_operations",
                "arguments": {
                    "operations": [
                        {
                            "tool": "create_part",
                            "params": {
                                "part_id": "wall_p3t6",
                                "name": "Fixed Wall",
                                "material": "steel_structural_aisi1020",
                                "is_fixed": true
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "wall_p3t6",
                                "primitive_type": "box",
                                "params": { "width": 20.0, "depth": 60.0, "height": 60.0 },
                                "position": [-20.0, 0.0, 0.0]
                            }
                        },
                        {
                            "tool": "create_part",
                            "params": {
                                "part_id": "beam_p3t6",
                                "name": "Cantilever Beam",
                                "material": "steel_structural_aisi1020"
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "beam_p3t6",
                                "primitive_type": "box",
                                "params": { "width": 200.0, "depth": 20.0, "height": 20.0 },
                                "position": [100.0, 0.0, 0.0]
                            }
                        }
                    ]
                }
            }
        }),
    )
    .await;

    // 2. Calling get_part_load_cases BEFORE run_physics_simulation must return INVALID_ARGUMENT
    let pre_sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3702,
            "method": "tools/call",
            "params": {
                "name": "get_part_load_cases",
                "arguments": { "part_id": "beam_p3t6" }
            }
        }),
    )
    .await;
    assert_eq!(pre_sim_resp["result"]["isError"], json!(true));
    let pre_sim_err = parse_error_envelope(&pre_sim_resp);
    assert_eq!(pre_sim_err.error.code, "INVALID_ARGUMENT");

    // 3. Connect wall_p3t6 and beam_p3t6 with a Fixed joint at [0, 0, 0] mm and run simulation
    let j_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3703,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "weld_root",
                    "joint_type": "fixed",
                    "part_a": "wall_p3t6",
                    "part_b": "beam_p3t6",
                    "anchor_a": [0.0, 0.0, 0.0],
                    "anchor_b": [0.0, 0.0, 0.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(j_resp["result"]["isError"], json!(true));

    let sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3704,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.4,
                    "step_size_ms": 5.0,
                    "gravity": [0.0, -9.81, 0.0]
                }
            }
        }),
    )
    .await;
    assert_ne!(sim_resp["result"]["isError"], json!(true));

    // 4. Query load cases with select="peak_force" (default mm), select="peak_torque", and select=0.25 (m override)
    let lc_force_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3705,
            "method": "tools/call",
            "params": {
                "name": "get_part_load_cases",
                "arguments": {
                    "part_id": "beam_p3t6",
                    "select": "peak_force"
                }
            }
        }),
    )
    .await;
    assert_ne!(lc_force_resp["result"]["isError"], json!(true));
    let lc_force = parse_content(&lc_force_resp);
    assert_eq!(lc_force["part_id"], "beam_p3t6");
    assert_eq!(lc_force["select"], "peak_force");
    assert_eq!(lc_force["length_unit"], "mm");

    let mass_kg = lc_force["mass"].as_f64().unwrap();
    let expected_fy = mass_kg * 9.81;
    let expected_tz = mass_kg * 9.81 * 0.10; // L/2 = 0.10 m

    let j0 = &lc_force["joints"][0];
    assert_eq!(j0["joint_id"], "weld_root");
    assert_eq!(j0["anchor_local"], json!([0.0, 0.0, 0.0]));
    let fy = j0["force"][1].as_f64().unwrap();
    let tz = j0["torque"][2].as_f64().unwrap();
    assert!(
        ((fy - expected_fy).abs() / expected_fy) < 0.01,
        "Expected Fy ≈ {expected_fy} N, got {fy} N"
    );
    assert!(
        ((tz - expected_tz).abs() / expected_tz) < 0.01,
        "Expected Tz ≈ {expected_tz} N*m, got {tz} N*m"
    );
    assert!(
        (lc_force["inertia"]["center_of_mass_local"][0].as_f64().unwrap() - 100.0).abs() < 1e-3,
        "Expected center_of_mass_local.x ≈ 100 mm in 'mm' mode, got {:?}",
        lc_force["inertia"]["center_of_mass_local"]
    );
    assert!(lc_force["equilibrium_residual_force_norm"].as_f64().unwrap() < 0.02 * expected_fy);

    // 5. Query at specific timestamp select=0.25 with length_unit="m" and verify Newton's 3rd law with wall_p3t6
    let lc_time_m_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3706,
            "method": "tools/call",
            "params": {
                "name": "get_part_load_cases",
                "arguments": {
                    "part_id": "beam_p3t6",
                    "select": 0.25,
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(lc_time_m_resp["result"]["isError"], json!(true));
    let lc_time_m = parse_content(&lc_time_m_resp);
    assert_eq!(lc_time_m["length_unit"], "m");
    assert!(
        (lc_time_m["inertia"]["center_of_mass_local"][0].as_f64().unwrap() - 0.10).abs() < 1e-5,
        "Expected center_of_mass_local.x ≈ 0.10 m in 'm' mode"
    );

    let lc_wall_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3707,
            "method": "tools/call",
            "params": {
                "name": "get_part_load_cases",
                "arguments": {
                    "part_id": "wall_p3t6",
                    "select": 0.25,
                    "length_unit": "m"
                }
            }
        }),
    )
    .await;
    assert_ne!(lc_wall_resp["result"]["isError"], json!(true));
    let lc_wall = parse_content(&lc_wall_resp);
    let fy_beam = lc_time_m["joints"][0]["force"][1].as_f64().unwrap();
    let fy_wall = lc_wall["joints"][0]["force"][1].as_f64().unwrap();
    let tz_beam = lc_time_m["joints"][0]["torque"][2].as_f64().unwrap();
    let tz_wall = lc_wall["joints"][0]["torque"][2].as_f64().unwrap();
    assert!((fy_beam + fy_wall).abs() < 1e-6, "Newton 3rd law force: {fy_beam} vs {fy_wall}");
    assert!((tz_beam + tz_wall).abs() < 1e-6, "Newton 3rd law torque: {tz_beam} vs {tz_wall}");

    // 6. Error checks: unknown part -> PART_NOT_FOUND; invalid select -> INVALID_ARGUMENT with param="select"
    let nf_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3708,
            "method": "tools/call",
            "params": {
                "name": "get_part_load_cases",
                "arguments": { "part_id": "missing_part" }
            }
        }),
    )
    .await;
    assert_eq!(nf_resp["result"]["isError"], json!(true));
    assert_eq!(parse_error_envelope(&nf_resp).error.code, "PART_NOT_FOUND");

    let bad_sel_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3709,
            "method": "tools/call",
            "params": {
                "name": "get_part_load_cases",
                "arguments": {
                    "part_id": "beam_p3t6",
                    "select": "invalid_selector"
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_sel_resp["result"]["isError"], json!(true));
    let bad_sel_err = parse_error_envelope(&bad_sel_resp);
    assert_eq!(bad_sel_err.error.code, "INVALID_ARGUMENT");
    assert_eq!(bad_sel_err.error.param.as_deref(), Some("select"));
}

#[tokio::test]
async fn test_mcp_p3_t7_run_fea_from_simulation_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Calling run_fea_from_simulation before run_physics_simulation must return INVALID_ARGUMENT
    let no_sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3801,
            "method": "tools/call",
            "params": {
                "name": "run_fea_from_simulation",
                "arguments": { "part_id": "beam_p3t7" }
            }
        }),
    )
    .await;
    assert_eq!(no_sim_resp["result"]["isError"], json!(true));
    assert_eq!(parse_error_envelope(&no_sim_resp).error.code, "INVALID_ARGUMENT");

    // 2. Build P3-T6(a) cantilever beam scene:
    //    L = 200 mm (0.20 m), b = h = 20 mm (0.02 m), steel_structural_aisi1020
    //    (rho = 7850 kg/m^3, E = 205 GPa, nu = 0.30, yield = 350 MPa),
    //    fixed joint 'weld_root' at x = 0 mm to fixed support wall.
    let batch_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3802,
            "method": "tools/call",
            "params": {
                "name": "batch_cad_operations",
                "arguments": {
                    "operations": [
                        {
                            "tool": "create_part",
                            "params": {
                                "part_id": "wall_p3t7",
                                "name": "Support Wall",
                                "material": "steel_structural_aisi1020",
                                "is_fixed": true
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "wall_p3t7",
                                "primitive_type": "box",
                                "params": {
                                    "width": 20.0,
                                    "depth": 40.0,
                                    "height": 40.0,
                                    "position": [-30.0, 0.0, 0.0]
                                }
                            }
                        },
                        {
                            "tool": "create_part",
                            "params": {
                                "part_id": "beam_p3t7",
                                "name": "Cantilever Beam P3T7",
                                "material": "steel_structural_aisi1020"
                            }
                        },
                        {
                            "tool": "add_feature_primitive",
                            "params": {
                                "part_id": "beam_p3t7",
                                "primitive_type": "box",
                                "params": {
                                    "width": 200.0,
                                    "depth": 20.0,
                                    "height": 20.0,
                                    "position": [100.0, 0.0, 0.0]
                                }
                            }
                        },
                        {
                            "tool": "create_joint",
                            "params": {
                                "joint_id": "weld_root",
                                "joint_type": "fixed",
                                "part_a": "wall_p3t7",
                                "part_b": "beam_p3t7",
                                "anchor_a": [0.0, 0.0, 0.0],
                                "anchor_b": [0.0, 0.0, 0.0]
                            }
                        }
                    ]
                }
            }
        }),
    )
    .await;
    assert_ne!(batch_resp["result"]["isError"], json!(true));

    // Set requirement linked to run_fea_from_simulation case
    let req_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3803,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": "beam_p3t7",
                    "auto_check": true,
                    "requirements": [
                        {
                            "id": "req_sim_fos",
                            "type": "min_safety_factor",
                            "value": 100.0,
                            "fea_case": "sim_gravity_root"
                        }
                    ]
                }
            }
        }),
    )
    .await;
    assert_ne!(req_resp["result"]["isError"], json!(true));

    // 3. Run physics simulation (0.4 s, dt = 2 ms)
    let sim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3804,
            "method": "tools/call",
            "params": {
                "name": "run_physics_simulation",
                "arguments": {
                    "duration_seconds": 0.4,
                    "step_size_ms": 2.0
                }
            }
        }),
    )
    .await;
    assert_ne!(sim_resp["result"]["isError"], json!(true));

    // 4. Call run_fea_from_simulation on beam_p3t7
    let fea_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3805,
            "method": "tools/call",
            "params": {
                "name": "run_fea_from_simulation",
                "arguments": {
                    "part_id": "beam_p3t7",
                    "select": 0.35,
                    "fea_case": "sim_gravity_root",
                    "mesh_density": "coarse",
                    "element_order": 2
                }
            }
        }),
    )
    .await;
    assert_ne!(fea_resp["result"]["isError"], json!(true));
    let fea = parse_content(&fea_resp);

    assert_eq!(fea["part_id"], "beam_p3t7");
    assert_eq!(fea["fea_case"], "sim_gravity_root");
    assert_eq!(fea["verdict"], "PASS");
    assert_eq!(fea["length_unit"], "mm");

    // Analytical root bending stress: sigma = 3 * rho * g * L^2 / h = 0.462051 MPa
    let sigma_analytical_mpa = (3.0 * 7850.0 * 9.81 * 0.20 * 0.20 / 0.02) / 1.0e6;
    let vm_mpa = fea["max_von_mises_mpa"].as_f64().unwrap();
    let rel_err_pct = ((vm_mpa - sigma_analytical_mpa).abs() / sigma_analytical_mpa) * 100.0;
    assert!(
        rel_err_pct < 15.0,
        "Cantilever root max_von_mises_mpa ({vm_mpa:.5} MPa) must match analytical ({sigma_analytical_mpa:.5} MPa) within 15%, got {rel_err_pct:.2}%"
    );

    // Peak stress must be near the root x = 0 mm
    let peak_x_mm = fea["peak_stress_location"][0].as_f64().unwrap();
    assert!(
        peak_x_mm < 50.0,
        "Expected peak stress near root x = 0 mm, got x = {peak_x_mm:.2} mm"
    );

    // Equilibrium error < 1% and 3-2-1 minimal kinematic support
    let eq_err_pct = fea["diagnostics"]["equilibrium_error_pct"].as_f64().unwrap();
    assert!(
        eq_err_pct < 1.0,
        "Expected equilibrium_error_pct < 1%, got {eq_err_pct:.6}%"
    );
    assert_eq!(fea["diagnostics"]["constrained_rigid_body_modes_ok"], true);

    // Verify source block
    let source = &fea["source"];
    assert!((source["simulation_time_s"].as_f64().unwrap() - 0.35).abs() < 0.01);
    assert_eq!(source["inertial_relief_applied"], true);
    assert_eq!(source["support_mode"], "3-2-1_inertial_relief");
    assert_eq!(source["support_nodes_321"].as_array().unwrap().len(), 3);
    let joints = source["joints"].as_array().unwrap();
    assert_eq!(joints.len(), 1);
    assert_eq!(joints[0]["joint_id"], "weld_root");
    assert_eq!(joints[0]["matched_face"], "left");
    assert!(joints[0]["matched_node_count"].as_u64().unwrap() >= 3);

    // Verify auto-checked requirement passed
    assert_eq!(fea["requirements_status"]["status"], "PASS");

    // 5. Error checks: unknown part -> PART_NOT_FOUND, invalid select -> INVALID_ARGUMENT, non-positive load_radius -> INVALID_ARGUMENT
    let nf_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3806,
            "method": "tools/call",
            "params": {
                "name": "run_fea_from_simulation",
                "arguments": { "part_id": "missing_part" }
            }
        }),
    )
    .await;
    assert_eq!(nf_resp["result"]["isError"], json!(true));
    assert_eq!(parse_error_envelope(&nf_resp).error.code, "PART_NOT_FOUND");

    let bad_rad_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3807,
            "method": "tools/call",
            "params": {
                "name": "run_fea_from_simulation",
                "arguments": {
                    "part_id": "beam_p3t7",
                    "load_radius": -5.0
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_rad_resp["result"]["isError"], json!(true));
    let bad_rad_err = parse_error_envelope(&bad_rad_resp);
    assert_eq!(bad_rad_err.error.code, "INVALID_ARGUMENT");
    assert_eq!(bad_rad_err.error.param.as_deref(), Some("load_radius"));
}

#[tokio::test]
async fn test_mcp_p3_t8_check_gear_strength_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list schema for `check_gear_strength`
    let list_tools_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3901,
            "method": "tools/list",
            "params": {}
        }),
    )
    .await;
    let tools = list_tools_resp["result"]["tools"].as_array().unwrap();
    let gear_tool = tools
        .iter()
        .find(|t| t["name"] == "check_gear_strength")
        .expect("check_gear_strength tool must exist in tools/list");
    let props = &gear_tool["inputSchema"]["properties"];
    assert!(props.get("module").is_some());
    assert!(props.get("teeth").is_some());
    assert!(props.get("face_width").is_some());
    assert!(props.get("torque").is_some());
    assert!(props.get("power_watts").is_some());
    assert!(props.get("speed_rpm").is_some());
    assert!(props.get("material").is_some());
    assert!(props.get("youngs_modulus_gpa").is_some());
    assert!(props.get("poissons_ratio").is_some());
    assert_eq!(props["youngs_modulus_gpa"]["type"], json!("number"));
    assert_eq!(props["poissons_ratio"]["type"], json!("number"));
    assert!(
        props["youngs_modulus_gpa"]["description"]
            .as_str()
            .is_some_and(|d| d.contains("GPa")),
        "check_gear_strength.youngs_modulus_gpa must document GPa"
    );
    assert!(
        props["poissons_ratio"]["description"]
            .as_str()
            .is_some_and(|d| d.contains("dimensionless") && d.contains("(-1.0, 0.5)")),
        "check_gear_strength.poissons_ratio must document dimensionless range (-1.0, 0.5)"
    );
    assert!(props.get("mating_teeth").is_some());

    // 2. Acceptance criteria manual calculation:
    // m = 3 mm, z = 20, b = 30 mm, T = 100 N*m, Kv = 1:
    // d = 60 mm, Wt = 3333.3 N, at Y = 0.322 sigma_b ≈ 115.0 MPa, sigma_H ≈ 906.1 MPa.
    let call_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3902,
            "method": "tools/call",
            "params": {
                "name": "check_gear_strength",
                "arguments": {
                    "module": 3.0,
                    "teeth": 20,
                    "face_width": 30.0,
                    "torque": 100.0,
                    "material": "steel_structural_aisi1020",
                    "manufacturing_method": "static"
                }
            }
        }),
    )
    .await;
    assert_ne!(call_resp["result"]["isError"], json!(true));
    let text = call_resp["result"]["content"][0]["text"].as_str().unwrap();
    let result: Value = serde_json::from_str(text).unwrap();

    assert!((result["pitch_diameter"].as_f64().unwrap() - 60.0).abs() < 1e-3);
    assert!((result["tangential_force_n"].as_f64().unwrap() - 3333.333).abs() < 1e-2);
    assert!((result["lewis_form_factor_y"].as_f64().unwrap() - 0.322).abs() < 1e-4);
    assert_eq!(result["dynamic_factor_kv"].as_f64().unwrap(), 1.0);
    assert!((result["bending_stress_mpa"].as_f64().unwrap() - 115.02).abs() < 0.1);
    assert!((result["bending_safety_factor"].as_f64().unwrap() - 2.173).abs() < 0.02);
    assert!((result["contact_stress_mpa"].as_f64().unwrap() - 906.1).abs() < 1.0);
    assert_eq!(result["length_unit"].as_str().unwrap(), "mm");

    // 3. Test dynamic verification with power and rotational speed and mating gear:
    let dyn_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3903,
            "method": "tools/call",
            "params": {
                "name": "check_gear_strength",
                "arguments": {
                    "module": 2.0,
                    "teeth": 25,
                    "face_width": 20.0,
                    "power_kw": 5.0,
                    "speed_rpm": 1200.0,
                    "mating_teeth": 50,
                    "material": "steel_high_strength_4140"
                }
            }
        }),
    )
    .await;
    assert_ne!(dyn_resp["result"]["isError"], json!(true));
    let dyn_result: Value = serde_json::from_str(dyn_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert!((dyn_result["pitch_diameter"].as_f64().unwrap() - 50.0).abs() < 1e-3);
    assert!((dyn_result["mating_pitch_diameter"].as_f64().unwrap() - 100.0).abs() < 1e-3);
    assert!(dyn_result["dynamic_factor_kv"].as_f64().unwrap() > 1.0);
    assert!(dyn_result["bending_safety_factor"].as_f64().unwrap() > 1.0);

    // 4. Test error handling for missing torque/power and missing module
    let err_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3904,
            "method": "tools/call",
            "params": {
                "name": "check_gear_strength",
                "arguments": {
                    "module": 3.0,
                    "teeth": 20,
                    "face_width": 30.0
                }
            }
        }),
    )
    .await;
    assert_eq!(err_resp["result"]["isError"], json!(true));
    assert_eq!(parse_error_envelope(&err_resp).error.code, "INVALID_ARGUMENT");

    // 5. Test UNKNOWN_MATERIAL for unknown `material` and `mating_material`
    let unknown_mat_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3905,
            "method": "tools/call",
            "params": {
                "name": "check_gear_strength",
                "arguments": {
                    "module": 3.0,
                    "teeth": 20,
                    "face_width": 30.0,
                    "torque": 100.0,
                    "material": "vibranium"
                }
            }
        }),
    )
    .await;
    assert_eq!(unknown_mat_resp["result"]["isError"], json!(true));
    let unknown_mat_env = parse_error_envelope(&unknown_mat_resp);
    assert_eq!(unknown_mat_env.error.code, "UNKNOWN_MATERIAL");
    assert_eq!(unknown_mat_env.error.param.as_deref(), Some("material"));
    assert!(
        unknown_mat_env.error.details["builtin_materials"]
            .as_array()
            .is_some_and(|arr| !arr.is_empty()),
        "UNKNOWN_MATERIAL must include builtin_materials list"
    );

    let unknown_mating_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3906,
            "method": "tools/call",
            "params": {
                "name": "check_gear_strength",
                "arguments": {
                    "module": 3.0,
                    "teeth": 20,
                    "face_width": 30.0,
                    "torque": 100.0,
                    "material": "steel_structural_aisi1020",
                    "mating_material": "unobtanium"
                }
            }
        }),
    )
    .await;
    assert_eq!(unknown_mating_resp["result"]["isError"], json!(true));
    let unknown_mating_env = parse_error_envelope(&unknown_mating_resp);
    assert_eq!(unknown_mating_env.error.code, "UNKNOWN_MATERIAL");
    assert_eq!(unknown_mating_env.error.param.as_deref(), Some("material"));
    assert!(
        unknown_mating_env.error.details["builtin_materials"]
            .as_array()
            .is_some_and(|arr| !arr.is_empty()),
        "UNKNOWN_MATERIAL for mating_material must include builtin_materials list"
    );

    // 6. P5-T25: Unregistered custom material succeeds when full manual overrides
    //    (yield_strength_mpa + youngs_modulus_gpa + poissons_ratio) are provided via JSON-RPC
    let custom_override_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 3907,
            "method": "tools/call",
            "params": {
                "name": "check_gear_strength",
                "arguments": {
                    "module": 3.0,
                    "teeth": 20,
                    "face_width": 30.0,
                    "torque": 100.0,
                    "material": "custom_bronze_gear",
                    "yield_strength_mpa": 300.0,
                    "youngs_modulus_gpa": 110.0,
                    "poissons_ratio": 0.34,
                    "manufacturing_method": "static"
                }
            }
        }),
    )
    .await;
    assert_ne!(custom_override_resp["result"]["isError"], json!(true));
    let custom_res: Value = serde_json::from_str(
        custom_override_resp["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(custom_res["material"].as_str(), Some("custom_bronze_gear"));
    let expected_cp_mpa_half =
        (1.0_f64 / (std::f64::consts::PI * 2.0 * (1.0 - 0.34_f64 * 0.34_f64) / 110.0e9)).sqrt()
            / 1000.0;
    assert!(
        (custom_res["elastic_coefficient_cp_mpa_half"].as_f64().unwrap() - expected_cp_mpa_half)
            .abs()
            < 1e-2,
        "Expected Hertz Cp to reflect youngs_modulus_gpa=110 GPa and poissons_ratio=0.34"
    );

    // 7. P5-T62: Strict type and physical range validation returns INVALID_ARGUMENT with expected param
    let invalid_cases = [
        ("torque", json!(-100.0)),
        ("torque", json!(0.0)),
        ("allowable_bending_stress_mpa", json!(0.0)),
        ("allowable_bending_stress_mpa", json!(-50.0)),
        ("allowable_contact_stress_mpa", json!(0.0)),
        ("allowable_contact_stress_mpa", json!(-100.0)),
        ("mating_teeth", json!(0)),
        ("mating_teeth", json!(2)),
        ("mating_teeth", json!("40")),
        ("pressure_angle_deg", json!(0.0)),
        ("pressure_angle_deg", json!(90.0)),
        ("pressure_angle_deg", json!("20")),
        ("manufacturing_method", json!("laser_sintered")),
        ("manufacturing_method", json!(123)),
        ("youngs_modulus_gpa", json!("205")),
        ("poissons_ratio", json!(true)),
        ("yield_strength_mpa", json!("250")),
        ("speed_rpm", json!("1500")),
    ];

    for (param_name, bad_value) in invalid_cases {
        let mut args = json!({
            "module": 3.0,
            "teeth": 20,
            "face_width": 30.0,
            "torque": 100.0,
            "material": "steel_structural_aisi1020"
        });
        args[param_name] = bad_value.clone();
        let bad_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 3908,
                "method": "tools/call",
                "params": {
                    "name": "check_gear_strength",
                    "arguments": args
                }
            }),
        )
        .await;
        assert_eq!(
            bad_resp["result"]["isError"],
            json!(true),
            "Expected error for {param_name}={bad_value}"
        );
        let env = parse_error_envelope(&bad_resp);
        assert_eq!(
            env.error.code, "INVALID_ARGUMENT",
            "Expected INVALID_ARGUMENT for {param_name}={bad_value}"
        );
        assert_eq!(
            env.error.param.as_deref(),
            Some(param_name),
            "Expected param='{param_name}' for value={bad_value}"
        );
    }
}

#[tokio::test]
async fn test_mcp_p3_t9_analyze_mechanism_and_requirement_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list schema for `analyze_mechanism`
    let list_tools_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4001,
            "method": "tools/list",
            "params": {}
        }),
    )
    .await;
    let tools = list_tools_resp["result"]["tools"].as_array().unwrap();
    let mech_tool = tools
        .iter()
        .find(|t| t["name"] == "analyze_mechanism")
        .expect("analyze_mechanism tool must exist in tools/list");
    let props = &mech_tool["inputSchema"]["properties"];
    assert!(props.get("part_ids").is_some());
    assert!(props.get("rank_tolerance").is_some());

    // 2. Build a planar four-bar linkage (ground + 3 moving links, 4 revolute joints along Z)
    for (id, name, w, h, pos) in [
        ("crank", "Crank", 10.0, 50.0, [0.0, 25.0, 0.0]),
        ("coupler", "Coupler", 200.0, 10.0, [100.0, 50.0, 0.0]),
        ("rocker", "Rocker", 10.0, 50.0, [200.0, 25.0, 0.0]),
    ] {
        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4002,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": id,
                        "name": name,
                        "material": "steel_structural_aisi1020",
                        "is_fixed": false
                    }
                }
            }),
        )
        .await;

        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4003,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": id,
                        "primitive_type": "box",
                        "params": {
                            "width": w,
                            "height": h,
                            "depth": 10.0,
                            "position": pos
                        }
                    }
                }
            }),
        )
        .await;
    }

    // Before adding joints: 3 free bodies -> DOF = 18, floating_parts = 3, warnings present
    let free_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4004,
            "method": "tools/call",
            "params": {
                "name": "analyze_mechanism",
                "arguments": {}
            }
        }),
    )
    .await;
    let free_res = parse_content(&free_resp);
    assert_eq!(free_res["dof_numeric"], 18);
    assert_eq!(free_res["dof_grubler"], 18);
    assert_eq!(free_res["unconnected_parts"].as_array().unwrap().len(), 3);
    assert_eq!(free_res["floating_parts"].as_array().unwrap().len(), 3);
    assert!(free_res["warnings"]
        .as_array()
        .unwrap()
        .iter()
        .any(|w| w.as_str().unwrap().contains("свободные детали")));

    // Connect 4 revolute joints (coordinates in active mm units)
    for (jid, pa, pb, aa, ab) in [
        ("j1", "ground", "crank", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        ("j2", "crank", "coupler", [0.0, 50.0, 0.0], [0.0, 50.0, 0.0]),
        ("j3", "coupler", "rocker", [200.0, 50.0, 0.0], [200.0, 50.0, 0.0]),
        ("j4", "rocker", "ground", [200.0, 0.0, 0.0], [200.0, 0.0, 0.0]),
    ] {
        let jr = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4005,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": {
                        "joint_id": jid,
                        "joint_type": "revolute",
                        "part_a": pa,
                        "part_b": pb,
                        "anchor_a": aa,
                        "anchor_b": ab,
                        "axis": [0.0, 0.0, 1.0]
                    }
                }
            }),
        )
        .await;
        assert_ne!(jr["result"]["isError"], json!(true));
    }

    let fourbar_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4006,
            "method": "tools/call",
            "params": {
                "name": "analyze_mechanism",
                "arguments": {}
            }
        }),
    )
    .await;
    let fourbar_res = parse_content(&fourbar_resp);
    assert_eq!(fourbar_res["dof_numeric"], 1);
    assert_eq!(fourbar_res["dof_grubler"], -2);
    assert_eq!(fourbar_res["redundant_constraints"], 3);
    assert_eq!(
        fourbar_res["redundant_joint_ids"],
        json!(["j1", "j2", "j3", "j4"])
    );
    assert_eq!(fourbar_res["joints_at_limits"], json!([]));
    assert_eq!(fourbar_res["jacobian_rank"], 17);
    assert_eq!(fourbar_res["floating_parts"], json!([]));
    assert_eq!(fourbar_res["unconnected_parts"], json!([]));
    assert_eq!(fourbar_res["status"], "PASS");

    // 3. Verify mechanism_dof requirement integration in set_requirements + check_requirements
    let set_req_pass = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4007,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "scope": "scene",
                    "requirements": [
                        { "id": "req_mech_1", "type": "mechanism_dof", "expected": 1 }
                    ]
                }
            }
        }),
    )
    .await;
    assert_eq!(parse_content(&set_req_pass)["status"], "requirements_set");

    let check_pass = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4008,
                "method": "tools/call",
                "params": { "name": "check_requirements", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(check_pass["status"], "PASS");
    assert_eq!(check_pass["requirements"][0]["type"], "mechanism_dof");
    assert_eq!(check_pass["requirements"][0]["status"], "PASS");
    assert_eq!(check_pass["requirements"][0]["measured"], 1);
    assert_eq!(check_pass["requirements"][0]["dof_grubler"], -2);
    assert_eq!(check_pass["requirements"][0]["redundant_constraints"], 3);

    // Mismatch expected DOF -> FAIL with hint
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4009,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "scope": "scene",
                    "requirements": [
                        { "id": "req_mech_2", "type": "mechanism_dof", "expected": 2 }
                    ]
                }
            }
        }),
    )
    .await;
    let check_fail = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4010,
                "method": "tools/call",
                "params": { "name": "check_requirements", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(check_fail["status"], "FAIL");
    assert_eq!(check_fail["requirements"][0]["status"], "FAIL");
    assert_eq!(check_fail["requirements"][0]["measured"], 1);
    assert!(check_fail["requirements"][0]["hint"]
        .as_str()
        .unwrap()
        .contains("analyze_mechanism"));
}

#[tokio::test]
async fn test_mcp_p3_t15_analyze_mechanism_limits_and_redundant_joints() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create a slider part and attach a prismatic joint with limits [0, 50] mm (starts at 0 mm = min boundary)
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4050,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "slider_p15",
                    "name": "Slider",
                    "material": "steel_structural_aisi1020",
                    "is_fixed": false
                }
            }
        }),
    )
    .await;
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4051,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "slider_p15",
                    "primitive_type": "box",
                    "params": { "width": 20.0, "height": 20.0, "depth": 20.0 }
                }
            }
        }),
    )
    .await;
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4052,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_prism_p15",
                    "joint_type": "prismatic",
                    "part_a": "ground",
                    "part_b": "slider_p15",
                    "anchor_a": [0.0, 0.0, 0.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [1.0, 0.0, 0.0],
                    "limits": [0.0, 50.0]
                }
            }
        }),
    )
    .await;

    let resp_mm = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4053,
                "method": "tools/call",
                "params": { "name": "analyze_mechanism", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(resp_mm["status"], "WARN");
    assert_eq!(resp_mm["dof_numeric"], 1);
    assert_eq!(resp_mm["redundant_joint_ids"], json!([]));
    let lims = resp_mm["joints_at_limits"].as_array().unwrap();
    assert_eq!(lims.len(), 1);
    assert_eq!(lims[0]["joint_id"], "j_prism_p15");
    assert_eq!(lims[0]["boundary"], "min");
    assert_eq!(lims[0]["unit"], "mm");
    assert!((lims[0]["limits"][1].as_f64().unwrap() - 50.0).abs() < 1e-6);
    assert!(resp_mm["warnings"]
        .as_array()
        .unwrap()
        .iter()
        .any(|w| w.as_str().unwrap().contains("limits")));

    // 2. Verify length_unit: "m" override scales prismatic limits to meters
    let resp_m = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4054,
                "method": "tools/call",
                "params": {
                    "name": "analyze_mechanism",
                    "arguments": { "length_unit": "m" }
                }
            }),
        )
        .await,
    );
    assert_eq!(resp_m["length_unit"], "m");
    assert_eq!(resp_m["joints_at_limits"][0]["unit"], "m");
    assert!((resp_m["joints_at_limits"][0]["limits"][1].as_f64().unwrap() - 0.05).abs() < 1e-9);
}

#[tokio::test]
async fn test_mcp_p3_t10_check_interference_sweep_joint_and_no_interference_requirement() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Two boxes with known overlap in mm:
    //    box_1: 100 x 100 x 100 mm at [0, 0, 0] -> x in [-50, 50]
    //    box_2: 100 x 100 x 100 mm at [60, 0, 0] -> x in [10, 110]
    //    Overlap: 40 x 100 x 100 mm = 400,000 mm^3, penetration_depth = 40 mm
    //    wall_fixed: 100 x 20 x 40 mm at [70, 60, 0] -> y in [50, 70]
    for (pid, w, h, d, pos, fixed) in [
        ("box_1", 100.0, 100.0, 100.0, [0.0, 0.0, 0.0], false),
        ("box_2", 100.0, 100.0, 100.0, [60.0, 0.0, 0.0], false),
        ("box_3", 100.0, 100.0, 100.0, [250.0, 0.0, 0.0], true),
    ] {
        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4100,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": pid,
                        "name": pid,
                        "material": "aluminum_6061_t6",
                        "is_fixed": fixed
                    }
                }
            }),
        )
        .await;
        rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4101,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "box",
                        "params": {
                            "width": w,
                            "height": h,
                            "depth": d,
                            "position": pos
                        }
                    }
                }
            }),
        )
        .await;
    }

    let interf_resp = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4102,
                "method": "tools/call",
                "params": {
                    "name": "check_interference",
                    "arguments": {}
                }
            }),
        )
        .await,
    );
    assert_eq!(interf_resp["status"], "FAIL");
    assert_eq!(interf_resp["intersects"], true);
    assert_eq!(interf_resp["interfering_pairs_count"], 1);
    let vol_mm3 = interf_resp["interfering_pairs"][0]["intersection_volume"]
        .as_f64()
        .unwrap();
    let expected_vol_mm3 = 400_000.0;
    assert!(
        (vol_mm3 - expected_vol_mm3).abs() / expected_vol_mm3 <= 0.01,
        "Expected intersection_volume ~ 400000 mm^3 within 1%, got {vol_mm3}"
    );
    let depth_mm = interf_resp["interfering_pairs"][0]["penetration_depth"]
        .as_f64()
        .unwrap();
    assert!((depth_mm - 40.0).abs() <= 0.1);
    assert!((interf_resp["min_clearance"].as_f64().unwrap() - 90.0).abs() <= 0.1);

    // 2. Verify no_interference requirement in set_requirements / check_requirements
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 4103,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "scope": "scene",
                    "requirements": [
                        { "id": "req_no_int_fail", "type": "no_interference", "pairs": [["box_1", "box_2"]] },
                        { "id": "req_no_int_pass", "type": "no_interference", "pairs": [["box_2", "box_3"]] }
                    ]
                }
            }
        }),
    )
    .await;

    let req_check = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 4104,
                "method": "tools/call",
                "params": { "name": "check_requirements", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(req_check["status"], "FAIL");
    assert_eq!(req_check["requirements"][0]["id"], "req_no_int_fail");
    assert_eq!(req_check["requirements"][0]["status"], "FAIL");
    assert_eq!(req_check["requirements"][0]["measured"], 1);
    assert_eq!(req_check["requirements"][1]["id"], "req_no_int_pass");
    assert_eq!(req_check["requirements"][1]["status"], "PASS");
    assert_eq!(req_check["requirements"][1]["measured"], 0);

    // 3. Test sweep_joint on hinged arm hitting a wall
    let state_sweep = EngineState::new()
        .expect("EngineState init")
        .into_shared();
    for (pid, w, h, d, pos, fixed) in [
        ("arm", 100.0, 10.0, 10.0, [50.0, 0.0, 0.0], false),
        ("wall", 100.0, 20.0, 40.0, [70.0, 60.0, 0.0], true),
    ] {
        rpc_call(
            &state_sweep,
            json!({
                "jsonrpc": "2.0",
                "id": 4110,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": pid,
                        "name": pid,
                        "material": "steel_1045",
                        "is_fixed": fixed
                    }
                }
            }),
        )
        .await;
        rpc_call(
            &state_sweep,
            json!({
                "jsonrpc": "2.0",
                "id": 4111,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "box",
                        "params": { "width": w, "height": h, "depth": d, "position": pos }
                    }
                }
            }),
        )
        .await;
    }

    rpc_call(
        &state_sweep,
        json!({
            "jsonrpc": "2.0",
            "id": 4112,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_arm_hinge",
                    "joint_type": "revolute",
                    "part_a": "ground",
                    "part_b": "arm",
                    "anchor_a": [0.0, 0.0, 0.0],
                    "anchor_b": [0.0, 0.0, 0.0],
                    "axis": [0.0, 0.0, 1.0]
                }
            }
        }),
    )
    .await;

    let sweep_res = parse_content(
        &rpc_call(
            &state_sweep,
            json!({
                "jsonrpc": "2.0",
                "id": 4113,
                "method": "tools/call",
                "params": {
                    "name": "sweep_joint",
                    "arguments": {
                        "joint_id": "j_arm_hinge",
                        "from": 0.0,
                        "to": 90.0,
                        "steps": 90
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(sweep_res["status"], "FAIL");
    assert_eq!(sweep_res["collision_detected"], true);
    let col_deg = sweep_res["first_collision_value"].as_f64().unwrap();
    assert!(
        (col_deg - 27.492).abs() <= 1.0,
        "Expected collision angle within 1 deg step of 27.49 deg, got {col_deg}"
    );
    assert!(sweep_res["min_clearance"].as_f64().unwrap() > 0.0);
}

#[tokio::test]
async fn test_mcp_p3_t16_sweep_joint_closed_loop_and_lockup() {
    // 1. Grashof 4-bar linkage in mm: L1=120, L2=40, L3=130, L4=90 (exact 50-120-130 triangle)
    let state_ok = EngineState::new().expect("EngineState init").into_shared();
    for (pid, w, h, d, pos) in [
        ("crank", 8.0, 40.0, 8.0, [0.0, 20.0, 0.0]),
        ("coupler", 130.0, 8.0, 8.0, [60.0, 65.0, 20.0]),
        ("rocker", 8.0, 90.0, 8.0, [120.0, 45.0, 0.0]),
    ] {
        rpc_call(
            &state_ok,
            json!({
                "jsonrpc": "2.0",
                "id": 4201,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": { "part_id": pid, "name": pid, "material": "steel_1045", "is_fixed": false }
                }
            }),
        )
        .await;
        rpc_call(
            &state_ok,
            json!({
                "jsonrpc": "2.0",
                "id": 4202,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "box",
                        "params": { "width": w, "height": h, "depth": d, "position": pos }
                    }
                }
            }),
        )
        .await;
    }
    for (jid, pa, pb, aa, ab) in [
        ("j1_crank", "ground", "crank", [0.0, 0.0, 0.0], [0.0, -20.0, 0.0]),
        ("j2_coupler_a", "crank", "coupler", [0.0, 20.0, 0.0], [-60.0, -25.0, -20.0]),
        ("j3_coupler_b", "coupler", "rocker", [60.0, 25.0, -20.0], [0.0, 45.0, 0.0]),
        ("j4_rocker", "rocker", "ground", [0.0, -45.0, 0.0], [120.0, 0.0, 0.0]),
    ] {
        rpc_call(
            &state_ok,
            json!({
                "jsonrpc": "2.0",
                "id": 4203,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": {
                        "joint_id": jid,
                        "joint_type": "revolute",
                        "part_a": pa,
                        "part_b": pb,
                        "anchor_a": aa,
                        "anchor_b": ab,
                        "axis": [0.0, 0.0, 1.0]
                    }
                }
            }),
        )
        .await;
    }

    let ok_res = parse_content(
        &rpc_call(
            &state_ok,
            json!({
                "jsonrpc": "2.0",
                "id": 4204,
                "method": "tools/call",
                "params": {
                    "name": "sweep_joint",
                    "arguments": {
                        "joint_id": "j1_crank",
                        "from": 0.0,
                        "to": 360.0,
                        "steps": 36,
                        "ignore_adjacent": true
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(ok_res["status"], "PASS");
    assert_eq!(ok_res["closed_loop_detected"], true);
    assert_eq!(ok_res["lockup_detected"], false);
    assert!(ok_res["lockup_step"].is_null());
    assert!(ok_res["lockup_value"].is_null());
    assert!(ok_res["max_closure_residual"].as_f64().unwrap() < 0.1);
    assert_eq!(ok_res["samples"].as_array().unwrap().len(), 37);

    // 2. Non-Grashof 4-bar geometric lockup at 90 deg (analytical 87.707 deg)
    let state_lk = EngineState::new().expect("EngineState init").into_shared();
    for (pid, w, h, d, pos) in [
        ("lk_crank", 100.0, 8.0, 8.0, [50.0, 0.0, 0.0]),
        ("lk_coupler", 120.0, 8.0, 8.0, [136.0, 48.0, 20.0]),
        ("lk_rocker", 100.0, 8.0, 8.0, [186.0, 48.0, 0.0]),
    ] {
        rpc_call(
            &state_lk,
            json!({
                "jsonrpc": "2.0",
                "id": 4210,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": { "part_id": pid, "name": pid, "material": "steel_1045", "is_fixed": false }
                }
            }),
        )
        .await;
        rpc_call(
            &state_lk,
            json!({
                "jsonrpc": "2.0",
                "id": 4211,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "box",
                        "params": { "width": w, "height": h, "depth": d, "position": pos }
                    }
                }
            }),
        )
        .await;
    }
    for (jid, pa, pb, aa, ab) in [
        ("j1_lk", "ground", "lk_crank", [0.0, 0.0, 0.0], [-50.0, 0.0, 0.0]),
        ("j2_lk", "lk_crank", "lk_coupler", [50.0, 0.0, 0.0], [-36.0, -48.0, -20.0]),
        ("j3_lk", "lk_coupler", "lk_rocker", [36.0, 48.0, -20.0], [-14.0, 48.0, 0.0]),
        ("j4_lk", "lk_rocker", "ground", [14.0, -48.0, 0.0], [200.0, 0.0, 0.0]),
    ] {
        rpc_call(
            &state_lk,
            json!({
                "jsonrpc": "2.0",
                "id": 4212,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": {
                        "joint_id": jid,
                        "joint_type": "revolute",
                        "part_a": pa,
                        "part_b": pb,
                        "anchor_a": aa,
                        "anchor_b": ab,
                        "axis": [0.0, 0.0, 1.0]
                    }
                }
            }),
        )
        .await;
    }

    let lk_res = parse_content(
        &rpc_call(
            &state_lk,
            json!({
                "jsonrpc": "2.0",
                "id": 4213,
                "method": "tools/call",
                "params": {
                    "name": "sweep_joint",
                    "arguments": {
                        "joint_id": "j1_lk",
                        "from": 0.0,
                        "to": 120.0,
                        "steps": 24,
                        "ignore_adjacent": true
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(lk_res["status"], "FAIL");
    assert_eq!(lk_res["closed_loop_detected"], true);
    assert_eq!(lk_res["lockup_detected"], true);
    assert_eq!(lk_res["lockup_step"], 18);
    let lock_deg = lk_res["lockup_angle_deg"].as_f64().unwrap();
    assert!((lock_deg - 90.0).abs() < 0.05, "Expected lockup at 90 deg, got {lock_deg}");
    assert_eq!(lk_res["samples"][18]["locked_up"], true);
}

#[tokio::test]
async fn test_mcp_p4_t0_apply_recipe_all_recipes_units_errors_and_auto_check() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Unknown recipe -> structured ErrorEnvelope (isError = true)
    let unknown_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 5001,
            "method": "tools/call",
            "params": {
                "name": "apply_recipe",
                "arguments": { "recipe": "nonexistent_assembly" }
            }
        }),
    )
    .await;
    assert_eq!(unknown_resp["result"]["isError"], true);
    let err_text = unknown_resp["result"]["content"][0]["text"].as_str().unwrap();
    let err_env: Value = serde_json::from_str(err_text).unwrap();
    assert_eq!(err_env["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(err_env["error"]["param"], "recipe");

    // 2. Invalid geometric invariant on flanged_bushing -> structured ErrorEnvelope + rollback
    let bad_bushing_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 5002,
            "method": "tools/call",
            "params": {
                "name": "apply_recipe",
                "arguments": {
                    "recipe": "flanged_bushing",
                    "params": {
                        "part_id": "bad_bushing",
                        "bore_diameter": 35.0,
                        "sleeve_outer_diameter": 30.0
                    }
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_bushing_resp["result"]["isError"], true);
    let bad_text = bad_bushing_resp["result"]["content"][0]["text"].as_str().unwrap();
    let bad_env: Value = serde_json::from_str(bad_text).unwrap();
    assert_eq!(bad_env["error"]["code"], "INVALID_ARGUMENT");
    let parts_after_err = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5003,
                "method": "tools/call",
                "params": { "name": "list_parts", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(parts_after_err["parts"].as_array().unwrap().len(), 0);

    // 3. Flanged bushing in mm + stepped_shaft in meters + gear_transmission
    let bushing_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5004,
                "method": "tools/call",
                "params": {
                    "name": "apply_recipe",
                    "arguments": {
                        "recipe": "flanged_bushing",
                        "params": {
                            "part_id": "bushing_1",
                            "bore_diameter": 36.0,
                            "sleeve_outer_diameter": 48.0,
                            "flange_diameter": 80.0,
                            "pcd_diameter": 64.0,
                            "bolt_holes_count": 4
                        }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bushing_res["status"], "recipe_applied");
    assert_eq!(bushing_res["length_unit"], "mm");
    assert_eq!(bushing_res["created_parts"], json!(["bushing_1"]));
    let bushing_mesh = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5005,
                "method": "tools/call",
                "params": {
                    "name": "validate_mesh",
                    "arguments": { "part_id": "bushing_1" }
                }
            }),
        )
        .await,
    );
    assert_eq!(bushing_mesh["topology"]["is_watertight"], true);
    assert_eq!(bushing_mesh["topology"]["boundary_edges_count"], 0);

    // Enable auto_check requirements (no_interference across bushing_1 + shaft_m) and run stepped_shaft in length_unit="m"
    let req_set_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5006,
                "method": "tools/call",
                "params": {
                    "name": "set_requirements",
                    "arguments": {
                        "scope": "scene",
                        "auto_check": true,
                        "requirements": [
                            { "id": "req_no_int", "type": "no_interference", "ignore_adjacent": true }
                        ]
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(req_set_res["auto_check"], true);

    let shaft_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5007,
                "method": "tools/call",
                "params": {
                    "name": "apply_recipe",
                    "arguments": {
                        "recipe": "stepped_shaft",
                        "length_unit": "m",
                        "params": {
                            "part_id": "shaft_m",
                            "steps": [
                                { "diameter": 0.024, "length": 0.030 },
                                { "diameter": 0.032, "length": 0.040 }
                            ],
                            "keyway_step_index": 0
                        }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(shaft_res["status"], "recipe_applied");
    assert_eq!(shaft_res["length_unit"], "m");
    assert_eq!(shaft_res["requirements_status"]["status"], "PASS");
    let shaft_mesh = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5008,
                "method": "tools/call",
                "params": {
                    "name": "validate_mesh",
                    "arguments": { "part_id": "shaft_m" }
                }
            }),
        )
        .await,
    );
    assert_eq!(shaft_mesh["topology"]["is_watertight"], true);
    assert_eq!(shaft_mesh["topology"]["boundary_edges_count"], 0);

    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 50080,
            "method": "tools/call",
            "params": { "name": "delete_part", "arguments": { "part_id": "bushing_1" } }
        }),
    )
    .await;
    rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 50081,
            "method": "tools/call",
            "params": { "name": "delete_part", "arguments": { "part_id": "shaft_m" } }
        }),
    )
    .await;

    // Gear transmission recipe + validate_mesh on all 3 generated parts + analyze_mechanism
    let gear_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5009,
                "method": "tools/call",
                "params": {
                    "name": "apply_recipe",
                    "arguments": {
                        "recipe": "gear_transmission",
                        "params": {
                            "id_prefix": "tx1",
                            "module": 2.0,
                            "teeth_pinion": 18,
                            "teeth_gear": 36,
                            "motor_velocity_rad_s": 5.0
                        }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(gear_res["status"], "recipe_applied");
    assert_eq!(gear_res["details"]["motor_active"], true);
    for pid in ["tx1_frame", "tx1_pinion", "tx1_gear"] {
        let vm = parse_content(
            &rpc_call(
                &state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 5010,
                    "method": "tools/call",
                    "params": {
                        "name": "validate_mesh",
                        "arguments": { "part_id": pid }
                    }
                }),
            )
            .await,
        );
        assert_eq!(vm["topology"]["is_watertight"], true, "Part {pid} must be watertight");
        assert_eq!(vm["topology"]["boundary_edges_count"], 0, "Part {pid} must have 0 boundary edges");
    }

    let mech = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 5011,
                "method": "tools/call",
                "params": { "name": "analyze_mechanism", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(mech["dof_numeric"], 1);
    assert_eq!(mech["redundant_constraints"], 0);
}

#[tokio::test]
async fn test_mcp_p4_t7_f64_dae_end_to_end_mechanisms_friction_and_fea_coupling() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Apply gear_transmission recipe and run dynamic f64 DAE simulation
    let rec = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 6001,
                "method": "tools/call",
                "params": {
                    "name": "apply_recipe",
                    "arguments": {
                        "recipe": "gear_transmission",
                        "params": {
                            "id_prefix": "p4t7",
                            "module": 2.0,
                            "teeth_pinion": 18,
                            "teeth_gear": 36,
                            "motor_velocity_rad_s": 8.0
                        }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(rec["status"], "recipe_applied");

    let sim = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 6002,
                "method": "tools/call",
                "params": {
                    "name": "run_physics_simulation",
                    "arguments": {
                        "duration_seconds": 0.25,
                        "step_size_ms": 5.0
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(sim["success"], true);

    // 2. Extract dynamic load case for the pinion and run coupled FEA from simulation
    let lc = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 6003,
                "method": "tools/call",
                "params": {
                    "name": "get_part_load_cases",
                    "arguments": {
                        "part_id": "p4t7_pinion",
                        "select": "peak_force"
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(lc["part_id"], "p4t7_pinion");
    assert!(
        lc["equilibrium_residual_force_norm"].as_f64().unwrap() < 1e-7,
        "Force equilibrium residual must be < 1e-7 N"
    );
    assert!(
        lc["equilibrium_residual_torque_norm"].as_f64().unwrap() < 1e-7,
        "Torque equilibrium residual must be < 1e-7 N*m"
    );

    let fea = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 6004,
                "method": "tools/call",
                "params": {
                    "name": "run_fea_from_simulation",
                    "arguments": {
                        "part_id": "p4t7_pinion",
                        "select": "peak_force",
                        "mesh_density": "coarse"
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(fea["part_id"], "p4t7_pinion");
    assert!(
        fea["max_von_mises_mpa"].as_f64().unwrap().is_finite()
            && fea["max_von_mises_mpa"].as_f64().unwrap() >= 0.0
    );
    assert!(
        fea["safety_factor"].as_f64().unwrap().is_finite()
            && fea["safety_factor"].as_f64().unwrap() > 0.0
    );
}

#[tokio::test]
async fn test_p5_t6_mcp_bake_coupled_simulation_and_query_simulation_frame() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7001,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "p5t6_beam",
                        "name": "Dynamic Beam",
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await,
    );

    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7002,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "p5t6_beam",
                        "primitive_type": "box",
                        "params": { "width": 100.0, "height": 20.0, "depth": 20.0 }
                    }
                }
            }),
        )
        .await,
    );

    let bake = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7003,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "accuracy_level": "standard",
                        "part_ids": ["p5t6_beam"],
                        "duration_s": 0.008,
                        "dt_ms": 1.0,
                        "hht_alpha": -0.05,
                        "enable_fracture": false,
                        "fixed_faces": [{"part_id": "p5t6_beam", "face": "min_x"}],
                        "loads": [{"part_id": "p5t6_beam", "face": "max_x", "force": [0.0, -500.0, 0.0]}]
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bake["status"], "completed");
    let sim_id = bake["simulation_id"].as_str().expect("simulation_id");
    let frame_count = bake["frame_count"].as_u64().expect("frame_count") as usize;
    assert!(frame_count >= 5);

    let frame = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7004,
                "method": "tools/call",
                "params": {
                    "name": "query_simulation_frame",
                    "arguments": {
                        "simulation_id": sim_id,
                        "frame_index": frame_count - 1,
                        "include_mesh_fields": true
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(frame["simulation_id"], sim_id);
    assert_eq!(frame["parts"][0]["part_id"], "p5t6_beam");
    assert!(frame["parts"][0]["max_von_mises_mpa"].as_f64().unwrap() > 0.0);
}

#[tokio::test]
async fn test_mcp_p5_t19_create_part_material_schema_sync() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let list_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7010,
            "method": "tools/list"
        }),
    )
    .await;
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools must be an array");
    let create_part_tool = tools
        .iter()
        .find(|t| t["name"] == "create_part")
        .expect("create_part tool must be registered");

    let desc = create_part_tool["description"]
        .as_str()
        .expect("create_part description");
    let mat_desc = create_part_tool["inputSchema"]["properties"]["material"]["description"]
        .as_str()
        .expect("create_part.material description");

    let reg = mcp_cad_core::MaterialRegistry::new();
    assert_eq!(reg.len(), 10);
    for mat in reg.list() {
        assert!(
            desc.contains(&mat.name),
            "create_part description missing '{}'",
            mat.name
        );
        assert!(
            mat_desc.contains(&mat.name),
            "create_part material schema missing '{}'",
            mat.name
        );
    }
    for alias in ["steel_1020", "steel_1045", "pyrex", "glass"] {
        assert!(desc.contains(alias), "create_part description missing alias '{alias}'");
        assert!(
            mat_desc.contains(alias),
            "create_part material schema missing alias '{alias}'"
        );
    }
    assert!(
        !desc.contains("steel_structural_aisi1020 / steel_1045"),
        "create_part description must not group steel_1045 under steel_structural_aisi1020"
    );

    // Verify docs/MCP_API_REFERENCE.md create_part section is also synchronized
    let api_ref_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("docs/MCP_API_REFERENCE.md");
    let api_ref = std::fs::read_to_string(&api_ref_path)
        .expect("docs/MCP_API_REFERENCE.md must exist");
    let create_part_section = api_ref
        .split("### 1. `create_part`")
        .nth(1)
        .and_then(|s| s.split("### 2. `list_parts`").next())
        .expect("create_part section in docs/MCP_API_REFERENCE.md");
    for mat in reg.list() {
        assert!(
            create_part_section.contains(&mat.name),
            "docs/MCP_API_REFERENCE.md create_part section missing '{}'",
            mat.name
        );
    }
    assert!(
        !create_part_section.contains("`steel_structural_aisi1020` (алиасы: `steel_1045`"),
        "docs/MCP_API_REFERENCE.md must not list steel_1045 as alias of steel_structural_aisi1020"
    );

    // Verify create_part works with newly documented materials and aliases
    for (idx, (part_id, mat_arg)) in [
        ("p5t19_1045", "steel_carbon_aisi1045"),
        ("p5t19_1045_alias", "steel_1045"),
        ("p5t19_glass", "borosilicate_glass"),
        ("p5t19_pyrex", "pyrex"),
    ]
    .iter()
    .enumerate()
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7020 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": part_id,
                        "name": format!("Part {part_id}"),
                        "material": mat_arg
                    }
                }
            }),
        )
        .await;
        assert_ne!(
            resp["result"]["isError"], true,
            "create_part failed for material '{mat_arg}': {resp:?}"
        );
    }
}

#[tokio::test]
async fn test_mcp_p5_t26_create_part_empty_name_part_id_and_docs_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Empty / whitespace-only `name` returns ErrorEnvelope with code == "INVALID_ARGUMENT", param == "name"
    for (idx, bad_name) in ["", "   ", "\t\n"].iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7100 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "name": bad_name,
                        "material": "aluminum_6061_t6"
                    }
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"], true,
            "Expected isError=true for bad_name={bad_name:?}: {resp:?}"
        );
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("error content text");
        let env: Value = serde_json::from_str(text).expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(env["error"]["param"], "name");
    }

    // 2. Empty / whitespace-only / non-string / whitespace-padded reserved `part_id` (and alias `id`)
    //    return ErrorEnvelope with code == "INVALID_ARGUMENT", param == "part_id"
    for (idx, bad_args) in [
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "part_id": "" }),
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "part_id": "   " }),
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "part_id": "\t\n" }),
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "id": "" }),
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "id": "  " }),
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "part_id": 42 }),
        json!({ "name": "Bracket", "material": "aluminum_6061_t6", "part_id": "  ground  " }),
    ]
    .iter()
    .enumerate()
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7120 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": bad_args
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"], true,
            "Expected isError=true for args={bad_args}: {resp:?}"
        );
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("error content text");
        let env: Value = serde_json::from_str(text).expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(env["error"]["param"], "part_id");
    }

    // 3. Verify scene remains completely empty after rejected calls
    let list_empty_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7140,
            "method": "tools/call",
            "params": { "name": "list_parts", "arguments": {} }
        }),
    )
    .await;
    let list_empty = parse_content(&list_empty_resp);
    assert_eq!(list_empty["parts_count"], 0);

    // 4. Valid call with trimmed custom `part_id` and `name`, plus omitted `part_id`
    let created_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7141,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "  p5t26_bracket  ",
                    "name": "  Support Bracket  ",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    let created = parse_content(&created_resp);
    assert_eq!(created["part_id"], "p5t26_bracket");

    let created_auto_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7142,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "name": "Auto Part",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    let created_auto = parse_content(&created_auto_resp);
    assert!(
        created_auto["part_id"]
            .as_str()
            .is_some_and(|s| s.starts_with("part-")),
        "Expected auto-generated part_id: {created_auto:?}"
    );

    // 5. Verify docs/MCP_API_REFERENCE.md §1 `create_part` table documents all schema properties including `part_id`
    let list_resp = rpc_call(
        &state,
        json!({ "jsonrpc": "2.0", "id": 7143, "method": "tools/list" }),
    )
    .await;
    let create_part_tool = list_resp["result"]["tools"]
        .as_array()
        .expect("tools array")
        .iter()
        .find(|t| t["name"] == "create_part")
        .expect("create_part schema");
    let schema_props = create_part_tool["inputSchema"]["properties"]
        .as_object()
        .expect("create_part properties");
    assert!(schema_props.contains_key("part_id"));

    let api_ref_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("docs/MCP_API_REFERENCE.md");
    let api_ref = std::fs::read_to_string(&api_ref_path)
        .expect("docs/MCP_API_REFERENCE.md must exist");
    let create_part_section = api_ref
        .split("### 1. `create_part`")
        .nth(1)
        .and_then(|s| s.split("### 2. `list_parts`").next())
        .expect("create_part section in docs/MCP_API_REFERENCE.md");
    let params_table = create_part_section
        .split("#### Входные параметры")
        .nth(1)
        .and_then(|s| s.split("#### Пример запроса").next())
        .expect("create_part input parameters table");

    for prop_key in schema_props.keys() {
        let row_marker = format!("| `{prop_key}` |");
        assert!(
            params_table.contains(&row_marker),
            "docs/MCP_API_REFERENCE.md §1 create_part table missing parameter row '{row_marker}'"
        );
    }
}

#[tokio::test]
async fn test_mcp_p5_t43_create_joint_limits_unit_and_ratio_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list exposes limits_unit and accurate ratio / Units descriptions for create_joint
    let list_resp = rpc_call(
        &state,
        json!({ "jsonrpc": "2.0", "id": 7200, "method": "tools/list" }),
    )
    .await;
    let create_joint_tool = list_resp["result"]["tools"]
        .as_array()
        .expect("tools array")
        .iter()
        .find(|t| t["name"] == "create_joint")
        .expect("create_joint tool definition");

    let desc = create_joint_tool["description"]
        .as_str()
        .expect("create_joint description");
    assert!(
        desc.contains("limits_unit") && desc.contains("deg") && desc.contains("rad"),
        "create_joint description must document limits_unit ('deg' / 'rad'): {desc}"
    );
    assert!(
        desc.contains("omega_b = -ratio * omega_a") && !desc.contains("omega_a / omega_b"),
        "create_joint description must document omega_b = -ratio * omega_a (not inverted omega_a / omega_b): {desc}"
    );

    let props = create_joint_tool["inputSchema"]["properties"]
        .as_object()
        .expect("create_joint properties");
    let limits_unit_prop = props
        .get("limits_unit")
        .expect("create_joint inputSchema.properties must include limits_unit");
    assert_eq!(limits_unit_prop["type"], "string");
    assert_eq!(limits_unit_prop["enum"], json!(["deg", "rad"]));

    let ratio_desc = props["ratio"]["description"]
        .as_str()
        .expect("ratio description");
    assert!(
        ratio_desc.contains("omega_b = -ratio * omega_a")
            && ratio_desc.contains("-omega_b / omega_a")
            && !ratio_desc.contains("omega_a / omega_b"),
        "create_joint ratio description must document omega_b = -ratio * omega_a: {ratio_desc}"
    );

    let limits_desc = props["limits"]["description"]
        .as_str()
        .expect("limits description");
    assert!(
        limits_desc.contains("limits_unit") && limits_desc.contains("rad"),
        "create_joint limits description must mention limits_unit ('deg' / 'rad'): {limits_desc}"
    );

    // 2. Create a valid part with geometry for joint tests
    let create_part_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7201,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "p5t43_rotor",
                    "name": "P5-T43 Rotor",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    assert_ne!(create_part_resp["result"]["isError"], true);

    let add_prim_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7202,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "p5t43_rotor",
                    "primitive_type": "cylinder",
                    "params": { "radius": 25.0, "height": 40.0 }
                }
            }
        }),
    )
    .await;
    assert_ne!(add_prim_resp["result"]["isError"], true);

    // 3. Reject invalid limits_unit values (unknown strings, whitespace-padded, empty, non-strings)
    //    both when limits are provided and when limits are omitted
    let invalid_units = [
        json!("degrees"),
        json!("radians"),
        json!("foo"),
        json!(""),
        json!("   "),
        json!(" deg "),
        json!(123),
        json!(true),
        json!([]),
        json!({}),
    ];

    for (idx, bad_unit) in invalid_units.iter().enumerate() {
        for (with_limits, suffix) in [(true, 0), (false, 100)] {
            let mut arguments = json!({
                "joint_id": format!("j_bad_{idx}_{suffix}"),
                "joint_type": "revolute",
                "part_a": "ground",
                "part_b": "p5t43_rotor",
                "axis": [0.0, 0.0, 1.0],
                "limits_unit": bad_unit
            });
            if with_limits {
                arguments["limits"] = json!([-45.0, 45.0]);
            }

            let resp = rpc_call(
                &state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 7210 + idx as i64 + suffix as i64,
                    "method": "tools/call",
                    "params": {
                        "name": "create_joint",
                        "arguments": arguments
                    }
                }),
            )
            .await;

            assert_eq!(
                resp["result"]["isError"], true,
                "Expected isError=true for limits_unit={bad_unit} (with_limits={with_limits}): {resp:?}"
            );
            let text = resp["result"]["content"][0]["text"]
                .as_str()
                .expect("error content text");
            let env: Value = serde_json::from_str(text).expect("ErrorEnvelope JSON");
            assert_eq!(
                env["error"]["code"], "INVALID_ARGUMENT",
                "Expected INVALID_ARGUMENT for limits_unit={bad_unit}: {env:?}"
            );
            assert_eq!(
                env["error"]["param"], "limits_unit",
                "Expected param='limits_unit' for limits_unit={bad_unit}: {env:?}"
            );
            let hint = env["error"]["hint"].as_str().unwrap_or("");
            assert!(
                hint.contains("'deg'") && hint.contains("'rad'"),
                "Expected hint to list 'deg' and 'rad': {hint}"
            );
        }
    }

    // Also verify invalid ratio (zero and non-numeric) error hints use omega_b = -ratio * omega_a (not omega_a / omega_b)
    for (idx, bad_ratio) in [json!(0.0), json!("not_a_number")].into_iter().enumerate() {
        let bad_ratio_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7350 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": {
                        "joint_id": format!("j_bad_ratio_{idx}"),
                        "joint_type": "gear",
                        "part_a": "ground",
                        "part_b": "p5t43_rotor",
                        "ratio": bad_ratio
                    }
                }
            }),
        )
        .await;
        assert_eq!(bad_ratio_resp["result"]["isError"], true);
        let bad_ratio_env: Value = serde_json::from_str(
            bad_ratio_resp["result"]["content"][0]["text"]
                .as_str()
                .expect("bad ratio error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(bad_ratio_env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(bad_ratio_env["error"]["param"], "ratio");
        let ratio_hint = bad_ratio_env["error"]["hint"].as_str().unwrap_or("");
        assert!(
            ratio_hint.contains("omega_b = -ratio * omega_a")
                && !ratio_hint.contains("omega_a / omega_b"),
            "ratio error hint must document omega_b = -ratio * omega_a for ratio={bad_ratio}: {ratio_hint}"
        );
    }

    // 4. Verify valid limits_unit variants (omitted, null, "deg", "DEG", "rad", "RAD") store exact SI radians
    let valid_cases = [
        (
            "j_omitted",
            None,
            [-45.0, 90.0],
            [-45.0_f64.to_radians(), 90.0_f64.to_radians()],
        ),
        (
            "j_null",
            Some(Value::Null),
            [-30.0, 60.0],
            [-30.0_f64.to_radians(), 60.0_f64.to_radians()],
        ),
        (
            "j_deg_lower",
            Some(json!("deg")),
            [-90.0, 90.0],
            [-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2],
        ),
        (
            "j_deg_upper",
            Some(json!("DEG")),
            [-180.0, 180.0],
            [-std::f64::consts::PI, std::f64::consts::PI],
        ),
        (
            "j_rad_lower",
            Some(json!("rad")),
            [-0.5, 1.25],
            [-0.5, 1.25],
        ),
        (
            "j_rad_upper",
            Some(json!("RAD")),
            [-1.5, 2.0],
            [-1.5, 2.0],
        ),
    ];

    for (idx, (jid, unit_opt, input_limits, expected_rad)) in valid_cases.into_iter().enumerate() {
        let mut arguments = json!({
            "joint_id": jid,
            "joint_type": "revolute",
            "part_a": "ground",
            "part_b": "p5t43_rotor",
            "axis": [0.0, 0.0, 1.0],
            "limits": input_limits
        });
        if let Some(u) = unit_opt {
            arguments["limits_unit"] = u;
        }

        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7360 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": arguments
                }
            }),
        )
        .await;
        assert_ne!(
            resp["result"]["isError"], true,
            "Expected create_joint '{jid}' to succeed: {resp:?}"
        );

        let guard = state.read();
        let rec = guard
            .physics_world
            .joints()
            .get(jid)
            .expect("joint must be registered in physics_world");
        match rec.joint_type {
            mcp_cad_physics::joint::CadJointType::Revolute { limits: Some(stored), .. } => {
                assert!(
                    (stored[0] - expected_rad[0]).abs() < 1e-12
                        && (stored[1] - expected_rad[1]).abs() < 1e-12,
                    "Joint '{jid}' expected stored SI radians {expected_rad:?}, got {stored:?}"
                );
            }
            ref other => panic!("Expected Revolute with limits for '{jid}', got {other:?}"),
        }
    }

    // 5. Verify prismatic joints also reject invalid limits_unit and keep limits in active length_unit
    let bad_prism_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7380,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_prism_bad_unit",
                    "joint_type": "prismatic",
                    "part_a": "ground",
                    "part_b": "p5t43_rotor",
                    "axis": [1.0, 0.0, 0.0],
                    "limits": [-50.0, 50.0],
                    "limits_unit": "mm"
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_prism_resp["result"]["isError"], true);
    let bad_prism_env: Value = serde_json::from_str(
        bad_prism_resp["result"]["content"][0]["text"]
            .as_str()
            .expect("prismatic bad limits_unit text"),
    )
    .expect("ErrorEnvelope JSON");
    assert_eq!(bad_prism_env["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(bad_prism_env["error"]["param"], "limits_unit");

    let valid_prism_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7381,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_prism_valid_unit",
                    "joint_type": "prismatic",
                    "part_a": "ground",
                    "part_b": "p5t43_rotor",
                    "axis": [1.0, 0.0, 0.0],
                    "limits": [-50.0, 100.0],
                    "limits_unit": "rad"
                }
            }
        }),
    )
    .await;
    assert_ne!(valid_prism_resp["result"]["isError"], true);
    let guard = state.read();
    match guard.physics_world.joints().get("j_prism_valid_unit").expect("prismatic joint").joint_type {
        mcp_cad_physics::joint::CadJointType::Prismatic { limits: Some(stored), .. } => {
            assert!(
                (stored[0] - (-0.05)).abs() < 1e-12 && (stored[1] - 0.10).abs() < 1e-12,
                "Prismatic joint limits must remain scaled by length_unit (mm -> m), got {stored:?}"
            );
        }
        ref other => panic!("Expected Prismatic with limits, got {other:?}"),
    }
}

#[tokio::test]
async fn test_mcp_p5_t51_coupled_sim_strict_validation_and_tolerance_units() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list schema documents tolerance + length_unit on fixed_faces and loads
    let list_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7400,
            "method": "tools/list"
        }),
    )
    .await;
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools must be an array");
    let bake_tool = tools
        .iter()
        .find(|t| t["name"] == "bake_coupled_simulation")
        .expect("bake_coupled_simulation tool must exist");
    let fixed_desc = bake_tool["inputSchema"]["properties"]["fixed_faces"]["description"]
        .as_str()
        .expect("fixed_faces description");
    let loads_desc = bake_tool["inputSchema"]["properties"]["loads"]["description"]
        .as_str()
        .expect("loads description");
    assert!(
        fixed_desc.contains("tolerance") && fixed_desc.contains("length_unit"),
        "fixed_faces description must document tolerance in active length_unit, got: {fixed_desc}"
    );
    assert!(
        loads_desc.contains("tolerance") && loads_desc.contains("length_unit"),
        "loads description must document tolerance in active length_unit, got: {loads_desc}"
    );

    // 2. Create a simple beam part (100x20x20 mm)
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7401,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "p5t51_beam",
                        "name": "P5-T51 Beam",
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await,
    );
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7402,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "p5t51_beam",
                        "primitive_type": "box",
                        "params": { "width": 100.0, "height": 20.0, "depth": 20.0 }
                    }
                }
            }),
        )
        .await,
    );

    // 3. Reject negative / non-numeric / non-integer parameters in bake_coupled_simulation
    let invalid_bake_cases: Vec<(&str, Value)> = vec![
        ("contact_friction", json!(-0.5)),
        ("contact_friction", json!("0.2")),
        ("max_frames", json!(-1)),
        ("max_frames", json!(4.5)),
        ("max_frames", json!("10")),
        ("dt_ms", json!("1.0")),
        ("dt_min_ms", json!("0.01")),
        ("dt_max_ms", json!(false)),
        ("output_fps", json!("60")),
        ("hht_alpha", json!("-0.05")),
        ("wait_timeout_ms", json!(-10)),
        ("wait_timeout_ms", json!("30000")),
        ("duration_s", json!("0.02")),
    ];
    for (idx, (param, bad_val)) in invalid_bake_cases.into_iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7410 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "part_ids": ["p5t51_beam"],
                        param: bad_val
                    }
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"], true,
            "bake_coupled_simulation must reject {param}={bad_val}: {resp:?}"
        );
        let env: Value = serde_json::from_str(
            resp["result"]["content"][0]["text"]
                .as_str()
                .expect("error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(env["error"]["param"], param);
    }

    // Also reject invalid wait_timeout_ms on action='status'
    let bad_status_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7440,
            "method": "tools/call",
            "params": {
                "name": "bake_coupled_simulation",
                "arguments": {
                    "action": "status",
                    "wait_timeout_ms": -50
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_status_resp["result"]["isError"], true);
    let bad_status_env: Value = serde_json::from_str(
        bad_status_resp["result"]["content"][0]["text"]
            .as_str()
            .expect("status error text"),
    )
    .expect("ErrorEnvelope JSON");
    assert_eq!(bad_status_env["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(bad_status_env["error"]["param"], "wait_timeout_ms");

    // 4. Reject invalid fixed_faces[].tolerance and loads[].tolerance
    let bad_tol_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7441,
            "method": "tools/call",
            "params": {
                "name": "bake_coupled_simulation",
                "arguments": {
                    "action": "bake",
                    "part_ids": ["p5t51_beam"],
                    "fixed_faces": [{"part_id": "p5t51_beam", "face": "min_x", "tolerance": -2.0}]
                }
            }
        }),
    )
    .await;
    assert_eq!(bad_tol_resp["result"]["isError"], true);
    let bad_tol_env: Value = serde_json::from_str(
        bad_tol_resp["result"]["content"][0]["text"]
            .as_str()
            .expect("tolerance error text"),
    )
    .expect("ErrorEnvelope JSON");
    assert_eq!(bad_tol_env["error"]["code"], "INVALID_ARGUMENT");
    assert_eq!(bad_tol_env["error"]["param"], "fixed_faces[].tolerance");

    // 5. Run a quick valid bake with mm tolerance (2.0 mm => 0.002 m), then validate query_simulation_frame
    let bake = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7450,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "accuracy_level": "standard",
                        "part_ids": ["p5t51_beam"],
                        "duration_s": 0.004,
                        "dt_ms": 1.0,
                        "enable_fracture": false,
                        "length_unit": "mm",
                        "fixed_faces": [{"part_id": "p5t51_beam", "face": "min_x", "tolerance": 2.0}],
                        "loads": [{"part_id": "p5t51_beam", "face": "max_x", "force": [0.0, -250.0, 0.0], "tolerance": 2.0}]
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bake["status"], "completed");
    let sim_id = bake["simulation_id"].as_str().expect("simulation_id");

    // Negative frame_index must return FRAME_OUT_OF_RANGE with param == "frame_index"
    let neg_frame_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7451,
            "method": "tools/call",
            "params": {
                "name": "query_simulation_frame",
                "arguments": {
                    "simulation_id": sim_id,
                    "frame_index": -1
                }
            }
        }),
    )
    .await;
    assert_eq!(neg_frame_resp["result"]["isError"], true);
    let neg_frame_env: Value = serde_json::from_str(
        neg_frame_resp["result"]["content"][0]["text"]
            .as_str()
            .expect("neg frame text"),
    )
    .expect("ErrorEnvelope JSON");
    assert_eq!(neg_frame_env["error"]["code"], "FRAME_OUT_OF_RANGE");
    assert_eq!(neg_frame_env["error"]["param"], "frame_index");

    // Non-integer frame_index and non-numeric time_s must return INVALID_ARGUMENT
    for (idx, (param, bad_val)) in [
        ("frame_index", json!(1.5)),
        ("frame_index", json!("0")),
        ("frame_index", json!(true)),
        ("time_s", json!("0.001")),
        ("time_s", json!(-0.01)),
    ]
    .into_iter()
    .enumerate()
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7460 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "query_simulation_frame",
                    "arguments": {
                        "simulation_id": sim_id,
                        param: bad_val
                    }
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"], true,
            "query_simulation_frame must reject {param}={bad_val}: {resp:?}"
        );
        let env: Value = serde_json::from_str(
            resp["result"]["content"][0]["text"]
                .as_str()
                .expect("query error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(env["error"]["param"], param);
    }

    // Explicit null frame_index must still return the latest solved frame
    let latest = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7470,
                "method": "tools/call",
                "params": {
                    "name": "query_simulation_frame",
                    "arguments": {
                        "simulation_id": sim_id,
                        "frame_index": null
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(latest["simulation_id"], sim_id);
    assert_eq!(
        latest["frame_index"].as_u64().unwrap(),
        latest["total_frames"].as_u64().unwrap() - 1
    );
}

#[tokio::test]
async fn test_mcp_p5_t58_bake_coupled_simulation_initial_overlap_mode_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list exposes initial_overlap_mode and initial_overlap_ramp_ms on bake_coupled_simulation
    let list_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7500,
            "method": "tools/list"
        }),
    )
    .await;
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools must be an array");
    let bake_tool = tools
        .iter()
        .find(|t| t["name"] == "bake_coupled_simulation")
        .expect("bake_coupled_simulation tool must exist");
    let props = &bake_tool["inputSchema"]["properties"];
    assert_eq!(props["initial_overlap_mode"]["type"], json!("string"));
    assert_eq!(
        props["initial_overlap_mode"]["enum"],
        json!(["offset", "ramp_in", "strict"])
    );
    assert_eq!(props["initial_overlap_ramp_ms"]["type"], json!("number"));
    let ramp_desc = props["initial_overlap_ramp_ms"]["description"]
        .as_str()
        .expect("initial_overlap_ramp_ms description");
    assert!(
        ramp_desc.contains("milliseconds") && ramp_desc.contains("(ms"),
        "initial_overlap_ramp_ms description must document milliseconds (ms), got: {ramp_desc}"
    );

    // 2. Create two slightly overlapping blocks (by 0.25 mm along X) to verify initial_overlap_mode behavior end-to-end
    for (idx, (pid, x_mm)) in [("p5t58_block_a", 0.0), ("p5t58_block_b", 19.75)]
        .into_iter()
        .enumerate()
    {
        let _ = parse_content(
            &rpc_call(
                &state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 7501 + (idx as i64) * 2,
                    "method": "tools/call",
                    "params": {
                        "name": "create_part",
                        "arguments": {
                            "part_id": pid,
                            "name": pid,
                            "material": "steel_structural_aisi1020"
                        }
                    }
                }),
            )
            .await,
        );
        let _ = parse_content(
            &rpc_call(
                &state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 7502 + (idx as i64) * 2,
                    "method": "tools/call",
                    "params": {
                        "name": "add_feature_primitive",
                        "arguments": {
                            "part_id": pid,
                            "primitive_type": "box",
                            "params": {
                                "width": 20.0,
                                "height": 20.0,
                                "depth": 20.0,
                                "position": [x_mm, 0.0, 0.0]
                            }
                        }
                    }
                }),
            )
            .await,
        );
    }

    // 3. Reject invalid initial_overlap_mode and initial_overlap_ramp_ms via JSON-RPC ErrorEnvelope
    let invalid_cases: Vec<(&str, Value)> = vec![
        ("initial_overlap_mode", json!("invalid_mode")),
        ("initial_overlap_mode", json!(42)),
        ("initial_overlap_mode", json!(true)),
        ("initial_overlap_ramp_ms", json!(0.0)),
        ("initial_overlap_ramp_ms", json!(-2.0)),
        ("initial_overlap_ramp_ms", json!("1.0")),
    ];
    for (idx, (param, bad_val)) in invalid_cases.into_iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7510 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "part_ids": ["p5t58_block_a", "p5t58_block_b"],
                        param: bad_val
                    }
                }
            }),
        )
        .await;
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT");
        assert_eq!(env.error.param.as_deref(), Some(param));
    }

    // 4. Run bake_coupled_simulation with initial_overlap_mode="ramp_in" and initial_overlap_ramp_ms=1.0
    let bake_ramp = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7520,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "accuracy_level": "standard",
                        "part_ids": ["p5t58_block_a", "p5t58_block_b"],
                        "duration_s": 0.002,
                        "dt_ms": 1.0,
                        "enable_fracture": false,
                        "initial_overlap_mode": "ramp_in",
                        "initial_overlap_ramp_ms": 1.0,
                        "fixed_faces": [{"part_id": "p5t58_block_a", "face": "min_x"}]
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bake_ramp["status"], "completed");
    let events = bake_ramp["events"].as_array().expect("events array");
    let overlap_ev = events
        .iter()
        .find(|e| e["kind"] == "initial_contact_overlap")
        .expect("expected initial_contact_overlap diagnostic event");
    let desc = overlap_ev["description"].as_str().unwrap_or("");
    assert!(
        desc.contains("RampIn"),
        "Expected RampIn mode in initial_contact_overlap event description, got: {desc}"
    );
}

#[tokio::test]
async fn test_mcp_p5_t104_face_splitting_options_and_telemetry_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Verify tools/list exposes FaceSplitting options on bake_coupled_simulation
    let list_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7800,
            "method": "tools/list"
        }),
    )
    .await;
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools must be an array");
    let bake_tool = tools
        .iter()
        .find(|t| t["name"] == "bake_coupled_simulation")
        .expect("bake_coupled_simulation tool must exist");
    let props = &bake_tool["inputSchema"]["properties"];
    assert_eq!(props["fracture_topology_mode"]["type"], json!("string"));
    assert_eq!(
        props["fracture_topology_mode"]["enum"],
        json!(["element_erosion", "face_splitting"])
    );
    assert_eq!(props["face_split_normal_alignment"]["type"], json!("number"));
    assert_eq!(props["crack_max_penetration_tol"]["type"], json!("number"));
    assert_eq!(
        props["crack_self_contact_friction"]["type"],
        json!("number")
    );
    let pen_tol_desc = props["crack_max_penetration_tol"]["description"]
        .as_str()
        .expect("crack_max_penetration_tol description");
    assert!(
        pen_tol_desc.contains("length_unit") && pen_tol_desc.contains("mm"),
        "crack_max_penetration_tol must document active length_unit, got: {pen_tol_desc}"
    );

    // 2. Define a quasi-brittle material (avoiding coarse-mesh Bazant snap-back) & create notched cantilever beam
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7801,
                "method": "tools/call",
                "params": {
                    "name": "define_material",
                    "arguments": {
                        "id": "p5t104_quasibrittle",
                        "name": "P5-T104 Quasi-Brittle Ceramic",
                        "young_modulus_gpa": 64.0,
                        "poisson_ratio": 0.2,
                        "yield_strength_mpa": 65.0,
                        "ultimate_strength_mpa": 65.0,
                        "hardening_modulus_pa": 0.0,
                        "fracture_strain": 0.002,
                        "fracture_energy_j_m2": 250.0,
                        "density_kg_m3": 2230.0,
                        "failure_mode": "brittle"
                    }
                }
            }),
        )
        .await,
    );

    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7802,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "p5t104_beam",
                        "name": "Brittle Beam",
                        "material": "p5t104_quasibrittle"
                    }
                }
            }),
        )
        .await,
    );
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7803,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "p5t104_beam",
                        "primitive_type": "box",
                        "params": {
                            "width": 60.0,
                            "height": 16.0,
                            "depth": 12.0
                        }
                    }
                }
            }),
        )
        .await,
    );
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7804,
                "method": "tools/call",
                "params": {
                    "name": "cut_hole",
                    "arguments": {
                        "part_id": "p5t104_beam",
                        "position": [0.0, 6.0, 0.0],
                        "direction": [0.0, 0.0, 1.0],
                        "radius": 3.0,
                        "through": true
                    }
                }
            }),
        )
        .await,
    );

    // 3. Reject invalid FaceSplitting parameters via JSON-RPC ErrorEnvelope
    let invalid_cases: Vec<(&str, Value)> = vec![
        ("fracture_topology_mode", json!("crack_magic")),
        ("fracture_topology_mode", json!(123)),
        ("face_split_normal_alignment", json!(-0.1)),
        ("face_split_normal_alignment", json!(1.2)),
        ("face_split_normal_alignment", json!("0.35")),
        ("crack_max_penetration_tol", json!(0.0)),
        ("crack_max_penetration_tol", json!(-0.01)),
        ("crack_max_penetration_tol", json!("0.01")),
        ("crack_self_contact_friction", json!(-0.2)),
        ("crack_self_contact_friction", json!(false)),
    ];
    for (idx, (param, bad_val)) in invalid_cases.into_iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7810 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "part_ids": ["p5t104_beam"],
                        param: bad_val
                    }
                }
            }),
        )
        .await;
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT");
        assert_eq!(env.error.param.as_deref(), Some(param));
    }

    // 4. Run bake_coupled_simulation in FaceSplitting mode with reversing bending load
    let bake = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7830,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "accuracy_level": "standard",
                        "mesh_density": "medium",
                        "part_ids": ["p5t104_beam"],
                        "duration_s": 0.004,
                        "dt_ms": 0.5,
                        "mass_matrix": "lumped",
                        "enable_plasticity": false,
                        "enable_fracture": true,
                        "enable_contact": false,
                        "fracture_topology_mode": "face_splitting",
                        "face_split_normal_alignment": 0.35,
                        "crack_max_penetration_tol": 0.01,
                        "crack_self_contact_friction": 0.0,
                        "length_unit": "mm",
                        "fixed_faces": [{"part_id": "p5t104_beam", "face": "min_x"}],
                        "loads": [{"part_id": "p5t104_beam", "face": "max_x", "force": [0.0, -900.0, 0.0]}],
                        "force_curve": { "type": "sine", "frequency_hz": 125.0, "amplitude": 1.0 }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bake["status"], "completed");
    assert_eq!(bake["fracture_topology_mode"], "face_splitting");
    let total_split_faces = bake["total_split_faces"]
        .as_u64()
        .expect("total_split_faces must be an integer");
    assert!(
        total_split_faces > 0,
        "Expected FaceSplitting to split interior faces on brittle beam, got bake={bake:?}"
    );
    let max_pen_summary = bake["max_crack_self_penetration_m"]
        .as_f64()
        .expect("max_crack_self_penetration_m must be a number");
    assert!(max_pen_summary.is_finite() && max_pen_summary >= 0.0);
    let events = bake["events"].as_array().expect("events array");
    assert!(
        events.iter().any(|e| e["kind"] == "face_splitting"),
        "Expected 'face_splitting' event in bake events: {events:?}"
    );
    assert!(
        events.iter().all(|e| e["kind"] != "element_erosion"),
        "FaceSplitting must not emit 'element_erosion' events"
    );

    let sim_id = bake["simulation_id"].as_str().expect("simulation_id");
    let frame = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 7831,
                "method": "tools/call",
                "params": {
                    "name": "query_simulation_frame",
                    "arguments": {
                        "simulation_id": sim_id,
                        "include_mesh_fields": false
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(frame["fracture_topology_mode"], "face_splitting");
    let part_frame = &frame["parts"][0];
    assert_eq!(part_frame["eroded_element_count"], 0);
    assert!(
        part_frame["split_face_count"].as_u64().unwrap() > 0,
        "Expected split_face_count > 0 in final frame: {part_frame:?}"
    );
    assert!(part_frame["max_crack_self_penetration_m"].is_number());
    assert!(part_frame["crack_self_contact_force_n"].is_number());
}

/// verifies P5-T123: full crack open -> close cycle through `bake_coupled_simulation` in
/// `fracture_topology_mode: "face_splitting"` with the default (undamped) accuracy preset must
/// converge to `status: "completed"` with active crack-bank self-contact and bounded penetration.
#[tokio::test]
async fn test_mcp_p5_t123_face_splitting_full_open_close_cycle_converges_without_rayleigh() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let setup_calls = vec![
        (
            "define_material",
            json!({
                "id": "p5t123_quasibrittle",
                "name": "P5-T123 Quasi-Brittle Ceramic",
                "young_modulus_gpa": 64.0,
                "poisson_ratio": 0.2,
                "yield_strength_mpa": 65.0,
                "ultimate_strength_mpa": 65.0,
                "hardening_modulus_pa": 0.0,
                "fracture_strain": 0.002,
                "fracture_energy_j_m2": 250.0,
                "density_kg_m3": 2230.0,
                "failure_mode": "brittle"
            }),
        ),
        (
            "create_part",
            json!({
                "part_id": "p5t123_beam",
                "name": "Brittle Beam",
                "material": "p5t123_quasibrittle"
            }),
        ),
        (
            "add_feature_primitive",
            json!({
                "part_id": "p5t123_beam",
                "primitive_type": "box",
                "params": { "width": 60.0, "height": 16.0, "depth": 12.0 }
            }),
        ),
        (
            "cut_hole",
            json!({
                "part_id": "p5t123_beam",
                "position": [0.0, 6.0, 0.0],
                "direction": [0.0, 0.0, 1.0],
                "radius": 3.0,
                "through": true
            }),
        ),
    ];
    for (idx, (name, arguments)) in setup_calls.into_iter().enumerate() {
        let _ = parse_content(
            &rpc_call(
                &state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 7900 + idx as i64,
                    "method": "tools/call",
                    "params": { "name": name, "arguments": arguments }
                }),
            )
            .await,
        );
    }

    // Full sine period at 125 Hz (8 ms): downward half-cycle opens the notch crack, the upward
    // half-cycle closes the split banks under compression (active AL self-contact, `al_iter >= 1`).
    // No Rayleigh damping is passed: the default `standard` preset must converge on its own.
    let pen_tol_mm = 0.01_f64;
    let bake_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 7920,
            "method": "tools/call",
            "params": {
                "name": "bake_coupled_simulation",
                "arguments": {
                    "action": "bake",
                    "accuracy_level": "standard",
                    "mesh_density": "medium",
                    "part_ids": ["p5t123_beam"],
                    "duration_s": 0.008,
                    "dt_ms": 0.5,
                    "mass_matrix": "lumped",
                    "enable_plasticity": false,
                    "enable_fracture": true,
                    "enable_contact": false,
                    "fracture_topology_mode": "face_splitting",
                    "face_split_normal_alignment": 0.35,
                    "crack_max_penetration_tol": pen_tol_mm,
                    "crack_self_contact_friction": 0.0,
                    "length_unit": "mm",
                    "fixed_faces": [{"part_id": "p5t123_beam", "face": "min_x"}],
                    "loads": [{"part_id": "p5t123_beam", "face": "max_x", "force": [0.0, -900.0, 0.0]}],
                    "force_curve": { "type": "sine", "frequency_hz": 125.0, "amplitude": 1.0 }
                }
            }
        }),
    )
    .await;
    let bake = parse_content(&bake_resp);
    assert_eq!(bake["status"], "completed", "bake={bake:?}");
    assert_eq!(bake["fracture_topology_mode"], "face_splitting");
    assert!(
        bake["total_split_faces"].as_u64().unwrap_or(0) > 0,
        "Opening half-cycle must split interior faces, bake={bake:?}"
    );
    let max_pen_m = bake["max_crack_self_penetration_m"]
        .as_f64()
        .expect("max_crack_self_penetration_m must be a number");
    assert!(
        max_pen_m.is_finite() && max_pen_m <= pen_tol_mm * 1e-3,
        "Crack self-penetration {max_pen_m:.3e} m exceeded tolerance {:.3e} m",
        pen_tol_mm * 1e-3
    );
    let duration = bake["duration_s"].as_f64().unwrap_or(0.0);
    assert!(
        (duration - 0.008).abs() <= 1e-9,
        "Bake must run the full open/close cycle to the end, bake={bake:?}"
    );

    let sim_id = bake["simulation_id"].as_str().expect("simulation_id");
    let frame_count = bake["frame_count"].as_u64().expect("frame_count") as usize;
    assert!(frame_count >= 2, "Expected multiple frames, bake={bake:?}");
    let mut peak_crack_force_n = 0.0_f64;
    let mut last_time_s = 0.0_f64;
    for idx in 0..frame_count {
        let frame = parse_content(
            &rpc_call(
                &state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 7930 + idx as i64,
                    "method": "tools/call",
                    "params": {
                        "name": "query_simulation_frame",
                        "arguments": {
                            "simulation_id": sim_id,
                            "frame_index": idx,
                            "include_mesh_fields": false
                        }
                    }
                }),
            )
            .await,
        );
        let part = &frame["parts"][0];
        assert_eq!(part["eroded_element_count"], 0);
        let pen = part["max_crack_self_penetration_m"].as_f64().unwrap_or(0.0);
        assert!(pen <= pen_tol_mm * 1e-3, "frame {idx} penetration {pen:.3e} m");
        peak_crack_force_n =
            peak_crack_force_n.max(part["crack_self_contact_force_n"].as_f64().unwrap_or(0.0));
        last_time_s = last_time_s.max(frame["time_s"].as_f64().unwrap_or(0.0));
    }
    assert!(
        peak_crack_force_n > 0.0,
        "Closing half-cycle must activate crack-bank self-contact (crack_self_contact_force_n > 0)"
    );
    assert!(
        last_time_s >= 0.008 - 1e-6,
        "Last cached frame must reach the end of the open/close cycle, got t = {last_time_s}"
    );
}

#[tokio::test]
async fn test_mcp_sculpt_primitives_subdivide_stroke_and_project_roundtrip() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Create clay sphere part in default 'mm' units
    parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9801,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "sculpt_head",
                        "name": "Sculpt Bust",
                        "material": "pla_filament_3dprint"
                    }
                }
            }),
        )
        .await,
    );

    let add_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9802,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "sculpt_head",
                        "primitive_type": "sculpt_clay_sphere",
                        "params": { "radius": 36.0, "subdivisions": 2 }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(add_res["primitive_type"], "sculpt_clay_sphere");

    // 2. Subdivide 1x (320 -> 1280 tris)
    let sub_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9803,
                "method": "tools/call",
                "params": {
                    "name": "subdivide_mesh",
                    "arguments": {
                        "part_id": "sculpt_head",
                        "iterations": 1,
                        "smooth_factor": 0.12
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(sub_res["triangles_count"], 1280);

    // 3. Apply a symmetric clay_buildup stroke with dyntopo in 'mm' and another in 'm'
    let stroke_mm = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9804,
                "method": "tools/call",
                "params": {
                    "name": "sculpt_stroke",
                    "arguments": {
                        "part_id": "sculpt_head",
                        "brush": "clay_buildup",
                        "radius_mm": 14.0,
                        "strength": 0.65,
                        "symmetry_x": true,
                        "radial_count": 2,
                        "dyntopo_enabled": true,
                        "points": [{
                            "position": [16.0, 0.0, 32.0],
                            "normal": [0.45, 0.0, 0.89],
                            "delta": [1.0, 0.0, 2.0]
                        }]
                    }
                }
            }),
        )
        .await,
    );
    assert!(stroke_mm["triangles_count"].as_u64().unwrap() >= 1280);

    let stroke_m = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9805,
                "method": "tools/call",
                "params": {
                    "name": "sculpt_stroke",
                    "arguments": {
                        "part_id": "sculpt_head",
                        "brush": "inflate",
                        "radius_mm": 12.0,
                        "strength": 0.45,
                        "symmetry_x": true,
                        "dyntopo_enabled": true,
                        "length_unit": "m",
                        "points": [{
                            "position": [0.0, 0.015, 0.032],
                            "normal": [0.0, 0.42, 0.90]
                        }]
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(stroke_m["length_unit"], "m");

    // 4. Validate mesh watertightness and save/load roundtrip
    let val_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9806,
                "method": "tools/call",
                "params": {
                    "name": "validate_mesh",
                    "arguments": { "part_id": "sculpt_head" }
                }
            }),
        )
        .await,
    );
    assert_eq!(val_res["topology"]["is_watertight"], true);
    assert_eq!(val_res["topology"]["non_manifold_edges_count"], 0);

    let proj_path = std::env::temp_dir().join(format!("sculpt_project_{}.json", uuid::Uuid::new_v4()));
    parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9807,
                "method": "tools/call",
                "params": {
                    "name": "save_project",
                    "arguments": { "path": proj_path.to_str().unwrap() }
                }
            }),
        )
        .await,
    );

    let state2 = EngineState::new().unwrap().into_shared();
    parse_content(
        &rpc_call(
            &state2,
            json!({
                "jsonrpc": "2.0",
                "id": 9808,
                "method": "tools/call",
                "params": {
                    "name": "load_project",
                    "arguments": { "path": proj_path.to_str().unwrap() }
                }
            }),
        )
        .await,
    );
    let _ = std::fs::remove_file(&proj_path);

    let tree_res = parse_content(
        &rpc_call(
            &state2,
            json!({
                "jsonrpc": "2.0",
                "id": 9809,
                "method": "tools/call",
                "params": {
                    "name": "get_feature_tree",
                    "arguments": { "part_id": "sculpt_head" }
                }
            }),
        )
        .await,
    );
    assert_eq!(tree_res["dag"].as_array().unwrap().len(), 4);

    // 5. Verify sculpt_bust_blank primitive too
    parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9810,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "sculpt_bust",
                        "name": "Bust Blank",
                        "material": "pla_filament_3dprint"
                    }
                }
            }),
        )
        .await,
    );
    let bust_res = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9811,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "sculpt_bust",
                        "primitive_type": "sculpt_bust_blank",
                        "params": { "scale": 40.0, "subdivisions": 2 }
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bust_res["primitive_type"], "sculpt_bust_blank");
}

#[tokio::test]
async fn test_mcp_p5_t64_import_stl_early_validation_and_create_part_is_fixed_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("content[0].text must be string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 1. create_part rejects non-boolean non-null `is_fixed` with INVALID_ARGUMENT (param: "is_fixed")
    for (idx, bad_fixed) in [json!("true"), json!("false"), json!(1), json!(0), json!([]), json!({})]
        .iter()
        .enumerate()
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9900 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "name": "Bracket",
                        "material": "aluminum_6061_t6",
                        "is_fixed": bad_fixed
                    }
                }
            }),
        )
        .await;
        assert_eq!(resp["result"]["isError"], true, "bad_fixed={bad_fixed}: {resp:?}");
        let env = parse_content(&resp);
        assert_eq!(env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(env["error"]["param"], "is_fixed");
    }

    // Create one baseline part with explicit `is_fixed: null` (must default to false)
    let create_ok = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9910,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "p5t64_existing",
                    "name": "P5T64 Baseline",
                    "material": "aluminum_6061_t6",
                    "is_fixed": null
                }
            }
        }),
    )
    .await;
    assert_ne!(create_ok["result"]["isError"], true);
    let create_data = parse_content(&create_ok);
    assert_eq!(create_data["is_fixed"], false);

    // 2. import_stl rejects empty/whitespace/wrong-type/reserved/duplicate/unknown-material
    //    BEFORE filesystem I/O (using a nonexistent STL path so IO_ERROR must NOT trigger).
    let nonexistent_stl = "./output/nonexistent_p5t64_contract.stl";
    let invalid_cases = [
        ("INVALID_ARGUMENT", "filepath", json!({})),
        ("INVALID_ARGUMENT", "filepath", json!({ "filepath": "" })),
        ("INVALID_ARGUMENT", "filepath", json!({ "filepath": "   " })),
        ("INVALID_ARGUMENT", "filepath", json!({ "filepath": 123 })),
        ("INVALID_ARGUMENT", "file_path", json!({ "file_path": "  " })),
        ("INVALID_ARGUMENT", "file_path", json!({ "file_path": false })),
        ("INVALID_ARGUMENT", "file_path", json!({ "filepath": nonexistent_stl, "file_path": "" })),
        ("INVALID_ARGUMENT", "name", json!({ "filepath": nonexistent_stl, "name": "" })),
        ("INVALID_ARGUMENT", "name", json!({ "filepath": nonexistent_stl, "name": "   " })),
        ("INVALID_ARGUMENT", "name", json!({ "filepath": nonexistent_stl, "name": 42 })),
        ("INVALID_ARGUMENT", "part_id", json!({ "filepath": nonexistent_stl, "part_id": "" })),
        ("INVALID_ARGUMENT", "part_id", json!({ "filepath": nonexistent_stl, "id": "  " })),
        ("INVALID_ARGUMENT", "part_id", json!({ "filepath": nonexistent_stl, "part_id": 123 })),
        ("INVALID_ARGUMENT", "part_id", json!({ "filepath": nonexistent_stl, "part_id": "  ground  " })),
        ("INVALID_ARGUMENT", "part_id", json!({ "filepath": nonexistent_stl, "id": "WORLD" })),
        ("INVALID_ARGUMENT", "material", json!({ "filepath": nonexistent_stl, "material": "" })),
        ("INVALID_ARGUMENT", "material", json!({ "filepath": nonexistent_stl, "material": 99 })),
        ("INVALID_ARGUMENT", "is_fixed", json!({ "filepath": nonexistent_stl, "is_fixed": "true" })),
        ("INVALID_ARGUMENT", "is_fixed", json!({ "filepath": nonexistent_stl, "is_fixed": 1 })),
        ("PART_ALREADY_EXISTS", "part_id", json!({ "filepath": nonexistent_stl, "part_id": "  p5t64_existing  " })),
        ("UNKNOWN_MATERIAL", "material", json!({ "filepath": nonexistent_stl, "material": "vibranium" })),
    ];

    for (idx, (expected_code, expected_param, bad_args)) in invalid_cases.iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9920 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "import_stl",
                    "arguments": bad_args
                }
            }),
        )
        .await;
        assert_eq!(resp["result"]["isError"], true, "args={bad_args}: {resp:?}");
        let env = parse_content(&resp);
        assert_eq!(env["error"]["code"], *expected_code, "args={bad_args}: {env:?}");
        assert_eq!(env["error"]["param"], *expected_param, "args={bad_args}: {env:?}");
    }

    // Scene still contains only the single baseline part
    let list_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9960,
            "method": "tools/call",
            "params": { "name": "list_parts", "arguments": {} }
        }),
    )
    .await;
    assert_eq!(parse_content(&list_resp)["parts_count"], 1);

    // 3. Export a valid STL and import via `filepath: null` + `file_path` + `is_fixed: null`
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9961,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "p5t64_existing",
                    "primitive_type": "box",
                    "params": { "width": 20.0, "height": 15.0, "depth": 10.0 }
                }
            }
        }),
    )
    .await;

    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p5t64_contract_{}", uuid::Uuid::new_v4().simple()));
    let stl_path = tmp_dir.join("p5t64_contract.stl");
    let exp_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9962,
            "method": "tools/call",
            "params": {
                "name": "export_stl",
                "arguments": {
                    "part_id": "p5t64_existing",
                    "filepath": stl_path.to_str().unwrap(),
                    "binary": true
                }
            }
        }),
    )
    .await;
    assert_ne!(exp_resp["result"]["isError"], true);

    let imp_ok = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9963,
            "method": "tools/call",
            "params": {
                "name": "import_stl",
                "arguments": {
                    "filepath": null,
                    "file_path": stl_path.to_str().unwrap(),
                    "part_id": "  p5t64_imported  ",
                    "name": "  Contract STL  ",
                    "material": null,
                    "is_fixed": null
                }
            }
        }),
    )
    .await;
    assert_ne!(imp_ok["result"]["isError"], true, "imp_ok={imp_ok:?}");
    let imp_data = parse_content(&imp_ok);
    assert_eq!(imp_data["part_id"], "p5t64_imported");
    assert_eq!(imp_data["name"], "Contract STL");
    assert_eq!(imp_data["is_fixed"], false);

    let _ = std::fs::remove_dir_all(tmp_dir);
}

#[tokio::test]
async fn test_mcp_p5_t75_create_joint_null_gear_params_and_transactional_physics_world() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    for (idx, (pid, radius)) in [
        ("p5t75_gear_a", 20.0),
        ("p5t75_gear_b", 40.0),
        ("p5t75_gear_c", 30.0),
    ]
    .into_iter()
    .enumerate()
    {
        let cp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9970 + idx as i64 * 2,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": pid,
                        "name": pid,
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await;
        assert_ne!(cp["result"]["isError"], true);

        let ap = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9971 + idx as i64 * 2,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": pid,
                        "primitive_type": "cylinder",
                        "params": { "radius": radius, "height": 15.0 }
                    }
                }
            }),
        )
        .await;
        assert_ne!(ap["result"]["isError"], true);
    }

    // 1. Invalid arguments (ratio: null + only teeth_a, zero axis, inverted limits) must fail
    //    without leaving parts registered in state.physics_world.
    for (idx, (args, expected_code, expected_param)) in [
        (
            json!({
                "joint_type": "gear",
                "part_a": "p5t75_gear_a",
                "part_b": "p5t75_gear_b",
                "ratio": null,
                "teeth_a": 20,
                "teeth_b": null
            }),
            "INVALID_ARGUMENT",
            "teeth_b",
        ),
        (
            json!({
                "joint_type": "gear",
                "part_a": "p5t75_gear_a",
                "part_b": "p5t75_gear_b",
                "ratio": null,
                "teeth_a": null,
                "teeth_b": 40
            }),
            "INVALID_ARGUMENT",
            "teeth_a",
        ),
        (
            json!({
                "joint_type": "revolute",
                "part_a": "p5t75_gear_a",
                "part_b": "p5t75_gear_b",
                "axis": [0.0, 0.0, 0.0]
            }),
            "INVALID_JOINT_CONFIGURATION",
            "axis",
        ),
        (
            json!({
                "joint_type": "revolute",
                "part_a": "p5t75_gear_a",
                "part_b": "p5t75_gear_b",
                "limits": [30.0, -30.0]
            }),
            "INVALID_JOINT_CONFIGURATION",
            "limits",
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let err_resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9980 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "create_joint",
                    "arguments": args
                }
            }),
        )
        .await;
        assert_eq!(err_resp["result"]["isError"], true);
        let env: Value = serde_json::from_str(
            err_resp["result"]["content"][0]["text"]
                .as_str()
                .expect("error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], expected_code);
        assert_eq!(env["error"]["param"], expected_param);

        let guard = state.read();
        assert!(!guard.physics_world.has_part("p5t75_gear_a"));
        assert!(!guard.physics_world.has_part("p5t75_gear_b"));
        assert!(guard.physics_world.joints().is_empty());
    }

    // 2. ratio: null with valid teeth_a/teeth_b -> computes teeth_a / teeth_b
    let teeth_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9990,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_p5t75_teeth",
                    "joint_type": "gear",
                    "part_a": "p5t75_gear_a",
                    "part_b": "p5t75_gear_b",
                    "ratio": null,
                    "teeth_a": 24,
                    "teeth_b": 48
                }
            }
        }),
    )
    .await;
    assert_ne!(teeth_resp["result"]["isError"], true);
    {
        let guard = state.read();
        match guard.physics_world.joints()["j_p5t75_teeth"].joint_type {
            mcp_cad_physics::joint::CadJointType::Gear { ratio, .. } => {
                assert!((ratio - 0.5).abs() < 1e-12);
            }
            ref other => panic!("Expected Gear joint, got {other:?}"),
        }
    }

    // 3. ratio: null, teeth_a: null, teeth_b: null -> defaults to 1.0
    let default_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 9991,
            "method": "tools/call",
            "params": {
                "name": "create_joint",
                "arguments": {
                    "joint_id": "j_p5t75_default",
                    "joint_type": "gear",
                    "part_a": "p5t75_gear_a",
                    "part_b": "p5t75_gear_c",
                    "ratio": null,
                    "teeth_a": null,
                    "teeth_b": null
                }
            }
        }),
    )
    .await;
    assert_ne!(default_resp["result"]["isError"], true);
    {
        let guard = state.read();
        match guard.physics_world.joints()["j_p5t75_default"].joint_type {
            mcp_cad_physics::joint::CadJointType::Gear { ratio, .. } => {
                assert!((ratio - 1.0).abs() < 1e-12);
            }
            ref other => panic!("Expected Gear joint, got {other:?}"),
        }
    }
}

#[tokio::test]
async fn test_mcp_p5_t84_coupled_sim_not_found_error_codes() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    // 1. Before any bake exists: query_simulation_frame and bake_coupled_simulation(status/cancel)
    //    must return structured SIMULATION_NOT_FOUND / JOB_NOT_FOUND codes.
    let empty_cases = [
        (
            "query_simulation_frame",
            json!({}),
            "SIMULATION_NOT_FOUND",
            "simulation_id",
        ),
        (
            "query_simulation_frame",
            json!({ "simulation_id": "nonexistent_sim_p5t84" }),
            "SIMULATION_NOT_FOUND",
            "simulation_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "status" }),
            "JOB_NOT_FOUND",
            "job_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "status", "job_id": "nonexistent_job_p5t84" }),
            "JOB_NOT_FOUND",
            "job_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "cancel" }),
            "JOB_NOT_FOUND",
            "job_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "cancel", "job_id": "nonexistent_job_p5t84" }),
            "JOB_NOT_FOUND",
            "job_id",
        ),
    ];

    for (idx, (tool_name, args, expected_code, expected_param)) in
        empty_cases.into_iter().enumerate()
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 9995 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": tool_name,
                    "arguments": args
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"], true,
            "{tool_name}({args}) must return isError=true: {resp:?}"
        );
        let env: Value = serde_json::from_str(
            resp["result"]["content"][0]["text"]
                .as_str()
                .expect("error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], expected_code);
        assert_eq!(env["error"]["param"], expected_param);
        assert_eq!(env["error"]["retryable"], false);
        assert!(
            !env["error"]["hint"]
                .as_str()
                .unwrap_or_default()
                .is_empty(),
            "hint must be non-empty"
        );
    }

    // 2. Create a part and run a quick bake so cached simulation & job records exist,
    //    then confirm explicit mismatched simulation_id / job_id still return exact codes.
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10010,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "p5t84_beam",
                        "name": "P5T84Beam",
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await,
    );
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10011,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "p5t84_beam",
                        "primitive_type": "box",
                        "params": { "width": 100.0, "height": 20.0, "depth": 20.0 }
                    }
                }
            }),
        )
        .await,
    );
    let bake = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10012,
                "method": "tools/call",
                "params": {
                    "name": "bake_coupled_simulation",
                    "arguments": {
                        "action": "bake",
                        "accuracy_level": "standard",
                        "part_ids": ["p5t84_beam"],
                        "duration_s": 0.002,
                        "dt_ms": 1.0,
                        "enable_contact": false,
                        "enable_plasticity": false,
                        "enable_fracture": false,
                        "fixed_faces": [{ "part_id": "p5t84_beam", "face": "min_x" }],
                        "loads": [{ "part_id": "p5t84_beam", "face": "max_x", "force": [0.0, -50.0, 0.0] }],
                        "wait_timeout_ms": 30000
                    }
                }
            }),
        )
        .await,
    );
    assert_eq!(bake["status"], "completed");

    let populated_cases = [
        (
            "query_simulation_frame",
            json!({ "simulation_id": "wrong_sim_id_p5t84" }),
            "SIMULATION_NOT_FOUND",
            "simulation_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "status", "job_id": "wrong_job_id_p5t84" }),
            "JOB_NOT_FOUND",
            "job_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "cancel", "job_id": "wrong_job_id_p5t84" }),
            "JOB_NOT_FOUND",
            "job_id",
        ),
    ];

    for (idx, (tool_name, args, expected_code, expected_param)) in
        populated_cases.into_iter().enumerate()
    {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10020 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": tool_name,
                    "arguments": args
                }
            }),
        )
        .await;
        assert_eq!(resp["result"]["isError"], true);
        let env: Value = serde_json::from_str(
            resp["result"]["content"][0]["text"]
                .as_str()
                .expect("error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], expected_code);
        assert_eq!(env["error"]["param"], expected_param);
    }
}

#[tokio::test]
async fn test_mcp_p5_t85_coupled_sim_strict_json_types() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10030,
                "method": "tools/call",
                "params": {
                    "name": "create_part",
                    "arguments": {
                        "part_id": "p5t85_beam",
                        "name": "P5T85Beam",
                        "material": "steel_structural_aisi1020"
                    }
                }
            }),
        )
        .await,
    );
    let _ = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10031,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "p5t85_beam",
                        "primitive_type": "box",
                        "params": { "width": 80.0, "height": 20.0, "depth": 20.0 }
                    }
                }
            }),
        )
        .await,
    );

    let invalid_cases = [
        (
            "bake_coupled_simulation",
            json!({ "action": 123 }),
            "action",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "status", "job_id": 123 }),
            "job_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "status", "wait_for_new_frame": "true" }),
            "wait_for_new_frame",
        ),
        (
            "bake_coupled_simulation",
            json!({ "action": "cancel", "job_id": false }),
            "job_id",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": "p5t85_beam" }),
            "part_ids",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "accuracy_level": 1 }),
            "accuracy_level",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "mass_matrix": true }),
            "mass_matrix",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "linear_solver": 42 }),
            "linear_solver",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "mesh_density": true }),
            "mesh_density",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "enable_fracture": "false" }),
            "enable_fracture",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "enable_plasticity": 0 }),
            "enable_plasticity",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "enable_contact": "true" }),
            "enable_contact",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "corotated": "true" }),
            "corotated",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "use_physics_joints": 1 }),
            "use_physics_joints",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "async_mode": "true" }),
            "async_mode",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "fixed_faces": "min_x" }),
            "fixed_faces",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "loads": "max_x" }),
            "loads",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "initial_velocities": "fast" }),
            "initial_velocities",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "force_curve": "constant" }),
            "force_curve",
        ),
        (
            "bake_coupled_simulation",
            json!({ "part_ids": ["p5t85_beam"], "force_curve": { "type": 123 } }),
            "force_curve.type",
        ),
        (
            "query_simulation_frame",
            json!({ "simulation_id": 123 }),
            "simulation_id",
        ),
        (
            "query_simulation_frame",
            json!({ "part_id": true }),
            "part_id",
        ),
        (
            "query_simulation_frame",
            json!({ "include_mesh_fields": "false" }),
            "include_mesh_fields",
        ),
        (
            "query_simulation_frame",
            json!({ "include_fragment_meshes": 0 }),
            "include_fragment_meshes",
        ),
    ];

    for (idx, (tool_name, args, expected_param)) in invalid_cases.into_iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 10040 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": tool_name,
                    "arguments": args
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"], true,
            "{tool_name}({args}) must fail with INVALID_ARGUMENT: {resp:?}"
        );
        let env: Value = serde_json::from_str(
            resp["result"]["content"][0]["text"]
                .as_str()
                .expect("error text"),
        )
        .expect("ErrorEnvelope JSON");
        assert_eq!(env["error"]["code"], "INVALID_ARGUMENT");
        assert_eq!(env["error"]["param"], expected_param);
    }
}

#[tokio::test]
async fn test_mcp_p5_t110_spur_gear_add_and_modify_strict_validation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let create_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11001,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "gear_p5_t110_rpc",
                    "name": "P5-T110 Spur Gear",
                    "material": "steel_structural_aisi1020"
                }
            }
        }),
    )
    .await;
    assert_ne!(create_resp["result"]["isError"], json!(true));

    // 1. Invalid add_feature_primitive("spur_gear") calls must return INVALID_ARGUMENT
    let add_invalid_cases = [
        (
            "pressure_angle_deg",
            json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 0.0 }),
        ),
        (
            "pressure_angle_deg",
            json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 90.0 }),
        ),
        (
            "pressure_angle_deg",
            json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": "20" }),
        ),
        (
            "pressure_angle",
            json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "pressure_angle_deg": 20.0, "pressure_angle": "bad" }),
        ),
        (
            "module",
            json!({ "module": 0.0, "teeth": 20, "face_width": 15.0 }),
        ),
        (
            "teeth",
            json!({ "module": 2.0, "teeth": 2, "face_width": 15.0 }),
        ),
        (
            "teeth",
            json!({ "module": 2.0, "teeth": 20.5, "face_width": 15.0 }),
        ),
        (
            "face_width",
            json!({ "module": 2.0, "teeth": 20, "face_width": -5.0 }),
        ),
        (
            "bore_diameter",
            json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "bore_diameter": -2.0 }),
        ),
        (
            "hub_diameter",
            json!({ "module": 2.0, "teeth": 20, "face_width": 15.0, "hub_diameter": "25" }),
        ),
    ];

    for (idx, (expected_param, bad_params)) in add_invalid_cases.iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 11010 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "add_feature_primitive",
                    "arguments": {
                        "part_id": "gear_p5_t110_rpc",
                        "primitive_type": "spur_gear",
                        "params": bad_params
                    }
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"],
            json!(true),
            "add_feature_primitive must reject {bad_params}"
        );
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT");
        assert_eq!(env.error.param.as_deref(), Some(*expected_param));
    }

    // 2. Valid add_feature_primitive("spur_gear") succeeds
    let add_ok_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11030,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "gear_p5_t110_rpc",
                    "primitive_type": "spur_gear",
                    "params": {
                        "module": 2.0,
                        "teeth": 20,
                        "face_width": 15.0,
                        "pressure_angle_deg": 20.0,
                        "bore_diameter": 10.0,
                        "keyway_width": null
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(add_ok_resp["result"]["isError"], json!(true));
    let add_ok_data: Value =
        serde_json::from_str(add_ok_resp["result"]["content"][0]["text"].as_str().unwrap())
            .unwrap();
    let feat_id = add_ok_data["feature_id"].as_str().unwrap().to_string();
    assert_eq!(add_ok_data["revision"], 1);

    // 3. Invalid modify_feature(AddSpurGear) overrides must return INVALID_ARGUMENT without mutating revision
    let modify_invalid_cases = [
        ("pressure_angle_deg", json!({ "pressure_angle_deg": 0.0 })),
        ("pressure_angle_deg", json!({ "pressure_angle_deg": -5.0 })),
        ("pressure_angle_deg", json!({ "pressure_angle_deg": 90.0 })),
        ("pressure_angle_deg", json!({ "pressure_angle_deg": "14.5" })),
        ("pressure_angle", json!({ "pressure_angle": true })),
        ("module", json!({ "module": "3" })),
        ("teeth", json!({ "teeth": 2 })),
        ("face_width", json!({ "face_width": 0.0 })),
        ("bore_radius", json!({ "bore_radius": -1.0 })),
        ("hub_length", json!({ "hub_length": "10" })),
    ];

    for (idx, (expected_param, bad_override)) in modify_invalid_cases.iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 11040 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "modify_feature",
                    "arguments": {
                        "part_id": "gear_p5_t110_rpc",
                        "feature_id": feat_id,
                        "params": bad_override
                    }
                }
            }),
        )
        .await;
        assert_eq!(
            resp["result"]["isError"],
            json!(true),
            "modify_feature must reject {bad_override}"
        );
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT");
        assert_eq!(env.error.param.as_deref(), Some(*expected_param));
    }

    // 4. Valid modify_feature updates pressure_angle_deg to 14.5 while null preserves bore_radius
    let mod_ok_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11060,
            "method": "tools/call",
            "params": {
                "name": "modify_feature",
                "arguments": {
                    "part_id": "gear_p5_t110_rpc",
                    "feature_id": feat_id,
                    "params": {
                        "pressure_angle_deg": 14.5,
                        "bore_radius": null
                    }
                }
            }
        }),
    )
    .await;
    assert_ne!(mod_ok_resp["result"]["isError"], json!(true));
    let mod_ok_data: Value =
        serde_json::from_str(mod_ok_resp["result"]["content"][0]["text"].as_str().unwrap())
            .unwrap();
    assert_eq!(mod_ok_data["revision"], 2);

    let dag_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11061,
            "method": "tools/call",
            "params": {
                "name": "get_feature_tree",
                "arguments": {
                    "part_id": "gear_p5_t110_rpc"
                }
            }
        }),
    )
    .await;
    assert_ne!(dag_resp["result"]["isError"], json!(true));
    let dag_data: Value =
        serde_json::from_str(dag_resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(dag_data["revision"], 2);
    let op = &dag_data["dag"][0]["op"]["AddSpurGear"];
    assert!((op["pressure_angle_deg"].as_f64().unwrap() - 14.5).abs() < 1e-9);
    assert!((op["bore_radius"].as_f64().unwrap() - 5.0).abs() < 1e-9);
}

#[tokio::test]
async fn test_mcp_p5_t111_export_stl_early_strict_validation_and_sandbox_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("content[0].text must be string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 0. Verify tools/list schema exposes file_path, angular_tolerance_deg, max_edge_length
    let list_resp = rpc_call(
        &state,
        json!({ "jsonrpc": "2.0", "id": 11100, "method": "tools/list" }),
    )
    .await;
    let export_tool = list_resp["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "export_stl")
        .expect("export_stl must be in tools/list");
    let props = export_tool["inputSchema"]["properties"].as_object().unwrap();
    for key in [
        "part_id",
        "filepath",
        "file_path",
        "binary",
        "quality",
        "length_unit",
        "chord_tolerance",
        "angular_tolerance_deg",
        "max_edge_length",
    ] {
        assert!(props.contains_key(key), "export_stl schema missing property '{key}'");
    }

    // 1. Create cylinder, add requirements, and run FEA (revision = 1)
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11101,
            "method": "tools/call",
            "params": {
                "name": "create_part",
                "arguments": {
                    "part_id": "part_p5_t111_rpc",
                    "name": "Export RPC Cylinder",
                    "material": "aluminum_6061_t6"
                }
            }
        }),
    )
    .await;
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11102,
            "method": "tools/call",
            "params": {
                "name": "add_feature_primitive",
                "arguments": {
                    "part_id": "part_p5_t111_rpc",
                    "primitive_type": "cylinder",
                    "params": { "radius": 20.0, "height": 40.0 }
                }
            }
        }),
    )
    .await;
    let _ = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11103,
            "method": "tools/call",
            "params": {
                "name": "set_requirements",
                "arguments": {
                    "part_id": "part_p5_t111_rpc",
                    "auto_check": true,
                    "requirements": [
                        { "id": "req_fos", "type": "min_safety_factor", "value": 1.5 },
                        { "id": "req_mesh", "type": "mesh_valid" }
                    ]
                }
            }
        }),
    )
    .await;
    let fea_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11104,
            "method": "tools/call",
            "params": {
                "name": "run_fea_analysis",
                "arguments": {
                    "part_id": "part_p5_t111_rpc",
                    "mesh_density": "coarse",
                    "fixed": [{ "face": "cap_bottom" }],
                    "loads": [{ "face": "cap_top", "force": [0.0, 0.0, 500.0] }]
                }
            }
        }),
    )
    .await;
    assert_ne!(fea_resp["result"]["isError"], json!(true));

    let list_before = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 11105,
                "method": "tools/call",
                "params": { "name": "list_parts", "arguments": {} }
            }),
        )
        .await,
    );
    let tris_before = list_before["parts"][0]["triangles_count"].as_u64().unwrap();

    // 2. Reject invalid types, empty strings, shadowed aliases, and sandbox escapes BEFORE tessellation
    let valid_out = "./output/never_written_p5_t111_rpc.stl";
    let invalid_cases = [
        ("part_id", json!({ "filepath": valid_out })),
        ("part_id", json!({ "part_id": "   ", "filepath": valid_out })),
        ("part_id", json!({ "part_id": 123, "filepath": valid_out })),
        ("filepath", json!({ "part_id": "part_p5_t111_rpc" })),
        ("filepath", json!({ "part_id": "part_p5_t111_rpc", "filepath": null, "file_path": null })),
        ("filepath", json!({ "part_id": "part_p5_t111_rpc", "filepath": "" })),
        ("filepath", json!({ "part_id": "part_p5_t111_rpc", "filepath": 42 })),
        ("file_path", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "file_path": "" })),
        ("file_path", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "file_path": false })),
        ("filepath", json!({ "part_id": "part_p5_t111_rpc", "filepath": "../escape_p5_t111_rpc.stl", "quality": "coarse" })),
        ("file_path", json!({ "part_id": "part_p5_t111_rpc", "filepath": null, "file_path": "../../etc/passwd", "quality": "coarse" })),
        ("binary", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "binary": "false" })),
        ("quality", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "quality": "ultra" })),
        ("quality", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "quality": 7 })),
        ("chord_tolerance", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "chord_tolerance": "0.1" })),
        ("chord_tolerance", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "chord_tolerance": 0.0 })),
        ("angular_tolerance_deg", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "angular_tolerance_deg": -5.0 })),
        ("max_edge_length", json!({ "part_id": "part_p5_t111_rpc", "filepath": valid_out, "max_edge_length": "2.0" })),
    ];

    for (idx, (expected_param, bad_args)) in invalid_cases.iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 11110 + idx as i64,
                "method": "tools/call",
                "params": {
                    "name": "export_stl",
                    "arguments": bad_args
                }
            }),
        )
        .await;
        assert_eq!(resp["result"]["isError"], json!(true), "bad_args={bad_args}: {resp:?}");
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT", "bad_args={bad_args}");
        assert_eq!(env.error.param.as_deref(), Some(*expected_param), "bad_args={bad_args}: {env:?}");
    }

    // Triangle count, revision, and FEA freshness must be completely untouched
    let list_mid = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 11150,
                "method": "tools/call",
                "params": { "name": "list_parts", "arguments": {} }
            }),
        )
        .await,
    );
    assert_eq!(list_mid["parts"][0]["triangles_count"].as_u64().unwrap(), tris_before);
    assert_eq!(list_mid["parts"][0]["revision"], 1);

    // 3. Valid export via `filepath: null` + `file_path` + `null` optional fields preserves FEA freshness
    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_p5t111_rpc_{}", uuid::Uuid::new_v4().simple()));
    let stl_path = tmp_dir.join("p5t111_rpc.stl");
    let ok_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 11151,
            "method": "tools/call",
            "params": {
                "name": "export_stl",
                "arguments": {
                    "part_id": "part_p5_t111_rpc",
                    "filepath": null,
                    "file_path": stl_path.to_str().unwrap(),
                    "binary": null,
                    "quality": null,
                    "chord_tolerance": null,
                    "angular_tolerance_deg": null,
                    "max_edge_length": null
                }
            }
        }),
    )
    .await;
    assert_ne!(ok_resp["result"]["isError"], json!(true), "ok_resp={ok_resp:?}");
    let ok_data = parse_content(&ok_resp);
    assert_eq!(ok_data["revision"], 1);
    assert_eq!(ok_data["quality_applied"], "fine");
    assert!(stl_path.exists());

    let check_after = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 11152,
                "method": "tools/call",
                "params": {
                    "name": "check_requirements",
                    "arguments": { "part_id": "part_p5_t111_rpc" }
                }
            }),
        )
        .await,
    );
    assert_eq!(check_after["status"], "PASS");
    assert_eq!(check_after["stale"], 0);

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

/// verifies P5-T127: strict JSON-type / non-empty validation of `tessellate_part` arguments
/// over JSON-RPC with structured `INVALID_ARGUMENT` + `param`, and no revision/mesh change.
#[tokio::test]
async fn test_mcp_p5_t127_tessellate_part_strict_validation_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("content[0].text must be string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    let pid = "part_p5_t127_rpc";
    for (id, name, arguments) in [
        (
            12701,
            "create_part",
            json!({ "part_id": pid, "name": "Tessellate RPC Cylinder", "material": "aluminum_6061_t6" }),
        ),
        (
            12702,
            "add_feature_primitive",
            json!({ "part_id": pid, "primitive_type": "cylinder", "params": { "radius": 20.0, "height": 40.0 } }),
        ),
    ] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": id,
                "method": "tools/call",
                "params": { "name": name, "arguments": arguments }
            }),
        )
        .await;
        assert_ne!(resp["result"]["isError"], json!(true), "{name}: {resp:?}");
    }

    let list_parts = |id: i64| {
        let st = std::sync::Arc::clone(&state);
        async move {
            rpc_call(
                &st,
                json!({
                    "jsonrpc": "2.0",
                    "id": id,
                    "method": "tools/call",
                    "params": { "name": "list_parts", "arguments": {} }
                }),
            )
            .await
        }
    };
    let list_before = parse_content(&list_parts(12703).await);
    let tris_before = list_before["parts"][0]["triangles_count"].as_u64().unwrap();
    let rev_before = list_before["parts"][0]["revision"].clone();

    let invalid_cases = [
        ("part_id", json!({})),
        ("part_id", json!({ "part_id": "   " })),
        ("part_id", json!({ "part_id": 123 })),
        ("quality", json!({ "part_id": pid, "quality": "" })),
        ("quality", json!({ "part_id": pid, "quality": 7 })),
        ("quality", json!({ "part_id": pid, "quality": "ultra" })),
        ("chord_tolerance", json!({ "part_id": pid, "quality": "coarse", "chord_tolerance": "0.1" })),
        ("chord_tolerance", json!({ "part_id": pid, "chord_tolerance": 0.0 })),
        ("angular_tolerance_deg", json!({ "part_id": pid, "angular_tolerance_deg": true })),
        ("angular_tolerance_deg", json!({ "part_id": pid, "angular_tolerance_deg": -5.0 })),
        ("max_edge_length", json!({ "part_id": pid, "quality": "coarse", "max_edge_length": "2.0" })),
    ];

    for (idx, (expected_param, bad_args)) in invalid_cases.iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 12710 + idx as i64,
                "method": "tools/call",
                "params": { "name": "tessellate_part", "arguments": bad_args }
            }),
        )
        .await;
        assert_eq!(resp["result"]["isError"], json!(true), "bad_args={bad_args}: {resp:?}");
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT", "bad_args={bad_args}");
        assert_eq!(env.error.param.as_deref(), Some(*expected_param), "bad_args={bad_args}: {env:?}");
    }

    let list_mid = parse_content(&list_parts(12750).await);
    assert_eq!(list_mid["parts"][0]["triangles_count"].as_u64().unwrap(), tris_before);
    assert_eq!(list_mid["parts"][0]["revision"], rev_before);

    // Valid call with trimmed part_id and explicit nulls.
    let ok_resp = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 12751,
            "method": "tools/call",
            "params": {
                "name": "tessellate_part",
                "arguments": {
                    "part_id": "  part_p5_t127_rpc ",
                    "quality": null,
                    "chord_tolerance": null,
                    "angular_tolerance_deg": null,
                    "max_edge_length": null
                }
            }
        }),
    )
    .await;
    assert_ne!(ok_resp["result"]["isError"], json!(true), "ok_resp={ok_resp:?}");
    let ok_data = parse_content(&ok_resp);
    assert_eq!(ok_data["part_id"], pid);
    assert_eq!(ok_data["quality_applied"], "medium");
    assert_eq!(ok_data["revision"], rev_before);
}

#[tokio::test]
async fn test_mcp_p5_t115_strict_length_unit_string_validation() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let mut rpc_id = 11500_i64;
    let mut call_tool = |name: &'static str, arguments: Value| {
        rpc_id += 1;
        let id = rpc_id;
        let st = std::sync::Arc::clone(&state);
        async move {
            rpc_call(
                &st,
                json!({
                    "jsonrpc": "2.0",
                    "id": id,
                    "method": "tools/call",
                    "params": {
                        "name": name,
                        "arguments": arguments
                    }
                }),
            )
            .await
        }
    };

    // Setup two box parts and a revolute joint so all tools have valid targets
    for (part_id, pos_x) in [("part_a_t115", 0.0), ("part_b_t115", 30.0)] {
        let r_create = call_tool(
            "create_part",
            json!({ "part_id": part_id, "name": part_id, "material": "steel_structural_aisi1020" }),
        )
        .await;
        assert_ne!(r_create["result"]["isError"], json!(true));
        let r_prim = call_tool(
            "add_feature_primitive",
            json!({
                "part_id": part_id,
                "primitive_type": "box",
                "params": { "width": 10.0, "height": 10.0, "depth": 10.0, "position": [pos_x, 0.0, 0.0] }
            }),
        )
        .await;
        assert_ne!(r_prim["result"]["isError"], json!(true));
    }

    let r_joint = call_tool(
        "create_joint",
        json!({
            "joint_id": "j_t115",
            "joint_type": "revolute",
            "part_a": "ground",
            "part_b": "part_a_t115",
            "axis": [0.0, 0.0, 1.0]
        }),
    )
    .await;
    assert_ne!(r_joint["result"]["isError"], json!(true));

    // Non-null non-string length_unit values must be rejected with INVALID_ARGUMENT (param = "length_unit")
    let tool_calls: Vec<(&'static str, Value)> = vec![
        ("list_parts", json!({})),
        ("get_feature_tree", json!({ "part_id": "part_a_t115" })),
        (
            "add_feature_primitive",
            json!({
                "part_id": "part_a_t115",
                "primitive_type": "box",
                "params": { "width": 5.0, "height": 5.0, "depth": 5.0, "length_unit": null }
            }),
        ),
        (
            "boolean_difference",
            json!({ "target_part_id": "part_a_t115", "tool_part_id": "part_b_t115" }),
        ),
        ("validate_mesh", json!({ "part_id": "part_a_t115" })),
        (
            "create_joint",
            json!({
                "joint_id": "j_t115_bad",
                "joint_type": "prismatic",
                "part_a": "ground",
                "part_b": "part_b_t115",
                "axis": [1.0, 0.0, 0.0]
            }),
        ),
        ("analyze_mechanism", json!({})),
        ("check_interference", json!({})),
        (
            "sweep_joint",
            json!({ "joint_id": "j_t115", "from": 0.0, "to": 30.0, "steps": 3 }),
        ),
        ("optimize_feature_tree", json!({ "part_id": "part_a_t115", "apply": false })),
        ("get_simulation_metrics_json", json!({})),
        ("set_units", json!({})),
    ];

    for (tool_name, base_args) in &tool_calls {
        for bad_unit in [json!(["mm"]), json!(123), json!(true), json!({})] {
            let mut args = base_args.clone();
            args.as_object_mut()
                .unwrap()
                .insert("length_unit".to_string(), bad_unit.clone());
            let resp = call_tool(tool_name, args).await;
            assert_eq!(
                resp["result"]["isError"],
                json!(true),
                "{tool_name} must reject length_unit={bad_unit}: {resp:?}"
            );
            let env = parse_error_envelope(&resp);
            assert_eq!(env.error.code, "INVALID_ARGUMENT", "{tool_name} {bad_unit}");
            assert_eq!(
                env.error.param.as_deref(),
                Some("length_unit"),
                "{tool_name} {bad_unit}: {env:?}"
            );
        }
    }

    // Valid length_unit = null (falls back to session "mm") and "m"
    let ok_null = call_tool("list_parts", json!({ "length_unit": null })).await;
    assert_ne!(ok_null["result"]["isError"], json!(true));
    assert_eq!(parse_content(&ok_null)["length_unit"], "mm");

    let ok_m = call_tool("list_parts", json!({ "length_unit": "m" })).await;
    assert_ne!(ok_m["result"]["isError"], json!(true));
    assert_eq!(parse_content(&ok_m)["length_unit"], "m");
}

/// verifies P5-T124: `sculpt_stroke` / `subdivide_mesh` reject invalid JSON types and out-of-range
/// `iterations` (1..=3) / `radial_count` (1..=32) with `INVALID_ARGUMENT` instead of silent fallback or clamping.
#[tokio::test]
async fn test_mcp_p5_t124_sculpt_stroke_and_subdivide_mesh_strict_validation_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let parse_content = |resp: &Value| -> Value {
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .expect("content[0].text must be string");
        serde_json::from_str(text).expect("content[0].text must be valid JSON")
    };

    // 0. tools/list schema advertises the integer ranges
    let list_resp = rpc_call(
        &state,
        json!({ "jsonrpc": "2.0", "id": 12400, "method": "tools/list" }),
    )
    .await;
    let tools = list_resp["result"]["tools"].as_array().unwrap();
    let stroke_tool = tools.iter().find(|t| t["name"] == "sculpt_stroke").unwrap();
    let rc = &stroke_tool["inputSchema"]["properties"]["radial_count"];
    assert_eq!(rc["minimum"], 1);
    assert_eq!(rc["maximum"], 32);
    let sub_tool = tools.iter().find(|t| t["name"] == "subdivide_mesh").unwrap();
    let it = &sub_tool["inputSchema"]["properties"]["iterations"];
    assert_eq!(it["minimum"], 1);
    assert_eq!(it["maximum"], 3);

    // 1. Clay sphere part
    for (id, name, arguments) in [
        (
            12401,
            "create_part",
            json!({ "part_id": "clay_p5_t124_rpc", "name": "Clay T124", "material": "pla_filament_3dprint" }),
        ),
        (
            12402,
            "add_feature_primitive",
            json!({
                "part_id": "clay_p5_t124_rpc",
                "primitive_type": "sculpt_clay_sphere",
                "params": { "radius": 30.0, "subdivisions": 1 }
            }),
        ),
    ] {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": id,
                "method": "tools/call",
                "params": { "name": name, "arguments": arguments }
            }),
        )
        .await;
        assert_ne!(resp["result"]["isError"], json!(true), "{name}: {resp:?}");
    }

    let pid = "clay_p5_t124_rpc";
    let pt = json!([{ "position": [0.0, 0.0, 30.0] }]);
    let invalid_cases: Vec<(&str, &str, Value)> = vec![
        ("subdivide_mesh", "part_id", json!({ "part_id": "  " })),
        ("subdivide_mesh", "part_id", json!({ "part_id": 7 })),
        ("subdivide_mesh", "iterations", json!({ "part_id": pid, "iterations": 0 })),
        ("subdivide_mesh", "iterations", json!({ "part_id": pid, "iterations": 4 })),
        ("subdivide_mesh", "iterations", json!({ "part_id": pid, "iterations": 1.5 })),
        ("subdivide_mesh", "iterations", json!({ "part_id": pid, "iterations": "2" })),
        ("subdivide_mesh", "smooth_factor", json!({ "part_id": pid, "smooth_factor": "0.1" })),
        ("sculpt_stroke", "part_id", json!({ "part_id": "", "points": pt })),
        ("sculpt_stroke", "strength", json!({ "part_id": pid, "strength": "high", "points": pt })),
        ("sculpt_stroke", "invert", json!({ "part_id": pid, "invert": "true", "points": pt })),
        ("sculpt_stroke", "symmetry_x", json!({ "part_id": pid, "symmetry_x": 1, "points": pt })),
        ("sculpt_stroke", "radial_count", json!({ "part_id": pid, "radial_count": 0, "points": pt })),
        ("sculpt_stroke", "radial_count", json!({ "part_id": pid, "radial_count": 33, "points": pt })),
        ("sculpt_stroke", "radial_count", json!({ "part_id": pid, "radial_count": 2.5, "points": pt })),
        ("sculpt_stroke", "auto_subdivide", json!({ "part_id": pid, "auto_subdivide": "no", "points": pt })),
        ("sculpt_stroke", "dyntopo_enabled", json!({ "part_id": pid, "dyntopo_enabled": 0, "points": pt })),
        ("sculpt_stroke", "dyntopo_detail_ratio", json!({ "part_id": pid, "dyntopo_detail_ratio": "0.2", "points": pt })),
        ("sculpt_stroke", "dyntopo_constant_mm", json!({ "part_id": pid, "dyntopo_constant_mm": "1.8", "points": pt })),
        ("sculpt_stroke", "dyntopo_split_factor", json!({ "part_id": pid, "dyntopo_split_factor": "1.5", "points": pt })),
        ("sculpt_stroke", "dyntopo_collapse_factor", json!({ "part_id": pid, "dyntopo_collapse_factor": true, "points": pt })),
        ("sculpt_stroke", "brush", json!({ "part_id": pid, "brush": 3, "points": pt })),
        ("sculpt_stroke", "points", json!({ "part_id": pid, "points": { "position": [0.0, 0.0, 30.0] } })),
        ("sculpt_stroke", "points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "normal": [0.0, "1", 0.0] }] })),
        ("sculpt_stroke", "points", json!({ "part_id": pid, "points": [{ "position": [0.0, 0.0, 30.0], "delta": [1.0, 0.0] }] })),
    ];
    for (idx, (tool, expected_param, bad_args)) in invalid_cases.iter().enumerate() {
        let resp = rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 12410 + idx as i64,
                "method": "tools/call",
                "params": { "name": tool, "arguments": bad_args }
            }),
        )
        .await;
        assert_eq!(resp["result"]["isError"], json!(true), "{tool} bad_args={bad_args}: {resp:?}");
        let env = parse_error_envelope(&resp);
        assert_eq!(env.error.code, "INVALID_ARGUMENT", "{tool} bad_args={bad_args}");
        assert_eq!(env.error.param.as_deref(), Some(*expected_param), "{tool} bad_args={bad_args}: {env:?}");
    }

    // 2. Rejected calls left the part untouched (revision 1 after one primitive)
    let list_mid = parse_content(
        &rpc_call(
            &state,
            json!({
                "jsonrpc": "2.0",
                "id": 12480,
                "method": "tools/call",
                "params": { "name": "list_parts", "arguments": {} }
            }),
        )
        .await,
    );
    let rev_before = list_mid["parts"][0]["revision"].clone();
    assert_eq!(rev_before, json!(1), "rejected sculpt/subdivide calls must not bump revision");

    // 3. Boundary values and explicit nulls are accepted
    let sub_ok = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 12481,
            "method": "tools/call",
            "params": {
                "name": "subdivide_mesh",
                "arguments": { "part_id": pid, "iterations": 1, "smooth_factor": null }
            }
        }),
    )
    .await;
    assert_ne!(sub_ok["result"]["isError"], json!(true), "sub_ok={sub_ok:?}");
    let sub_data = parse_content(&sub_ok);
    assert_eq!(sub_data["iterations"], 1);
    assert_ne!(sub_data["revision"], rev_before);

    let stroke_ok = rpc_call(
        &state,
        json!({
            "jsonrpc": "2.0",
            "id": 12482,
            "method": "tools/call",
            "params": {
                "name": "sculpt_stroke",
                "arguments": {
                    "part_id": pid,
                    "radius_mm": 10.0,
                    "strength": null,
                    "invert": null,
                    "radial_count": 32,
                    "dyntopo_enabled": false,
                    "points": [{ "position": [0.0, 0.0, 30.0], "normal": null, "delta": null }]
                }
            }
        }),
    )
    .await;
    assert_ne!(stroke_ok["result"]["isError"], json!(true), "stroke_ok={stroke_ok:?}");
    assert_eq!(parse_content(&stroke_ok)["part_id"], pid);
}

#[tokio::test]
async fn test_opt01_skill_and_docs_match_tools_list() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();
    let list_resp = rpc_call(
        &state,
        json!({ "jsonrpc": "2.0", "id": 13001, "method": "tools/list" }),
    )
    .await;
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools/list must return an array");
    assert_eq!(tools.len(), 69, "Server must expose 69 tools");

    let repo_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap();
    let skill_md = std::fs::read_to_string(repo_root.join("SKILL.md"))
        .expect("SKILL.md must exist at repo root");
    let agent_guide_md = std::fs::read_to_string(repo_root.join("docs/AGENT_GUIDE.md"))
        .expect("docs/AGENT_GUIDE.md must exist");
    let readme_md = std::fs::read_to_string(repo_root.join("README.md"))
        .expect("README.md must exist at repo root");

    assert!(
        skill_md.contains("69 tools"),
        "SKILL.md must declare 69 tools"
    );

    for tool in tools {
        let name = tool["name"].as_str().expect("tool name must be string");
        assert!(
            skill_md.contains(name),
            "SKILL.md is missing documented MCP tool '{name}'"
        );
        assert!(
            readme_md.contains(name),
            "README.md is missing documented MCP tool '{name}'"
        );
    }

    let add_prim = tools
        .iter()
        .find(|t| t["name"] == "add_feature_primitive")
        .expect("add_feature_primitive tool missing");
    let prim_enum = add_prim["inputSchema"]["properties"]["primitive_type"]["enum"]
        .as_array()
        .expect("primitive_type must be an enum array");
    assert_eq!(prim_enum.len(), 17, "Expected 17 primitives in schema");
    for prim in prim_enum {
        let p = prim.as_str().unwrap();
        assert!(
            skill_md.contains(p),
            "SKILL.md missing primitive_type '{p}'"
        );
        assert!(
            agent_guide_md.contains(p),
            "docs/AGENT_GUIDE.md missing primitive_type '{p}'"
        );
    }

    let apply_recipe_tool = tools
        .iter()
        .find(|t| t["name"] == "apply_recipe")
        .expect("apply_recipe tool missing");
    let recipe_enum = apply_recipe_tool["inputSchema"]["properties"]["recipe"]["enum"]
        .as_array()
        .expect("recipe must be an enum array");
    assert_eq!(recipe_enum.len(), 4, "Expected 4 recipes in schema");
    for recipe in recipe_enum {
        let r = recipe.as_str().unwrap();
        assert!(
            skill_md.contains(r),
            "SKILL.md missing apply_recipe option '{r}'"
        );
    }
}

#[tokio::test]
async fn test_waves_1_to_4_new_tools_jsonrpc_contract() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();
    let mut rpc_id = 14000i64;
    let mut call = |name: &str, arguments: Value| {
        rpc_id += 1;
        let id = rpc_id;
        let st = state.clone();
        let tool_name = name.to_string();
        async move {
            let resp = rpc_call(
                &st,
                json!({
                    "jsonrpc": "2.0",
                    "id": id,
                    "method": "tools/call",
                    "params": { "name": tool_name, "arguments": arguments }
                }),
            )
            .await;
            assert_ne!(
                resp["result"]["isError"],
                json!(true),
                "Tool '{tool_name}' failed unexpectedly: {resp:?}"
            );
            parse_content(&resp)
        }
    };

    // Wave 2: extrude_sketch (L-bracket with hole & corner fillet)
    call(
        "create_part",
        json!({ "part_id": "w_bracket", "name": "L-Bracket", "material": "aluminum_6061_t6" }),
    )
    .await;
    let ext = call(
        "extrude_sketch",
        json!({
            "part_id": "w_bracket",
            "profile": [[0.0, 0.0], [60.0, 0.0], [60.0, 15.0], [15.0, 15.0], [15.0, 50.0], [0.0, 50.0]],
            "holes": [[[7.5, 7.5], [10.5, 7.5], [10.5, 10.5], [7.5, 10.5]]],
            "depth": 20.0,
            "corner_fillet_radius": 2.0,
            "plane": "xy",
            "centered": true
        }),
    )
    .await;
    assert_eq!(ext["part_id"], "w_bracket");

    // Wave 4: fillet_edges, chamfer_edges, shell_part, export_step, export_3mf, export_glb
    call(
        "create_part",
        json!({ "part_id": "w_box", "name": "Box", "material": "steel_structural_aisi1020" }),
    )
    .await;
    let _ = call(
        "add_feature_primitive",
        json!({ "part_id": "w_box", "primitive_type": "box", "params": { "width": 40.0, "height": 40.0, "depth": 40.0 } }),
    )
    .await;
    let cloned = call(
        "clone_part",
        json!({ "source_part_id": "w_box", "new_part_id": "w_box_shell", "name": "Box Shell" }),
    )
    .await;
    assert_eq!(cloned["part_id"], "w_box_shell");
    call(
        "shell_part",
        json!({ "part_id": "w_box_shell", "wall_thickness": 2.0, "open_faces": ["max_z"] }),
    )
    .await;

    let box_hole = call(
        "cut_hole",
        json!({ "part_id": "w_box", "position": [-12.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0], "radius": 2.0, "through": true }),
    )
    .await;
    let hole_feat_id = box_hole["feature_id"]
        .as_str()
        .expect("cut_hole must return feature_id")
        .to_string();

    let chamfered = call(
        "chamfer_edges",
        json!({ "part_id": "w_box", "distance": 1.5 }),
    )
    .await;
    assert_eq!(chamfered["part_id"], "w_box");

    call(
        "create_part",
        json!({ "part_id": "w_box_fillet", "name": "Fillet Box", "material": "aluminum_6061_t6" }),
    )
    .await;
    call(
        "add_feature_primitive",
        json!({ "part_id": "w_box_fillet", "primitive_type": "box", "params": { "width": 30.0, "height": 30.0, "depth": 30.0 } }),
    )
    .await;
    let filleted = call(
        "fillet_edges",
        json!({ "part_id": "w_box_fillet", "radius": 1.5 }),
    )
    .await;
    assert_eq!(filleted["part_id"], "w_box_fillet");

    // Wave 1: update_part, manage_feature, manage_joint, reset_physics_state
    let upd = call(
        "update_part",
        json!({ "part_id": "w_box", "name": "Updated Box", "is_fixed": true }),
    )
    .await;
    assert_eq!(upd["name"], "Updated Box");
    assert_eq!(upd["is_fixed"], true);

    call(
        "manage_feature",
        json!({ "part_id": "w_box", "action": "suppress", "feature_id": hole_feat_id }),
    )
    .await;
    call(
        "manage_feature",
        json!({ "part_id": "w_box", "action": "unsuppress", "feature_id": hole_feat_id }),
    )
    .await;

    // Wave 2: linear_pattern, circular_pattern, mirror_part, mate_parts, measure_distance, capture_viewport
    call(
        "linear_pattern",
        json!({ "part_id": "w_box", "feature_id": hole_feat_id, "direction": [0.0, 1.0, 0.0], "count": 2, "spacing": 8.0 }),
    )
    .await;
    call(
        "circular_pattern",
        json!({ "part_id": "w_box", "feature_id": hole_feat_id, "axis_origin": [0.0, 0.0, 0.0], "axis_direction": [0.0, 0.0, 1.0], "count": 4, "total_angle_deg": 360.0 }),
    )
    .await;
    call(
        "mirror_part",
        json!({ "part_id": "w_box", "plane": "yz", "new_part_id": "w_box_mir", "keep_original": true }),
    )
    .await;
    // Wave 2/3/1: clean mate_parts, measure_distance, multi-part FEA, capture_viewport, joints
    call(
        "create_part",
        json!({ "part_id": "w_mate_a", "name": "Mate A", "material": "aluminum_6061_t6", "is_fixed": true }),
    )
    .await;
    call(
        "add_feature_primitive",
        json!({ "part_id": "w_mate_a", "primitive_type": "box", "params": { "width": 40.0, "height": 40.0, "depth": 40.0 } }),
    )
    .await;
    call(
        "create_part",
        json!({ "part_id": "w_mate_b", "name": "Mate B", "material": "aluminum_6061_t6" }),
    )
    .await;
    call(
        "add_feature_primitive",
        json!({ "part_id": "w_mate_b", "primitive_type": "box", "params": { "width": 40.0, "height": 40.0, "depth": 40.0 } }),
    )
    .await;

    let mated = call(
        "mate_parts",
        json!({
            "moving_part_id": "w_mate_b",
            "moving_face": "min_x",
            "target_part_id": "w_mate_a",
            "target_face": "max_x",
            "mate_type": "coincident",
            "offset": 5.0
        }),
    )
    .await;
    assert_eq!(mated["moving_part_id"], "w_mate_b");

    let measured = call(
        "measure_distance",
        json!({
            "part_a": "w_mate_a",
            "part_b": "w_mate_b",
            "face_a": "max_x",
            "face_b": "min_x"
        }),
    )
    .await;
    assert!(measured["min_surface_distance"].as_f64().is_some());

    let view = call(
        "capture_viewport",
        json!({
            "layout": "multiview_2x2",
            "clip_plane": { "origin": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0] },
            "show_annotations": true,
            "width": 320,
            "height": 240
        }),
    )
    .await;
    assert_eq!(view["layout"], "multiview_2x2");
    assert_eq!(view["clip_plane_applied"], true);
    assert_eq!(view["show_annotations"], true);

    // Wave 3: Multi-part static FEA with tied_contacts
    call(
        "mate_parts",
        json!({
            "moving_part_id": "w_mate_b",
            "moving_face": "min_x",
            "target_part_id": "w_mate_a",
            "target_face": "max_x",
            "mate_type": "coincident"
        }),
    )
    .await;
    let mp_fea = call(
        "run_fea_analysis",
        json!({
            "part_ids": ["w_mate_a", "w_mate_b"],
            "tied_contacts": [{ "part_a": "w_mate_a", "face_a": "max_x", "part_b": "w_mate_b", "face_b": "min_x", "tolerance": 2.0 }],
            "fixed": [{ "part_id": "w_mate_a", "face": "min_x" }],
            "loads": [{ "part_id": "w_mate_b", "face": "max_x", "force": [0.0, 0.0, -500.0] }],
            "mesh_density": "coarse",
            "accuracy_mode": "fast"
        }),
    )
    .await;
    assert!(mp_fea["max_von_mises_mpa"].as_f64().is_some());

    // Wave 1: joints & reset_physics_state
    call(
        "create_joint",
        json!({ "joint_id": "j_w1", "joint_type": "revolute", "part_a": "ground", "part_b": "w_mate_b" }),
    )
    .await;
    call(
        "manage_joint",
        json!({ "joint_id": "j_w1", "action": "modify", "params": { "limits": [-30.0, 30.0], "limits_unit": "deg" } }),
    )
    .await;
    call(
        "run_physics_simulation",
        json!({ "duration_seconds": 0.05, "step_size_ms": 10.0 }),
    )
    .await;
    call("reset_physics_state", json!({})).await;
    call(
        "manage_joint",
        json!({ "joint_id": "j_w1", "action": "delete" }),
    )
    .await;

    // Wave 4: Industrial exports (STEP, 3MF, GLB)
    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_w4_exp_{}", uuid::Uuid::new_v4().simple()));
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let step_path = tmp_dir.join("bracket.step");
    let threemf_path = tmp_dir.join("scene.3mf");
    let glb_path = tmp_dir.join("bracket.glb");

    let step_res = call(
        "export_step",
        json!({ "part_id": "w_bracket", "filepath": step_path.to_str().unwrap() }),
    )
    .await;
    assert_eq!(step_res["status"], "exported");
    assert!(step_path.exists());

    let threemf_res = call(
        "export_3mf",
        json!({ "filepath": threemf_path.to_str().unwrap() }),
    )
    .await;
    assert_eq!(threemf_res["status"], "exported");
    assert!(threemf_path.exists());

    let glb_res = call(
        "export_glb",
        json!({ "part_id": "w_bracket", "filepath": glb_path.to_str().unwrap() }),
    )
    .await;
    assert_eq!(glb_res["status"], "exported");
    assert!(glb_path.exists());
    let _ = std::fs::remove_dir_all(&tmp_dir);

    // Wave 1: clear_scene
    let cleared = call("clear_scene", json!({})).await;
    assert_eq!(cleared["status"], "cleared");
    let listed = call("list_parts", json!({})).await;
    assert_eq!(listed["parts"].as_array().unwrap().len(), 0);
}

#[tokio::test]
async fn test_cad_impeller_e2e_benchmark() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();

    let call = |name: &'static str, arguments: Value| {
        let state = &state;
        async move {
            let resp = rpc_call(
                state,
                json!({
                    "jsonrpc": "2.0",
                    "id": 9101,
                    "method": "tools/call",
                    "params": {
                        "name": name,
                        "arguments": arguments
                    }
                }),
            )
            .await;
            assert!(
                resp["error"].is_null(),
                "RPC error calling {name}: {resp}"
            );
            assert_ne!(
                resp["result"]["isError"],
                json!(true),
                "Tool {name} returned isError: {resp}"
            );
            let txt = resp["result"]["content"][0]["text"]
                .as_str()
                .expect("tool content text");
            serde_json::from_str::<Value>(txt).expect("valid JSON tool payload")
        }
    };

    // 1. Create Ti-6Al-4V impeller part
    call(
        "create_part",
        json!({
            "part_id": "impeller",
            "name": "Axial-Centrifugal Impeller",
            "material": "titanium_ti6al4v"
        }),
    )
    .await;

    // 2. Revolved contoured conical hub with 16 mm bore (r in [8, 28 -> 15] mm, z in [-12, 16] mm)
    call(
        "add_feature_primitive",
        json!({
            "part_id": "impeller",
            "primitive_type": "revolve",
            "params": {
                "profile": [[8.0, -12.0], [28.0, -12.0], [27.0, -9.0], [15.0, 16.0], [8.0, 16.0]],
                "angle_deg": 360.0,
                "segments": 48
            }
        }),
    )
    .await;

    // 3. 3D twisted NACA 2412 blade lofted radially from r=14mm (inside hub) to r=46mm
    let loft_res = call(
        "loft_profiles",
        json!({
            "part_id": "impeller",
            "interpolation": "smooth_spline",
            "seam_alignment": "auto_min_twist",
            "v_substeps": 4,
            "sections": [
                {
                    "segments": [{
                        "type": "naca_airfoil",
                        "code": "2412",
                        "chord": 22.0,
                        "origin": [-11.0, 0.0],
                        "angle_deg": -22.0,
                        "points": 16
                    }],
                    "plane": { "kind": "offset_principal", "base": "yz", "offset": 14.0 },
                    "twist_deg": 0.0,
                    "scale": 1.0
                },
                {
                    "segments": [{
                        "type": "naca_airfoil",
                        "code": "2412",
                        "chord": 18.0,
                        "origin": [-9.0, 0.0],
                        "angle_deg": -22.0,
                        "points": 16
                    }],
                    "plane": { "kind": "offset_principal", "base": "yz", "offset": 30.0 },
                    "twist_deg": 14.0,
                    "scale": 1.0
                },
                {
                    "segments": [{
                        "type": "naca_airfoil",
                        "code": "2412",
                        "chord": 14.0,
                        "origin": [-7.0, 0.0],
                        "angle_deg": -22.0,
                        "points": 16
                    }],
                    "plane": { "kind": "offset_principal", "base": "yz", "offset": 46.0 },
                    "twist_deg": 28.0,
                    "scale": 1.0
                }
            ]
        }),
    )
    .await;
    let blade_feat_id = loft_res["feature_id"]
        .as_str()
        .expect("loft feature_id")
        .to_string();

    // 4. Pattern 7 blades around Z axis
    call(
        "circular_pattern",
        json!({
            "part_id": "impeller",
            "feature_id": blade_feat_id,
            "axis_origin": [0.0, 0.0, 0.0],
            "axis_direction": [0.0, 0.0, 1.0],
            "count": 7,
            "total_angle_deg": 360.0
        }),
    )
    .await;

    // 5. Through-all keyway cut along shaft bore (x in [6.5, 10.5] mm, y in [-2.0, 2.0] mm)
    call(
        "extrude_sketch",
        json!({
            "part_id": "impeller",
            "plane": "xy",
            "operation": "cut",
            "through_all": true,
            "profile": [[6.5, -1.56], [10.5, -1.56], [10.5, 1.56], [6.5, 1.56]]
        }),
    )
    .await;

    // 6. Validate strict mesh quality invariants
    let val = call(
        "validate_mesh",
        json!({ "part_id": "impeller", "expected_genus": 1 }),
    )
    .await;
    assert_eq!(val["status"], "PASS", "Impeller validation failed: {val}");
    assert_eq!(val["topology"]["boundary_edges_count"], 0);
    assert_eq!(val["topology"]["non_manifold_edges_count"], 0);
    assert_eq!(val["geometry"]["self_intersections_count"], 0);
    let lt_1_count = val["geometry"]["lt_1_deg_count"]
        .as_u64()
        .unwrap_or(u64::MAX);
    assert!(
        lt_1_count <= 4,
        "Expected near-zero lt_1_deg_count at CSG blade-hub seams, got {lt_1_count}"
    );
    let lt_5_ratio = val["geometry"]["lt_5_deg_ratio"]
        .as_f64()
        .unwrap_or(1.0);
    assert!(
        lt_5_ratio <= 0.01,
        "Expected lt_5_deg_ratio <= 0.01, got {lt_5_ratio}"
    );

    // 7. Export STL & 3MF cleanly
    let tmp_dir = std::env::temp_dir().join(format!("mcpcad_impeller_{}", uuid::Uuid::new_v4().simple()));
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let stl_path = tmp_dir.join("impeller.stl");
    let mf_path = tmp_dir.join("impeller.3mf");
    let stl_res = call(
        "export_stl",
        json!({ "part_id": "impeller", "filepath": stl_path.to_str().unwrap() }),
    )
    .await;
    assert!(stl_res["filepath"].is_string() || stl_res["file_path"].is_string(), "export_stl response: {stl_res}");
    assert!(stl_path.exists() && std::fs::metadata(&stl_path).unwrap().len() > 1000);
    let mf_res = call(
        "export_3mf",
        json!({ "part_id": "impeller", "filepath": mf_path.to_str().unwrap() }),
    )
    .await;
    assert_eq!(mf_res["status"], "exported");
    assert!(mf_path.exists() && std::fs::metadata(&mf_path).unwrap().len() > 1000);
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[tokio::test]
async fn test_mcp_adjacent_joint_contacts_interference_filtering_and_simulation_audit() {
    let state = EngineState::new()
        .expect("EngineState initialization failed")
        .into_shared();
    let call = |name: &'static str, arguments: Value| {
        let st = state.clone();
        async move {
            let resp = rpc_call(
                &st,
                json!({
                    "jsonrpc": "2.0",
                    "id": 9101,
                    "method": "tools/call",
                    "params": { "name": name, "arguments": arguments }
                }),
            )
            .await;
            assert_ne!(
                resp["result"]["isError"], true,
                "Tool '{name}' unexpectedly returned error: {resp}"
            );
            parse_content(&resp)
        }
    };

    // 1. Build roboarm-like subassembly in mm:
    //    upper_arm (fixed): 40x40x100 mm centered at [0,0,50] -> Z in [0, 100]
    //    forearm (dynamic): 40x40x100 mm centered at [0,0,138] -> Z in [88, 188] (12 mm overlap with upper_arm!)
    //    j3_pinion (dynamic): 30x20x20 mm centered at [34.7,0,120] -> 0.3 mm nominal tooth overlap with forearm
    for (pid, fixed, dims, pos) in [
        ("upper_arm", true, [40.0, 40.0, 100.0], [0.0, 0.0, 50.0]),
        ("forearm", false, [40.0, 40.0, 100.0], [0.0, 0.0, 138.0]),
        ("j3_pinion", false, [30.0, 20.0, 20.0], [34.7, 0.0, 120.0]),
    ] {
        call(
            "create_part",
            json!({
                "part_id": pid,
                "name": pid,
                "material": "aluminum_6061_t6",
                "is_fixed": fixed
            }),
        )
        .await;
        call(
            "add_feature_primitive",
            json!({
                "part_id": pid,
                "primitive_type": "box",
                "params": {
                    "width": dims[0],
                    "height": dims[1],
                    "depth": dims[2],
                    "position": pos
                }
            }),
        )
        .await;
    }

    let j3_res = call(
        "create_joint",
        json!({
            "joint_id": "j3_elbow_pitch",
            "joint_type": "revolute",
            "part_a": "upper_arm",
            "part_b": "forearm",
            "anchor_a": [0.0, 0.0, 95.0],
            "anchor_b": [0.0, 0.0, 95.0],
            "axis": [0.0, 1.0, 0.0]
        }),
    )
    .await;
    assert_eq!(j3_res["contacts_enabled"], false);
    assert_eq!(j3_res["contact_exclusion_radius"], 0.0);

    call(
        "create_joint",
        json!({
            "joint_id": "j3_motor_rev",
            "joint_type": "revolute",
            "part_a": "upper_arm",
            "part_b": "j3_pinion",
            "anchor_a": [34.7, 0.0, 120.0],
            "anchor_b": [34.7, 0.0, 120.0],
            "axis": [0.0, 1.0, 0.0]
        }),
    )
    .await;
    call(
        "create_joint",
        json!({
            "joint_id": "g3_elbow_mesh",
            "joint_type": "gear",
            "part_a": "j3_pinion",
            "part_b": "forearm",
            "axis_a": [0.0, 1.0, 0.0],
            "axis_b": [0.0, 1.0, 0.0],
            "ratio": 0.3333333
        }),
    )
    .await;

    // 2. check_interference with ignore_joint_types: ["gear"] catches upper_arm <-> forearm
    let ci_gear = call(
        "check_interference",
        json!({ "ignore_joint_types": ["gear"] }),
    )
    .await;
    assert_eq!(ci_gear["status"], "FAIL");
    assert_eq!(ci_gear["interfering_pairs_count"], 1);
    assert_eq!(ci_gear["interfering_pairs"][0]["a"], "forearm");
    assert_eq!(ci_gear["interfering_pairs"][0]["b"], "upper_arm");
    assert_eq!(
        ci_gear["interfering_pairs"][0]["adjacent_joint_ids"],
        json!(["j3_elbow_pitch"])
    );
    assert_eq!(
        ci_gear["interfering_pairs"][0]["adjacent_joint_types"],
        json!(["revolute"])
    );

    // 3. check_interference with penetration_tolerance=0.5 mm accepts 0.3 mm gear overlap, fails on 12 mm elbow
    let ci_tol = call(
        "check_interference",
        json!({ "penetration_tolerance": 0.5 }),
    )
    .await;
    assert_eq!(ci_tol["status"], "FAIL");
    assert_eq!(ci_tol["interfering_pairs_count"], 1);
    assert_eq!(ci_tol["within_tolerance_pairs_count"], 1);

    // 4. check_interference with legacy ignore_adjacent=true still reports skipped_adjacent_interferences + warnings
    let ci_legacy = call("check_interference", json!({ "ignore_adjacent": true })).await;
    assert_eq!(ci_legacy["status"], "PASS");
    assert_eq!(ci_legacy["skipped_adjacent_interferences"].as_array().unwrap().len(), 1);
    assert!(!ci_legacy["warnings"].as_array().unwrap().is_empty());

    // 5. sweep_joint with ignore_joint_types: ["gear"] catches adjacent-link penetration
    let sw = call(
        "sweep_joint",
        json!({
            "joint_id": "j3_elbow_pitch",
            "from": 0.0,
            "to": 30.0,
            "steps": 3,
            "ignore_joint_types": ["gear"]
        }),
    )
    .await;
    assert_eq!(sw["status"], "FAIL");
    assert_eq!(sw["collision_detected"], true);

    // 6. set_requirements / check_requirements with no_interference + ignore_joint_types: ["gear"]
    call(
        "set_requirements",
        json!({
            "scope": "scene",
            "requirements": [
                {
                    "id": "req_no_arm_clash",
                    "type": "no_interference",
                    "ignore_joint_types": ["gear"]
                }
            ]
        }),
    )
    .await;
    let req_res = call("check_requirements", json!({})).await;
    assert_eq!(req_res["status"], "FAIL");
    assert_eq!(req_res["requirements"][0]["measured"], 1);

    // 7. run_physics_simulation with default contacts_enabled=false flags adjacent_penetrations + warnings
    let sim_default = call(
        "run_physics_simulation",
        json!({
            "duration_seconds": 0.05,
            "step_size_ms": 10.0,
            "gravity": [0.0, 0.0, 0.0]
        }),
    )
    .await;
    assert_eq!(sim_default["success"], true);
    assert_eq!(sim_default["adjacent_penetrations_count"], 1);
    assert_eq!(sim_default["adjacent_penetrations"][0]["joint_id"], "j3_elbow_pitch");
    assert!(
        sim_default["adjacent_penetrations"][0]["max_penetration_depth"]
            .as_f64()
            .unwrap()
            > 2.0
    );
    assert!(!sim_default["warnings"].as_array().unwrap().is_empty());

    // 8. run_physics_simulation with joint_contacts_mode="non_gear" generates real collisions
    //    and restores per-joint contacts_enabled=false afterward
    call("reset_physics_state", json!({})).await;
    let sim_non_gear = call(
        "run_physics_simulation",
        json!({
            "duration_seconds": 0.05,
            "step_size_ms": 10.0,
            "gravity": [0.0, 0.0, 0.0],
            "joint_contacts_mode": "non_gear"
        }),
    )
    .await;
    assert_eq!(sim_non_gear["success"], true);
    assert_eq!(sim_non_gear["joint_contacts_mode"], "non_gear");
    assert!(!sim_non_gear["collisions"].as_array().unwrap().is_empty());
    assert_eq!(sim_non_gear["adjacent_penetrations_count"], 0);

    // 9. manage_joint modifies contacts_enabled & contact_exclusion_radius, and save/load persists them
    let mod_j = call(
        "manage_joint",
        json!({
            "joint_id": "j3_elbow_pitch",
            "action": "modify",
            "params": {
                "contacts_enabled": true,
                "contact_exclusion_radius": 18.0
            }
        }),
    )
    .await;
    assert_eq!(mod_j["contacts_enabled"], true);
    assert!((mod_j["contact_exclusion_radius"].as_f64().unwrap() - 18.0).abs() < 1e-6);

    let tmp_dir = std::env::temp_dir().join(format!(
        "mcpcad_adj_joint_{}",
        uuid::Uuid::new_v4().simple()
    ));
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let proj_path = tmp_dir.join("adj_test_project.json");
    call(
        "save_project",
        json!({ "filepath": proj_path.to_str().unwrap() }),
    )
    .await;
    let loaded = call(
        "load_project",
        json!({ "filepath": proj_path.to_str().unwrap() }),
    )
    .await;
    let loaded_j3 = loaded["joints"]
        .as_array()
        .unwrap()
        .iter()
        .find(|j| j["joint_id"] == "j3_elbow_pitch")
        .expect("j3_elbow_pitch restored");
    assert_eq!(loaded_j3["contacts_enabled"], true);
    assert!((loaded_j3["contact_exclusion_radius"].as_f64().unwrap() - 18.0).abs() < 1e-6);
    let _ = std::fs::remove_dir_all(&tmp_dir);
}
