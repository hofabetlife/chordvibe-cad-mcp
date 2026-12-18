//! HTTP and Server-Sent Events (SSE) server using Axum, including real-time
//! coupled dynamic `HHT-α` simulation baking, SSE progress streaming, job cancellation,
//! and compact per-frame cache endpoints (`P5-T6`).

use std::collections::HashMap;
use std::convert::Infallible;
use std::io::Cursor;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;

use axum::{
    body::Bytes,
    extract::{DefaultBodyLimit, Path, Query, State},
    http::{header, HeaderValue, Method, StatusCode},
    response::{
        sse::{Event, KeepAlive, Sse},
        IntoResponse,
    },
    routing::{get, post},
    Json, Router,
};
use futures_util::stream::Stream;
use parking_lot::RwLock;
use serde::Deserialize;
use serde_json::{json, Value};
use tokio::sync::broadcast;
use tokio_stream::wrappers::BroadcastStream;
use tokio_stream::StreamExt;
use tower_http::cors::{AllowOrigin, CorsLayer};

use mcp_cad_core::part::Part;
use mcp_cad_fea::tetra_mesh::TetrahedralMesh;
use mcp_cad_physics::joint::CadJointType;
use mcp_cad_physics::simulator::CadJointRecord;
use mcp_cad_physics::PhysicsWorld;

use crate::error::ServerError;
use crate::live_sync::sanitize_part_id;
use crate::protocol::{handle_request, JsonRpcRequest, JsonRpcResponse};
use crate::state::{EngineState, LengthUnit, SharedState};
use crate::tools::coupled_sim::{
    launch_prepared_bake, prepare_coupled_bake_from_parts_with_physics,
    query_cached_fragment_meshes_from_manager, query_cached_frame_from_manager,
    CoupledSimSseEvent, SharedCoupledSimManager,
};

/// Maximum binary STL upload size accepted by `POST /api/parts/import-stl-bytes` (64 MiB).
const MAX_STL_UPLOAD_BYTES: usize = 64 * 1024 * 1024;
/// Maximum JSON project payload size accepted by `POST /api/project/import` (128 MiB).
const MAX_PROJECT_IMPORT_BYTES: usize = 128 * 1024 * 1024;
/// Magic header `"MCPM"` (`0x4D43504D` LE) for `GET /api/parts/:part_id/mesh`.
const MCPM_MAGIC: u32 = 0x4D43_504D;

/// Internal state passed to Axum route handlers.
#[derive(Clone)]
pub struct AppState {
    pub engine: SharedState,
    pub tx: broadcast::Sender<String>,
    pub coupled_sim: SharedCoupledSimManager,
    pub coupled_sim_events_tx: broadcast::Sender<CoupledSimSseEvent>,
    pub live_scene_events_tx: broadcast::Sender<u64>,
    pub scene_event_seq: Arc<AtomicU64>,
    pub physics_step_count: Arc<AtomicUsize>,
    pub last_synced_session_ms: Arc<AtomicU64>,
}

/// Lightweight Vulkan-independent state for the standalone coupled simulation router
/// (usable both standalone and in headless tests without a GPU/Vulkan ICD).
#[derive(Clone)]
pub struct CoupledSimHttpState {
    pub parts: Arc<RwLock<HashMap<String, Part>>>,
    pub physics_world: Arc<RwLock<PhysicsWorld>>,
    pub length_unit: Arc<RwLock<LengthUnit>>,
    pub manager: SharedCoupledSimManager,
    pub events_tx: broadcast::Sender<CoupledSimSseEvent>,
}

/// Optional query parameters for `GET /api/coupled-sim/frames/*`.
#[derive(Debug, Default, Deserialize)]
pub struct FrameQueryParams {
    pub part_id: Option<String>,
    pub include_mesh_fields: Option<bool>,
    pub include_fragment_meshes: Option<bool>,
    pub length_unit: Option<String>,
}

/// Optional query parameters for `GET /api/coupled-sim/fragments/*`.
#[derive(Debug, Default, Deserialize)]
pub struct FragmentQueryParams {
    pub length_unit: Option<String>,
}

fn error_response(err: ServerError) -> (StatusCode, Json<Value>) {
    let status = match &err {
        ServerError::InvalidArgument(_) | ServerError::Cad(_) | ServerError::Physics(_) => {
            StatusCode::BAD_REQUEST
        }
        ServerError::PartNotFound(_) => StatusCode::NOT_FOUND,
        _ => StatusCode::INTERNAL_SERVER_ERROR,
    };
    (status, Json(json!({ "error": err.to_string() })))
}

fn emit_scene_changed(app_state: &AppState) -> u64 {
    let seq = app_state.scene_event_seq.fetch_add(1, Ordering::Relaxed) + 1;
    let _ = app_state.live_scene_events_tx.send(seq);
    seq
}

fn find_part_by_id_or_sanitized<'a>(guard: &'a EngineState, raw_id: &str) -> Option<&'a Part> {
    guard.parts.get(raw_id).or_else(|| {
        guard
            .parts
            .values()
            .find(|p| sanitize_part_id(&p.id) == raw_id)
    })
}

fn serialize_joint_record(j: &CadJointRecord) -> Value {
    match &j.joint_type {
        CadJointType::Revolute {
            anchor_a,
            anchor_b,
            axis,
            limits,
        } => json!({
            "id": j.id,
            "part_a": j.part_a,
            "part_b": j.part_b,
            "joint_type": "revolute",
            "anchor_a_m": anchor_a,
            "anchor_b_m": anchor_b,
            "axis": axis,
            "limits": limits,
            "motor_target_velocity": j.motor.map(|m| m.target_velocity),
            "motor_max_force": j.motor.map(|m| m.max_force),
            "motor_target_position": j.motor.and_then(|m| m.target_position),
            "motor_position_gain": j.motor.and_then(|m| m.position_gain),
            "enabled": j.enabled,
            "contacts_enabled": j.contacts_enabled,
            "contact_exclusion_radius_m": j.contact_exclusion_radius_m,
        }),
        CadJointType::Prismatic {
            anchor_a,
            anchor_b,
            axis,
            limits,
        } => json!({
            "id": j.id,
            "part_a": j.part_a,
            "part_b": j.part_b,
            "joint_type": "prismatic",
            "anchor_a_m": anchor_a,
            "anchor_b_m": anchor_b,
            "axis": axis,
            "limits": limits,
            "motor_target_velocity": j.motor.map(|m| m.target_velocity),
            "motor_max_force": j.motor.map(|m| m.max_force),
            "motor_target_position": j.motor.and_then(|m| m.target_position),
            "motor_position_gain": j.motor.and_then(|m| m.position_gain),
            "enabled": j.enabled,
            "contacts_enabled": j.contacts_enabled,
            "contact_exclusion_radius_m": j.contact_exclusion_radius_m,
        }),
        CadJointType::Spherical { anchor_a, anchor_b } => json!({
            "id": j.id,
            "part_a": j.part_a,
            "part_b": j.part_b,
            "joint_type": "spherical",
            "anchor_a_m": anchor_a,
            "anchor_b_m": anchor_b,
            "motor_target_velocity": j.motor.map(|m| m.target_velocity),
            "motor_max_force": j.motor.map(|m| m.max_force),
            "motor_target_position": j.motor.and_then(|m| m.target_position),
            "motor_position_gain": j.motor.and_then(|m| m.position_gain),
            "enabled": j.enabled,
            "contacts_enabled": j.contacts_enabled,
            "contact_exclusion_radius_m": j.contact_exclusion_radius_m,
        }),
        CadJointType::Fixed { anchor_a, anchor_b } => json!({
            "id": j.id,
            "part_a": j.part_a,
            "part_b": j.part_b,
            "joint_type": "fixed",
            "anchor_a_m": anchor_a,
            "anchor_b_m": anchor_b,
            "motor_target_velocity": j.motor.map(|m| m.target_velocity),
            "motor_max_force": j.motor.map(|m| m.max_force),
            "motor_target_position": j.motor.and_then(|m| m.target_position),
            "motor_position_gain": j.motor.and_then(|m| m.position_gain),
            "enabled": j.enabled,
            "contacts_enabled": j.contacts_enabled,
            "contact_exclusion_radius_m": j.contact_exclusion_radius_m,
        }),
        CadJointType::Gear {
            ratio,
            axis_a,
            axis_b,
        } => json!({
            "id": j.id,
            "part_a": j.part_a,
            "part_b": j.part_b,
            "joint_type": "gear",
            "ratio": ratio,
            "axis_a": axis_a,
            "axis_b": axis_b,
            "motor_target_velocity": j.motor.map(|m| m.target_velocity),
            "motor_max_force": j.motor.map(|m| m.max_force),
            "motor_target_position": j.motor.and_then(|m| m.target_position),
            "motor_position_gain": j.motor.and_then(|m| m.position_gain),
            "enabled": j.enabled,
            "contacts_enabled": j.contacts_enabled,
            "contact_exclusion_radius_m": j.contact_exclusion_radius_m,
        }),
    }
}

/// Handler for the `/sse` endpoint.
///
/// Sends an initial `endpoint` event referencing `/message`, followed by JSON-RPC responses
/// (`message` events) and real-time coupled simulation progress (`coupled_sim` events).
async fn sse_handler(
    State(app_state): State<AppState>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    let rx_rpc = app_state.tx.subscribe();
    let rx_sim = app_state.coupled_sim_events_tx.subscribe();
    let rx_live = app_state.live_scene_events_tx.subscribe();

    let initial = tokio_stream::once(Ok::<_, Infallible>(
        Event::default().event("endpoint").data("/message"),
    ));

    let rpc_stream = BroadcastStream::new(rx_rpc).filter_map(|res| match res {
        Ok(msg) => Some(Ok(Event::default().event("message").data(msg))),
        Err(_) => None,
    });

    let sim_stream = BroadcastStream::new(rx_sim).filter_map(|res| match res {
        Ok(ev) => serde_json::to_string(&ev)
            .ok()
            .map(|payload| Ok(Event::default().event("coupled_sim").data(payload))),
        Err(_) => None,
    });

    let live_stream = BroadcastStream::new(rx_live).filter_map(|res| match res {
        Ok(rev) => Some(Ok(Event::default()
            .event("scene_updated")
            .data(json!({ "revision": rev }).to_string()))),
        Err(_) => None,
    });

    let merged = rpc_stream.merge(sim_stream).merge(live_stream);
    let combined = initial.chain(merged);

    Sse::new(combined).keep_alive(KeepAlive::default())
}

/// Handler for POST `/message` JSON-RPC calls.
async fn message_handler(
    State(app_state): State<AppState>,
    Json(req): Json<JsonRpcRequest>,
) -> Json<Option<JsonRpcResponse>> {
    let is_tools_call = req.method == "tools/call";
    let tool_name = req
        .params
        .as_ref()
        .and_then(|p| p.get("name"))
        .and_then(|n| n.as_str())
        .map(str::to_string);

    let resp = handle_request(req, &app_state.engine).await;

    if let Some(ref r) = resp {
        if let Ok(serialized) = serde_json::to_string(r) {
            let _ = app_state.tx.send(serialized);
        }
        let succeeded = r.error.is_none()
            && r.result
                .as_ref()
                .and_then(|res| res.get("isError"))
                .and_then(|v| v.as_bool())
                != Some(true);
        if is_tools_call && succeeded {
            let already_published = tool_name
                .as_deref()
                .is_some_and(crate::live_sync::should_publish_for_tool);
            if !already_published {
                emit_scene_changed(&app_state);
            }
        }
    }

    Json(resp)
}

/// SSE endpoint streaming real-time [`CoupledSimSseEvent`] updates (`/api/coupled-sim/events`).
async fn coupled_sim_events_sse(
    tx: broadcast::Sender<CoupledSimSseEvent>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    let rx = tx.subscribe();
    let initial = tokio_stream::once(Ok::<_, Infallible>(
        Event::default()
            .event("ready")
            .data(json!({ "channel": "coupled_sim" }).to_string()),
    ));
    let stream = BroadcastStream::new(rx).filter_map(|res| match res {
        Ok(ev) => serde_json::to_string(&ev)
            .ok()
            .map(|payload| Ok(Event::default().event("coupled_sim").data(payload))),
        Err(_) => None,
    });
    Sse::new(initial.chain(stream)).keep_alive(KeepAlive::default())
}

async fn app_coupled_events_handler(
    State(app_state): State<AppState>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    coupled_sim_events_sse(app_state.coupled_sim_events_tx.clone()).await
}

async fn app_coupled_bake_handler(
    State(app_state): State<AppState>,
    Json(args): Json<Value>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let (prepared, unit) = {
        let state = app_state.engine.read();
        let unit = state.resolve_length_unit(&args).map_err(error_response)?;
        let prepared = prepare_coupled_bake_from_parts_with_physics(
            &args,
            &state.parts,
            Some(&state.physics_world),
            unit,
        )
        .map_err(error_response)?;
        (prepared, unit)
    };
    let res = launch_prepared_bake(
        prepared,
        Arc::clone(&app_state.coupled_sim),
        app_state.coupled_sim_events_tx.clone(),
        unit,
    )
    .map_err(error_response)?;
    Ok(Json(res))
}

async fn app_coupled_status_latest_handler(
    State(app_state): State<AppState>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let m = app_state.coupled_sim.read();
    Ok(Json(json!({
        "latest_job": m.job_status(None),
        "jobs": m.list_jobs(),
        "cached_simulations": m.list_cached_simulation_ids()
    })))
}

async fn app_coupled_status_by_id_handler(
    State(app_state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let m = app_state.coupled_sim.read();
    let job = m.job_status(Some(&job_id)).ok_or_else(|| {
        error_response(ServerError::InvalidArgument(format!(
            "JOB_NOT_FOUND: No bake job with job_id '{job_id}'"
        )))
    })?;
    Ok(Json(json!({ "job": job })))
}

async fn app_coupled_cancel_handler(
    State(app_state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let cancelled = {
        let mut m = app_state.coupled_sim.write();
        m.cancel_job(&job_id)
    };
    if !cancelled {
        return Err(error_response(ServerError::InvalidArgument(format!(
            "JOB_NOT_FOUND: No bake job with job_id '{job_id}'"
        ))));
    }
    Ok(Json(json!({
        "status": "cancel_requested",
        "job_id": job_id
    })))
}

async fn app_coupled_frame_latest_handler(
    State(app_state): State<AppState>,
    Path(frame_index): Path<usize>,
    Query(q): Query<FrameQueryParams>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let default_unit = app_state.engine.read().length_unit;
    let unit = match q.length_unit.as_deref() {
        Some(s) => LengthUnit::parse(s).map_err(error_response)?,
        None => default_unit,
    };
    let args = json!({
        "frame_index": frame_index,
        "part_id": q.part_id,
        "include_mesh_fields": q.include_mesh_fields.unwrap_or(true),
        "include_fragment_meshes": q.include_fragment_meshes
    });
    let res =
        query_cached_frame_from_manager(&args, &app_state.coupled_sim, unit).map_err(error_response)?;
    Ok(Json(res))
}

async fn app_coupled_frame_by_sim_handler(
    State(app_state): State<AppState>,
    Path((sim_id, frame_index)): Path<(String, usize)>,
    Query(q): Query<FrameQueryParams>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let default_unit = app_state.engine.read().length_unit;
    let unit = match q.length_unit.as_deref() {
        Some(s) => LengthUnit::parse(s).map_err(error_response)?,
        None => default_unit,
    };
    let args = json!({
        "simulation_id": sim_id,
        "frame_index": frame_index,
        "part_id": q.part_id,
        "include_mesh_fields": q.include_mesh_fields.unwrap_or(true),
        "include_fragment_meshes": q.include_fragment_meshes
    });
    let res =
        query_cached_frame_from_manager(&args, &app_state.coupled_sim, unit).map_err(error_response)?;
    Ok(Json(res))
}

async fn app_coupled_fragments_latest_handler(
    State(app_state): State<AppState>,
    Query(q): Query<FragmentQueryParams>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let default_unit = app_state.engine.read().length_unit;
    let unit = match q.length_unit.as_deref() {
        Some(s) => LengthUnit::parse(s).map_err(error_response)?,
        None => default_unit,
    };
    let res = query_cached_fragment_meshes_from_manager(None, &app_state.coupled_sim, unit)
        .map_err(error_response)?;
    Ok(Json(res))
}

async fn app_coupled_fragments_by_sim_handler(
    State(app_state): State<AppState>,
    Path(sim_id): Path<String>,
    Query(q): Query<FragmentQueryParams>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let default_unit = app_state.engine.read().length_unit;
    let unit = match q.length_unit.as_deref() {
        Some(s) => LengthUnit::parse(s).map_err(error_response)?,
        None => default_unit,
    };
    let res = query_cached_fragment_meshes_from_manager(Some(&sim_id), &app_state.coupled_sim, unit)
        .map_err(error_response)?;
    Ok(Json(res))
}

async fn app_live_scene_handler(State(app_state): State<AppState>) -> Json<Value> {
    let guard = app_state.engine.read();
    let snap = crate::live_sync::build_live_snapshot(&guard, "sse");
    Json(serde_json::to_value(snap).unwrap_or_else(|_| json!({ "parts": [], "joints": [] })))
}

async fn app_live_part_stl_handler(
    State(app_state): State<AppState>,
    Path(part_id): Path<String>,
) -> impl IntoResponse {
    let mesh_opt = {
        let guard = app_state.engine.read();
        guard
            .parts
            .get(&part_id)
            .or_else(|| {
                guard
                    .parts
                    .values()
                    .find(|p| crate::live_sync::sanitize_part_id(&p.id) == part_id)
            })
            .map(|p| p.mesh.clone())
    };

    let Some(mesh) = mesh_opt else {
        return (StatusCode::NOT_FOUND, "Part not found").into_response();
    };

    let mut buf = Vec::with_capacity(84 + mesh.indices.len() * 50);
    if let Err(e) = mcp_cad_core::export_stl::export_stl_binary(&mesh, &mut buf) {
        return (StatusCode::INTERNAL_SERVER_ERROR, format!("STL export failed: {e}")).into_response();
    }

    (
        StatusCode::OK,
        [(header::CONTENT_TYPE, "application/octet-stream")],
        buf,
    )
        .into_response()
}

/// `GET /api/state`: Returns a compact JSON scene snapshot for Web Studio (`P6-T1`).
async fn studio_state_handler(State(app_state): State<AppState>) -> Json<Value> {
    let guard = app_state.engine.read();

    let mut sorted_parts: Vec<&Part> = guard.parts.values().collect();
    sorted_parts.sort_by(|a, b| a.id.cmp(&b.id));

    let parts_json: Vec<Value> = sorted_parts
        .into_iter()
        .map(|part| {
            let aabb = part.bounding_box();
            let has_mesh = !part.mesh.vertices.is_empty() && !part.mesh.indices.is_empty();
            let is_watertight =
                has_mesh && mcp_cad_viewer::extract_boundary_indices(&part.mesh).is_empty();
            let fea_status = match guard.fea.report_with_revision(&part.id) {
                Some((_, fea_rev)) if fea_rev != part.revision => "stale",
                Some(_) => "fresh",
                None => "none",
            };
            json!({
                "id": part.id,
                "name": part.name,
                "material_id": part.material.name,
                "material": part.material,
                "is_fixed": part.is_fixed,
                "revision": part.revision,
                "dag_nodes_count": part.dag.nodes.len(),
                "triangles_count": part.mesh.indices.len(),
                "vertices_count": part.mesh.vertices.len(),
                "bounding_box": {
                    "min": aabb.min,
                    "max": aabb.max,
                    "dimensions": aabb.dimensions(),
                },
                "volume_m3": part.volume(),
                "mass_kg": part.mass(),
                "is_watertight": is_watertight,
                "fea_status": fea_status,
            })
        })
        .collect();

    let mut sorted_materials = guard.materials.list();
    sorted_materials.sort_by(|a, b| a.name.cmp(&b.name));

    let mut sorted_joints: Vec<&CadJointRecord> = guard.physics_world.joints().values().collect();
    sorted_joints.sort_by(|a, b| a.id.cmp(&b.id));
    let joints_json: Vec<Value> = sorted_joints
        .into_iter()
        .map(serialize_joint_record)
        .collect();

    let mut fea_map = serde_json::Map::new();
    let mut fea_ids: Vec<&String> = guard.fea.reports.keys().collect();
    fea_ids.sort();
    for part_id in fea_ids {
        if let Some((rep, rev)) = guard.fea.report_with_revision(part_id) {
            fea_map.insert(
                part_id.clone(),
                json!({
                    "revision": rev,
                    "max_von_mises_mpa": rep.max_stress_von_mises_pa / 1.0e6,
                    "max_displacement_m": rep.max_displacement_m,
                    "min_safety_factor": rep.factor_of_safety,
                    "verdict": rep.verdict,
                    "equilibrium_error_pct": rep.diagnostics.equilibrium_error_pct,
                }),
            );
        }
    }

    let step_count = app_state
        .physics_step_count
        .load(Ordering::Relaxed)
        .max(guard.last_simulation.as_ref().map(|s| s.step_count).unwrap_or(0));

    Json(json!({
        "parts": parts_json,
        "materials": sorted_materials,
        "joints": joints_json,
        "fea": Value::Object(fea_map),
        "physics": {
            "gravity_m_s2": guard.physics_world.gravity(),
            "current_time_s": guard.physics_world.current_time(),
            "step_count": step_count,
            "has_simulation": guard.last_simulation.is_some(),
        },
        "length_unit": guard.length_unit.as_str(),
    }))
}

/// `GET /api/events`: Studio SSE endpoint emitting `ready`, `state_changed`, and `coupled_sim` (`P6-T1`).
async fn studio_events_handler(
    State(app_state): State<AppState>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    let rx_live = app_state.live_scene_events_tx.subscribe();
    let rx_sim = app_state.coupled_sim_events_tx.subscribe();

    let initial = tokio_stream::once(Ok::<_, Infallible>(
        Event::default()
            .event("ready")
            .data(json!({ "channel": "studio" }).to_string()),
    ));

    let live_stream = BroadcastStream::new(rx_live).filter_map(|res| match res {
        Ok(rev) => Some(Ok(Event::default()
            .event("state_changed")
            .data(json!({ "revision": rev }).to_string()))),
        Err(_) => None,
    });

    let sim_stream = BroadcastStream::new(rx_sim).filter_map(|res| match res {
        Ok(ev) => serde_json::to_string(&ev)
            .ok()
            .map(|payload| Ok(Event::default().event("coupled_sim").data(payload))),
        Err(_) => None,
    });

    Sse::new(initial.chain(live_stream.merge(sim_stream))).keep_alive(KeepAlive::default())
}

/// `GET /api/parts/:part_id/mesh`: Packs `TriangleMesh` positions, normals, indices, and boundary edges
/// into a compact little-endian `MCPM` binary buffer (`P6-T1`).
async fn studio_part_mesh_handler(
    State(app_state): State<AppState>,
    Path(part_id): Path<String>,
) -> impl IntoResponse {
    let (mesh, boundary_indices) = {
        let guard = app_state.engine.read();
        let Some(part) = find_part_by_id_or_sanitized(&guard, &part_id) else {
            return error_response(ServerError::PartNotFound(part_id)).into_response();
        };
        let boundary = mcp_cad_viewer::extract_boundary_indices(&part.mesh);
        (part.mesh.clone(), boundary)
    };

    let vertex_count = mesh.vertices.len();
    let index_count = mesh.indices.len() * 3;
    let boundary_vertex_count = boundary_indices.len();
    let total_bytes =
        16 + vertex_count * 12 + vertex_count * 12 + index_count * 4 + boundary_vertex_count * 12;

    let mut buf = Vec::with_capacity(total_bytes);
    buf.extend_from_slice(&MCPM_MAGIC.to_le_bytes());
    buf.extend_from_slice(&(vertex_count as u32).to_le_bytes());
    buf.extend_from_slice(&(index_count as u32).to_le_bytes());
    buf.extend_from_slice(&(boundary_vertex_count as u32).to_le_bytes());

    for v in &mesh.vertices {
        buf.extend_from_slice(&(v.position[0] as f32).to_le_bytes());
        buf.extend_from_slice(&(v.position[1] as f32).to_le_bytes());
        buf.extend_from_slice(&(v.position[2] as f32).to_le_bytes());
    }
    for v in &mesh.vertices {
        buf.extend_from_slice(&(v.normal[0] as f32).to_le_bytes());
        buf.extend_from_slice(&(v.normal[1] as f32).to_le_bytes());
        buf.extend_from_slice(&(v.normal[2] as f32).to_le_bytes());
    }
    for tri in &mesh.indices {
        buf.extend_from_slice(&tri[0].to_le_bytes());
        buf.extend_from_slice(&tri[1].to_le_bytes());
        buf.extend_from_slice(&tri[2].to_le_bytes());
    }
    for &idx in &boundary_indices {
        let pos = mesh
            .vertices
            .get(idx as usize)
            .map(|v| v.position)
            .unwrap_or([0.0, 0.0, 0.0]);
        buf.extend_from_slice(&(pos[0] as f32).to_le_bytes());
        buf.extend_from_slice(&(pos[1] as f32).to_le_bytes());
        buf.extend_from_slice(&(pos[2] as f32).to_le_bytes());
    }

    (
        StatusCode::OK,
        [
            (header::CONTENT_TYPE, "application/octet-stream"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        buf,
    )
        .into_response()
}

/// Projects FEA nodal von Mises stress (`MPa`) and nodal displacements (`m`) onto surface vertices
/// using a spatial grid + inverse-distance weighting over the 4 nearest tetrahedral nodes.
fn project_fea_field_to_surface(
    surface_mesh: &mcp_cad_core::topology::TriangleMesh,
    tet_mesh: &TetrahedralMesh,
    nodal_stresses_pa: &[f64],
    nodal_displacements_m: &[[f64; 3]],
) -> (Vec<f64>, Vec<[f64; 3]>) {
    let n_nodes = tet_mesh.nodes.len();
    if surface_mesh.vertices.is_empty() || n_nodes == 0 {
        return (Vec::new(), Vec::new());
    }

    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for node in &tet_mesh.nodes {
        for k in 0..3 {
            min[k] = min[k].min(node.position[k]);
            max[k] = max[k].max(node.position[k]);
        }
    }
    let diag = ((max[0] - min[0]).powi(2) + (max[1] - min[1]).powi(2) + (max[2] - min[2]).powi(2))
        .sqrt()
        .max(1e-6);
    let cell_size = (diag / (n_nodes as f64).cbrt().max(1.0)).max(1e-6);
    let inv_cell = 1.0 / cell_size;

    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::with_capacity(n_nodes);
    for (idx, node) in tet_mesh.nodes.iter().enumerate() {
        let cell = [
            (node.position[0] * inv_cell).floor() as i64,
            (node.position[1] * inv_cell).floor() as i64,
            (node.position[2] * inv_cell).floor() as i64,
        ];
        grid.entry(cell).or_default().push(idx);
    }

    let mut vertex_stress_mpa = Vec::with_capacity(surface_mesh.vertices.len());
    let mut vertex_displacements_m = Vec::with_capacity(surface_mesh.vertices.len());
    let mut candidates: Vec<(f64, usize)> = Vec::with_capacity(32);

    for v in &surface_mesh.vertices {
        let p = v.position;
        let base = [
            (p[0] * inv_cell).floor() as i64,
            (p[1] * inv_cell).floor() as i64,
            (p[2] * inv_cell).floor() as i64,
        ];
        candidates.clear();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&[base[0] + dx, base[1] + dy, base[2] + dz]) {
                        for &node_idx in bucket {
                            let np = tet_mesh.nodes[node_idx].position;
                            let d2 = (np[0] - p[0]).powi(2)
                                + (np[1] - p[1]).powi(2)
                                + (np[2] - p[2]).powi(2);
                            candidates.push((d2, node_idx));
                        }
                    }
                }
            }
        }

        if candidates.is_empty() {
            for (node_idx, node) in tet_mesh.nodes.iter().enumerate() {
                let np = node.position;
                let d2 = (np[0] - p[0]).powi(2)
                    + (np[1] - p[1]).powi(2)
                    + (np[2] - p[2]).powi(2);
                candidates.push((d2, node_idx));
            }
        }

        candidates.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let (nearest_d2, nearest_idx) = candidates[0];
        if nearest_d2 <= 1e-24 {
            let stress_mpa = nodal_stresses_pa.get(nearest_idx).copied().unwrap_or(0.0) / 1.0e6;
            let disp = nodal_displacements_m
                .get(nearest_idx)
                .copied()
                .unwrap_or([0.0; 3]);
            vertex_stress_mpa.push(stress_mpa);
            vertex_displacements_m.push(disp);
            continue;
        }

        let k_count = candidates.len().min(4);
        let mut w_sum = 0.0_f64;
        let mut stress_acc = 0.0_f64;
        let mut disp_acc = [0.0_f64; 3];
        for &(d2, idx) in &candidates[..k_count] {
            let w = 1.0 / d2.max(1e-24);
            w_sum += w;
            stress_acc += w * (nodal_stresses_pa.get(idx).copied().unwrap_or(0.0) / 1.0e6);
            let disp = nodal_displacements_m.get(idx).copied().unwrap_or([0.0; 3]);
            disp_acc[0] += w * disp[0];
            disp_acc[1] += w * disp[1];
            disp_acc[2] += w * disp[2];
        }
        let inv_w = if w_sum > 0.0 { 1.0 / w_sum } else { 1.0 };
        vertex_stress_mpa.push(stress_acc * inv_w);
        vertex_displacements_m.push([
            disp_acc[0] * inv_w,
            disp_acc[1] * inv_w,
            disp_acc[2] * inv_w,
        ]);
    }

    (vertex_stress_mpa, vertex_displacements_m)
}

/// `GET /api/parts/:part_id/fea-field`: Projects static FEA stress & displacement onto surface mesh (`P6-T1`).
async fn studio_part_fea_field_handler(
    State(app_state): State<AppState>,
    Path(part_id): Path<String>,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let guard = app_state.engine.read();
    let part = find_part_by_id_or_sanitized(&guard, &part_id)
        .ok_or_else(|| error_response(ServerError::PartNotFound(part_id.clone())))?;

    let (report, fea_revision) = guard.fea.report_with_revision(&part.id).ok_or_else(|| {
        (
            StatusCode::NOT_FOUND,
            Json(json!({
                "error": format!("FEA_NOT_FOUND: No FEA report computed for part '{}'", part.id)
            })),
        )
    })?;
    let tet_mesh = guard.fea.meshes.get(&part.id).ok_or_else(|| {
        (
            StatusCode::NOT_FOUND,
            Json(json!({
                "error": format!("FEA_MESH_NOT_FOUND: No tetrahedral FEA mesh cached for part '{}'", part.id)
            })),
        )
    })?;

    if tet_mesh.nodes.is_empty()
        || report.nodal_von_mises_stresses.len() != tet_mesh.nodes.len()
        || report.nodal_displacements.len() != tet_mesh.nodes.len()
    {
        return Err(error_response(ServerError::InvalidArgument(format!(
            "FEA nodal arrays are empty or mismatched for part '{}'",
            part.id
        ))));
    }

    let (vertex_stress_mpa, vertex_displacements_m) = project_fea_field_to_surface(
        &part.mesh,
        tet_mesh,
        &report.nodal_von_mises_stresses,
        &report.nodal_displacements,
    );

    let safety_status = if report.factor_of_safety >= 1.5 {
        "SAFE"
    } else if report.factor_of_safety >= 1.0 {
        "WARNING_HIGH_STRESS"
    } else {
        "FAILURE_YIELD_EXCEEDED"
    };

    let annotations = crate::tools::render::collect_fea_annotations_json(&guard, &part.id);

    Ok(Json(json!({
        "part_id": part.id,
        "fea_revision": fea_revision,
        "part_revision": part.revision,
        "is_stale": fea_revision != part.revision,
        "max_von_mises_mpa": report.max_stress_von_mises_pa / 1.0e6,
        "max_displacement_m": report.max_displacement_m,
        "min_safety_factor": report.factor_of_safety,
        "safety_status": safety_status,
        "verdict": report.verdict,
        "element_order": report.element_order,
        "equilibrium_error_pct": report.diagnostics.equilibrium_error_pct,
        "vertex_stress_mpa": vertex_stress_mpa,
        "vertex_displacements_m": vertex_displacements_m,
        "annotations": annotations,
    })))
}

fn parse_positive_opt_f64(args: &Value, field: &str) -> Result<Option<f64>, ServerError> {
    let Some(v) = args.get(field) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let val = v.as_f64().ok_or_else(|| {
        ServerError::InvalidArgument(format!("Invalid '{field}': must be a finite positive number"))
    })?;
    if !val.is_finite() || val <= 0.0 {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{field}': must be finite and > 0.0, got {val}"
        )));
    }
    Ok(Some(val))
}

/// `POST /api/physics/step`: Advances the rigid-body `f64` `PhysicsWorld` and returns updated transforms (`P6-T1`).
async fn studio_physics_step_handler(
    State(app_state): State<AppState>,
    body: Bytes,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let args: Value = if body.is_empty() {
        json!({})
    } else {
        serde_json::from_slice(&body).map_err(|e| {
            error_response(ServerError::InvalidArgument(format!(
                "Invalid JSON body: {e}"
            )))
        })?
    };

    let dt_s = if let Some(s) = parse_positive_opt_f64(&args, "dt_s").map_err(error_response)? {
        s
    } else if let Some(ms) = parse_positive_opt_f64(&args, "dt_ms").map_err(error_response)? {
        ms / 1000.0
    } else {
        1.0 / 60.0
    };
    let duration_opt = parse_positive_opt_f64(&args, "duration_s").map_err(error_response)?;

    let (time_s, steps_executed, bodies_map, collisions) = {
        let mut guard = app_state.engine.write();

        // Sync any missing CAD parts into PhysicsWorld before stepping
        let missing_parts: Vec<Part> = guard
            .parts
            .values()
            .filter(|p| !p.mesh.vertices.is_empty() && !guard.physics_world.has_part(&p.id))
            .cloned()
            .collect();
        for part in &missing_parts {
            let _ = guard.physics_world.add_part(part, !part.is_fixed);
        }

        let (steps, collisions) = if let Some(dur) = duration_opt {
            let n_steps = ((dur / dt_s).ceil() as usize).clamp(1, 2048);
            let sub_dt = dur / (n_steps as f64);
            let mut all_collisions = Vec::new();
            for _ in 0..n_steps {
                let mut recs = guard.physics_world.step(sub_dt);
                all_collisions.append(&mut recs);
            }
            (n_steps, all_collisions)
        } else {
            (1usize, guard.physics_world.step(dt_s))
        };

        let mut bodies = serde_json::Map::new();
        for (_handle, rb) in guard.physics_world.body_registry().iter() {
            if rb.part_id.eq_ignore_ascii_case("ground") || rb.part_id.eq_ignore_ascii_case("world") {
                continue;
            }
            let q = rb.orientation.quaternion();
            bodies.insert(
                rb.part_id.clone(),
                json!({
                    "position": [rb.position.x, rb.position.y, rb.position.z],
                    "quaternion": [q.i, q.j, q.k, q.w],
                }),
            );
        }

        (
            guard.physics_world.current_time(),
            steps,
            Value::Object(bodies),
            collisions,
        )
    };

    let step_count = app_state
        .physics_step_count
        .fetch_add(steps_executed, Ordering::Relaxed)
        + steps_executed;

    Ok(Json(json!({
        "time_s": time_s,
        "step_count": step_count,
        "bodies": bodies_map,
        "collisions": collisions,
    })))
}

/// `GET /api/physics/trajectory`: Returns the latest physics simulation telemetry summary (`P6-T1`).
async fn studio_physics_trajectory_handler(State(app_state): State<AppState>) -> Json<Value> {
    let guard = app_state.engine.read();
    Json(json!({
        "has_simulation": guard.last_simulation.is_some(),
        "summary": guard.last_simulation,
    }))
}

/// `POST /api/live-sync/sync-engine`: Synchronizes this SSE engine with the latest saved
/// Live MCP session (`project_session.json`) when the disk snapshot is newer (or `force: true`).
async fn studio_sync_live_engine_handler(
    State(app_state): State<AppState>,
    body: Bytes,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    let args: Value = if body.is_empty() {
        json!({})
    } else {
        serde_json::from_slice(&body).map_err(|e| {
            error_response(ServerError::InvalidArgument(format!(
                "Invalid JSON body: {e}"
            )))
        })?
    };
    let force = args.get("force").and_then(|v| v.as_bool()).unwrap_or(false);

    let status = crate::tools::project::session_status_from_live_dirs();
    let exists = status
        .get("exists")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if !exists {
        return Ok(Json(json!({
            "synced": false,
            "reason": "no_saved_session",
        })));
    }
    let disk_ms = status
        .get("saved_at_ms")
        .and_then(|v| v.as_u64())
        .unwrap_or(0);
    let prev_ms = app_state.last_synced_session_ms.load(Ordering::Relaxed);
    let current_parts_empty = app_state.engine.read().parts.is_empty();

    if !force && disk_ms > 0 && disk_ms <= prev_ms && !current_parts_empty {
        let guard = app_state.engine.read();
        return Ok(Json(json!({
            "synced": false,
            "reason": "already_up_to_date",
            "saved_at_ms": disk_ms,
            "parts_count": guard.parts.len(),
            "joints_count": guard.physics_world.joints().len(),
        })));
    }

    let (restored, parts_count, joints_count) = {
        let mut guard = app_state.engine.write();
        let ok = crate::tools::project::restore_session_from_live_dirs(&mut guard)
            .map_err(error_response)?;
        (ok, guard.parts.len(), guard.physics_world.joints().len())
    };

    if restored && disk_ms > 0 {
        app_state
            .last_synced_session_ms
            .store(disk_ms, Ordering::Relaxed);
    }

    Ok(Json(json!({
        "synced": restored,
        "saved_at_ms": disk_ms,
        "parts_count": parts_count,
        "joints_count": joints_count,
    })))
}

/// Query parameters for `POST /api/parts/import-stl-bytes`.
#[derive(Debug, Default, Deserialize)]
pub struct ImportStlBytesQuery {
    pub name: Option<String>,
    pub material: Option<String>,
    pub part_id: Option<String>,
    pub stl_unit: Option<String>,
    pub is_fixed: Option<bool>,
}

/// `POST /api/parts/import-stl-bytes`: Imports raw binary/ASCII STL bytes directly into `EngineState` (`P6-T1`).
async fn studio_import_stl_bytes_handler(
    State(app_state): State<AppState>,
    Query(q): Query<ImportStlBytesQuery>,
    body: Bytes,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    if body.is_empty() {
        return Err(error_response(ServerError::InvalidArgument(
            "STL request body is empty".to_string(),
        )));
    }
    if body.len() > MAX_STL_UPLOAD_BYTES {
        return Err(error_response(ServerError::InvalidArgument(format!(
            "STL upload exceeds {MAX_STL_UPLOAD_BYTES} bytes limit"
        ))));
    }

    let stl_unit = match q.stl_unit.as_deref() {
        Some(raw) if !raw.trim().is_empty() => LengthUnit::parse(raw).map_err(error_response)?,
        Some(_) => {
            return Err(error_response(ServerError::InvalidArgument(
                "Query parameter 'stl_unit' cannot be empty".to_string(),
            )))
        }
        None => LengthUnit::Mm,
    };

    let part_id = match q.part_id.as_deref() {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(error_response(ServerError::InvalidArgument(
                    "Query parameter 'part_id' cannot be empty".to_string(),
                )));
            }
            if trimmed.eq_ignore_ascii_case("ground") || trimmed.eq_ignore_ascii_case("world") {
                return Err(error_response(ServerError::InvalidArgument(format!(
                    "Part id '{trimmed}' is reserved ('ground' and 'world' are reserved static physics anchors)"
                ))));
            }
            trimmed.to_string()
        }
        None => format!("part-{}", uuid::Uuid::new_v4().simple()),
    };

    let part_name = match q.name.as_deref() {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(error_response(ServerError::InvalidArgument(
                    "Query parameter 'name' cannot be empty".to_string(),
                )));
            }
            trimmed.to_string()
        }
        None => part_id.clone(),
    };

    let material_key = match q.material.as_deref() {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return Err(error_response(ServerError::InvalidArgument(
                    "Query parameter 'material' cannot be empty".to_string(),
                )));
            }
            trimmed.to_string()
        }
        None => "steel_structural_aisi1020".to_string(),
    };
    let is_fixed = q.is_fixed.unwrap_or(false);

    // Parse and scale STL before taking EngineState write lock
    let mut cursor = Cursor::new(body.as_ref());
    let mut mesh = mcp_cad_core::import_stl(&mut cursor)
        .map_err(|e| error_response(ServerError::Cad(e)))?;
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(error_response(ServerError::InvalidArgument(
            "Imported STL contains no triangles".to_string(),
        )));
    }

    let scale = stl_unit.to_meters_factor();
    if (scale - 1.0).abs() > f64::EPSILON {
        for v in &mut mesh.vertices {
            v.position[0] *= scale;
            v.position[1] *= scale;
            v.position[2] *= scale;
        }
    }

    let resp = {
        let mut guard = app_state.engine.write();
        if guard.parts.contains_key(&part_id) {
            return Err(error_response(ServerError::InvalidArgument(format!(
                "Part with id '{part_id}' already exists"
            ))));
        }

        let material = guard.materials.get(&material_key).cloned().ok_or_else(|| {
            let available: Vec<_> = guard
                .materials
                .list()
                .into_iter()
                .map(|m| m.name.as_str())
                .collect();
            error_response(ServerError::InvalidArgument(format!(
                "Material '{material_key}' not found in registry. Available presets: {}",
                available.join(", ")
            )))
        })?;

        let material_id = material.name.clone();
        let mut part = Part::new(&part_id, &part_name, material);
        part.is_fixed = is_fixed;
        part.mesh = mesh;
        part.ensure_imported_mesh_in_dag();
        part.bump_revision();

        if !part.mesh.vertices.is_empty() {
            let _ = guard.physics_world.add_part(&part, !part.is_fixed);
        }

        let bbox = part.bounding_box();
        let summary = part.summary();
        let vertices_count = part.mesh.vertices.len();
        let triangles_count = part.mesh.indices.len();
        let revision = part.revision;

        guard.send_gui_mesh(&part.mesh);
        guard.parts.insert(part_id.clone(), part);

        crate::live_sync::publish_live_snapshot(
            &mut guard,
            "import_stl",
            &json!({ "part_id": part_id, "name": part_name }),
            false,
            0.0,
            "web_studio",
        );

        json!({
            "part_id": part_id,
            "name": part_name,
            "material_id": material_id,
            "is_fixed": is_fixed,
            "revision": revision,
            "triangles_count": triangles_count,
            "vertices_count": vertices_count,
            "volume_m3": summary.volume,
            "mass_kg": summary.mass,
            "bounding_box": {
                "min": bbox.min,
                "max": bbox.max,
                "dimensions": bbox.dimensions(),
            },
            "stl_unit": stl_unit.as_str(),
            "status": "stl_imported",
        })
    };

    emit_scene_changed(&app_state);
    Ok(Json(resp))
}

/// Query parameters for `GET /api/project/export`.
#[derive(Debug, Default, Deserialize)]
pub struct ExportProjectQuery {
    pub project_name: Option<String>,
    pub include_simulation_data: Option<bool>,
}

/// `GET /api/project/export`: Serializes the complete Rust engine state (CAD DAG, materials,
/// joints, requirements, FEA reports/meshes, physics telemetry, and coupled simulations) into a `ProjectFile` JSON.
async fn studio_project_export_handler(
    State(app_state): State<AppState>,
    Query(q): Query<ExportProjectQuery>,
) -> impl IntoResponse {
    let project_name = q
        .project_name
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("MCP-CAD Project")
        .to_string();
    let include_sim = q.include_simulation_data.unwrap_or(true);

    let project_file = {
        let guard = app_state.engine.read();
        crate::tools::project::build_project_file(&guard, &project_name, include_sim, include_sim, None)
    };

    match serde_json::to_vec_pretty(&project_file) {
        Ok(bytes) => (
            StatusCode::OK,
            [
                (header::CONTENT_TYPE, "application/json"),
                (header::CACHE_CONTROL, "no-store"),
            ],
            bytes,
        )
            .into_response(),
        Err(e) => error_response(ServerError::Json(e)).into_response(),
    }
}

/// `POST /api/project/import`: Atomically restores a `ProjectFile` JSON document into `EngineState`,
/// rebuilds DAG geometry, physics, FEA, and coupled simulations, and publishes Live Sync + session checkpoint.
async fn studio_project_import_handler(
    State(app_state): State<AppState>,
    body: Bytes,
) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
    if body.is_empty() {
        return Err(error_response(ServerError::InvalidArgument(
            "Project JSON payload is empty".to_string(),
        )));
    }
    let project_file: crate::tools::project::ProjectFile =
        serde_json::from_slice(&body).map_err(|e| error_response(ServerError::Json(e)))?;

    let resp = {
        let mut guard = app_state.engine.write();
        let info = crate::tools::project::apply_project_file(project_file, &mut guard)
            .map_err(error_response)?;

        crate::live_sync::publish_live_snapshot(
            &mut guard,
            "load_project",
            &json!({ "project": info.project, "source": "web_studio" }),
            false,
            0.0,
            "web_studio",
        );

        json!({
            "status": "loaded",
            "schema_version": info.schema_version,
            "project": info.project,
            "saved_at_ms": info.saved_at_ms,
            "parts_count": guard.parts.len(),
            "joints_count": guard.physics_world.joints().len(),
            "materials_count": guard.materials.len(),
            "fea_reports_count": info.fea_reports_count,
            "has_physics_simulation": info.has_physics_simulation,
            "coupled_simulations_count": info.coupled_simulations_count,
            "length_unit": guard.length_unit.as_str(),
            "units": guard.length_unit.units_metadata(),
            "workspace_meta": info.workspace_meta,
            "parts": info.parts_summary,
            "joints": info.joints_summary,
        })
    };

    emit_scene_changed(&app_state);
    Ok(Json(resp))
}

/// `GET /api/project/session-status`: Reports metadata about the auto-saved session checkpoint on disk.
async fn studio_project_session_status_handler() -> Json<Value> {
    Json(crate::tools::project::session_status_from_live_dirs())
}

/// Creates the Axum router for the MCP HTTP/SSE server including coupled simulation baking,
/// real-time SSE progress streaming, job cancellation, live scene inspection, and per-frame cache endpoints (`P5-T6`).
pub fn build_router(engine: SharedState) -> (Router, broadcast::Sender<String>) {
    let (tx, _) = broadcast::channel(128);
    let (coupled_sim, coupled_sim_events_tx, live_scene_events_tx) = {
        let guard = engine.read();
        (
            Arc::clone(&guard.coupled_sim),
            guard.coupled_sim_events_tx.clone(),
            guard.live_scene_events_tx.clone(),
        )
    };
    let app_state = AppState {
        engine,
        tx: tx.clone(),
        coupled_sim,
        coupled_sim_events_tx,
        live_scene_events_tx,
        scene_event_seq: Arc::new(AtomicU64::new(0)),
        physics_step_count: Arc::new(AtomicUsize::new(0)),
        last_synced_session_ms: Arc::new(AtomicU64::new(0)),
    };

    let router = Router::new()
        .route("/sse", get(sse_handler))
        .route("/message", post(message_handler))
        .route("/api/state", get(studio_state_handler))
        .route("/api/events", get(studio_events_handler))
        .route("/api/parts/:part_id/mesh", get(studio_part_mesh_handler))
        .route(
            "/api/parts/:part_id/fea-field",
            get(studio_part_fea_field_handler),
        )
        .route("/api/physics/step", post(studio_physics_step_handler))
        .route(
            "/api/physics/trajectory",
            get(studio_physics_trajectory_handler),
        )
        .route(
            "/api/parts/import-stl-bytes",
            post(studio_import_stl_bytes_handler)
                .layer(DefaultBodyLimit::max(MAX_STL_UPLOAD_BYTES)),
        )
        .route("/api/project/export", get(studio_project_export_handler))
        .route(
            "/api/project/import",
            post(studio_project_import_handler)
                .layer(DefaultBodyLimit::max(MAX_PROJECT_IMPORT_BYTES)),
        )
        .route(
            "/api/project/session-status",
            get(studio_project_session_status_handler),
        )
        .route("/api/live/scene", get(app_live_scene_handler))
        .route("/api/live/part/:part_id", get(app_live_part_stl_handler))
        .route(
            "/api/live-sync/sync-engine",
            post(studio_sync_live_engine_handler),
        )
        .route("/api/coupled-sim/events", get(app_coupled_events_handler))
        .route("/api/coupled-sim/bake", post(app_coupled_bake_handler))
        .route("/api/coupled-sim/status", get(app_coupled_status_latest_handler))
        .route(
            "/api/coupled-sim/status/:job_id",
            get(app_coupled_status_by_id_handler),
        )
        .route(
            "/api/coupled-sim/cancel/:job_id",
            post(app_coupled_cancel_handler),
        )
        .route(
            "/api/coupled-sim/frames/:frame_index",
            get(app_coupled_frame_latest_handler),
        )
        .route(
            "/api/coupled-sim/frames/:sim_id/:frame_index",
            get(app_coupled_frame_by_sim_handler),
        )
        .route(
            "/api/coupled-sim/fragments",
            get(app_coupled_fragments_latest_handler),
        )
        .route(
            "/api/coupled-sim/fragments/:sim_id",
            get(app_coupled_fragments_by_sim_handler),
        )
        .layer(build_cors_layer())
        .with_state(app_state);

    (router, tx)
}

/// Builds a strict local-only CORS layer (`P5-T90`).
/// Allows local Web Studio origins by default plus any explicit comma-separated origins
/// configured via `MCP_CAD_ALLOWED_ORIGINS` (ignoring wildcard `*`).
pub fn build_cors_layer() -> CorsLayer {
    let mut allowed: Vec<HeaderValue> = vec![
        HeaderValue::from_static("http://localhost:3000"),
        HeaderValue::from_static("http://127.0.0.1:3000"),
        HeaderValue::from_static("http://localhost:5173"),
        HeaderValue::from_static("http://127.0.0.1:5173"),
    ];

    if let Ok(extra) = std::env::var("MCP_CAD_ALLOWED_ORIGINS") {
        for raw in extra.split(',') {
            let trimmed = raw.trim();
            if trimmed.is_empty() || trimmed == "*" {
                continue;
            }
            if let Ok(val) = HeaderValue::from_str(trimmed) {
                if !allowed.contains(&val) {
                    allowed.push(val);
                }
            }
        }
    }

    CorsLayer::new()
        .allow_origin(AllowOrigin::list(allowed))
        .allow_methods([Method::GET, Method::POST, Method::OPTIONS])
        .allow_headers([
            header::CONTENT_TYPE,
            header::ACCEPT,
            header::AUTHORIZATION,
        ])
}

/// Creates a standalone Vulkan-independent Axum router exposing only `/api/coupled-sim/*`
/// endpoints (for embedded deployments and headless integration testing).
pub fn build_coupled_sim_router(state: CoupledSimHttpState) -> Router {
    async fn events_h(
        State(st): State<CoupledSimHttpState>,
    ) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
        coupled_sim_events_sse(st.events_tx.clone()).await
    }

    async fn bake_h(
        State(st): State<CoupledSimHttpState>,
        Json(args): Json<Value>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let unit = LengthUnit::resolve_from_args(&args, *st.length_unit.read())
            .map_err(error_response)?;
        let prepared = {
            let parts = st.parts.read();
            let physics_world = st.physics_world.read();
            prepare_coupled_bake_from_parts_with_physics(
                &args,
                &parts,
                Some(&physics_world),
                unit,
            )
            .map_err(error_response)?
        };
        let res = launch_prepared_bake(
            prepared,
            Arc::clone(&st.manager),
            st.events_tx.clone(),
            unit,
        )
        .map_err(error_response)?;
        Ok(Json(res))
    }

    async fn status_latest_h(State(st): State<CoupledSimHttpState>) -> Json<Value> {
        let m = st.manager.read();
        Json(json!({
            "latest_job": m.job_status(None),
            "jobs": m.list_jobs(),
            "cached_simulations": m.list_cached_simulation_ids()
        }))
    }

    async fn status_by_id_h(
        State(st): State<CoupledSimHttpState>,
        Path(job_id): Path<String>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let m = st.manager.read();
        let job = m.job_status(Some(&job_id)).ok_or_else(|| {
            error_response(ServerError::InvalidArgument(format!(
                "JOB_NOT_FOUND: No bake job with job_id '{job_id}'"
            )))
        })?;
        Ok(Json(json!({ "job": job })))
    }

    async fn cancel_h(
        State(st): State<CoupledSimHttpState>,
        Path(job_id): Path<String>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let cancelled = {
            let mut m = st.manager.write();
            m.cancel_job(&job_id)
        };
        if !cancelled {
            return Err(error_response(ServerError::InvalidArgument(format!(
                "JOB_NOT_FOUND: No bake job with job_id '{job_id}'"
            ))));
        }
        Ok(Json(json!({
            "status": "cancel_requested",
            "job_id": job_id
        })))
    }

    async fn frame_latest_h(
        State(st): State<CoupledSimHttpState>,
        Path(frame_index): Path<usize>,
        Query(q): Query<FrameQueryParams>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let default_unit = *st.length_unit.read();
        let unit = match q.length_unit.as_deref() {
            Some(s) => LengthUnit::parse(s).map_err(error_response)?,
            None => default_unit,
        };
        let args = json!({
            "frame_index": frame_index,
            "part_id": q.part_id,
            "include_mesh_fields": q.include_mesh_fields.unwrap_or(true),
            "include_fragment_meshes": q.include_fragment_meshes
        });
        let res = query_cached_frame_from_manager(&args, &st.manager, unit).map_err(error_response)?;
        Ok(Json(res))
    }

    async fn frame_by_sim_h(
        State(st): State<CoupledSimHttpState>,
        Path((sim_id, frame_index)): Path<(String, usize)>,
        Query(q): Query<FrameQueryParams>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let default_unit = *st.length_unit.read();
        let unit = match q.length_unit.as_deref() {
            Some(s) => LengthUnit::parse(s).map_err(error_response)?,
            None => default_unit,
        };
        let args = json!({
            "simulation_id": sim_id,
            "frame_index": frame_index,
            "part_id": q.part_id,
            "include_mesh_fields": q.include_mesh_fields.unwrap_or(true),
            "include_fragment_meshes": q.include_fragment_meshes
        });
        let res = query_cached_frame_from_manager(&args, &st.manager, unit).map_err(error_response)?;
        Ok(Json(res))
    }

    async fn fragments_latest_h(
        State(st): State<CoupledSimHttpState>,
        Query(q): Query<FragmentQueryParams>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let default_unit = *st.length_unit.read();
        let unit = match q.length_unit.as_deref() {
            Some(s) => LengthUnit::parse(s).map_err(error_response)?,
            None => default_unit,
        };
        let res = query_cached_fragment_meshes_from_manager(None, &st.manager, unit)
            .map_err(error_response)?;
        Ok(Json(res))
    }

    async fn fragments_by_sim_h(
        State(st): State<CoupledSimHttpState>,
        Path(sim_id): Path<String>,
        Query(q): Query<FragmentQueryParams>,
    ) -> Result<Json<Value>, (StatusCode, Json<Value>)> {
        let default_unit = *st.length_unit.read();
        let unit = match q.length_unit.as_deref() {
            Some(s) => LengthUnit::parse(s).map_err(error_response)?,
            None => default_unit,
        };
        let res = query_cached_fragment_meshes_from_manager(Some(&sim_id), &st.manager, unit)
            .map_err(error_response)?;
        Ok(Json(res))
    }

    Router::new()
        .route("/api/coupled-sim/events", get(events_h))
        .route("/api/coupled-sim/bake", post(bake_h))
        .route("/api/coupled-sim/status", get(status_latest_h))
        .route("/api/coupled-sim/status/:job_id", get(status_by_id_h))
        .route("/api/coupled-sim/cancel/:job_id", post(cancel_h))
        .route("/api/coupled-sim/frames/:frame_index", get(frame_latest_h))
        .route(
            "/api/coupled-sim/frames/:sim_id/:frame_index",
            get(frame_by_sim_h),
        )
        .route("/api/coupled-sim/fragments", get(fragments_latest_h))
        .route("/api/coupled-sim/fragments/:sim_id", get(fragments_by_sim_h))
        .layer(build_cors_layer())
        .with_state(state)
}

/// Runs the HTTP/SSE server on the specified port.
pub async fn run_sse(
    engine: SharedState,
    port: u16,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    let (app, _) = build_router(engine);

    tracing::info!("MCP-CAD SSE Server listening on http://{}", addr);

    let listener = tokio::net::TcpListener::bind(addr).await?;
    axum::serve(listener, app).await?;

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::body::Body;
    use axum::http::Request;
    use mcp_cad_core::material::MaterialRegistry;
    use mcp_cad_core::primitives::create_box;
    use tower::ServiceExt;

    use crate::tools::coupled_sim::CoupledSimulationManager;

    fn make_test_state_with_beam() -> CoupledSimHttpState {
        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").expect("steel").clone();
        let mut beam = Part::new("beam_1", "Cantilever Beam", steel);
        beam.mesh = create_box(0.10, 0.02, 0.02);

        let mut parts = HashMap::new();
        parts.insert("beam_1".to_string(), beam);

        CoupledSimHttpState {
            parts: Arc::new(RwLock::new(parts)),
            physics_world: Arc::new(RwLock::new(PhysicsWorld::new())),
            length_unit: Arc::new(RwLock::new(LengthUnit::Mm)),
            manager: Arc::new(RwLock::new(CoupledSimulationManager::new())),
            events_tx: broadcast::channel(256).0,
        }
    }

    async fn read_json_body(resp: axum::response::Response) -> Value {
        let bytes = axum::body::to_bytes(resp.into_body(), 8 * 1024 * 1024)
            .await
            .expect("read body");
        serde_json::from_slice(&bytes).expect("valid json")
    }

    #[tokio::test]
    async fn test_p5_t6_http_bake_sse_progress_and_frame_cache_query() {
        let state = make_test_state_with_beam();
        let mut sse_rx = state.events_tx.subscribe();
        let app = build_coupled_sim_router(state);

        // 1. Trigger coupled HHT-alpha bake over HTTP API
        let req_body = json!({
            "accuracy_level": "standard",
            "part_ids": ["beam_1"],
            "duration_s": 0.008,
            "dt_ms": 1.0,
            "hht_alpha": -0.05,
            "mass_matrix": "consistent",
            "linear_solver": "auto",
            "enable_plasticity": true,
            "enable_fracture": false,
            "fixed_faces": [{"part_id": "beam_1", "face": "min_x"}],
            "loads": [{"part_id": "beam_1", "face": "max_x", "force": [0.0, -500.0, 0.0]}],
            "async_mode": false
        });

        let bake_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/coupled-sim/bake")
                    .header("content-type", "application/json")
                    .body(Body::from(req_body.to_string()))
                    .unwrap(),
            )
            .await
            .expect("bake response");
        assert_eq!(bake_resp.status(), StatusCode::OK);
        let bake_json = read_json_body(bake_resp).await;
        assert_eq!(bake_json["status"], "completed");
        let sim_id = bake_json["simulation_id"].as_str().expect("simulation_id");
        let frame_count = bake_json["frame_count"].as_u64().expect("frame_count") as usize;
        assert!(frame_count >= 5, "Expected >= 5 cached frames, got {frame_count}");
        assert!(
            bake_json["cfl_ratio_max"].as_f64().unwrap() > 10.0,
            "Implicit HHT-alpha step must exceed explicit CFL limit"
        );

        // 2. Verify SSE channel delivered Started -> Progress -> Completed events
        let mut saw_started = false;
        let mut progress_count = 0usize;
        let mut saw_completed = false;
        while let Ok(ev) = sse_rx.try_recv() {
            match ev {
                CoupledSimSseEvent::Started { .. } => saw_started = true,
                CoupledSimSseEvent::Progress { .. } => progress_count += 1,
                CoupledSimSseEvent::Completed { .. } => saw_completed = true,
                _ => {}
            }
        }
        assert!(saw_started, "SSE stream must emit Started event");
        assert!(progress_count >= 1, "SSE stream must emit Progress events");
        assert!(saw_completed, "SSE stream must emit Completed event");

        // 3. Query compact cached frame via HTTP GET /api/coupled-sim/frames/:sim_id/:frame_index
        let last_idx = frame_count - 1;
        let frame_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri(format!("/api/coupled-sim/frames/{sim_id}/{last_idx}"))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("frame response");
        assert_eq!(frame_resp.status(), StatusCode::OK);
        let frame_json = read_json_body(frame_resp).await;
        assert_eq!(frame_json["simulation_id"], sim_id);
        assert_eq!(frame_json["frame_index"], last_idx);
        let parts_arr = frame_json["parts"].as_array().expect("parts array");
        assert_eq!(parts_arr.len(), 1);
        let part0 = &parts_arr[0];
        let n_nodes = part0["node_count"].as_u64().unwrap() as usize;
        assert_eq!(part0["deformed_positions"].as_array().unwrap().len(), n_nodes);
        assert_eq!(part0["nodal_von_mises_mpa"].as_array().unwrap().len(), n_nodes);
        assert_eq!(part0["nodal_equiv_plastic_strain"].as_array().unwrap().len(), n_nodes);
        assert_eq!(part0["nodal_damage"].as_array().unwrap().len(), n_nodes);
        assert!(part0["max_von_mises_mpa"].as_f64().unwrap() > 0.0);
        assert!(frame_json["energy_balance"]["total_mechanical_j"].as_f64().unwrap() >= 0.0);

        // 4. Also verify GET /api/coupled-sim/events returns text/event-stream
        let sse_resp = app
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/coupled-sim/events")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("sse response");
        assert_eq!(sse_resp.status(), StatusCode::OK);
        let ct = sse_resp
            .headers()
            .get("content-type")
            .and_then(|v| v.to_str().ok())
            .unwrap_or("");
        assert!(ct.contains("text/event-stream"), "Unexpected SSE content-type: {ct}");
    }

    #[tokio::test]
    async fn test_p5_t6_async_bake_and_cancellation_endpoint() {
        let state = make_test_state_with_beam();
        let mut sse_rx = state.events_tx.subscribe();
        let app = build_coupled_sim_router(state.clone());

        // Start a long-running async bake (2000 steps) so cancellation interrupts it cleanly
        let req_body = json!({
            "accuracy_level": "standard",
            "part_ids": ["beam_1"],
            "duration_s": 2.0,
            "dt_ms": 0.5,
            "dt_max_ms": 0.5,
            "hht_alpha": -0.05,
            "enable_plasticity": true,
            "enable_fracture": false,
            "fixed_faces": [{"part_id": "beam_1", "face": "min_x"}],
            "loads": [{"part_id": "beam_1", "face": "max_x", "force": [0.0, -500.0, 0.0]}],
            "async_mode": true
        });

        let start_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/coupled-sim/bake")
                    .header("content-type", "application/json")
                    .body(Body::from(req_body.to_string()))
                    .unwrap(),
            )
            .await
            .expect("async bake start");
        assert_eq!(start_resp.status(), StatusCode::OK);
        let start_json = read_json_body(start_resp).await;
        assert_eq!(start_json["status"], "running");
        let job_id = start_json["job_id"].as_str().expect("job_id").to_string();

        // Wait briefly for worker to start, then cancel via POST /api/coupled-sim/cancel/:job_id
        tokio::time::sleep(std::time::Duration::from_millis(15)).await;
        let cancel_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri(format!("/api/coupled-sim/cancel/{job_id}"))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("cancel response");
        assert_eq!(cancel_resp.status(), StatusCode::OK);
        let cancel_json = read_json_body(cancel_resp).await;
        assert_eq!(cancel_json["status"], "cancel_requested");

        // Poll status until worker settles into cancelled (or completed if machine was extraordinarily fast)
        let mut final_state = String::new();
        for _ in 0..80 {
            let st_resp = app
                .clone()
                .oneshot(
                    Request::builder()
                        .method("GET")
                        .uri(format!("/api/coupled-sim/status/{job_id}"))
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .expect("status response");
            let st_json = read_json_body(st_resp).await;
            final_state = st_json["job"]["state"].as_str().unwrap_or("").to_string();
            if final_state == "cancelled" || final_state == "completed" {
                break;
            }
            tokio::time::sleep(std::time::Duration::from_millis(15)).await;
        }
        assert_eq!(
            final_state, "cancelled",
            "Active bake job should transition cleanly to 'cancelled'"
        );

        // Drain SSE events to confirm lifecycle event was emitted
        let mut saw_terminal = false;
        while let Ok(ev) = sse_rx.try_recv() {
            if matches!(ev, CoupledSimSseEvent::Cancelled { .. }) {
                saw_terminal = true;
            }
        }
        // Even if Cancelled fired before subscribe drain check, confirm partial frames cached
        let cached = state.manager.read().get_simulation(None).expect("cached partial sim");
        assert!(cached.cancelled || saw_terminal);
    }

    #[test]
    fn test_p5_t6_mcp_tool_registry_contract_45_tools() {
        let tools = crate::tools::list_tools();
        assert_eq!(tools.len(), 69, "Expected 69 MCP tools across Waves 1-5");

        let unit_keywords = [
            "length_unit",
            "mm",
            "m/s",
            "rad/s",
            "deg",
            "degree",
            "mpa",
            "gpa",
            "n*m",
            "n·m",
            "newton",
            "(n)",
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
            "dimensionless",
        ];

        for name in ["bake_coupled_simulation", "query_simulation_frame"] {
            let tool = tools
                .iter()
                .find(|t| t.name == name)
                .unwrap_or_else(|| panic!("Missing MCP tool '{name}'"));
            assert!(tool.description.contains("Example"));
            assert!(tool.description.contains("Units:"));
            assert!(tool.description.contains("Common errors:"));
            assert!(tool.description.contains("Next step:"));

            let props = tool.input_schema["properties"].as_object().unwrap();
            for (k, v) in props {
                let ty = v.get("type").and_then(|t| t.as_str()).unwrap_or("");
                let is_num_arr = ty == "array"
                    && v.get("items")
                        .and_then(|i| i.get("type"))
                        .and_then(|t| t.as_str())
                        == Some("number");
                if ty == "number" || ty == "integer" || is_num_arr {
                    let desc = v
                        .get("description")
                        .and_then(|d| d.as_str())
                        .unwrap_or("")
                        .to_ascii_lowercase();
                    assert!(
                        unit_keywords.iter().any(|kw| desc.contains(kw)),
                        "Tool '{name}' numeric property '{k}' missing unit keyword in description: '{desc}'"
                    );
                }
            }
        }
    }

    #[tokio::test]
    async fn test_p5_t14_bake_coupled_simulation_auto_extracts_revolute_joints_and_motor() {
        use mcp_cad_core::primitives::create_spur_gear;
        use mcp_cad_physics::{CadJointType, MotorConfig};

        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").expect("steel").clone();

        // Build a meshing spur-gear pair (8T + 8T, module 4 mm, pitch diameter 32 mm,
        // realistic 0.4 mm tooth backlash so coarse tet meshes start stress-free at t = 0
        // and cleanly engage under the Revolute motor drive).
        let module_m = 0.004;
        let teeth = 8usize;
        let face_width = 0.008;
        let bore_r = 0.005;
        let backlash_m = 0.0004;
        let center_dist = module_m * teeth as f64 + backlash_m;

        let mut pinion = Part::new("pinion", "Driver Pinion", steel.clone());
        pinion.mesh = create_spur_gear(
            module_m,
            teeth,
            20.0,
            face_width,
            Some(bore_r),
            None,
            None,
            None,
            None,
        );

        let mut gear = Part::new("gear", "Driven Gear", steel);
        let mut gear_mesh = create_spur_gear(
            module_m,
            teeth,
            20.0,
            face_width,
            Some(bore_r),
            None,
            None,
            None,
            None,
        );
        // Rotate driven gear by half-tooth pitch (180/8 = 22.5 deg) around Z and translate to +center_dist
        let phase_rad = std::f64::consts::PI / (teeth as f64);
        let (s, c) = phase_rad.sin_cos();
        for v in &mut gear_mesh.vertices {
            let x = v.position[0];
            let y = v.position[1];
            v.position[0] = c * x - s * y + center_dist;
            v.position[1] = s * x + c * y;
            let nx = v.normal[0];
            let ny = v.normal[1];
            v.normal[0] = c * nx - s * ny;
            v.normal[1] = s * nx + c * ny;
        }
        gear.mesh = gear_mesh;

        // Register both parts and Revolute + Motor + Gear joints in PhysicsWorld
        let mut pw = PhysicsWorld::new();
        pw.add_part(&pinion, true).expect("add pinion rigid body");
        pw.add_part(&gear, true).expect("add gear rigid body");

        pw.add_joint(
            "pinion_revolute",
            "ground",
            "pinion",
            CadJointType::Revolute {
                anchor_a: [0.0, 0.0, 0.0],
                anchor_b: [0.0, 0.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                limits: None,
            },
            Some(MotorConfig::new(20.0, 80.0)),
        )
        .expect("add pinion revolute motor");

        pw.add_joint(
            "gear_revolute",
            "ground",
            "gear",
            CadJointType::Revolute {
                anchor_a: [center_dist, 0.0, 0.0],
                anchor_b: [center_dist, 0.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                limits: None,
            },
            None,
        )
        .expect("add gear revolute");

        pw.add_joint(
            "gear_mesh",
            "pinion",
            "gear",
            CadJointType::Gear {
                ratio: 1.0,
                axis_a: [0.0, 0.0, 1.0],
                axis_b: [0.0, 0.0, 1.0],
            },
            None,
        )
        .expect("add gear mesh joint");

        let mut parts = HashMap::new();
        parts.insert("pinion".to_string(), pinion);
        parts.insert("gear".to_string(), gear);

        let state = CoupledSimHttpState {
            parts: Arc::new(RwLock::new(parts)),
            physics_world: Arc::new(RwLock::new(pw)),
            length_unit: Arc::new(RwLock::new(LengthUnit::Mm)),
            manager: Arc::new(RwLock::new(CoupledSimulationManager::new())),
            events_tx: broadcast::channel(256).0,
        };
        let app = build_coupled_sim_router(state);

        // Bake WITHOUT manual initial_velocities, fixed_faces, or loads: PhysicsWorld joints drive the scene!
        let req_body = json!({
            "accuracy_level": "standard",
            "part_ids": ["pinion", "gear"],
            "duration_s": 0.008,
            "dt_ms": 0.4,
            "hht_alpha": -0.05,
            "mass_matrix": "lumped",
            "enable_plasticity": false,
            "enable_fracture": false,
            "enable_contact": true,
            "async_mode": false
        });

        let bake_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/coupled-sim/bake")
                    .header("content-type", "application/json")
                    .body(Body::from(req_body.to_string()))
                    .unwrap(),
            )
            .await
            .expect("bake response");
        let status = bake_resp.status();
        let bake_json = read_json_body(bake_resp).await;
        assert_eq!(
            status,
            StatusCode::OK,
            "Expected HTTP 200 from /api/coupled-sim/bake, got {status}: {bake_json}"
        );
        assert_eq!(bake_json["status"], "completed");
        assert_eq!(
            bake_json["applied_joint_couplings_count"], 2,
            "Expected 2 extracted Revolute hub couplings from PhysicsWorld"
        );
        assert_eq!(
            bake_json["applied_gear_couplings"].as_array().unwrap().len(),
            1,
            "Expected 1 extracted Gear coupling from PhysicsWorld"
        );

        let sim_id = bake_json["simulation_id"].as_str().expect("simulation_id");
        let frame_count = bake_json["frame_count"].as_u64().expect("frame_count") as usize;
        assert!(frame_count >= 4, "Expected >= 4 cached frames, got {frame_count}");

        // Scan cached frames for contact engagement, hub kinematics, and torque transmission
        let mut max_contact_n = 0.0_f64;
        let mut peak_pinion_omega = 0.0_f64;
        let mut min_gear_omega = 0.0_f64;
        let mut peak_hub_torque_nm = 0.0_f64;
        let mut last_frame = Value::Null;
        for fidx in 0..frame_count {
            let f_resp = app
                .clone()
                .oneshot(
                    Request::builder()
                        .method("GET")
                        .uri(format!(
                            "/api/coupled-sim/frames/{sim_id}/{fidx}?include_mesh_fields=false"
                        ))
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .expect("frame query");
            assert_eq!(f_resp.status(), StatusCode::OK);
            let fj = read_json_body(f_resp).await;
            if let Some(cfs) = fj["contact_forces"].as_array() {
                for cf in cfs {
                    if let Some(fn_val) = cf["normal_force_n"].as_f64() {
                        max_contact_n = max_contact_n.max(fn_val);
                    }
                }
            }
            if let Some(hubs) = fj["hub_reactions"].as_array() {
                for h in hubs {
                    let vel = h["velocity"].as_f64().unwrap_or(0.0);
                    let eff = h["reaction_effort"].as_f64().unwrap_or(0.0).abs();
                    peak_hub_torque_nm = peak_hub_torque_nm.max(eff);
                    if h["part_id"] == "pinion" {
                        peak_pinion_omega = peak_pinion_omega.max(vel);
                    } else if h["part_id"] == "gear" {
                        min_gear_omega = min_gear_omega.min(vel);
                    }
                }
            }
            if fidx + 1 == frame_count {
                last_frame = fj;
            }
        }

        let hubs = last_frame["hub_reactions"]
            .as_array()
            .expect("hub_reactions array in queried frame");
        assert_eq!(hubs.len(), 2);
        let pinion_hub = hubs
            .iter()
            .find(|h| h["part_id"] == "pinion")
            .expect("pinion hub");
        let gear_hub = hubs
            .iter()
            .find(|h| h["part_id"] == "gear")
            .expect("gear hub");

        let pinion_theta = pinion_hub["coordinate"].as_f64().unwrap();
        let gear_theta = gear_hub["coordinate"].as_f64().unwrap();

        assert!(
            pinion_theta > 0.02 && peak_pinion_omega > 5.0,
            "Pinion must rotate CCW under extracted PhysicsWorld motor: theta={pinion_theta:.5} rad, peak_omega={peak_pinion_omega:.3} rad/s"
        );
        assert!(
            max_contact_n > 1.0,
            "Expected dynamic tooth-meshing contact force > 1.0 N, got {max_contact_n:.4} N"
        );
        assert!(
            gear_theta < -0.002 && min_gear_omega < -0.5,
            "Driven gear must rotate CW via tooth contact without manual initial_velocities: theta={gear_theta:.5} rad, min_omega={min_gear_omega:.3} rad/s"
        );
        assert!(
            peak_hub_torque_nm > 0.01,
            "Expected non-zero hub reaction torque during gear meshing, got {peak_hub_torque_nm:.6} N*m"
        );
    }

    #[test]
    fn test_p5_t15_active_surface_topology_outward_winding_and_erosion_cavity() {
        use crate::tools::coupled_sim::extract_active_surface_topology;
        use mcp_cad_fea::tetra_mesh::TetrahedralMesh;

        let signed_volume = |mesh: &TetrahedralMesh, topo: &crate::tools::coupled_sim::ActiveSurfaceTopology| -> f64 {
            let mut vol6 = 0.0_f64;
            for tri in topo.surface_indices.chunks_exact(3) {
                let a = mesh.nodes[topo.surface_node_indices[tri[0] as usize] as usize].position;
                let b = mesh.nodes[topo.surface_node_indices[tri[1] as usize] as usize].position;
                let c = mesh.nodes[topo.surface_node_indices[tri[2] as usize] as usize].position;
                let cr = [
                    b[1] * c[2] - b[2] * c[1],
                    b[2] * c[0] - b[0] * c[2],
                    b[0] * c[1] - b[1] * c[0],
                ];
                vol6 += a[0] * cr[0] + a[1] * cr[1] + a[2] * cr[2];
            }
            vol6 / 6.0
        };

        let expected_vol = 0.04 * 0.02 * 0.02;
        let tet4 = TetrahedralMesh::from_box([0.0, 0.0, 0.0], [0.04, 0.02, 0.02], 4, 2, 2)
            .expect("tet4 box");
        let all_active = vec![true; tet4.elements.len()];
        let topo4 = extract_active_surface_topology(&tet4, &all_active);
        assert!(!topo4.surface_node_indices.is_empty());
        assert!(topo4.surface_indices.len() >= 12 * 3);
        assert_eq!(topo4.surface_indices.len() % 3, 0);
        for &idx in &topo4.surface_indices {
            assert!((idx as usize) < topo4.surface_node_indices.len());
        }
        let vol4 = signed_volume(&tet4, &topo4);
        assert!(
            (vol4 - expected_vol).abs() < 1e-9,
            "TET4 active surface must have strict outward CCW winding: vol={vol4:.9e}, expected={expected_vol:.9e}"
        );

        // Erode 2 interior/boundary elements -> new cavity faces are exposed and signed volume drops strictly
        let mut eroded_mask = all_active.clone();
        eroded_mask[0] = false;
        eroded_mask[1] = false;
        let topo4_eroded = extract_active_surface_topology(&tet4, &eroded_mask);
        let vol4_eroded = signed_volume(&tet4, &topo4_eroded);
        assert!(
            vol4_eroded > 0.0 && vol4_eroded < vol4,
            "Eroded TET4 surface volume must drop strictly while remaining outward oriented: {vol4_eroded:.9e} vs {vol4:.9e}"
        );
        assert_ne!(topo4.surface_indices, topo4_eroded.surface_indices);

        // Verify TET10 quadratic element 4-sub-triangle outward subdivision as well
        let tet10 = tet4.to_tet10();
        let topo10 = extract_active_surface_topology(&tet10, &all_active);
        assert_eq!(
            topo10.surface_indices.len(),
            topo4.surface_indices.len() * 4,
            "Each 6-node TET10 exterior face must split into 4 conforming outward sub-triangles"
        );
        let vol10 = signed_volume(&tet10, &topo10);
        assert!(
            (vol10 - expected_vol).abs() < 1e-9,
            "TET10 active surface must have strict outward CCW winding: vol={vol10:.9e}, expected={expected_vol:.9e}"
        );
    }

    #[tokio::test]
    async fn test_p5_t15_query_simulation_frame_returns_active_surface_mesh_and_fragment_geometry() {
        let reg = MaterialRegistry::new();
        let glass = reg.get("borosilicate_glass").expect("borosilicate_glass").clone();
        let mut bar = Part::new("glass_bar", "Brittle Glass Bar", glass);
        // Cantilever bar under pure transverse tip bending: bending moment M(x) = F*(L - x)
        // peaks at the clamped root (min_x) and vanishes at the free tip (max_x), so the root
        // cross-section erodes completely and detaches the unstressed distal half as a real FEM fragment.
        bar.mesh = create_box(0.10, 0.016, 0.016);

        let mut parts = HashMap::new();
        parts.insert("glass_bar".to_string(), bar);

        let state = CoupledSimHttpState {
            parts: Arc::new(RwLock::new(parts)),
            physics_world: Arc::new(RwLock::new(PhysicsWorld::new())),
            length_unit: Arc::new(RwLock::new(LengthUnit::M)),
            manager: Arc::new(RwLock::new(CoupledSimulationManager::new())),
            events_tx: broadcast::channel(256).0,
        };
        let app = build_coupled_sim_router(state);

        let req_body = json!({
            "accuracy_level": "standard",
            "mesh_density": "medium",
            "part_ids": ["glass_bar"],
            "duration_s": 0.005,
            "dt_ms": 0.5,
            "hht_alpha": -0.05,
            "mass_matrix": "lumped",
            "enable_plasticity": true,
            "enable_fracture": true,
            "enable_contact": false,
            "fixed_faces": [{"part_id": "glass_bar", "face": "min_x"}],
            "loads": [{"part_id": "glass_bar", "face": "max_x", "force": [0.0, -4000.0, 0.0]}],
            "async_mode": false
        });

        let bake_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/coupled-sim/bake")
                    .header("content-type", "application/json")
                    .body(Body::from(req_body.to_string()))
                    .unwrap(),
            )
            .await
            .expect("bake response");
        assert_eq!(bake_resp.status(), StatusCode::OK);
        let bake_json = read_json_body(bake_resp).await;
        assert_eq!(bake_json["status"], "completed");

        let sim_id = bake_json["simulation_id"].as_str().expect("simulation_id");
        let frame_count = bake_json["frame_count"].as_u64().expect("frame_count") as usize;
        assert!(frame_count >= 3, "Expected >= 3 frames, got {frame_count}");
        assert_eq!(
            bake_json["fragment_meshes_endpoint"].as_str(),
            Some(format!("/api/coupled-sim/fragments/{sim_id}").as_str())
        );

        // 1. Verify frame 0 active FEM surface mesh payload
        let f0_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri(format!(
                        "/api/coupled-sim/frames/{sim_id}/0?include_mesh_fields=true&length_unit=m"
                    ))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("frame 0 response");
        assert_eq!(f0_resp.status(), StatusCode::OK);
        let f0 = read_json_body(f0_resp).await;
        let p0 = &f0["parts"][0];
        let s0_verts = p0["surface_positions_m"].as_array().expect("surface_positions_m");
        let s0_ref = p0["surface_reference_positions_m"]
            .as_array()
            .expect("surface_reference_positions_m");
        let s0_idx = p0["surface_indices"].as_array().expect("surface_indices");
        let s0_nidx = p0["surface_node_indices"]
            .as_array()
            .expect("surface_node_indices");
        assert!(!s0_verts.is_empty());
        assert_eq!(s0_verts.len(), s0_ref.len());
        assert_eq!(s0_verts.len(), s0_nidx.len());
        assert_eq!(s0_verts.len() as u64, p0["surface_vertex_count"].as_u64().unwrap());
        assert_eq!(
            (s0_idx.len() / 3) as u64,
            p0["surface_triangle_count"].as_u64().unwrap()
        );
        assert!(s0_idx.len() >= 12 * 3 && s0_idx.len() % 3 == 0);
        for v in s0_idx {
            assert!((v.as_u64().unwrap() as usize) < s0_verts.len());
        }

        // 2. Verify last frame reflects erosion/fracture topology change and carries real fragment meshes
        let last_idx = frame_count - 1;
        let fl_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri(format!(
                        "/api/coupled-sim/frames/{sim_id}/{last_idx}?include_mesh_fields=true&length_unit=m"
                    ))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("last frame response");
        assert_eq!(fl_resp.status(), StatusCode::OK);
        let fl = read_json_body(fl_resp).await;
        let pl = &fl["parts"][0];
        let eroded_count = pl["eroded_element_count"].as_u64().unwrap();
        assert!(
            eroded_count > 0,
            "Expected brittle glass bar under 45 kN tension to erode elements, got {eroded_count}"
        );
        assert_ne!(
            pl["surface_indices"], p0["surface_indices"],
            "Active FEM exterior surface topology must update when elements erode or detach"
        );

        // 3. Verify GET /api/coupled-sim/fragments/:sim_id endpoint transfers cached fragment meshes once
        let frags_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri(format!("/api/coupled-sim/fragments/{sim_id}?length_unit=m"))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("fragments endpoint");
        assert_eq!(frags_resp.status(), StatusCode::OK);
        let frags_json = read_json_body(frags_resp).await;
        assert_eq!(frags_json["simulation_id"], sim_id);
        let cached_frags = frags_json["fragments"].as_array().expect("fragments array");
        assert_eq!(
            cached_frags.len() as u64,
            bake_json["fragment_meshes_count"].as_u64().unwrap()
        );

        let frame_frags = fl["detached_fragments"].as_array().expect("detached_fragments");
        assert!(
            !frame_frags.is_empty(),
            "Expected brittle glass bar under overload to detach at least 1 real FEM fragment (eroded_count={eroded_count}, cached_frags={})",
            cached_frags.len()
        );
        assert!(!cached_frags.is_empty());
        let fm = &frame_frags[0]["mesh"];
        assert!(
            fm.is_object(),
            "Inline fragment mesh must be present by default when include_mesh_fields=true"
        );
        let fv = fm["vertices_m"].as_array().expect("fragment vertices_m");
        let fnm = fm["normals"].as_array().expect("fragment normals");
        let fi = fm["indices"].as_array().expect("fragment indices");
        assert!(fv.len() >= 4, "Fragment must have >= 4 real FEM vertices");
        assert_eq!(fv.len(), fnm.len());
        assert!(
            fi.len() >= 12 && fi.len() % 3 == 0,
            "Fragment must have >= 4 real triangles"
        );
        assert_eq!(
            fm["fragment_id"],
            cached_frags[0]["fragment_id"],
            "Inline fragment mesh must match /api/coupled-sim/fragments/:sim_id"
        );

        // Verify include_fragment_meshes=false strips inline mesh while keeping active surface
        let no_fm_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri(format!(
                        "/api/coupled-sim/frames/{sim_id}/{last_idx}?include_mesh_fields=true&include_fragment_meshes=false"
                    ))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("frame without inline fragment meshes");
        assert_eq!(no_fm_resp.status(), StatusCode::OK);
        let no_fm = read_json_body(no_fm_resp).await;
        assert!(no_fm["parts"][0]["surface_positions_m"].is_array());
        assert!(no_fm["detached_fragments"][0].get("mesh").is_none());

        // 4. Verify include_mesh_fields=false omits heavy surface arrays but retains scalar counts
        let light_resp = app
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri(format!(
                        "/api/coupled-sim/frames/{sim_id}/{last_idx}?include_mesh_fields=false"
                    ))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("lightweight frame");
        assert_eq!(light_resp.status(), StatusCode::OK);
        let light = read_json_body(light_resp).await;
        assert!(light["parts"][0].get("surface_positions_m").is_none());
        assert!(light["parts"][0].get("surface_indices").is_none());
        assert!(light["parts"][0]["surface_vertex_count"].is_u64());
        assert!(light["parts"][0]["surface_triangle_count"].is_u64());
    }

    #[tokio::test]
    async fn test_p5_t90_cors_restricts_external_origins() {
        let state = make_test_state_with_beam();
        let app = build_coupled_sim_router(state);

        // Allowed local Web Studio origin receives matching Access-Control-Allow-Origin
        let local_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/coupled-sim/status")
                    .header(header::ORIGIN, "http://localhost:3000")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("local origin request");
        assert_eq!(local_resp.status(), StatusCode::OK);
        assert_eq!(
            local_resp
                .headers()
                .get(header::ACCESS_CONTROL_ALLOW_ORIGIN)
                .and_then(|v| v.to_str().ok()),
            Some("http://localhost:3000")
        );

        // External third-party origin must NOT receive Access-Control-Allow-Origin
        let external_resp = app
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/coupled-sim/status")
                    .header(header::ORIGIN, "https://untrusted.example.com")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("external origin request");
        assert!(
            external_resp
                .headers()
                .get(header::ACCESS_CONTROL_ALLOW_ORIGIN)
                .is_none(),
            "External origin must not be granted CORS access"
        );
    }

    fn make_engine_with_beam() -> SharedState {
        let mut engine = EngineState::new().expect("EngineState init");
        let steel = engine
            .materials
            .get("steel_structural_aisi1020")
            .expect("steel")
            .clone();
        let mut beam = Part::new("beam_1", "Cantilever Beam", steel);
        beam.mesh = create_box(0.10, 0.02, 0.02);
        beam.ensure_imported_mesh_in_dag();
        beam.bump_revision();
        engine
            .physics_world
            .add_part(&beam, true)
            .expect("add beam to physics");
        engine.parts.insert("beam_1".to_string(), beam);
        Arc::new(RwLock::new(engine))
    }

    #[tokio::test]
    async fn test_p6_t1_studio_state_mesh_binary_and_fea_field() {
        let engine = make_engine_with_beam();
        {
            let mut guard = engine.write();
            crate::tools::fea::run_fea_analysis(
                &json!({
                    "part_id": "beam_1",
                    "fixed_faces": ["min_x"],
                    "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -500.0, 0.0]}],
                    "mesh_density": "coarse",
                    "element_order": 1
                }),
                &mut guard,
            )
            .expect("run_fea_analysis");
        }

        let (app, _) = build_router(Arc::clone(&engine));

        // 1. GET /api/state
        let state_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/state")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/state");
        assert_eq!(state_resp.status(), StatusCode::OK);
        let state_json = read_json_body(state_resp).await;
        assert_eq!(state_json["length_unit"], "mm");
        assert!(!state_json["materials"].as_array().unwrap().is_empty());
        let parts = state_json["parts"].as_array().unwrap();
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0]["id"], "beam_1");
        assert_eq!(parts[0]["is_watertight"], true);
        assert_eq!(parts[0]["fea_status"], "fresh");
        assert!(parts[0]["volume_m3"].as_f64().unwrap() > 0.0);
        assert!(state_json["fea"]["beam_1"]["max_von_mises_mpa"].as_f64().unwrap() > 0.0);
        assert_eq!(state_json["physics"]["has_simulation"], false);

        // 2. GET /api/parts/beam_1/mesh (MCPM binary)
        let mesh_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/parts/beam_1/mesh")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/parts/beam_1/mesh");
        assert_eq!(mesh_resp.status(), StatusCode::OK);
        assert_eq!(
            mesh_resp
                .headers()
                .get(header::CONTENT_TYPE)
                .and_then(|v| v.to_str().ok()),
            Some("application/octet-stream")
        );
        let bytes = axum::body::to_bytes(mesh_resp.into_body(), 4 * 1024 * 1024)
            .await
            .expect("mesh bytes");
        assert!(bytes.len() >= 16);
        let magic = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
        let v_count = u32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize;
        let i_count = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize;
        let b_count = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        assert_eq!(magic, MCPM_MAGIC);
        assert_eq!(v_count, 24);
        assert_eq!(i_count, 36);
        assert_eq!(b_count, 0);
        assert_eq!(bytes.len(), 16 + v_count * 12 + v_count * 12 + i_count * 4 + b_count * 12);

        // 3. GET /api/parts/beam_1/fea-field
        let fea_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/parts/beam_1/fea-field")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/parts/beam_1/fea-field");
        assert_eq!(fea_resp.status(), StatusCode::OK);
        let fea_json = read_json_body(fea_resp).await;
        assert_eq!(fea_json["part_id"], "beam_1");
        assert_eq!(fea_json["is_stale"], false);
        assert_eq!(fea_json["element_order"], 1);
        let stresses = fea_json["vertex_stress_mpa"].as_array().unwrap();
        let disps = fea_json["vertex_displacements_m"].as_array().unwrap();
        assert_eq!(stresses.len(), v_count);
        assert_eq!(disps.len(), v_count);
        assert!(stresses.iter().any(|v| v.as_f64().unwrap() > 0.0));

        // 4. Missing part returns 404
        let missing_resp = app
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/parts/nonexistent/fea-field")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("missing part");
        assert_eq!(missing_resp.status(), StatusCode::NOT_FOUND);
    }

    #[tokio::test]
    async fn test_p6_t1_physics_step_trajectory_import_stl_and_events_sse() {
        let engine = make_engine_with_beam();
        let mut live_rx = engine.read().live_scene_events_tx.subscribe();
        let (app, _) = build_router(Arc::clone(&engine));

        // 1. GET /api/events returns text/event-stream and initial ready event
        let sse_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/events")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/events");
        assert_eq!(sse_resp.status(), StatusCode::OK);
        let ct = sse_resp
            .headers()
            .get(header::CONTENT_TYPE)
            .and_then(|v| v.to_str().ok())
            .unwrap_or("");
        assert!(ct.contains("text/event-stream"), "Unexpected content-type: {ct}");

        // 2. POST /api/physics/step advances dynamic body under gravity
        let step_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/physics/step")
                    .header("content-type", "application/json")
                    .body(Body::from(json!({ "dt_ms": 16.0 }).to_string()))
                    .unwrap(),
            )
            .await
            .expect("POST /api/physics/step");
        assert_eq!(step_resp.status(), StatusCode::OK);
        let step_json = read_json_body(step_resp).await;
        assert!(step_json["time_s"].as_f64().unwrap() > 0.0);
        assert_eq!(step_json["step_count"], 1);
        let pos = step_json["bodies"]["beam_1"]["position"]
            .as_array()
            .expect("beam_1 position array");
        let pos_z = pos[2].as_f64().unwrap();
        assert!(pos_z < 0.0, "Gravity (Z-up: [0,0,-9.81]) must pull dynamic beam_1 downward, got z={pos_z}");

        // 3. GET /api/physics/trajectory (empty before full simulation, populated after)
        let traj_empty = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/physics/trajectory")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/physics/trajectory");
        assert_eq!(traj_empty.status(), StatusCode::OK);
        let traj_json = read_json_body(traj_empty).await;
        assert_eq!(traj_json["has_simulation"], false);

        // 4. POST /api/parts/import-stl-bytes (binary STL in mm -> scaled to m)
        let stl_box = create_box(20.0, 10.0, 10.0);
        let mut stl_bytes = Vec::new();
        mcp_cad_core::export_stl::export_stl_binary(&stl_box, &mut stl_bytes)
            .expect("export binary stl");

        let import_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/parts/import-stl-bytes?part_id=uploaded_box&name=UploadedBox&material=alu_6061&stl_unit=mm")
                    .header("content-type", "application/octet-stream")
                    .body(Body::from(stl_bytes))
                    .unwrap(),
            )
            .await
            .expect("POST /api/parts/import-stl-bytes");
        assert_eq!(import_resp.status(), StatusCode::OK);
        let import_json = read_json_body(import_resp).await;
        assert_eq!(import_json["part_id"], "uploaded_box");
        assert_eq!(import_json["material_id"], "aluminum_6061_t6");
        assert_eq!(import_json["triangles_count"], 12);
        let dims = import_json["bounding_box"]["dimensions"]
            .as_array()
            .unwrap();
        assert!((dims[0].as_f64().unwrap() - 0.02).abs() < 1e-5);

        // Verify live_scene_events_tx received broadcast from import-stl-bytes
        assert!(live_rx.try_recv().is_ok(), "import-stl-bytes must emit scene event");

        // 5. POST /message tools/call emits on live_scene_events_tx
        let msg_resp = app
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/message")
                    .header("content-type", "application/json")
                    .body(Body::from(
                        json!({
                            "jsonrpc": "2.0",
                            "id": 99,
                            "method": "tools/call",
                            "params": {
                                "name": "create_part",
                                "arguments": {
                                    "part_id": "mcp_box",
                                    "name": "MCP Box",
                                    "material": "steel_1020"
                                }
                            }
                        })
                        .to_string(),
                    ))
                    .unwrap(),
            )
            .await
            .expect("POST /message");
        assert_eq!(msg_resp.status(), StatusCode::OK);
        assert!(live_rx.try_recv().is_ok(), "POST /message tools/call must emit scene event");
    }

    #[tokio::test]
    async fn test_studio_project_export_and_import_roundtrip() {
        let mut engine = EngineState::new().expect("EngineState");
        let mat = engine.materials.get("aluminum_6061_t6").unwrap().clone();
        let mut part = Part::new("proj_box", "Project Box", mat);
        part.dag.add_feature(
            mcp_cad_core::dag::FeatureOp::AddBox {
                width: 0.05,
                height: 0.04,
                depth: 0.03,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        part.rebuild().unwrap();
        engine.physics_world.add_part(&part, true).unwrap();
        engine.parts.insert(part.id.clone(), part);
        engine.last_simulation = Some(engine.physics_world.simulate(0.02, 0.01));

        let shared = engine.into_shared();
        let (app1, _) = build_router(shared);

        // 1. Export project JSON
        let exp_resp = app1
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/project/export?project_name=StudioRoundtrip")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/project/export");
        assert_eq!(exp_resp.status(), StatusCode::OK);
        let exported_json = read_json_body(exp_resp).await;
        assert_eq!(exported_json["project"], "StudioRoundtrip");
        assert_eq!(exported_json["parts"].as_array().unwrap().len(), 1);
        assert!(exported_json["last_simulation"].is_object());

        // 2. Import into fresh EngineState
        let fresh_engine = EngineState::new().expect("fresh EngineState").into_shared();
        let (app2, _) = build_router(fresh_engine.clone());
        let imp_resp = app2
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/project/import")
                    .header("content-type", "application/json")
                    .body(Body::from(exported_json.to_string()))
                    .unwrap(),
            )
            .await
            .expect("POST /api/project/import");
        assert_eq!(imp_resp.status(), StatusCode::OK);
        let imp_json = read_json_body(imp_resp).await;
        assert_eq!(imp_json["status"], "loaded");
        assert_eq!(imp_json["parts_count"], 1);
        assert_eq!(imp_json["has_physics_simulation"], true);

        let guard = fresh_engine.read();
        assert!(guard.parts.contains_key("proj_box"));
        assert!(guard.last_simulation.is_some());

        // 3. Session status endpoint responds cleanly
        let sess_resp = app2
            .oneshot(
                Request::builder()
                    .method("GET")
                    .uri("/api/project/session-status")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .expect("GET /api/project/session-status");
        assert_eq!(sess_resp.status(), StatusCode::OK);
    }
}
