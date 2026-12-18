//! Cross-process Live Sync publisher for real-time Web CAD Studio visualization.
//!
//! Bridges isolated MCP agent processes (`--mode stdio` in Antigravity / Claude Desktop / Cursor
//! as well as `--mode sse`) with the full Web CAD Studio (`http://localhost:3000`) by writing
//! atomic JSON scene manifests (`scene.json`) and binary STL meshes (`parts/<id>.stl`) to a
//! shared live-sync workspace directory.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use mcp_cad_core::dag::{FeatureNode, FeatureOp};
use mcp_cad_core::export_stl::export_stl_binary;
use mcp_cad_core::part::Part;
use mcp_cad_physics::joint::CadJointType;
use mcp_cad_physics::simulator::CadJointRecord;
use mcp_cad_physics::telemetry::{CollisionEventType, SimulationSummary};

use crate::state::EngineState;
use crate::tools::coupled_sim::BakedSimulationRecord;

/// Live scene manifest schema version.
pub const LIVE_SYNC_SCHEMA_VERSION: &str = "1.0.0";

/// Heartbeat freshness threshold (in milliseconds) for detecting an active Web Studio client.
const STUDIO_HEARTBEAT_MAX_AGE_MS: u64 = 15_000;

/// Maximum number of recent MCP tool calls retained in the live manifest.
const MAX_RECENT_TOOLS: usize = 25;

static LIVE_SNAPSHOT_SEQ: AtomicU64 = AtomicU64::new(0);
static ATOMIC_WRITE_SEQ: AtomicU64 = AtomicU64::new(0);

/// Compact record of an MCP tool execution shown in Web Studio's live agent feed.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveToolEvent {
    pub tool_name: String,
    pub status: String,
    pub summary: String,
    pub timestamp_ms: u64,
    pub duration_ms: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params_preview: Option<Value>,
}

/// Compact serialized representation of a parametric DAG node (strips raw embedded meshes).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveDagNode {
    pub id: String,
    pub name: String,
    pub op_type: String,
    pub enabled: bool,
    pub params: Value,
}

/// Compact FEA analysis telemetry attached to a live part.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePartFeaSummary {
    pub max_von_mises_mpa: f64,
    pub yield_strength_mpa: f64,
    pub safety_factor: f64,
    pub max_displacement_mm: f64,
    pub verdict: String,
    pub node_count: usize,
    pub element_count: usize,
    pub element_order: u8,
    pub is_stale: bool,
}

/// Serialized material snapshot for a live part.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveMaterialInfo {
    pub name: String,
    pub youngs_modulus_gpa: f64,
    pub poissons_ratio: f64,
    pub yield_strength_mpa: f64,
    pub density_kg_m3: f64,
    pub failure_mode: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ultimate_strength_pa: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hardening_modulus_pa: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fracture_strain: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fracture_energy_j_m2: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub friction_coeff: Option<f64>,
}

/// Serialized CAD part entry inside `scene.json`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveScenePart {
    pub id: String,
    pub safe_id: String,
    pub name: String,
    pub revision: u64,
    pub is_fixed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_color: Option<String>,
    pub material: LiveMaterialInfo,
    pub triangle_count: usize,
    pub vertex_count: usize,
    pub volume_m3: f64,
    pub mass_kg: f64,
    pub bounding_box_m: [[f64; 3]; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_hash: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stl_file: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fea_file: Option<String>,
    pub dag: Vec<LiveDagNode>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fea: Option<LivePartFeaSummary>,
}

/// Serialized kinematic joint entry inside `scene.json`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveSceneJoint {
    pub id: String,
    pub part_a: String,
    pub part_b: String,
    pub joint_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub anchor_a_m: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub anchor_b_m: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_b: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ratio: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_target_velocity: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_max_force: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_target_position: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_position_gain: Option<f64>,
    #[serde(default = "default_live_joint_enabled")]
    pub enabled: bool,
    #[serde(default)]
    pub contacts_enabled: bool,
    #[serde(default)]
    pub contact_exclusion_radius_m: f64,
}

fn default_live_joint_enabled() -> bool {
    true
}

/// Single sampled rigid-body pose in a live physics trajectory.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePhysicsSample {
    pub time_s: f64,
    pub position_m: [f64; 3],
    pub orientation_quat: [f64; 4],
    pub linear_velocity_m_s: [f64; 3],
    pub angular_velocity_rad_s: [f64; 3],
}

/// Sampled rigid-body trajectory for a single CAD part.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePhysicsPartTrajectory {
    pub part_id: String,
    pub samples: Vec<LivePhysicsSample>,
}

/// Serialized collision event from `run_physics_simulation`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePhysicsCollision {
    pub time_s: f64,
    pub body_a: String,
    pub body_b: String,
    pub event_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact_normal: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_impulse: Option<f64>,
}

/// Single sampled 3D joint reaction wrench in a live physics simulation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePhysicsJointReactionSample {
    pub time_s: f64,
    /// World-space reaction force acting ON `part_a` at `anchor_a` [Fx, Fy, Fz] (N).
    pub force_on_a_n: [f64; 3],
    /// World-space reaction torque acting ON `part_a` at `anchor_a` [Tx, Ty, Tz] (N*m).
    pub torque_on_a_nm: [f64; 3],
}

/// Downsampled 3D reaction force/torque history and peak vectors for a single joint.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePhysicsJointReactionSeries {
    pub joint_id: String,
    /// 3D world-space force acting ON `part_a` at the peak force timestep [Fx, Fy, Fz] (N).
    pub peak_force_on_a_n: [f64; 3],
    /// 3D world-space torque acting ON `part_a` at the peak torque timestep [Tx, Ty, Tz] (N*m).
    pub peak_torque_on_a_nm: [f64; 3],
    pub samples: Vec<LivePhysicsJointReactionSample>,
}

/// Compact multi-body physics simulation payload published in `scene.json` after `run_physics_simulation`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LivePhysicsSimulation {
    pub success: bool,
    pub duration_s: f64,
    pub step_count: usize,
    pub step_size_s: f64,
    pub peak_joint_forces: HashMap<String, f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joint_reactions: Vec<LivePhysicsJointReactionSeries>,
    pub collisions: Vec<LivePhysicsCollision>,
    pub trajectories: Vec<LivePhysicsPartTrajectory>,
}

/// Summary metadata for a baked coupled HHT-α elastoplastic/fracture simulation (`coupled_sim.json`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveCoupledSimulationSummary {
    pub simulation_id: String,
    pub accuracy_level: String,
    pub duration_s: f64,
    pub frame_count: usize,
    pub peak_von_mises_mpa: f64,
    pub peak_damage: f64,
    pub detached_fragments_count: usize,
    pub events_count: usize,
    pub data_file: String,
}

/// Real-time coupled HHT-α simulation progress telemetry written atomically to `coupled_sim_progress.json`
/// so cross-process MCP (`stdio`) and HTTP clients stream solver progress and partial frames live.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveCoupledSimProgress {
    pub job_id: String,
    pub simulation_id: String,
    pub state: String,
    pub accuracy_level: String,
    pub part_ids: Vec<String>,
    pub total_time_s: f64,
    pub current_time_s: f64,
    pub progress_pct: f64,
    pub step_count: usize,
    pub frame_count: usize,
    pub frames_cached: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latest_frame_index: Option<usize>,
    pub current_dt_s: f64,
    pub bisections: usize,
    pub eroded_elements: usize,
    pub detached_fragments: usize,
    pub max_von_mises_mpa: f64,
    pub elapsed_ms: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimated_remaining_ms: Option<f64>,
    pub stage_label: String,
    pub updated_at_ms: u64,
}

/// Top-level live scene snapshot manifest written atomically to `scene.json`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveSceneSnapshot {
    pub schema_version: String,
    pub revision: u64,
    pub timestamp_ms: u64,
    pub pid: u32,
    pub source: String,
    pub length_unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_tool: Option<LiveToolEvent>,
    #[serde(default)]
    pub recent_tools: Vec<LiveToolEvent>,
    pub parts: Vec<LiveScenePart>,
    pub joints: Vec<LiveSceneJoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physics_simulation: Option<LivePhysicsSimulation>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coupled_simulation: Option<LiveCoupledSimulationSummary>,
}

/// Per-EngineState tracker keeping exported STL revisions and recent MCP tool feed.
#[derive(Debug, Default)]
pub struct LiveSyncTracker {
    pub recent_tools: Vec<LiveToolEvent>,
    pub exported_part_revisions: HashMap<String, (u64, usize, u64)>,
    pub exported_fea_signatures: HashMap<String, (u64, usize, u64)>,
    pub exported_coupled_sim_id: Option<String>,
    pub exported_session_coupled_sim_id: Option<String>,
}

impl LiveSyncTracker {
    pub fn record_tool(&mut self, event: LiveToolEvent) {
        self.recent_tools.insert(0, event);
        if self.recent_tools.len() > MAX_RECENT_TOOLS {
            self.recent_tools.truncate(MAX_RECENT_TOOLS);
        }
    }
}

/// Returns current Unix timestamp in milliseconds.
pub fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// Computes a deterministic 64-bit FNV-1a fingerprint over a `TriangleMesh`'s vertices and indices
/// so live-sync STL exports and Web Studio caches never serve stale geometry when a part is deleted
/// and recreated with the same `part_id`, `revision`, and `triangle_count`.
pub fn compute_mesh_fingerprint(mesh: &mcp_cad_core::topology::TriangleMesh) -> u64 {
    const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;
    let mut hash = FNV_OFFSET;
    #[inline]
    fn mix(h: &mut u64, val: u64) {
        *h ^= val;
        *h = h.wrapping_mul(FNV_PRIME);
    }
    mix(&mut hash, mesh.vertices.len() as u64);
    mix(&mut hash, mesh.indices.len() as u64);
    for v in &mesh.vertices {
        for coord in v.position {
            let bits = if coord == 0.0 { 0u64 } else { coord.to_bits() };
            mix(&mut hash, bits);
        }
    }
    for tri in &mesh.indices {
        mix(&mut hash, (u64::from(tri[0]) << 32) | u64::from(tri[1]));
        mix(&mut hash, u64::from(tri[2]));
    }
    hash
}

/// Sanitizes a part ID into a filesystem-safe stem for `parts/<safe_id>.stl`.
pub fn sanitize_part_id(part_id: &str) -> String {
    let mut out = String::with_capacity(part_id.len());
    for ch in part_id.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch);
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        "part".to_string()
    } else {
        out
    }
}

/// Returns true if the current process is executing inside a Cargo test binary.
pub fn is_running_in_test_binary() -> bool {
    cfg!(test)
        || std::env::current_exe()
            .ok()
            .and_then(|exe| {
                exe.parent()
                    .and_then(|p| p.file_name())
                    .map(|n| n == std::ffi::OsStr::new("deps"))
            })
            .unwrap_or(false)
}

/// Returns true if an MCP tool can mutate the visual scene, geometry, physics, or FEA state.
pub fn should_publish_for_tool(tool_name: &str) -> bool {
    matches!(
        tool_name,
        "create_part"
            | "delete_part"
            | "add_feature_primitive"
            | "cut_hole"
            | "cut_helical_groove"
            | "modify_feature"
            | "boolean_difference"
            | "boolean_union"
            | "boolean_intersection"
            | "transform_part"
            | "sculpt_stroke"
            | "subdivide_mesh"
            | "tessellate_part"
            | "import_stl"
            | "optimize_feature_tree"
            | "batch_cad_operations"
            | "apply_recipe"
            | "create_joint"
            | "set_joint_motor"
            | "run_physics_simulation"
            | "run_fea_analysis"
            | "run_fea_from_simulation"
            | "bake_coupled_simulation"
            | "define_material"
            | "set_units"
            | "load_project"
            | "open_preview_window"
            | "manage_feature"
            | "update_part"
            | "clone_part"
            | "manage_joint"
            | "reset_physics_state"
            | "clear_scene"
            | "extrude_sketch"
            | "linear_pattern"
            | "circular_pattern"
            | "mirror_part"
            | "mate_parts"
            | "fillet_edges"
            | "chamfer_edges"
            | "shell_part"
    )
}

/// Resolves the live-sync directories where `scene.json` and `parts/*.stl` should be written.
///
/// Priority:
/// 1. Explicit `MCP_CAD_LIVE_DIR` env var (returns only that directory; also enables sync in tests).
/// 2. If `MCP_CAD_DISABLE_LIVE_SYNC=1` or running in a test binary without `MCP_CAD_LIVE_DIR` -> empty.
/// 3. Workspace root `.mcp_live` (inferred from `current_exe()` walking up from `target/{release,debug}`,
///    or from `current_dir()` if `package.json`/`Cargo.toml` exists there) PLUS the OS temp fallback
///    `<temp_dir>/mcp-cad-live` so `server.ts` always finds the snapshot regardless of CWD!
pub fn resolve_live_sync_dirs() -> Vec<PathBuf> {
    if let Ok(explicit) = std::env::var("MCP_CAD_LIVE_DIR") {
        let trimmed = explicit.trim();
        if !trimmed.is_empty() {
            return vec![PathBuf::from(trimmed)];
        }
    }

    if let Ok(disabled) = std::env::var("MCP_CAD_DISABLE_LIVE_SYNC") {
        if disabled == "1" || disabled.eq_ignore_ascii_case("true") {
            return Vec::new();
        }
    }

    if is_running_in_test_binary() {
        return Vec::new();
    }

    let mut dirs: Vec<PathBuf> = Vec::new();

    // 1. Try deriving repository root from executable path (`.../target/{release,debug}/mcp-cad-server[.exe]`)
    if let Ok(exe) = std::env::current_exe() {
        let mut cursor = exe.parent();
        for _ in 0..4 {
            if let Some(dir) = cursor {
                if dir.join("Cargo.toml").exists() && dir.join("server.ts").exists() {
                    dirs.push(dir.join(".mcp_live"));
                    break;
                }
                cursor = dir.parent();
            } else {
                break;
            }
        }
    }

    // 2. Also check current working directory if it looks like the repo root
    if let Ok(cwd) = std::env::current_dir() {
        if cwd.join("Cargo.toml").exists() && cwd.join("server.ts").exists() {
            let candidate = cwd.join(".mcp_live");
            if !dirs.iter().any(|d| d == &candidate) {
                dirs.push(candidate);
            }
        }
    }

    // 3. Always include deterministic OS temp directory fallback (cross-CWD safe on Windows/Linux/macOS)
    let temp_dir = std::env::temp_dir().join("mcp-cad-live");
    if !dirs.iter().any(|d| d == &temp_dir) {
        dirs.push(temp_dir);
    }

    dirs
}

/// Checks whether a Web CAD Studio browser tab is currently connected and heartbeating.
pub fn is_web_studio_active() -> bool {
    let now = now_unix_ms();
    for dir in resolve_live_sync_dirs() {
        let hb_path = dir.join("studio_heartbeat.json");
        if let Ok(raw) = fs::read_to_string(&hb_path) {
            if let Ok(val) = serde_json::from_str::<Value>(&raw) {
                let clients = val
                    .get("connected_clients")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(0);
                let ts = val
                    .get("timestamp_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(0);
                if clients > 0 && now.saturating_sub(ts) <= STUDIO_HEARTBEAT_MAX_AGE_MS {
                    return true;
                }
            }
        }
    }
    false
}

/// Extracts the live-sync operation type string and summary parameter JSON from a `FeatureOp`.
fn feature_op_kind_and_params(op: &FeatureOp) -> (&'static str, Value) {
    match op {
        FeatureOp::AddBox {
            width,
            height,
            depth,
            position,
            rotation_deg,
        } => (
            "box",
            json!({
                "width": width,
                "height": height,
                "depth": depth,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddCylinder {
            radius,
            height,
            segments,
            position,
            rotation_deg,
        } => (
            "cylinder",
            json!({
                "radius": radius,
                "height": height,
                "segments": segments,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddPolygonPrism {
            sides,
            height,
            width_across_flats,
            radius,
            chamfer,
            position,
            rotation_deg,
        } => (
            "polygon_prism",
            json!({
                "sides": sides,
                "height": height,
                "width_across_flats": width_across_flats,
                "radius": radius,
                "chamfer": chamfer,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddSphere {
            radius,
            sectors,
            stacks,
            position,
            rotation_deg,
        } => (
            "sphere",
            json!({
                "radius": radius,
                "sectors": sectors,
                "stacks": stacks,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddCone {
            radius_bottom,
            radius_top,
            height,
            segments,
            position,
            rotation_deg,
        } => (
            "cone",
            json!({
                "radius_bottom": radius_bottom,
                "radius_top": radius_top,
                "height": height,
                "segments": segments,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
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
        } => (
            "internal_gear",
            json!({
                "module": module * 1000.0,
                "teeth": teeth,
                "pressure_angle_deg": pressure_angle_deg,
                "face_width": face_width,
                "outer_radius": outer_radius,
                "backlash": backlash,
                "profile_shift": profile_shift,
                "phase_angle_deg": phase_angle_deg,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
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
        } => (
            "spline",
            json!({
                "teeth": teeth,
                "length": length,
                "is_internal": is_internal,
                "profile": profile,
                "module": module.map(|m| m * 1000.0),
                "major_radius": major_radius,
                "minor_radius": minor_radius,
                "pressure_angle_deg": pressure_angle_deg,
                "tooth_width": tooth_width,
                "outer_radius": outer_radius,
                "bore_radius": bore_radius,
                "clearance": clearance,
                "phase_angle_deg": phase_angle_deg,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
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
        } => (
            "metric_thread",
            json!({
                "nominal_diameter": nominal_diameter * 1000.0,
                "pitch": pitch * 1000.0,
                "height": height,
                "start_z": start_z,
                "is_internal": is_internal,
                "is_right_hand": is_right_hand,
                "clearance": clearance,
                "lead_in_chamfer": lead_in_chamfer,
                "lead_out_chamfer": lead_out_chamfer,
            }),
        ),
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
        } => (
            "spur_gear",
            json!({
                "module": module * 1000.0, // Web Studio displays gear module in mm
                "teeth": teeth,
                "pressure_angle_deg": pressure_angle_deg,
                "face_width": face_width,
                "bore_diameter": bore_radius.map(|r| r * 2.0),
                "keyway_width": keyway_width,
                "keyway_depth": keyway_depth,
                "hub_diameter": hub_diameter,
                "hub_length": hub_length,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddRevolve {
            profile,
            angle_deg,
            segments,
            position,
            rotation_deg,
            operation,
        } => (
            "revolve",
            json!({
                "profile": profile,
                "angle_deg": angle_deg,
                "segments": segments,
                "position": position,
                "rotation_deg": rotation_deg,
                "operation": operation,
            }),
        ),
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
        } => (
            "wheel_rim",
            json!({
                "rim_diameter": rim_diameter,
                "rim_width": rim_width,
                "flange_diameter": flange_diameter,
                "hub_diameter": hub_diameter,
                "hub_bore_diameter": hub_bore_diameter,
                "pcd_diameter": pcd_diameter,
                "bolt_holes_count": bolt_holes_count,
                "bolt_hole_diameter": bolt_hole_diameter,
                "spokes_count": spokes_count,
                "spoke_width": spoke_width,
                "spoke_thickness": spoke_thickness,
                "offset_et": offset_et,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddHelix {
            helix_radius,
            wire_radius,
            pitch,
            height,
            starts,
            is_right_hand,
            position,
            rotation_deg,
        } => (
            "helix",
            json!({
                "helix_radius": helix_radius,
                "wire_radius": wire_radius,
                "pitch": pitch,
                "height": height,
                "turns": if *pitch > 1e-9 { height / pitch } else { 1.0 },
                "starts": starts,
                "is_right_hand": is_right_hand,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::CutHole {
            center,
            normal,
            radius,
            depth,
            keyway_width,
            keyway_depth,
        } => (
            "cut_hole",
            json!({
                "position": center,
                "normal": normal,
                "radius": radius,
                "depth": depth,
                "keyway_width": keyway_width,
                "keyway_depth": keyway_depth,
            }),
        ),
        FeatureOp::CutHelicalGroove {
            helix_radius,
            groove_radius,
            pitch,
            height,
            start_z,
            starts,
            is_right_hand,
            profile_type,
        } => (
            "cut_helical_groove",
            json!({
                "helix_radius": helix_radius,
                "groove_radius": groove_radius,
                "pitch": pitch,
                "height": height,
                "start_z": start_z,
                "starts": starts,
                "is_right_hand": is_right_hand,
                "profile_type": profile_type,
            }),
        ),
        FeatureOp::BooleanDifferenceMesh { tool_mesh } => (
            "boolean_difference",
            json!({ "tool_triangles": tool_mesh.indices.len() }),
        ),
        FeatureOp::BooleanUnionMesh { tool_mesh } => (
            "boolean_union",
            json!({ "tool_triangles": tool_mesh.indices.len() }),
        ),
        FeatureOp::BooleanIntersectionMesh { tool_mesh } => (
            "boolean_intersection",
            json!({ "tool_triangles": tool_mesh.indices.len() }),
        ),
        FeatureOp::ImportedMesh { mesh } => (
            "stl_import",
            json!({ "triangles": mesh.indices.len() }),
        ),
        FeatureOp::AddSculptClaySphere {
            radius,
            subdivisions,
            position,
            rotation_deg,
        } => (
            "sculpt_clay_sphere",
            json!({
                "radius": radius,
                "subdivisions": subdivisions,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddSculptBustBlank {
            scale,
            subdivisions,
            include_shoulders,
            position,
            rotation_deg,
        } => (
            "sculpt_bust_blank",
            json!({
                "scale": scale,
                "subdivisions": subdivisions,
                "include_shoulders": include_shoulders,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::AddCurveTube {
            points,
            radius,
            radius_end,
            profile_flatten,
            segments,
            cap_style,
            position,
            rotation_deg,
            ..
        } => (
            "curve_tube",
            json!({
                "points_count": points.len(),
                "radius": radius,
                "radius_end": radius_end,
                "profile_flatten": profile_flatten,
                "segments": segments,
                "cap_style": cap_style,
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::SubdivideMesh {
            iterations,
            smooth_factor,
        } => (
            "subdivide_mesh",
            json!({
                "iterations": iterations,
                "smooth_factor": smooth_factor,
            }),
        ),
        FeatureOp::RemeshMesh {
            voxel_size,
            smooth_iterations,
            reproject_strength,
        } => (
            "remesh_mesh",
            json!({
                "voxel_size": voxel_size,
                "voxel_size_mm": voxel_size * 1000.0,
                "smooth_iterations": smooth_iterations,
                "reproject_strength": reproject_strength,
            }),
        ),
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
        } => (
            "sculpt_stroke",
            json!({
                "brush": brush,
                "radius": radius,
                "radius_mm": radius * 1000.0,
                "strength": strength,
                "invert": invert,
                "falloff": falloff,
                "symmetry_x": symmetry_x,
                "symmetry_y": symmetry_y,
                "symmetry_z": symmetry_z,
                "radial_count": radial_count,
                "auto_subdivide": auto_subdivide,
                "dyntopo_enabled": dyntopo_enabled,
                "dyntopo_mode": dyntopo_mode,
                "dyntopo_detail_ratio": dyntopo_detail_ratio,
                "dyntopo_constant_mm": dyntopo_constant_detail_m * 1000.0,
                "dyntopo_split_factor": dyntopo_split_factor,
                "dyntopo_collapse_factor": dyntopo_collapse_factor,
                "points_count": points.len(),
                "masks_count": masks.len(),
            }),
        ),
        FeatureOp::Transform {
            translation,
            rotation_deg,
            scale,
        } => (
            "transform",
            json!({
                "translation": translation,
                "rotation_deg": rotation_deg,
                "scale": scale,
            }),
        ),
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
        } => (
            "extrude_sketch",
            json!({
                "profile": profile,
                "segments": segments,
                "holes": holes,
                "hole_segments": hole_segments,
                "depth": depth,
                "plane": plane,
                "corner_fillet_radius": corner_fillet_radius,
                "vertex_fillets": vertex_fillets,
                "centered": centered,
                "position": position,
                "rotation_deg": rotation_deg,
                "operation": operation,
                "draft_angle_deg": draft_angle_deg,
                "twist_deg": twist_deg,
                "through_all": through_all,
            }),
        ),
        FeatureOp::LinearPattern {
            direction,
            count,
            spacing,
            direction_2,
            count_2,
            spacing_2,
            feature_id,
        } => (
            "linear_pattern",
            json!({
                "direction": direction,
                "count": count,
                "spacing": spacing,
                "direction_2": direction_2,
                "count_2": count_2,
                "spacing_2": spacing_2,
                "feature_id": feature_id.map(|id| id.to_string()),
            }),
        ),
        FeatureOp::CircularPattern {
            axis_origin,
            axis_direction,
            count,
            total_angle_deg,
            feature_id,
        } => (
            "circular_pattern",
            json!({
                "axis_origin": axis_origin,
                "axis_direction": axis_direction,
                "count": count,
                "total_angle_deg": total_angle_deg,
                "feature_id": feature_id.map(|id| id.to_string()),
            }),
        ),
        FeatureOp::Mirror {
            plane_origin,
            plane_normal,
            keep_original,
        } => (
            "mirror",
            json!({
                "plane_origin": plane_origin,
                "plane_normal": plane_normal,
                "keep_original": keep_original,
            }),
        ),
        FeatureOp::FilletEdges {
            face_a,
            face_b,
            radius,
            radius_end,
            radius_points,
            segments,
        } => (
            "fillet_edges",
            json!({
                "face_a": face_a,
                "face_b": face_b,
                "radius": radius,
                "radius_end": radius_end,
                "radius_points": radius_points,
                "segments": segments,
            }),
        ),
        FeatureOp::ChamferEdges {
            face_a,
            face_b,
            distance,
        } => (
            "chamfer_edges",
            json!({
                "face_a": face_a,
                "face_b": face_b,
                "distance": distance,
            }),
        ),
        FeatureOp::ShellPart {
            open_faces,
            wall_thickness,
        } => (
            "shell_part",
            json!({
                "open_faces": open_faces,
                "wall_thickness": wall_thickness,
            }),
        ),
        FeatureOp::Loft {
            params,
            operation,
            position,
            rotation_deg,
        } => (
            "loft",
            json!({
                "sections_count": params.sections.len(),
                "interpolation": params.interpolation,
                "seam_alignment": params.seam_alignment,
                "wall_thickness": params.wall_thickness,
                "operation": operation.as_str(),
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::Sweep {
            params,
            operation,
            position,
            rotation_deg,
        } => (
            "sweep",
            json!({
                "path_segments": params.path_segments,
                "twist_deg": params.twist_deg,
                "scale_end": params.scale_end,
                "operation": operation.as_str(),
                "position": position,
                "rotation_deg": rotation_deg,
            }),
        ),
        FeatureOp::ThickenSurface {
            points_grid,
            thickness,
            symmetric,
            operation,
            ..
        } => (
            "thicken_surface",
            json!({
                "rows": points_grid.len(),
                "cols": points_grid.first().map(|r| r.len()).unwrap_or(0),
                "thickness": thickness,
                "symmetric": symmetric,
                "operation": operation.as_str(),
            }),
        ),
        FeatureOp::DraftFaces {
            face_selectors,
            angle_deg,
            neutral_origin,
            pull_direction,
        } => (
            "draft_faces",
            json!({
                "faces": face_selectors,
                "angle_deg": angle_deg,
                "neutral_origin": neutral_origin,
                "pull_direction": pull_direction,
            }),
        ),
        FeatureOp::AddRib {
            path_2d,
            thickness,
            depth,
            draft_angle_deg,
            ..
        } => (
            "add_rib",
            json!({
                "points_count": path_2d.len(),
                "thickness": thickness,
                "depth": depth,
                "draft_angle_deg": draft_angle_deg,
            }),
        ),
        FeatureOp::SplitBody {
            plane_origin,
            plane_normal,
            keep,
        } => (
            "split_body",
            json!({
                "plane_origin": plane_origin,
                "plane_normal": plane_normal,
                "keep": keep,
            }),
        ),
        FeatureOp::PrimitiveBoolean { inner, operation } => {
            let (inner_kind, mut inner_params) = feature_op_kind_and_params(inner);
            if let Some(obj) = inner_params.as_object_mut() {
                obj.insert("operation".into(), json!(operation.as_str()));
            }
            (inner_kind, inner_params)
        }
    }
}

/// Converts a single Rust `FeatureNode` into a lightweight `LiveDagNode` for Web Studio.
fn serialize_live_dag_node(node: &FeatureNode) -> LiveDagNode {
    let (op_type, params) = feature_op_kind_and_params(&node.op);
    LiveDagNode {
        id: node.id.to_string(),
        name: node.name.clone(),
        op_type: op_type.to_string(),
        enabled: node.enabled,
        params,
    }
}

fn serialize_live_joint(j: &CadJointRecord) -> LiveSceneJoint {
    let (joint_type, anchor_a_m, anchor_b_m, axis, axis_b, limits, ratio) = match &j.joint_type {
        CadJointType::Revolute {
            anchor_a,
            anchor_b,
            axis,
            limits,
        } => (
            "revolute",
            Some(*anchor_a),
            Some(*anchor_b),
            Some(*axis),
            None,
            *limits,
            None,
        ),
        CadJointType::Prismatic {
            anchor_a,
            anchor_b,
            axis,
            limits,
        } => (
            "prismatic",
            Some(*anchor_a),
            Some(*anchor_b),
            Some(*axis),
            None,
            *limits,
            None,
        ),
        CadJointType::Spherical { anchor_a, anchor_b } => {
            ("spherical", Some(*anchor_a), Some(*anchor_b), None, None, None, None)
        }
        CadJointType::Fixed { anchor_a, anchor_b } => {
            ("fixed", Some(*anchor_a), Some(*anchor_b), None, None, None, None)
        }
        CadJointType::Gear {
            ratio,
            axis_a,
            axis_b,
        } => ("gear", None, None, Some(*axis_a), Some(*axis_b), None, Some(*ratio)),
    };

    LiveSceneJoint {
        id: j.id.clone(),
        part_a: j.part_a.clone(),
        part_b: j.part_b.clone(),
        joint_type: joint_type.to_string(),
        anchor_a_m,
        anchor_b_m,
        axis,
        axis_b,
        limits,
        ratio,
        motor_target_velocity: j.motor.map(|m| m.target_velocity),
        motor_max_force: j.motor.map(|m| m.max_force),
        motor_target_position: j.motor.and_then(|m| m.target_position),
        motor_position_gain: j.motor.and_then(|m| m.position_gain),
        enabled: j.enabled,
        contacts_enabled: j.contacts_enabled,
        contact_exclusion_radius_m: j.contact_exclusion_radius_m,
    }
}

/// Builds an in-memory `LiveSceneSnapshot` from the current `EngineState`.
pub fn build_live_snapshot(state: &EngineState, source: &str) -> LiveSceneSnapshot {
    let seq = LIVE_SNAPSHOT_SEQ.fetch_add(1, Ordering::SeqCst) + 1;

    let mut sorted_parts: Vec<&Part> = state.parts.values().collect();
    sorted_parts.sort_by(|a, b| a.id.cmp(&b.id));

    let parts: Vec<LiveScenePart> = sorted_parts
        .into_iter()
        .map(|p| {
            let safe_id = sanitize_part_id(&p.id);
            let aabb = p.bounding_box();
            let has_mesh = !p.mesh.indices.is_empty();
            let fea = state.fea.report_with_revision(&p.id).map(|(rep, fea_rev)| {
                LivePartFeaSummary {
                    max_von_mises_mpa: rep.max_stress_von_mises_pa / 1.0e6,
                    yield_strength_mpa: rep.yield_strength_pa / 1.0e6,
                    safety_factor: rep.factor_of_safety,
                    max_displacement_mm: rep.max_displacement_m * 1000.0,
                    verdict: rep.verdict.clone(),
                    node_count: rep.node_count,
                    element_count: rep.element_count,
                    element_order: rep.element_order,
                    is_stale: fea_rev != p.revision,
                }
            });
            let has_fea_field = state.fea.has_heatmap_data(&p.id);

            LiveScenePart {
                id: p.id.clone(),
                safe_id: safe_id.clone(),
                name: p.name.clone(),
                revision: p.revision,
                is_fixed: p.is_fixed,
                color: p.color.clone(),
                effective_color: Some(crate::tools::export_ops::part_effective_color_hex(p)),
                material: LiveMaterialInfo {
                    name: p.material.name.clone(),
                    youngs_modulus_gpa: p.material.youngs_modulus_gpa,
                    poissons_ratio: p.material.poissons_ratio,
                    yield_strength_mpa: p.material.yield_strength_mpa,
                    density_kg_m3: p.material.density_kg_m3,
                    failure_mode: p.material.failure_mode.as_str().to_string(),
                    ultimate_strength_pa: Some(p.material.ultimate_strength_pa),
                    hardening_modulus_pa: Some(p.material.hardening_modulus_pa),
                    fracture_strain: Some(p.material.fracture_strain),
                    fracture_energy_j_m2: Some(p.material.fracture_energy_j_m2),
                    friction_coeff: Some(p.material.friction_coeff),
                },
                triangle_count: p.mesh.indices.len(),
                vertex_count: p.mesh.vertices.len(),
                volume_m3: p.volume(),
                mass_kg: p.mass(),
                bounding_box_m: [aabb.min, aabb.max],
                mesh_hash: if has_mesh {
                    Some(format!("{:016x}", compute_mesh_fingerprint(&p.mesh)))
                } else {
                    None
                },
                stl_file: if has_mesh {
                    Some(format!("parts/{safe_id}.stl"))
                } else {
                    None
                },
                fea_file: if has_fea_field {
                    Some(format!("parts/{safe_id}.fea.json"))
                } else {
                    None
                },
                dag: p.dag.nodes.iter().map(serialize_live_dag_node).collect(),
                fea,
            }
        })
        .collect();

    let mut sorted_joints: Vec<&CadJointRecord> = state.physics_world.joints().values().collect();
    sorted_joints.sort_by(|a, b| a.id.cmp(&b.id));
    let joints: Vec<LiveSceneJoint> = sorted_joints
        .into_iter()
        .map(serialize_live_joint)
        .collect();

    let physics_simulation = state
        .last_simulation
        .as_ref()
        .map(serialize_live_physics_simulation);

    let coupled_simulation = state
        .coupled_sim
        .read()
        .get_simulation(None)
        .filter(|rec| !rec.frames.is_empty())
        .map(|rec| serialize_live_coupled_summary(&rec));

    LiveSceneSnapshot {
        schema_version: LIVE_SYNC_SCHEMA_VERSION.to_string(),
        revision: seq,
        timestamp_ms: now_unix_ms(),
        pid: std::process::id(),
        source: source.to_string(),
        length_unit: state.length_unit.as_str().to_string(),
        last_tool: state.live_sync.recent_tools.first().cloned(),
        recent_tools: state.live_sync.recent_tools.clone(),
        parts,
        joints,
        physics_simulation,
        coupled_simulation,
    }
}

/// Downsamples a `SimulationSummary` into a compact, browser-ready trajectory bundle (<= 120 frames).
fn serialize_live_physics_simulation(sim: &SimulationSummary) -> LivePhysicsSimulation {
    const MAX_TRAJ_SAMPLES: usize = 120;

    let mut part_ids: Vec<&String> = sim.trajectories.keys().collect();
    part_ids.sort();

    let trajectories: Vec<LivePhysicsPartTrajectory> = part_ids
        .into_iter()
        .filter_map(|pid| {
            let body = sim.trajectories.get(pid)?;
            let total = body.samples.len();
            if total == 0 {
                return None;
            }
            let samples: Vec<LivePhysicsSample> = if total <= MAX_TRAJ_SAMPLES {
                body.samples
                    .iter()
                    .map(|s| LivePhysicsSample {
                        time_s: s.time_s,
                        position_m: s.position,
                        orientation_quat: s.orientation_quat,
                        linear_velocity_m_s: s.linear_velocity,
                        angular_velocity_rad_s: s.angular_velocity,
                    })
                    .collect()
            } else {
                let mut picked = Vec::with_capacity(MAX_TRAJ_SAMPLES);
                let last_idx = total - 1;
                for i in 0..MAX_TRAJ_SAMPLES {
                    let idx = ((i as f64) * (last_idx as f64) / ((MAX_TRAJ_SAMPLES - 1) as f64))
                        .round() as usize;
                    let s = &body.samples[idx.min(last_idx)];
                    picked.push(LivePhysicsSample {
                        time_s: s.time_s,
                        position_m: s.position,
                        orientation_quat: s.orientation_quat,
                        linear_velocity_m_s: s.linear_velocity,
                        angular_velocity_rad_s: s.angular_velocity,
                    });
                }
                picked
            };
            Some(LivePhysicsPartTrajectory {
                part_id: pid.clone(),
                samples,
            })
        })
        .collect();

    let collisions: Vec<LivePhysicsCollision> = sim
        .collisions
        .iter()
        .take(64)
        .map(|c| LivePhysicsCollision {
            time_s: c.time_s,
            body_a: c.body_a.clone(),
            body_b: c.body_b.clone(),
            event_type: match c.event_type {
                CollisionEventType::Started => "started".to_string(),
                CollisionEventType::Stopped => "stopped".to_string(),
            },
            contact_normal: c.contact_normal,
            max_impulse: c.max_impulse,
        })
        .collect();

    let mut joint_ids: Vec<&String> = sim.joint_reactions.keys().collect();
    joint_ids.sort();
    let joint_reactions: Vec<LivePhysicsJointReactionSeries> = joint_ids
        .into_iter()
        .filter_map(|jid| {
            let history = sim.joint_reactions.get(jid)?;
            let total = history.len();
            if total == 0 {
                return None;
            }
            let mut peak_force = [0.0_f64; 3];
            let mut peak_force_mag = -1.0_f64;
            let mut peak_torque = [0.0_f64; 3];
            let mut peak_torque_mag = -1.0_f64;
            for r in history {
                if r.force_magnitude > peak_force_mag {
                    peak_force_mag = r.force_magnitude;
                    peak_force = r.force;
                }
                if r.torque_magnitude > peak_torque_mag {
                    peak_torque_mag = r.torque_magnitude;
                    peak_torque = r.torque;
                }
            }
            let samples: Vec<LivePhysicsJointReactionSample> = if total <= MAX_TRAJ_SAMPLES {
                history
                    .iter()
                    .map(|r| LivePhysicsJointReactionSample {
                        time_s: r.time_s,
                        force_on_a_n: r.force,
                        torque_on_a_nm: r.torque,
                    })
                    .collect()
            } else {
                let mut picked = Vec::with_capacity(MAX_TRAJ_SAMPLES);
                let last_idx = total - 1;
                for i in 0..MAX_TRAJ_SAMPLES {
                    let idx = ((i as f64) * (last_idx as f64) / ((MAX_TRAJ_SAMPLES - 1) as f64))
                        .round() as usize;
                    let r = &history[idx.min(last_idx)];
                    picked.push(LivePhysicsJointReactionSample {
                        time_s: r.time_s,
                        force_on_a_n: r.force,
                        torque_on_a_nm: r.torque,
                    });
                }
                picked
            };
            Some(LivePhysicsJointReactionSeries {
                joint_id: jid.clone(),
                peak_force_on_a_n: peak_force,
                peak_torque_on_a_nm: peak_torque,
                samples,
            })
        })
        .collect();

    LivePhysicsSimulation {
        success: sim.success,
        duration_s: sim.duration_s,
        step_count: sim.step_count,
        step_size_s: sim.step_size_s,
        peak_joint_forces: sim.peak_joint_forces.clone(),
        joint_reactions,
        collisions,
        trajectories,
    }
}

/// Builds lightweight summary metadata for a cached `BakedSimulationRecord`.
fn serialize_live_coupled_summary(record: &BakedSimulationRecord) -> LiveCoupledSimulationSummary {
    let peak_von_mises_mpa = record
        .frames
        .iter()
        .flat_map(|f| f.parts.iter())
        .map(|p| p.max_von_mises_mpa)
        .fold(0.0_f64, f64::max);
    let peak_damage = record
        .frames
        .iter()
        .flat_map(|f| f.parts.iter())
        .map(|p| p.max_damage)
        .fold(0.0_f64, f64::max);
    let detached_fragments_count = record
        .frames
        .last()
        .map_or(0, |f| f.detached_fragments.len());

    LiveCoupledSimulationSummary {
        simulation_id: record.simulation_id.clone(),
        accuracy_level: record.accuracy_level.as_str().to_string(),
        duration_s: record.duration_s,
        frame_count: record.frames.len(),
        peak_von_mises_mpa,
        peak_damage,
        detached_fragments_count,
        events_count: record.events.len(),
        data_file: "coupled_sim.json".to_string(),
    }
}

/// Serializes a compact `coupled_sim.json` payload compatible with Web Studio's `convertRustCoupledSimToDestructionCache`.
pub fn build_live_coupled_sim_payload(record: &BakedSimulationRecord) -> Value {
    const MAX_EXPORT_FRAMES: usize = 60;
    let total = record.frames.len();
    let frame_indices: Vec<usize> = if total <= MAX_EXPORT_FRAMES {
        (0..total).collect()
    } else {
        let last = total - 1;
        (0..MAX_EXPORT_FRAMES)
            .map(|i| ((i as f64) * (last as f64) / ((MAX_EXPORT_FRAMES - 1) as f64)).round() as usize)
            .collect()
    };

    let topo_by_part: HashMap<&str, &Vec<[f64; 3]>> = record
        .topologies
        .iter()
        .map(|t| (t.part_id.as_str(), &t.reference_positions_m))
        .collect();

    let frames_json: Vec<Value> = frame_indices
        .iter()
        .enumerate()
        .map(|(out_idx, &src_idx)| {
            let frame = &record.frames[src_idx.min(total - 1)];
            let parts_json: Vec<Value> = frame
                .parts
                .iter()
                .map(|p| {
                    let surf_topo = record.surface_topologies.get(p.surface_topology_index);
                    let ref_pos_opt = topo_by_part.get(p.part_id.as_str()).copied();
                    let (s_pos, s_ref, s_idx, s_nodes) = if let Some(surf) = surf_topo {
                        let pos: Vec<[f64; 3]> = surf
                            .surface_node_indices
                            .iter()
                            .map(|&nid| {
                                p.deformed_positions_m
                                    .get(nid as usize)
                                    .copied()
                                    .unwrap_or([0.0; 3])
                            })
                            .collect();
                        let rpos: Vec<[f64; 3]> = surf
                            .surface_node_indices
                            .iter()
                            .map(|&nid| {
                                ref_pos_opt
                                    .and_then(|rp| rp.get(nid as usize).copied())
                                    .unwrap_or([0.0; 3])
                            })
                            .collect();
                        (pos, rpos, surf.surface_indices.clone(), surf.surface_node_indices.clone())
                    } else {
                        (Vec::new(), Vec::new(), Vec::new(), Vec::new())
                    };
                    json!({
                        "part_id": p.part_id,
                        "node_count": p.node_count,
                        "active_element_count": p.active_element_count,
                        "eroded_element_count": p.eroded_element_indices.len(),
                        "max_displacement_mm": p.max_displacement_mm,
                        "max_von_mises_mpa": p.max_von_mises_mpa,
                        "max_equiv_plastic_strain": p.max_equiv_plastic_strain,
                        "max_damage": p.max_damage,
                        "nodal_von_mises_mpa": p.nodal_von_mises_mpa,
                        "nodal_equiv_plastic_strain": p.nodal_equiv_plastic_strain,
                        "nodal_damage": p.nodal_damage,
                        "surface_positions_m": s_pos,
                        "surface_reference_positions_m": s_ref,
                        "surface_indices": s_idx,
                        "surface_node_indices": s_nodes
                    })
                })
                .collect();

            json!({
                "simulation_id": record.simulation_id,
                "frame_index": out_idx,
                "total_frames": frame_indices.len(),
                "time_s": frame.time_s,
                "dt_used_s": frame.dt_used_s,
                "length_unit": "m",
                "parts": parts_json,
                "detached_fragments": frame.detached_fragments,
                "contact_forces": frame.contact_forces,
                "hub_reactions": frame.hub_reactions,
                "energy_balance": frame.energy
            })
        })
        .collect();

    json!({
        "summary": {
            "simulation_id": record.simulation_id,
            "accuracy_level": record.accuracy_level.as_str(),
            "duration_s": record.duration_s,
            "frame_count": frames_json.len(),
            "elapsed_ms": record.elapsed_ms,
            "events": record.events,
            "fragment_meshes": record.fragment_meshes
        },
        "frames": frames_json
    })
}

/// Atomically writes bytes to `target_path` by writing to a sibling `.tmp` file first and renaming.
pub fn atomic_write_bytes(target_path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    if let Some(parent) = target_path.parent() {
        fs::create_dir_all(parent)?;
    }
    let tmp_name = format!(
        ".{}.{}.{}.tmp",
        target_path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("live"),
        std::process::id(),
        ATOMIC_WRITE_SEQ.fetch_add(1, Ordering::Relaxed)
    );
    let tmp_path = target_path.with_file_name(tmp_name);
    fs::write(&tmp_path, bytes)?;
    // On Windows, fs::rename fails if target exists in some older environments; remove fallback ensures reliability.
    if fs::rename(&tmp_path, target_path).is_err() {
        let _ = fs::remove_file(target_path);
        fs::rename(&tmp_path, target_path)?;
    }
    Ok(())
}

/// Summarizes a tool call compactly for the live status banner in Web Studio.
fn summarize_tool_call(tool_name: &str, args: &Value, is_error: bool) -> String {
    if is_error {
        return format!("{tool_name}: ошибка");
    }
    let part_id = args
        .get("part_id")
        .or_else(|| args.get("target_part_id"))
        .and_then(|v| v.as_str());
    let prim = args
        .get("primitive_type")
        .or_else(|| args.get("recipe"))
        .and_then(|v| v.as_str());
    match (part_id, prim) {
        (Some(pid), Some(pt)) => format!("{tool_name}({pt} → {pid})"),
        (Some(pid), None) => format!("{tool_name}({pid})"),
        (None, Some(pt)) => format!("{tool_name}({pt})"),
        (None, None) => tool_name.to_string(),
    }
}

/// Publishes the current `EngineState` snapshot and any changed part STL meshes to all resolved
/// live-sync directories, and emits a notification on `state.live_scene_events_tx`.
pub fn publish_live_snapshot(
    state: &mut EngineState,
    tool_name: &str,
    args: &Value,
    is_error: bool,
    duration_ms: f64,
    source: &str,
) {
    let dirs = resolve_live_sync_dirs();
    publish_live_snapshot_to_dirs(state, tool_name, args, is_error, duration_ms, source, &dirs);
}

fn publish_live_snapshot_to_dirs(
    state: &mut EngineState,
    tool_name: &str,
    args: &Value,
    is_error: bool,
    duration_ms: f64,
    source: &str,
    dirs: &[PathBuf],
) {
    let event = LiveToolEvent {
        tool_name: tool_name.to_string(),
        status: if is_error { "error" } else { "success" }.to_string(),
        summary: summarize_tool_call(tool_name, args, is_error),
        timestamp_ms: now_unix_ms(),
        duration_ms: (duration_ms * 10.0).round() / 10.0,
        params_preview: Some(args.clone()),
    };
    state.live_sync.record_tool(event);

    let snapshot = build_live_snapshot(state, source);
    let _ = state.live_scene_events_tx.send(snapshot.revision);

    if dirs.is_empty() {
        return;
    }

    // Export binary STL bytes for parts whose revision, triangle count, or mesh geometry hash changed
    let mut updated_stls: Vec<(String, Vec<u8>)> = Vec::new();
    let mut active_safe_ids = std::collections::HashSet::new();

    for part in state.parts.values() {
        let safe_id = sanitize_part_id(&part.id);
        active_safe_ids.insert(safe_id.clone());
        let tri_count = part.mesh.indices.len();
        if tri_count == 0 {
            continue;
        }

        let mesh_hash = compute_mesh_fingerprint(&part.mesh);
        let sig = (part.revision, tri_count, mesh_hash);
        let prev = state.live_sync.exported_part_revisions.get(&safe_id).copied();
        let needs_disk_write = prev != Some(sig)
            || dirs
                .iter()
                .any(|d| !d.join("parts").join(format!("{safe_id}.stl")).exists());

        if needs_disk_write {
            let mut buf = Vec::with_capacity(84 + tri_count * 50);
            if export_stl_binary(&part.mesh, &mut buf).is_ok() {
                updated_stls.push((safe_id.clone(), buf));
                state
                    .live_sync
                    .exported_part_revisions
                    .insert(safe_id, sig);
            }
        }
    }

    // Prune deleted parts from tracker
    state
        .live_sync
        .exported_part_revisions
        .retain(|safe_id, _| active_safe_ids.contains(safe_id));

    // Export FEA surface heatmap & displacement payload (`parts/<safe_id>.fea.json`) for Web Studio Live Sync
    let mut updated_feas: Vec<(String, Vec<u8>)> = Vec::new();
    let mut active_fea_ids = std::collections::HashSet::new();
    for part in state.parts.values() {
        let safe_id = sanitize_part_id(&part.id);
        let (Some((report, fea_rev)), Some(tet_mesh)) = (
            state.fea.report_with_revision(&part.id),
            state.fea.meshes.get(&part.id),
        ) else {
            continue;
        };
        if tet_mesh.nodes.is_empty()
            || report.nodal_von_mises_stresses.len() != tet_mesh.nodes.len()
            || report.nodal_displacements.len() != tet_mesh.nodes.len()
        {
            continue;
        }
        active_fea_ids.insert(safe_id.clone());
        let sig = (
            fea_rev,
            report.element_count,
            report.max_stress_von_mises_pa.to_bits() ^ report.max_displacement_m.to_bits(),
        );
        let prev_sig = state.live_sync.exported_fea_signatures.get(&safe_id).copied();
        let needs_fea_write = prev_sig != Some(sig)
            || dirs
                .iter()
                .any(|d| !d.join("parts").join(format!("{safe_id}.fea.json")).exists());
        if needs_fea_write {
            let nodal_mpa: Vec<f32> = report
                .nodal_von_mises_stresses
                .iter()
                .map(|&s| (s / 1.0e6) as f32)
                .collect();
            let (surf_mesh, surf_stress_mpa, surf_disps) =
                crate::tools::fea::build_fea_surface_mesh_and_scalars(
                    tet_mesh,
                    &nodal_mpa,
                    Some(&report.nodal_displacements),
                );
            if !surf_mesh.vertices.is_empty() && !surf_mesh.indices.is_empty() {
                let mut positions = Vec::with_capacity(surf_mesh.vertices.len() * 3);
                let mut normals = Vec::with_capacity(surf_mesh.vertices.len() * 3);
                for v in &surf_mesh.vertices {
                    positions.push(v.position[0] as f32);
                    positions.push(v.position[1] as f32);
                    positions.push(v.position[2] as f32);
                    normals.push(v.normal[0] as f32);
                    normals.push(v.normal[1] as f32);
                    normals.push(v.normal[2] as f32);
                }
                let mut indices = Vec::with_capacity(surf_mesh.indices.len() * 3);
                for tri in &surf_mesh.indices {
                    indices.push(tri[0]);
                    indices.push(tri[1]);
                    indices.push(tri[2]);
                }
                let mut disps_flat = Vec::with_capacity(surf_disps.len() * 3);
                for d in &surf_disps {
                    disps_flat.push(d[0] as f32);
                    disps_flat.push(d[1] as f32);
                    disps_flat.push(d[2] as f32);
                }
                let annotations = crate::tools::render::collect_fea_annotations_json(state, &part.id);
                let payload = json!({
                    "part_id": part.id,
                    "part_revision": part.revision,
                    "fea_revision": fea_rev,
                    "is_stale": fea_rev != part.revision,
                    "max_von_mises_mpa": report.max_stress_von_mises_pa / 1.0e6,
                    "min_von_mises_mpa": 0.0,
                    "yield_strength_mpa": report.yield_strength_pa / 1.0e6,
                    "safety_factor": report.factor_of_safety,
                    "max_displacement_mm": report.max_displacement_m * 1000.0,
                    "verdict": report.verdict,
                    "element_order": report.element_order,
                    "node_count": report.node_count,
                    "element_count": report.element_count,
                    "positions": positions,
                    "normals": normals,
                    "indices": indices,
                    "vertex_stress_mpa": surf_stress_mpa,
                    "vertex_displacements_m": disps_flat,
                    "annotations": annotations,
                });
                if let Ok(bytes) = serde_json::to_vec(&payload) {
                    updated_feas.push((safe_id.clone(), bytes));
                    state.live_sync.exported_fea_signatures.insert(safe_id, sig);
                }
            }
        }
    }
    let stale_fea_ids: Vec<String> = state
        .live_sync
        .exported_fea_signatures
        .keys()
        .filter(|id| !active_fea_ids.contains(*id))
        .cloned()
        .collect();
    state
        .live_sync
        .exported_fea_signatures
        .retain(|safe_id, _| active_fea_ids.contains(safe_id));

    let mut coupled_sim_bytes: Option<Vec<u8>> = None;
    if let Some(record) = state.coupled_sim.read().get_simulation(None) {
        if !record.frames.is_empty() {
            let needs_coupled_write = state.live_sync.exported_coupled_sim_id.as_deref()
                != Some(record.simulation_id.as_str())
                || dirs.iter().any(|d| !d.join("coupled_sim.json").exists());
            if needs_coupled_write {
                let payload = build_live_coupled_sim_payload(&record);
                if let Ok(bytes) = serde_json::to_vec(&payload) {
                    coupled_sim_bytes = Some(bytes);
                    state.live_sync.exported_coupled_sim_id = Some(record.simulation_id.clone());
                }
            }
        }
    }

    let Ok(scene_bytes) = serde_json::to_vec_pretty(&snapshot) else {
        return;
    };

    for dir in dirs {
        let parts_dir = dir.join("parts");
        for (safe_id, stl_bytes) in &updated_stls {
            let target = parts_dir.join(format!("{safe_id}.stl"));
            if let Err(e) = atomic_write_bytes(&target, stl_bytes) {
                tracing::debug!("Live sync STL write skipped for {:?}: {e}", target);
            }
        }
        for (safe_id, fea_bytes) in &updated_feas {
            let target = parts_dir.join(format!("{safe_id}.fea.json"));
            if let Err(e) = atomic_write_bytes(&target, fea_bytes) {
                tracing::debug!("Live sync FEA write skipped for {:?}: {e}", target);
            }
        }
        for safe_id in &stale_fea_ids {
            let target = parts_dir.join(format!("{safe_id}.fea.json"));
            let _ = fs::remove_file(&target);
        }
        if let Some(ref c_bytes) = coupled_sim_bytes {
            let coupled_path = dir.join("coupled_sim.json");
            if let Err(e) = atomic_write_bytes(&coupled_path, c_bytes) {
                tracing::debug!("Live sync coupled_sim write skipped for {:?}: {e}", coupled_path);
            }
        }
        let manifest_path = dir.join("scene.json");
        if let Err(e) = atomic_write_bytes(&manifest_path, &scene_bytes) {
            tracing::debug!("Live sync manifest write skipped for {:?}: {e}", manifest_path);
        }
    }

    crate::tools::project::save_session_to_dirs(state, dirs);
}

/// Removes stale `coupled_sim.json` files from all live-sync directories before a new
/// coupled bake begins computing frame 0 so Web Studio never flashes frames from a prior run.
pub fn clear_live_coupled_sim_files() {
    for dir in resolve_live_sync_dirs() {
        let coupled_path = dir.join("coupled_sim.json");
        if let Err(e) = fs::remove_file(&coupled_path) {
            if e.kind() != std::io::ErrorKind::NotFound {
                tracing::debug!(
                    "Live sync coupled_sim remove skipped for {:?}: {e}",
                    coupled_path
                );
            }
        }
    }
}

/// Publishes real-time coupled HHT-α simulation progress (`coupled_sim_progress.json`) and,
/// when available, an incremental partial or final frame bundle (`coupled_sim.json`) to all
/// live-sync directories so Web CAD Studio displays every newly computed frame as it solves.
pub fn publish_live_coupled_sim_progress(
    progress: &LiveCoupledSimProgress,
    live_record: Option<&BakedSimulationRecord>,
) {
    let dirs = resolve_live_sync_dirs();
    if dirs.is_empty() {
        return;
    }

    let Ok(progress_bytes) = serde_json::to_vec(progress) else {
        return;
    };

    let coupled_bytes = live_record
        .filter(|rec| !rec.frames.is_empty())
        .and_then(|rec| {
            let payload = build_live_coupled_sim_payload(rec);
            serde_json::to_vec(&payload).ok()
        });

    for dir in dirs {
        let progress_path = dir.join("coupled_sim_progress.json");
        if let Err(e) = atomic_write_bytes(&progress_path, &progress_bytes) {
            tracing::debug!(
                "Live sync coupled progress write skipped for {:?}: {e}",
                progress_path
            );
        }
        if let Some(ref c_bytes) = coupled_bytes {
            let coupled_path = dir.join("coupled_sim.json");
            if let Err(e) = atomic_write_bytes(&coupled_path, c_bytes) {
                tracing::debug!(
                    "Live sync incremental coupled_sim write skipped for {:?}: {e}",
                    coupled_path
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mcp_cad_core::dag::FeatureOp;
    use mcp_cad_viewer::offscreen::OffscreenRenderer;

    #[test]
    fn test_live_sync_publishes_atomic_scene_and_stl() {
        let temp_dir =
            std::env::temp_dir().join(format!("mcp_cad_live_sync_test_{}", uuid::Uuid::new_v4()));

        let renderer = OffscreenRenderer::shared().expect("renderer");
        let mut state = EngineState::with_renderer(renderer);

        let steel = state
            .materials
            .get("steel_carbon_aisi1045")
            .expect("steel")
            .clone();
        let mut spring = Part::new("spring_1", "Coil Spring", steel);
        spring.dag.add_feature(
            FeatureOp::AddHelix {
                helix_radius: 0.0175,
                wire_radius: 0.0025,
                pitch: 0.012,
                height: 0.06,
                starts: 1,
                is_right_hand: true,
                position: None,
                rotation_deg: None,
            },
            Some("Helix Coil".to_string()),
        );
        spring.rebuild().expect("rebuild spring");
        state.parts.insert(spring.id.clone(), spring);

        publish_live_snapshot_to_dirs(
            &mut state,
            "add_feature_primitive",
            &json!({ "part_id": "spring_1", "primitive_type": "helix" }),
            false,
            4.2,
            "stdio",
            std::slice::from_ref(&temp_dir),
        );

        let manifest_path = temp_dir.join("scene.json");
        let stl_path = temp_dir.join("parts").join("spring_1.stl");
        assert!(manifest_path.exists(), "scene.json must exist");
        assert!(stl_path.exists(), "parts/spring_1.stl must exist");

        let parsed: LiveSceneSnapshot =
            serde_json::from_str(&fs::read_to_string(&manifest_path).unwrap()).unwrap();
        assert_eq!(parsed.parts.len(), 1);
        assert_eq!(parsed.parts[0].id, "spring_1");
        assert_eq!(parsed.parts[0].dag.len(), 1);
        assert_eq!(parsed.parts[0].dag[0].op_type, "helix");
        assert!(parsed.parts[0].triangle_count > 100);
        assert_eq!(
            parsed.last_tool.as_ref().map(|t| t.tool_name.as_str()),
            Some("add_feature_primitive")
        );

        let _ = fs::remove_dir_all(&temp_dir);
    }

    #[test]
    fn test_p5_t38_live_material_info_phase5_fields_and_legacy_compat() {
        use mcp_cad_core::{FailureMode, Material};

        let renderer = OffscreenRenderer::shared().expect("renderer");
        let mut state = EngineState::with_renderer(renderer);

        let custom_ductile = Material::new(
            "inconel_718_custom",
            200.0,
            0.29,
            1035.0,
            8190.0,
            "Custom Inconel 718",
        )
        .with_nonlinear_properties(
            1375.0e6,
            3.45e9,
            0.19,
            52_000.0,
            0.17,
            FailureMode::Ductile,
        );
        custom_ductile.validate().expect("valid ductile alloy");

        let custom_brittle = Material::new(
            "sic_ceramic_custom",
            410.0,
            0.14,
            350.0,
            3100.0,
            "Silicon Carbide Ceramic",
        )
        .with_nonlinear_properties(
            380.0e6,
            0.0,
            0.0012,
            42.5,
            0.0,
            FailureMode::Brittle,
        );
        custom_brittle.validate().expect("valid brittle ceramic");

        let p1 = Part::new("part_ductile", "Turbine Blade", custom_ductile);
        let p2 = Part::new("part_brittle", "Ceramic Insert", custom_brittle);
        state.parts.insert(p1.id.clone(), p1);
        state.parts.insert(p2.id.clone(), p2);

        let snapshot = build_live_snapshot(&state, "stdio");
        let json_str = serde_json::to_string(&snapshot).expect("serialize snapshot");
        let parsed: LiveSceneSnapshot =
            serde_json::from_str(&json_str).expect("deserialize snapshot");

        assert_eq!(parsed.parts.len(), 2);

        // Parts are deterministically sorted by id: part_brittle, part_ductile
        let brittle_mat = &parsed.parts[0].material;
        assert_eq!(brittle_mat.name, "sic_ceramic_custom");
        assert_eq!(brittle_mat.failure_mode, "brittle");
        assert_eq!(brittle_mat.ultimate_strength_pa, Some(380.0e6));
        assert_eq!(brittle_mat.hardening_modulus_pa, Some(0.0));
        assert_eq!(brittle_mat.fracture_strain, Some(0.0012));
        assert_eq!(brittle_mat.fracture_energy_j_m2, Some(42.5));
        assert_eq!(brittle_mat.friction_coeff, Some(0.0));

        let ductile_mat = &parsed.parts[1].material;
        assert_eq!(ductile_mat.name, "inconel_718_custom");
        assert_eq!(ductile_mat.failure_mode, "ductile");
        assert_eq!(ductile_mat.ultimate_strength_pa, Some(1375.0e6));
        assert_eq!(ductile_mat.hardening_modulus_pa, Some(3.45e9));
        assert_eq!(ductile_mat.fracture_strain, Some(0.19));
        assert_eq!(ductile_mat.fracture_energy_j_m2, Some(52_000.0));
        assert_eq!(ductile_mat.friction_coeff, Some(0.17));

        // Backward compatibility: legacy 6-field LiveMaterialInfo JSON without Phase 5 fields
        let legacy_json = r#"{
            "name": "legacy_alloy",
            "youngs_modulus_gpa": 190.0,
            "poissons_ratio": 0.30,
            "yield_strength_mpa": 400.0,
            "density_kg_m3": 7900.0,
            "failure_mode": "ductile"
        }"#;
        let legacy: LiveMaterialInfo =
            serde_json::from_str(legacy_json).expect("legacy 6-field LiveMaterialInfo");
        assert_eq!(legacy.name, "legacy_alloy");
        assert_eq!(legacy.ultimate_strength_pa, None);
        assert_eq!(legacy.hardening_modulus_pa, None);
        assert_eq!(legacy.fracture_strain, None);
        assert_eq!(legacy.fracture_energy_j_m2, None);
        assert_eq!(legacy.friction_coeff, None);

        // Serializing a legacy struct omits None optional fields
        let reserialized = serde_json::to_string(&legacy).expect("reserialize legacy");
        assert!(!reserialized.contains("ultimate_strength_pa"));
        assert!(!reserialized.contains("hardening_modulus_pa"));
        assert!(!reserialized.contains("fracture_strain"));
        assert!(!reserialized.contains("fracture_energy_j_m2"));
        assert!(!reserialized.contains("friction_coeff"));
    }

    #[test]
    fn test_p5_t69_live_scene_joint_preserves_gear_axis_b_and_legacy_compat() {
        let renderer = OffscreenRenderer::shared().expect("renderer");
        let mut state = EngineState::with_renderer(renderer);

        let steel = state
            .materials
            .get("steel_carbon_aisi1045")
            .expect("steel")
            .clone();

        let mut gear_a = Part::new("gear_a", "Bevel Pinion", steel.clone());
        gear_a.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.02,
                height: 0.015,
                segments: 24,
                position: None,
                rotation_deg: None,
            },
            Some("Pinion Body".to_string()),
        );
        gear_a.rebuild().expect("rebuild gear_a");

        let mut gear_b = Part::new("gear_b", "Bevel Crown", steel);
        gear_b.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.04,
                height: 0.015,
                segments: 24,
                position: Some([0.05, 0.0, 0.0]),
                rotation_deg: Some([0.0, 90.0, 0.0]),
            },
            Some("Crown Body".to_string()),
        );
        gear_b.rebuild().expect("rebuild gear_b");

        state.physics_world.add_part(&gear_a, true).expect("add gear_a to physics");
        state.physics_world.add_part(&gear_b, true).expect("add gear_b to physics");
        state.parts.insert(gear_a.id.clone(), gear_a);
        state.parts.insert(gear_b.id.clone(), gear_b);

        state
            .physics_world
            .add_joint(
                "j_drive".to_string(),
                "world",
                "gear_a",
                CadJointType::Revolute {
                    anchor_a: [0.0, 0.0, 0.0],
                    anchor_b: [0.0, 0.0, 0.0],
                    axis: [0.0, 0.0, 1.0],
                    limits: None,
                },
                None,
            )
            .expect("add revolute joint");

        state
            .physics_world
            .add_joint(
                "j_bevel".to_string(),
                "gear_a",
                "gear_b",
                CadJointType::Gear {
                    ratio: 0.5,
                    axis_a: [0.0, 0.0, 1.0],
                    axis_b: [1.0, 0.0, 0.0],
                },
                None,
            )
            .expect("add bevel gear joint");

        let snapshot = build_live_snapshot(&state, "stdio");
        let json_str = serde_json::to_string(&snapshot).expect("serialize snapshot");
        let parsed: LiveSceneSnapshot =
            serde_json::from_str(&json_str).expect("deserialize snapshot");

        assert_eq!(parsed.joints.len(), 2);
        // Sorted deterministically by joint id: j_bevel, j_drive
        let bevel = &parsed.joints[0];
        assert_eq!(bevel.id, "j_bevel");
        assert_eq!(bevel.joint_type, "gear");
        assert_eq!(bevel.axis, Some([0.0, 0.0, 1.0]));
        assert_eq!(bevel.axis_b, Some([1.0, 0.0, 0.0]));
        assert_eq!(bevel.ratio, Some(0.5));

        let drive = &parsed.joints[1];
        assert_eq!(drive.id, "j_drive");
        assert_eq!(drive.joint_type, "revolute");
        assert_eq!(drive.axis, Some([0.0, 0.0, 1.0]));
        assert_eq!(drive.axis_b, None);
        let drive_json = serde_json::to_string(drive).expect("serialize revolute joint");
        assert!(!drive_json.contains("axis_b"));

        // Backward compatibility: legacy LiveSceneJoint JSON without axis_b deserializes cleanly
        let legacy_joint_json = r#"{
            "id": "j_legacy_gear",
            "part_a": "gear_a",
            "part_b": "gear_b",
            "joint_type": "gear",
            "axis": [0.0, 1.0, 0.0],
            "ratio": 0.25
        }"#;
        let legacy_joint: LiveSceneJoint =
            serde_json::from_str(legacy_joint_json).expect("deserialize legacy gear joint");
        assert_eq!(legacy_joint.axis, Some([0.0, 1.0, 0.0]));
        assert_eq!(legacy_joint.axis_b, None);
        let reserialized_legacy =
            serde_json::to_string(&legacy_joint).expect("reserialize legacy gear joint");
        assert!(!reserialized_legacy.contains("axis_b"));
    }

    #[test]
    fn test_p5_t120_live_sync_compact_boolean_and_sculpt_dag() {
        use mcp_cad_core::primitives::create_box;
        use mcp_cad_core::sculpt::{
            SculptBrushType, SculptDyntopoMode, SculptFalloffType, SculptStrokePoint,
        };

        let renderer = OffscreenRenderer::shared().expect("renderer");
        let mut state = EngineState::with_renderer(renderer);
        let steel = state
            .materials
            .get("steel_carbon_aisi1045")
            .expect("steel")
            .clone();

        let mut bool_part = Part::new("bool_box", "Boolean Box", steel.clone());
        bool_part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.08,
                height: 0.08,
                depth: 0.08,
                position: None,
                rotation_deg: None,
            },
            Some("Base Box".to_string()),
        );
        let tool_mesh = create_box(0.04, 0.04, 0.12);
        let expected_tool_tris = tool_mesh.indices.len();
        bool_part.dag.add_feature(
            FeatureOp::BooleanDifferenceMesh { tool_mesh },
            Some("Boolean Cut".to_string()),
        );
        bool_part.rebuild().expect("rebuild bool_part");
        state.parts.insert(bool_part.id.clone(), bool_part);

        let mut sculpt_part = Part::new("sculpt_clay", "Sculpt Clay", steel);
        sculpt_part.dag.add_feature(
            FeatureOp::AddSculptClaySphere {
                radius: 0.036,
                subdivisions: 2,
                position: None,
                rotation_deg: None,
            },
            Some("Clay Sphere".to_string()),
        );
        sculpt_part.dag.add_feature(
            FeatureOp::SubdivideMesh {
                iterations: 1,
                smooth_factor: 0.1,
            },
            Some("Subdivide".to_string()),
        );
        sculpt_part.dag.add_feature(
            FeatureOp::SculptStroke {
                brush: SculptBrushType::ClayBuildup,
                radius: 0.012,
                strength: 0.65,
                invert: false,
                falloff: SculptFalloffType::Smooth,
                symmetry_x: false,
                symmetry_y: false,
                symmetry_z: false,
                radial_count: 1,
                auto_subdivide: false,
                dyntopo_enabled: false,
                dyntopo_mode: SculptDyntopoMode::Relative,
                dyntopo_detail_ratio: 0.22,
                dyntopo_constant_detail_m: 0.0018,
                dyntopo_split_factor: 1.48,
                dyntopo_collapse_factor: 0.48,
                points: vec![SculptStrokePoint {
                    position: [0.0, 0.036, 0.0],
                    normal: [0.0, 1.0, 0.0],
                    delta: Some([0.0, 0.003, 0.0]),
                }],
                masks: Vec::new(),
            },
            Some("Clay Stroke".to_string()),
        );
        sculpt_part.rebuild().expect("rebuild sculpt_part");
        state.parts.insert(sculpt_part.id.clone(), sculpt_part);

        let snapshot = build_live_snapshot(&state, "stdio");
        assert_eq!(snapshot.parts.len(), 2);

        // Sorted deterministically by id: bool_box, sculpt_clay
        let bool_dag = &snapshot.parts[0].dag;
        assert_eq!(bool_dag.len(), 2);
        assert_eq!(bool_dag[0].op_type, "box");
        assert_eq!(bool_dag[1].op_type, "boolean_difference");
        assert_eq!(bool_dag[1].params["tool_triangles"], expected_tool_tris);
        assert!(bool_dag[1].params.get("tool_mesh").is_none());

        let sculpt_dag = &snapshot.parts[1].dag;
        assert_eq!(sculpt_dag.len(), 3);
        assert_eq!(sculpt_dag[0].op_type, "sculpt_clay_sphere");
        assert_eq!(sculpt_dag[1].op_type, "subdivide_mesh");
        assert_eq!(sculpt_dag[2].op_type, "sculpt_stroke");
        assert_eq!(sculpt_dag[2].params["points_count"], 1);
        assert!(sculpt_dag[2].params.get("points").is_none());
    }

    #[test]
    fn test_live_sync_publishes_fea_surface_field_json_after_fea_analysis() {
        let temp_root =
            std::env::temp_dir().join(format!("mcp_cad_live_fea_test_{}", uuid::Uuid::new_v4()));
        let dirs = vec![temp_root.clone()];

        let mut state = EngineState::new().expect("EngineState init");
        crate::tools::cad::create_part(
            &json!({
                "part_id": "beam_live_fea",
                "name": "BeamLiveFea",
                "material": "steel_structural_aisi1020"
            }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::add_feature_primitive(
            &json!({
                "part_id": "beam_live_fea",
                "primitive_type": "box",
                "width": 100.0,
                "height": 20.0,
                "depth": 20.0
            }),
            &mut state,
        )
        .unwrap();

        let fea_args = json!({
            "part_id": "beam_live_fea",
            "fixed_faces": ["min_x"],
            "applied_forces": [{"face_id": "max_x", "force_vector": [0.0, -500.0, 0.0]}],
            "mesh_density": "coarse"
        });
        crate::tools::fea::run_fea_analysis(&fea_args, &mut state)
            .expect("FEA must succeed");

        publish_live_snapshot_to_dirs(
            &mut state,
            "run_fea_analysis",
            &fea_args,
            false,
            12.0,
            "stdio",
            &dirs,
        );

        let manifest_raw = std::fs::read_to_string(temp_root.join("scene.json")).unwrap();
        let manifest: LiveSceneSnapshot = serde_json::from_str(&manifest_raw).unwrap();
        assert_eq!(manifest.parts.len(), 1);
        assert_eq!(
            manifest.parts[0].fea_file.as_deref(),
            Some("parts/beam_live_fea.fea.json")
        );
        assert!(manifest.parts[0].fea.is_some());

        let fea_path = temp_root.join("parts").join("beam_live_fea.fea.json");
        assert!(fea_path.exists(), "FEA field JSON must be written to live sync dir");
        let fea_json: Value =
            serde_json::from_str(&std::fs::read_to_string(&fea_path).unwrap()).unwrap();
        let pos_len = fea_json["positions"].as_array().unwrap().len();
        let stress_len = fea_json["vertex_stress_mpa"].as_array().unwrap().len();
        let disp_len = fea_json["vertex_displacements_m"].as_array().unwrap().len();
        assert!(pos_len > 0);
        assert_eq!(pos_len, stress_len * 3);
        assert_eq!(pos_len, disp_len);
        assert!(fea_json["indices"].as_array().unwrap().len() >= 12);

        let _ = std::fs::remove_dir_all(&temp_root);
    }

    #[test]
    fn test_serialize_live_dag_node_curve_tube_cap_style_and_primitive_boolean() {
        let tube_node = FeatureNode::new(
            "Flat Tube",
            FeatureOp::AddCurveTube {
                points: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.05]],
                radii: vec![],
                radius: 0.005,
                radius_end: None,
                profile_flatten: 1.0,
                segments: 16,
                cap_style: mcp_cad_core::CurveTubeCapStyle::Flat,
                position: None,
                rotation_deg: None,
            },
        );
        let tube_live = serialize_live_dag_node(&tube_node);
        assert_eq!(tube_live.op_type, "curve_tube");
        assert_eq!(tube_live.params["cap_style"], "flat");

        let bool_node = FeatureNode::new(
            "Box Cut",
            FeatureOp::PrimitiveBoolean {
                inner: Box::new(FeatureOp::AddBox {
                    width: 0.02,
                    height: 0.02,
                    depth: 0.02,
                    position: None,
                    rotation_deg: None,
                }),
                operation: mcp_cad_core::SketchBooleanOp::Cut,
            },
        );
        let bool_live = serialize_live_dag_node(&bool_node);
        assert_eq!(bool_live.op_type, "box");
        assert_eq!(bool_live.params["operation"], "cut");
        assert_eq!(bool_live.params["width"], 0.02);
    }

    #[test]
    fn test_live_sync_rewrites_stl_when_part_recreated_with_same_revision_and_tri_count() {
        let temp_root = std::env::temp_dir().join(format!(
            "mcp_cad_live_stale_stl_test_{}",
            uuid::Uuid::new_v4()
        ));
        let dirs = vec![temp_root.clone()];

        let mut state = EngineState::new().expect("EngineState init");

        // Helper to read max X from exported binary STL
        let stl_max_x = |path: &Path| -> f32 {
            let bytes = fs::read(path).expect("read stl");
            assert!(bytes.len() >= 84);
            let ntri = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
            let mut max_x = f32::NEG_INFINITY;
            for i in 0..ntri {
                let off = 84 + i * 50;
                for v in 0..3 {
                    let voff = off + 12 + v * 12;
                    let x = f32::from_le_bytes(bytes[voff..voff + 4].try_into().unwrap());
                    if x > max_x {
                        max_x = x;
                    }
                }
            }
            max_x
        };

        // 1. Create initial box at x = 90mm (width 39mm -> max_x = 109.5mm), rev = 1, 12 tris
        crate::tools::cad::create_part(
            &json!({ "part_id": "servo_box", "name": "Servo", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::add_feature_primitive(
            &json!({
                "part_id": "servo_box",
                "primitive_type": "box",
                "width": 39.0,
                "height": 19.0,
                "depth": 20.0,
                "position": [90.0, 8.5, 260.0]
            }),
            &mut state,
        )
        .unwrap();

        publish_live_snapshot_to_dirs(
            &mut state,
            "batch_cad_operations",
            &json!({}),
            false,
            1.0,
            "stdio",
            &dirs,
        );

        let stl_path = temp_root.join("parts").join("servo_box.stl");
        let manifest_1: LiveSceneSnapshot =
            serde_json::from_str(&fs::read_to_string(temp_root.join("scene.json")).unwrap())
                .unwrap();
        let hash_1 = manifest_1.parts[0]
            .mesh_hash
            .clone()
            .expect("mesh_hash must be present");
        assert!(
            (stl_max_x(&stl_path) - 0.1095).abs() < 1e-4,
            "initial STL max_x expected ~0.1095, got {}",
            stl_max_x(&stl_path)
        );

        // 2. Delete and recreate the part in one batch at x = 79mm (same rev=1, same 12 tris!)
        crate::tools::cad::delete_part(&json!({ "part_id": "servo_box" }), &mut state).unwrap();
        crate::tools::cad::create_part(
            &json!({ "part_id": "servo_box", "name": "Servo", "material": "aluminum_6061_t6" }),
            &mut state,
        )
        .unwrap();
        crate::tools::cad::add_feature_primitive(
            &json!({
                "part_id": "servo_box",
                "primitive_type": "box",
                "width": 39.0,
                "height": 19.0,
                "depth": 20.0,
                "position": [79.0, 8.5, 260.0]
            }),
            &mut state,
        )
        .unwrap();

        assert_eq!(state.parts["servo_box"].revision, 1);
        assert_eq!(state.parts["servo_box"].mesh.indices.len(), 12);

        publish_live_snapshot_to_dirs(
            &mut state,
            "batch_cad_operations",
            &json!({}),
            false,
            1.0,
            "stdio",
            &dirs,
        );

        let manifest_2: LiveSceneSnapshot =
            serde_json::from_str(&fs::read_to_string(temp_root.join("scene.json")).unwrap())
                .unwrap();
        let hash_2 = manifest_2.parts[0]
            .mesh_hash
            .clone()
            .expect("mesh_hash must be present");
        assert_ne!(hash_1, hash_2, "mesh_hash must change when geometry moves");
        assert!(
            (stl_max_x(&stl_path) - 0.0985).abs() < 1e-4,
            "recreated STL max_x must update to ~0.0985, got {}",
            stl_max_x(&stl_path)
        );

        // 3. Even without calling delete_part (direct in-place replacement with same rev=1, 12 tris),
        //    mesh_hash mismatch must still force STL rewrite on disk!
        let mat = state.parts["servo_box"].material.clone();
        let mut replacement = Part::new("servo_box", "Servo", mat);
        replacement.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.039,
                height: 0.019,
                depth: 0.02,
                position: Some([0.05, 0.0085, 0.26]),
                rotation_deg: None,
            },
            Some("Box".to_string()),
        );
        replacement.rebuild().unwrap();
        assert_eq!(replacement.revision, 1);
        assert_eq!(replacement.mesh.indices.len(), 12);
        state.parts.insert("servo_box".to_string(), replacement);

        publish_live_snapshot_to_dirs(
            &mut state,
            "batch_cad_operations",
            &json!({}),
            false,
            1.0,
            "stdio",
            &dirs,
        );

        assert!(
            (stl_max_x(&stl_path) - 0.0695).abs() < 1e-4,
            "in-place replaced STL max_x must update to ~0.0695, got {}",
            stl_max_x(&stl_path)
        );

        let _ = fs::remove_dir_all(&temp_root);
    }
}
