//! Project file persistence (`save_project` and `load_project`) with schema versioning.
//!
//! Encapsulates full assembly serialization including parametric DAG histories,
//! user-defined materials, kinematic joints with motor actuations, and active unit settings.
//! Boundary surface meshes are re-evaluated from the DAG on load to keep files compact.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use mcp_cad_core::dag::FeatureTree;
use mcp_cad_core::material::{Material, MaterialRegistry};
use mcp_cad_core::part::Part;
use mcp_cad_core::sketch::{DatumAxis, DatumPlane};
use mcp_cad_core::topology::TriangleMesh;
use mcp_cad_fea::result::FeaReport;
use mcp_cad_fea::tetra_mesh::TetrahedralMesh;
use mcp_cad_physics::joint::{CadJointType, MotorConfig};
use mcp_cad_physics::simulator::{CadJointRecord, PhysicsWorld};
use mcp_cad_physics::telemetry::SimulationSummary;

use crate::error::ServerError;
use crate::state::{EngineState, FeaCache, LengthUnit};
use crate::tools::coupled_sim::BakedSimulationRecord;

/// Canonical schema version supported by this server.
pub const PROJECT_SCHEMA_VERSION: &str = "1.0.0";
/// Filename used for automatic session state persistence inside live-sync directories.
pub const SESSION_FILE_NAME: &str = "project_session.json";
/// Sidecar filename storing cached coupled HHT-α simulations for session resume.
pub const SESSION_COUPLED_FILE_NAME: &str = "project_session_coupled.json";

fn default_project_name() -> String {
    "MCP-CAD Project".to_string()
}

fn default_length_unit() -> String {
    "mm".to_string()
}

/// Flexible material representation supporting either a full Material object or a preset/registry name.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum PartMaterialRef {
    /// Fully specified material with mechanical and physical properties.
    Full(Material),
    /// Identifier or preset name from the material registry.
    Name(String),
}

/// Serialized representation of a CAD part in a saved project file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectPart {
    /// Unique part identifier.
    pub id: String,
    /// Human-readable label for the part.
    pub name: String,
    /// Material properties or registry identifier.
    pub material: PartMaterialRef,
    /// Parametric DAG history.
    pub dag: FeatureTree,
    /// Explicit mesh only retained for non-parametric imported geometries (e.g. raw STL).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh: Option<TriangleMesh>,
    /// Whether the part is fixed in 3D space during physics simulations.
    #[serde(default)]
    pub is_fixed: bool,
    /// Optional per-part visual color override (`#RRGGBB` or `#RRGGBBAA`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    /// Optional physics collider strategy override (`"auto"`, `"trimesh"`, `"convex_hull"`, etc.).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub collider_type: Option<String>,
    /// Monotonically increasing geometry/DAG revision counter.
    #[serde(default)]
    pub revision: u64,
    /// Named 3D datum planes stored on the part (`CAD-02`).
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub datum_planes: std::collections::BTreeMap<String, DatumPlane>,
    /// Named 3D datum axes stored on the part (`CAD-02`).
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub datum_axes: std::collections::BTreeMap<String, DatumAxis>,
}

fn default_joint_enabled() -> bool {
    true
}

/// Serialized representation of a kinematic/dynamic joint in a saved project file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SavedJoint {
    /// Unique joint identifier.
    pub id: String,
    /// First connected part identifier (or "ground" / "world").
    pub part_a: String,
    /// Second connected part identifier (or "ground" / "world").
    pub part_b: String,
    /// Joint type and geometric anchors.
    pub joint_type: CadJointType,
    /// Optional motor actuation configuration.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor: Option<MotorConfig>,
    /// Whether this joint constraint is enabled (defaults to `true` for older files).
    #[serde(default = "default_joint_enabled")]
    pub enabled: bool,
    /// Whether rigid-body collision contacts between `part_a` and `part_b` are enabled.
    #[serde(default)]
    pub contacts_enabled: bool,
    /// Optional contact exclusion radius around the joint world anchor in SI meters.
    #[serde(default)]
    pub contact_exclusion_radius_m: f64,
}

impl From<&CadJointRecord> for SavedJoint {
    fn from(r: &CadJointRecord) -> Self {
        Self {
            id: r.id.clone(),
            part_a: r.part_a.clone(),
            part_b: r.part_b.clone(),
            joint_type: r.joint_type.clone(),
            motor: r.motor,
            enabled: r.enabled,
            contacts_enabled: r.contacts_enabled,
            contact_exclusion_radius_m: r.contact_exclusion_radius_m,
        }
    }
}

/// Serialized named FEA load case entry `(part_id, case_name) -> (FeaReport, revision)`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SavedFeaCaseReport {
    pub part_id: String,
    pub case_name: String,
    pub report: FeaReport,
    #[serde(default)]
    pub revision: u64,
}

/// Serialized FEA results cache (`FeaCache`) stored inside a project or session file.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SavedFeaState {
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub reports: HashMap<String, FeaReport>,
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub revisions: HashMap<String, u64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub case_reports: Vec<SavedFeaCaseReport>,
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub meshes: HashMap<String, TetrahedralMesh>,
}

/// Serialized coupled HHT-α dynamic simulations cached on the server.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SavedCoupledSimulations {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latest_simulation_id: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub simulations: Vec<BakedSimulationRecord>,
}

/// Complete serialized document schema for a CAD project file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProjectFile {
    /// JSON Schema identifier.
    #[serde(rename = "$schema", default, skip_serializing_if = "Option::is_none")]
    pub schema: Option<String>,
    /// Schema version for format stability and migration checks.
    pub schema_version: String,
    /// Human-readable project title or description.
    #[serde(default = "default_project_name")]
    pub project: String,
    /// Unix timestamp in milliseconds when this snapshot was saved.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub saved_at_ms: Option<u64>,
    /// Active linear length unit ("mm" or "m").
    #[serde(default = "default_length_unit")]
    pub length_unit: String,
    /// Full unit metadata dictionary.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub units: Option<Value>,
    /// Gravity vector in m/s^2 for rigid-body physics.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gravity_m_s2: Option<[f64; 3]>,
    /// Custom materials defined in this session beyond standard built-in presets.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<Material>,
    /// CAD parts comprising the assembly.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<ProjectPart>,
    /// Kinematic and dynamic joints connecting parts in the assembly.
    #[serde(default, alias = "kinematic_joints", skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<SavedJoint>,
    /// Engineering requirements and auto-check configuration.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub requirements: Option<crate::tools::requirements::RequirementsState>,
    /// Cached static/simulation FEA reports and tetrahedral meshes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fea: Option<SavedFeaState>,
    /// Most recent multi-body physics simulation telemetry summary.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_simulation: Option<SimulationSummary>,
    /// Cached coupled dynamic HHT-α simulation frames and topologies.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coupled_simulations: Option<SavedCoupledSimulations>,
    /// Optional Web Studio workspace UI state (workbench, render mode, camera, selection).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workspace_meta: Option<Value>,
}

/// Summary returned after applying a [`ProjectFile`] to [`EngineState`].
#[derive(Debug, Clone)]
pub struct AppliedProjectInfo {
    pub project: String,
    pub schema_version: String,
    pub saved_at_ms: Option<u64>,
    pub fea_reports_count: usize,
    pub has_physics_simulation: bool,
    pub coupled_simulations_count: usize,
    pub workspace_meta: Option<Value>,
    pub parts_summary: Vec<Value>,
    pub joints_summary: Vec<Value>,
}

fn capture_saved_fea(fea: &FeaCache) -> Option<SavedFeaState> {
    if fea.reports.is_empty()
        && fea.revisions.is_empty()
        && fea.case_reports.is_empty()
        && fea.meshes.is_empty()
    {
        return None;
    }
    let mut case_reports: Vec<SavedFeaCaseReport> = fea
        .case_reports
        .iter()
        .map(|((part_id, case_name), (report, revision))| SavedFeaCaseReport {
            part_id: part_id.clone(),
            case_name: case_name.clone(),
            report: report.clone(),
            revision: *revision,
        })
        .collect();
    case_reports.sort_by(|a, b| (&a.part_id, &a.case_name).cmp(&(&b.part_id, &b.case_name)));

    Some(SavedFeaState {
        reports: fea.reports.clone(),
        revisions: fea.revisions.clone(),
        case_reports,
        meshes: fea.meshes.clone(),
    })
}

fn restore_fea_cache(saved: Option<SavedFeaState>) -> FeaCache {
    let Some(s) = saved else {
        return FeaCache::default();
    };
    let mut case_reports = HashMap::new();
    for entry in s.case_reports {
        case_reports.insert(
            (entry.part_id, entry.case_name),
            (entry.report, entry.revision),
        );
    }
    FeaCache {
        reports: s.reports,
        revisions: s.revisions,
        case_reports,
        meshes: s.meshes,
    }
}

/// Builds a serializable [`ProjectFile`] snapshot from the current [`EngineState`].
pub fn build_project_file(
    state: &EngineState,
    project_name: &str,
    include_simulation_data: bool,
    include_coupled_simulations: bool,
    workspace_meta: Option<Value>,
) -> ProjectFile {
    let default_reg = MaterialRegistry::new();
    let mut custom_materials: Vec<Material> = state
        .materials
        .list()
        .into_iter()
        .filter(|m| default_reg.get(&m.name) != Some(m))
        .cloned()
        .collect();
    custom_materials.sort_by(|a, b| a.name.cmp(&b.name));

    let mut sorted_parts: Vec<&Part> = state.parts.values().collect();
    sorted_parts.sort_by(|a, b| a.id.cmp(&b.id));

    let project_parts: Vec<ProjectPart> = sorted_parts
        .into_iter()
        .map(|p| {
            let mesh = if p.dag.nodes.is_empty() && !p.mesh.vertices.is_empty() {
                Some(p.mesh.clone())
            } else {
                None
            };
            ProjectPart {
                id: p.id.clone(),
                name: p.name.clone(),
                material: PartMaterialRef::Full(p.material.clone()),
                dag: p.dag.clone(),
                mesh,
                is_fixed: p.is_fixed,
                color: p.color.clone(),
                collider_type: p.collider_type.clone(),
                revision: p.revision,
                datum_planes: p.datum_planes.clone(),
                datum_axes: p.datum_axes.clone(),
            }
        })
        .collect();

    let mut sorted_joints: Vec<&CadJointRecord> = state.physics_world.joints().values().collect();
    sorted_joints.sort_by(|a, b| a.id.cmp(&b.id));
    let saved_joints: Vec<SavedJoint> = sorted_joints.into_iter().map(SavedJoint::from).collect();

    let requirements = if state.requirements.is_empty() {
        None
    } else {
        Some(state.requirements.clone())
    };

    let fea = if include_simulation_data {
        capture_saved_fea(&state.fea)
    } else {
        None
    };

    let last_simulation = if include_simulation_data {
        state.last_simulation.clone()
    } else {
        None
    };

    let coupled_simulations = if include_simulation_data && include_coupled_simulations {
        let (simulations, latest_simulation_id) =
            state.coupled_sim.read().export_cached_simulations();
        if simulations.is_empty() {
            None
        } else {
            Some(SavedCoupledSimulations {
                latest_simulation_id,
                simulations,
            })
        }
    } else {
        None
    };

    ProjectFile {
        schema: Some("https://json-schema.org/draft/2020-12/schema".to_string()),
        schema_version: PROJECT_SCHEMA_VERSION.to_string(),
        project: project_name.to_string(),
        saved_at_ms: Some(crate::live_sync::now_unix_ms()),
        length_unit: state.length_unit.as_str().to_string(),
        units: Some(state.length_unit.units_metadata()),
        gravity_m_s2: Some(state.physics_world.gravity()),
        materials: custom_materials,
        parts: project_parts,
        joints: saved_joints,
        requirements,
        fea,
        last_simulation,
        coupled_simulations,
        workspace_meta,
    }
}

/// 30. `save_project`: Persists active assembly state to a versioned JSON file on disk.
pub fn save_project(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let path_str = args
        .get("path")
        .or_else(|| args.get("filepath"))
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'path'".to_string()))?;

    if path_str.trim().is_empty() {
        return Err(ServerError::InvalidArgument("Project path cannot be empty".to_string()));
    }

    let project_name = args
        .get("project_name")
        .or_else(|| args.get("project"))
        .and_then(|v| v.as_str())
        .unwrap_or("MCP-CAD Project")
        .to_string();

    let include_simulation_data =
        parse_opt_bool_strict(args, "include_simulation_data")?.unwrap_or(true);
    let workspace_meta = args.get("workspace_meta").cloned().filter(|v| !v.is_null());

    let project_file = build_project_file(
        state,
        &project_name,
        include_simulation_data,
        include_simulation_data,
        workspace_meta,
    );

    let json_str = serde_json::to_string_pretty(&project_file)?;

    let resolved_path = crate::path_safety::resolve_workspace_path(path_str, "path")?;
    let target_path = resolved_path.as_path();
    if let Some(parent) = target_path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }

    std::fs::write(target_path, &json_str)?;

    let fea_reports_count = project_file
        .fea
        .as_ref()
        .map(|f| f.reports.len())
        .unwrap_or(0);
    let coupled_simulations_count = project_file
        .coupled_simulations
        .as_ref()
        .map(|c| c.simulations.len())
        .unwrap_or(0);

    Ok(json!({
        "status": "saved",
        "path": path_str,
        "schema_version": PROJECT_SCHEMA_VERSION,
        "project": project_file.project,
        "saved_at_ms": project_file.saved_at_ms,
        "parts_count": project_file.parts.len(),
        "joints_count": project_file.joints.len(),
        "materials_count": project_file.materials.len(),
        "fea_reports_count": fea_reports_count,
        "has_physics_simulation": project_file.last_simulation.is_some(),
        "coupled_simulations_count": coupled_simulations_count,
        "file_size_bytes": json_str.len(),
        "length_unit": state.length_unit.as_str(),
        "units": state.length_unit.units_metadata(),
    }))
}

/// 31. `load_project`: Atomically replaces session state from a versioned JSON project file.
pub fn load_project(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let path_str = args
        .get("path")
        .or_else(|| args.get("filepath"))
        .and_then(|v| v.as_str())
        .ok_or_else(|| ServerError::InvalidArgument("Missing required argument 'path'".to_string()))?;

    if path_str.trim().is_empty() {
        return Err(ServerError::InvalidArgument("Project path cannot be empty".to_string()));
    }

    let resolved_path = crate::path_safety::resolve_workspace_path(path_str, "path")?;
    let target_path = resolved_path.as_path();
    let content = std::fs::read_to_string(target_path)?;
    let project_file: ProjectFile = serde_json::from_str(&content)?;
    let info = apply_project_file(project_file, state)?;

    Ok(json!({
        "status": "loaded",
        "path": path_str,
        "schema_version": info.schema_version,
        "project": info.project,
        "saved_at_ms": info.saved_at_ms,
        "parts_count": state.parts.len(),
        "joints_count": state.physics_world.joints().len(),
        "materials_count": state.materials.len(),
        "fea_reports_count": info.fea_reports_count,
        "has_physics_simulation": info.has_physics_simulation,
        "coupled_simulations_count": info.coupled_simulations_count,
        "length_unit": state.length_unit.as_str(),
        "units": state.length_unit.units_metadata(),
        "parts": info.parts_summary,
        "joints": info.joints_summary,
    }))
}

/// Validates and atomically applies a parsed [`ProjectFile`] to [`EngineState`],
/// rebuilding procedural DAG meshes, physics joints, FEA cache, and coupled simulations.
pub fn apply_project_file(
    project_file: ProjectFile,
    state: &mut EngineState,
) -> Result<AppliedProjectInfo, ServerError> {
    // Validate schema version
    if project_file.schema_version != PROJECT_SCHEMA_VERSION && project_file.schema_version != "1.1.0" {
        return Err(ServerError::InvalidArgument(format!(
            "Unsupported project schema_version '{}'. Current supported version is '{}'.",
            project_file.schema_version, PROJECT_SCHEMA_VERSION
        )));
    }

    let new_unit = LengthUnit::parse(&project_file.length_unit)?;

    // Transactional candidate stage: any failure before state mutation aborts without altering session
    let mut new_materials = MaterialRegistry::new();
    for mat in project_file.materials {
        new_materials.register(mat);
    }

    let mut new_parts = HashMap::new();
    for p_proj in project_file.parts {
        let p_id = p_proj.id.clone();
        if p_id.eq_ignore_ascii_case("ground") || p_id.eq_ignore_ascii_case("world") {
            return Err(ServerError::InvalidArgument(format!(
                "Part id '{p_id}' is reserved ('ground' and 'world' are reserved static physics anchors)"
            )));
        }
        let saved_revision = p_proj.revision;
        let material = match p_proj.material {
            PartMaterialRef::Full(m) => m,
            PartMaterialRef::Name(ref name) => new_materials.get(name).cloned().ok_or_else(|| {
                ServerError::InvalidArgument(format!(
                    "Part '{}' references material '{}' which was not found in registry",
                    p_id, name
                ))
            })?,
        };

        let mut part = Part {
            id: p_id.clone(),
            name: p_proj.name,
            material,
            dag: p_proj.dag,
            mesh: p_proj.mesh.unwrap_or_else(TriangleMesh::empty),
            cached_mesh: None,
            cached_settings: None,
            tessellation_cache: Default::default(),
            is_fixed: p_proj.is_fixed,
            color: p_proj.color,
            collider_type: p_proj.collider_type,
            revision: saved_revision,
            datum_planes: p_proj.datum_planes,
            datum_axes: p_proj.datum_axes,
        };

        if !part.dag.nodes.is_empty() {
            part.rebuild().map_err(ServerError::Cad)?;
            if saved_revision > 0 {
                part.revision = saved_revision;
            }
        } else if !part.mesh.vertices.is_empty() {
            part.ensure_imported_mesh_in_dag();
            if saved_revision > 0 {
                part.revision = saved_revision;
            }
        }

        new_parts.insert(p_id, part);
    }

    let mut new_physics_world = match project_file.gravity_m_s2 {
        Some(g) if g.iter().all(|v| v.is_finite()) => PhysicsWorld::with_gravity(g),
        _ => PhysicsWorld::new(),
    };
    for part in new_parts.values() {
        if !part.mesh.vertices.is_empty() {
            new_physics_world
                .add_part(part, !part.is_fixed)
                .map_err(ServerError::Physics)?;
        }
    }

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
    for joint in project_file.joints {
        let part_a = norm_part_id(&joint.part_a);
        let part_b = norm_part_id(&joint.part_b);

        if !is_world_or_ground(&part_a) && !new_parts.contains_key(&part_a) {
            return Err(ServerError::InvalidArgument(format!(
                "Joint '{}' references non-existent part_a '{}'",
                joint.id, joint.part_a
            )));
        }
        if !is_world_or_ground(&part_b) && !new_parts.contains_key(&part_b) {
            return Err(ServerError::InvalidArgument(format!(
                "Joint '{}' references non-existent part_b '{}'",
                joint.id, joint.part_b
            )));
        }

        let joint_id = joint.id;
        let joint_enabled = joint.enabled;
        let joint_contacts_enabled = joint.contacts_enabled;
        let joint_excl_radius_m = joint.contact_exclusion_radius_m;
        new_physics_world
            .add_joint(
                joint_id.clone(),
                &part_a,
                &part_b,
                joint.joint_type,
                joint.motor,
            )
            .map_err(ServerError::Physics)?;
        if !joint_enabled {
            new_physics_world
                .set_joint_enabled(&joint_id, false)
                .map_err(ServerError::Physics)?;
        }
        if joint_contacts_enabled {
            new_physics_world
                .set_joint_contacts_enabled(&joint_id, true)
                .map_err(ServerError::Physics)?;
        }
        if joint_excl_radius_m > 0.0 && joint_excl_radius_m.is_finite() {
            new_physics_world
                .set_joint_contact_exclusion_radius(&joint_id, joint_excl_radius_m)
                .map_err(ServerError::Physics)?;
        }
    }

    let restored_fea = restore_fea_cache(project_file.fea);
    let fea_reports_count = restored_fea.reports.len();
    let has_physics_simulation = project_file.last_simulation.is_some();

    // All validation and geometry rebuilds succeeded: perform atomic state swap
    state.length_unit = new_unit;
    state.materials = new_materials;
    state.parts = new_parts;
    state.physics_world = new_physics_world;
    state.fea = restored_fea;
    state.last_simulation = project_file.last_simulation;
    state.requirements = project_file.requirements.unwrap_or_default();

    state.live_sync.exported_part_revisions.clear();
    state.live_sync.exported_fea_signatures.clear();
    state.live_sync.exported_coupled_sim_id = None;
    state.live_sync.exported_session_coupled_sim_id = None;

    let coupled_simulations_count = match project_file.coupled_simulations {
        Some(saved_coupled) if !saved_coupled.simulations.is_empty() => {
            let count = saved_coupled.simulations.len();
            let mut sim_guard = state.coupled_sim.write();
            sim_guard.restore_cached_simulations(
                saved_coupled.simulations,
                saved_coupled.latest_simulation_id,
            );
            count
        }
        _ => {
            let mut sim_guard = state.coupled_sim.write();
            sim_guard.restore_cached_simulations(Vec::new(), None);
            drop(sim_guard);
            crate::live_sync::clear_live_coupled_sim_files();
            0
        }
    };

    if let Some(first_mesh) = state.parts.values().find(|p| !p.mesh.vertices.is_empty()).map(|p| &p.mesh) {
        state.send_gui_mesh(first_mesh);
    } else {
        state.send_gui_mesh(&TriangleMesh::empty());
    }

    let u_str = state.length_unit.as_str();
    let k_from_m = state.length_unit.from_meters_factor();
    let mut parts_summary = Vec::new();
    let mut sorted_loaded_parts: Vec<&Part> = state.parts.values().collect();
    sorted_loaded_parts.sort_by(|a, b| a.id.cmp(&b.id));

    for p in sorted_loaded_parts {
        let vol_m3 = p.volume();
        let vol_display = vol_m3 * k_from_m.powi(3);
        let mass_kg = vol_m3 * p.material.density_kg_m3;
        parts_summary.push(json!({
            "part_id": p.id,
            "name": p.name,
            "revision": p.revision,
            "material": p.material.name,
            "volume": vol_display,
            "volume_m3": vol_m3,
            "mass_kg": mass_kg,
            "triangles_count": p.mesh.indices.len(),
            "is_fixed": p.is_fixed,
        }));
    }

    let mut joints_summary = Vec::new();
    let mut sorted_loaded_joints: Vec<&CadJointRecord> = state.physics_world.joints().values().collect();
    sorted_loaded_joints.sort_by(|a, b| a.id.cmp(&b.id));

    for j in sorted_loaded_joints {
        let (type_name, anchor_a_opt, anchor_b_opt, axis_opt, axis_a_opt, axis_b_opt, limits_opt, limits_unit_opt, ratio_opt) =
            match &j.joint_type {
                CadJointType::Revolute {
                    anchor_a,
                    anchor_b,
                    axis,
                    limits,
                } => (
                    "revolute",
                    Some([
                        anchor_a[0] * k_from_m,
                        anchor_a[1] * k_from_m,
                        anchor_a[2] * k_from_m,
                    ]),
                    Some([
                        anchor_b[0] * k_from_m,
                        anchor_b[1] * k_from_m,
                        anchor_b[2] * k_from_m,
                    ]),
                    Some(*axis),
                    None,
                    None,
                    limits.map(|[min_rad, max_rad]| [min_rad.to_degrees(), max_rad.to_degrees()]),
                    limits.map(|_| "deg"),
                    None,
                ),
                CadJointType::Prismatic {
                    anchor_a,
                    anchor_b,
                    axis,
                    limits,
                } => (
                    "prismatic",
                    Some([
                        anchor_a[0] * k_from_m,
                        anchor_a[1] * k_from_m,
                        anchor_a[2] * k_from_m,
                    ]),
                    Some([
                        anchor_b[0] * k_from_m,
                        anchor_b[1] * k_from_m,
                        anchor_b[2] * k_from_m,
                    ]),
                    Some(*axis),
                    None,
                    None,
                    limits.map(|[min_m, max_m]| [min_m * k_from_m, max_m * k_from_m]),
                    limits.map(|_| u_str),
                    None,
                ),
                CadJointType::Spherical { anchor_a, anchor_b } => (
                    "spherical",
                    Some([
                        anchor_a[0] * k_from_m,
                        anchor_a[1] * k_from_m,
                        anchor_a[2] * k_from_m,
                    ]),
                    Some([
                        anchor_b[0] * k_from_m,
                        anchor_b[1] * k_from_m,
                        anchor_b[2] * k_from_m,
                    ]),
                    None,
                    None,
                    None,
                    None,
                    None,
                    None,
                ),
                CadJointType::Fixed { anchor_a, anchor_b } => (
                    "fixed",
                    Some([
                        anchor_a[0] * k_from_m,
                        anchor_a[1] * k_from_m,
                        anchor_a[2] * k_from_m,
                    ]),
                    Some([
                        anchor_b[0] * k_from_m,
                        anchor_b[1] * k_from_m,
                        anchor_b[2] * k_from_m,
                    ]),
                    None,
                    None,
                    None,
                    None,
                    None,
                    None,
                ),
                CadJointType::Gear {
                    ratio,
                    axis_a,
                    axis_b,
                } => (
                    "gear",
                    None,
                    None,
                    Some(*axis_a),
                    Some(*axis_a),
                    Some(*axis_b),
                    None,
                    None,
                    Some(*ratio),
                ),
            };
        let motor_json = j.motor.map(|m| {
            json!({
                "target_velocity": m.target_velocity,
                "max_force": m.max_force,
            })
        });
        let mut joint_obj = json!({
            "joint_id": j.id,
            "part_a": j.part_a,
            "part_b": j.part_b,
            "joint_type": type_name,
            "anchor_a": anchor_a_opt,
            "anchor_b": anchor_b_opt,
            "axis": axis_opt,
            "limits": limits_opt,
            "limits_unit": limits_unit_opt,
            "ratio": ratio_opt,
            "enabled": j.enabled,
            "contacts_enabled": j.contacts_enabled,
            "contact_exclusion_radius": j.contact_exclusion_radius_m * k_from_m,
            "has_motor": j.motor.is_some(),
            "motor": motor_json,
        });
        if let (Some(aa), Some(ab)) = (axis_a_opt, axis_b_opt) {
            if let Some(map) = joint_obj.as_object_mut() {
                map.insert("axis_a".to_string(), json!(aa));
                map.insert("axis_b".to_string(), json!(ab));
            }
        }
        joints_summary.push(joint_obj);
    }

    Ok(AppliedProjectInfo {
        project: project_file.project,
        schema_version: project_file.schema_version,
        saved_at_ms: project_file.saved_at_ms,
        fea_reports_count,
        has_physics_simulation,
        coupled_simulations_count,
        workspace_meta: project_file.workspace_meta,
        parts_summary,
        joints_summary,
    })
}

/// Automatically persists the active session (`project_session.json` + sidecar `project_session_coupled.json`)
/// to all provided live-sync directories so work can be resumed across server restarts.
pub fn save_session_to_dirs(state: &mut EngineState, dirs: &[PathBuf]) {
    if dirs.is_empty() {
        return;
    }

    let project_file = build_project_file(state, "Active Session", true, false, None);
    let Ok(session_bytes) = serde_json::to_vec(&project_file) else {
        return;
    };
    for dir in dirs {
        let target = dir.join(SESSION_FILE_NAME);
        if let Err(e) = crate::live_sync::atomic_write_bytes(&target, &session_bytes) {
            tracing::debug!("Session auto-save skipped for {:?}: {e}", target);
        }
    }

    let (records, latest_id) = state.coupled_sim.read().export_cached_simulations();
    if records.is_empty() {
        let needs_remove = state.live_sync.exported_session_coupled_sim_id.is_some()
            || dirs.iter().any(|d| d.join(SESSION_COUPLED_FILE_NAME).exists());
        if needs_remove {
            for dir in dirs {
                let _ = std::fs::remove_file(dir.join(SESSION_COUPLED_FILE_NAME));
            }
            state.live_sync.exported_session_coupled_sim_id = None;
        }
        return;
    }

    let needs_coupled_write = state.live_sync.exported_session_coupled_sim_id != latest_id
        || dirs.iter().any(|d| !d.join(SESSION_COUPLED_FILE_NAME).exists());
    if needs_coupled_write {
        let coupled_payload = SavedCoupledSimulations {
            latest_simulation_id: latest_id.clone(),
            simulations: records,
        };
        if let Ok(coupled_bytes) = serde_json::to_vec(&coupled_payload) {
            for dir in dirs {
                let target = dir.join(SESSION_COUPLED_FILE_NAME);
                if let Err(e) = crate::live_sync::atomic_write_bytes(&target, &coupled_bytes) {
                    tracing::debug!("Session coupled-sim auto-save skipped for {:?}: {e}", target);
                }
            }
            state.live_sync.exported_session_coupled_sim_id = latest_id;
        }
    }
}

/// Persists the active session into all resolved live-sync directories.
pub fn save_session_to_live_dirs(state: &mut EngineState) {
    let dirs = crate::live_sync::resolve_live_sync_dirs();
    save_session_to_dirs(state, &dirs);
}

/// Persists completed coupled HHT-α simulations directly into `project_session_coupled.json`
/// in all resolved live-sync directories.
pub fn save_coupled_sim_session_to_live_dirs(
    records: &[BakedSimulationRecord],
    latest_id: Option<String>,
) {
    let dirs = crate::live_sync::resolve_live_sync_dirs();
    if dirs.is_empty() {
        return;
    }
    if records.is_empty() {
        for dir in &dirs {
            let _ = std::fs::remove_file(dir.join(SESSION_COUPLED_FILE_NAME));
        }
        return;
    }
    let payload = SavedCoupledSimulations {
        latest_simulation_id: latest_id,
        simulations: records.to_vec(),
    };
    if let Ok(bytes) = serde_json::to_vec(&payload) {
        for dir in &dirs {
            let target = dir.join(SESSION_COUPLED_FILE_NAME);
            if let Err(e) = crate::live_sync::atomic_write_bytes(&target, &bytes) {
                tracing::debug!("Session coupled-sim save skipped for {:?}: {e}", target);
            }
        }
    }
}

fn find_freshest_session_file(dirs: &[PathBuf]) -> Option<(PathBuf, ProjectFile)> {
    let mut best: Option<(u64, PathBuf, ProjectFile)> = None;
    for dir in dirs {
        let session_path = dir.join(SESSION_FILE_NAME);
        let Ok(content) = std::fs::read_to_string(&session_path) else {
            continue;
        };
        let Ok(parsed) = serde_json::from_str::<ProjectFile>(&content) else {
            continue;
        };
        let mtime_ms = std::fs::metadata(&session_path)
            .and_then(|m| m.modified())
            .ok()
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);
        let freshness = parsed.saved_at_ms.unwrap_or(0).max(mtime_ms);
        let is_newer = match &best {
            None => true,
            Some((best_ts, _, _)) => freshness > *best_ts,
        };
        if is_newer {
            best = Some((freshness, dir.clone(), parsed));
        }
    }
    best.map(|(_, dir, file)| (dir, file))
}

/// Restores the freshest auto-saved session from `dirs` into `state`.
/// Returns `Ok(true)` if a session file was found and restored, `Ok(false)` if none existed.
pub fn restore_session_from_dirs(
    state: &mut EngineState,
    dirs: &[PathBuf],
) -> Result<bool, ServerError> {
    let Some((dir, mut project_file)) = find_freshest_session_file(dirs) else {
        return Ok(false);
    };

    if project_file.coupled_simulations.is_none() {
        let coupled_path = dir.join(SESSION_COUPLED_FILE_NAME);
        if let Ok(raw) = std::fs::read_to_string(&coupled_path) {
            if let Ok(coupled) = serde_json::from_str::<SavedCoupledSimulations>(&raw) {
                if !coupled.simulations.is_empty() {
                    project_file.coupled_simulations = Some(coupled);
                }
            }
        }
    }

    let restored_latest_coupled = project_file
        .coupled_simulations
        .as_ref()
        .and_then(|c| c.latest_simulation_id.clone());

    apply_project_file(project_file, state)?;
    state.live_sync.exported_session_coupled_sim_id = restored_latest_coupled;
    Ok(true)
}

/// Restores the freshest auto-saved session from resolved live-sync directories into `state`.
pub fn restore_session_from_live_dirs(state: &mut EngineState) -> Result<bool, ServerError> {
    let dirs = crate::live_sync::resolve_live_sync_dirs();
    restore_session_from_dirs(state, &dirs)
}

/// Inspects resolved live-sync directories and returns summary metadata about the saved session.
pub fn session_status_from_live_dirs() -> Value {
    let dirs = crate::live_sync::resolve_live_sync_dirs();
    let Some((dir, mut project_file)) = find_freshest_session_file(&dirs) else {
        return json!({
            "exists": false,
            "parts_count": 0,
            "joints_count": 0,
            "fea_reports_count": 0,
            "has_physics_simulation": false,
            "coupled_simulations_count": 0,
        });
    };

    if project_file.coupled_simulations.is_none() {
        let coupled_path = dir.join(SESSION_COUPLED_FILE_NAME);
        if let Ok(raw) = std::fs::read_to_string(&coupled_path) {
            if let Ok(coupled) = serde_json::from_str::<SavedCoupledSimulations>(&raw) {
                if !coupled.simulations.is_empty() {
                    project_file.coupled_simulations = Some(coupled);
                }
            }
        }
    }

    let session_path = dir.join(SESSION_FILE_NAME);
    json!({
        "exists": true,
        "path": session_path.to_string_lossy(),
        "project": project_file.project,
        "saved_at_ms": project_file.saved_at_ms,
        "length_unit": project_file.length_unit,
        "parts_count": project_file.parts.len(),
        "joints_count": project_file.joints.len(),
        "fea_reports_count": project_file.fea.as_ref().map(|f| f.reports.len()).unwrap_or(0),
        "has_physics_simulation": project_file.last_simulation.is_some(),
        "coupled_simulations_count": project_file.coupled_simulations.as_ref().map(|c| c.simulations.len()).unwrap_or(0),
    })
}

/// Ensures `Path` import stays used if needed by callers.
fn _ensure_path_ref(_p: &Path) {}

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

/// Clears all parts, physics bodies/joints, FEA caches, coupled simulation caches, and requirements.
pub fn clear_scene(args: &Value, state: &mut EngineState) -> Result<Value, ServerError> {
    let clear_custom_materials = parse_opt_bool_strict(args, "clear_custom_materials")?.unwrap_or(false);
    let reset_units = parse_opt_bool_strict(args, "reset_units")?.unwrap_or(false);

    state.parts.clear();
    state.physics_world = PhysicsWorld::new();
    state.fea.clear();
    state.last_simulation = None;
    state.requirements = crate::tools::requirements::RequirementsState::default();
    state.live_sync.exported_part_revisions.clear();
    state.live_sync.exported_fea_signatures.clear();
    state.live_sync.exported_coupled_sim_id = None;
    state.live_sync.exported_session_coupled_sim_id = None;

    {
        let mut sim_guard = state.coupled_sim.write();
        let active_job_ids: Vec<String> = sim_guard
            .list_jobs()
            .into_iter()
            .map(|j| j.job_id)
            .collect();
        for job_id in active_job_ids {
            sim_guard.cancel_job(&job_id);
        }
        *sim_guard = crate::tools::coupled_sim::CoupledSimulationManager::new();
    }
    crate::live_sync::clear_live_coupled_sim_files();

    if clear_custom_materials {
        state.materials = MaterialRegistry::new();
    }
    if reset_units {
        state.length_unit = LengthUnit::Mm;
    }

    state.send_gui_mesh(&TriangleMesh::empty());
    let _ = state.live_scene_events_tx.send(0);

    Ok(json!({
        "status": "cleared",
        "parts_count": 0,
        "joints_count": 0,
        "materials_count": state.materials.len(),
        "clear_custom_materials": clear_custom_materials,
        "reset_units": reset_units,
        "length_unit": state.length_unit.as_str(),
        "units": state.length_unit.units_metadata(),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mcp_cad_core::dag::FeatureOp;
    use mcp_cad_viewer::offscreen::OffscreenRenderer;

    fn test_engine_state() -> EngineState {
        let renderer = OffscreenRenderer::shared().expect("OffscreenRenderer init");
        EngineState::with_renderer(renderer)
    }

    #[test]
    fn test_project_schema_version_constant() {
        assert_eq!(PROJECT_SCHEMA_VERSION, "1.0.0");
    }

    #[test]
    fn test_part_material_ref_deserialize() {
        let json_name = json!("aluminum_6061_t6");
        let ref_name: PartMaterialRef = serde_json::from_value(json_name).unwrap();
        assert_eq!(ref_name, PartMaterialRef::Name("aluminum_6061_t6".to_string()));

        let json_full = json!({
            "name": "custom_alloy",
            "youngs_modulus_gpa": 70.0,
            "poissons_ratio": 0.33,
            "yield_strength_mpa": 300.0,
            "density_kg_m3": 2800.0,
            "description": "Custom alloy"
        });
        let ref_full: PartMaterialRef = serde_json::from_value(json_full).unwrap();
        match ref_full {
            PartMaterialRef::Full(m) => {
                assert_eq!(m.name, "custom_alloy");
                assert_eq!(m.youngs_modulus_gpa, 70.0);
            }
            _ => panic!("Expected PartMaterialRef::Full"),
        }
    }

    #[test]
    fn test_save_and_load_roundtrip() {
        let mut state = test_engine_state();

        // 1. Define custom material
        let custom_mat = Material::new(
            "custom_carbon_fiber",
            150.0,
            0.28,
            600.0,
            1550.0,
            "Carbon fiber test material",
        );
        state.materials.register(custom_mat.clone());

        // 2. Create part A (Box)
        let mut part_a = Part::new("part_base", "Base Plate", custom_mat);
        part_a.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.1, // 100 mm in SI
                height: 0.02,
                depth: 0.05,
                position: Some([0.0, 0.0, 0.0]),
                rotation_deg: Some([0.0, 0.0, 0.0]),
            },
            None,
        );
        part_a.is_fixed = true;
        part_a.rebuild().expect("rebuild part_a");
        state.physics_world.add_part(&part_a, false).expect("add part_a to physics");
        state.parts.insert(part_a.id.clone(), part_a);

        // 3. Create part B (Cylinder)
        let al_mat = state.materials.get("aluminum_6061_t6").unwrap().clone();
        let mut part_b = Part::new("part_arm", "Rotor Arm", al_mat);
        part_b.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.01,
                height: 0.06,
                position: Some([0.0, 0.02, 0.0]),
                rotation_deg: Some([0.0, 0.0, 0.0]),
                segments: 32,
            },
            None,
        );
        part_b.rebuild().expect("rebuild part_b");
        state.physics_world.add_part(&part_b, true).expect("add part_b to physics");
        state.parts.insert(part_b.id.clone(), part_b);

        // 4. Create joint with motor
        let joint_type = CadJointType::Revolute {
            anchor_a: [0.0, 0.02, 0.0],
            anchor_b: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
            limits: None,
        };
        let motor = MotorConfig::new(5.0, 50.0);
        state
            .physics_world
            .add_joint("joint-rev-1", "part_base", "part_arm", joint_type, Some(motor))
            .expect("add joint");

        let temp_dir = std::env::temp_dir().join(format!("mcpcad_test_{}", uuid::Uuid::new_v4()));
        let file_path = temp_dir.join("test_assembly.json");
        let path_str = file_path.to_str().unwrap();

        // Save
        let save_res = save_project(
            &json!({
                "path": path_str,
                "project_name": "Test Assembly"
            }),
            &mut state,
        )
        .expect("save_project failed");
        assert_eq!(save_res["status"], "saved");
        assert_eq!(save_res["parts_count"], 2);
        assert_eq!(save_res["joints_count"], 1);
        assert_eq!(save_res["materials_count"], 1);

        // Clear state
        let mut fresh_state = test_engine_state();
        assert_eq!(fresh_state.parts.len(), 0);
        assert_eq!(fresh_state.physics_world.joints().len(), 0);
        assert!(!fresh_state.materials.contains("custom_carbon_fiber"));

        // Load into fresh state
        let load_res = load_project(
            &json!({
                "path": path_str
            }),
            &mut fresh_state,
        )
        .expect("load_project failed");

        assert_eq!(load_res["status"], "loaded");
        assert_eq!(load_res["parts_count"], 2);
        assert_eq!(load_res["joints_count"], 1);
        let expected_materials_count = mcp_cad_core::MaterialRegistry::new().list().len() + 1;
        assert_eq!(load_res["materials_count"], expected_materials_count); // 10 builtins + 1 custom

        // Verify parts
        assert!(fresh_state.parts.contains_key("part_base"));
        assert!(fresh_state.parts.contains_key("part_arm"));
        let loaded_a = &fresh_state.parts["part_base"];
        let loaded_b = &fresh_state.parts["part_arm"];

        assert!(loaded_a.is_fixed);
        assert!(!loaded_b.is_fixed);
        assert_eq!(loaded_a.material.name, "custom_carbon_fiber");
        assert_eq!(loaded_b.material.name, "aluminum_6061_t6");

        // Verify geometric meshes were re-evaluated from DAG
        assert!(!loaded_a.mesh.vertices.is_empty());
        assert!(!loaded_b.mesh.vertices.is_empty());
        assert!((loaded_a.volume() - (0.1 * 0.02 * 0.05)).abs() < 1e-6);

        // Verify joint and motor in physics world
        let loaded_joints = fresh_state.physics_world.joints();
        assert_eq!(loaded_joints.len(), 1);
        let j = &loaded_joints["joint-rev-1"];
        assert_eq!(j.part_a, "part_base");
        assert_eq!(j.part_b, "part_arm");
        assert_eq!(j.motor, Some(MotorConfig::new(5.0, 50.0)));

        // Clean up
        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_load_corrupted_file_preserves_state() {
        let mut state = test_engine_state();
        let part = Part::new("p1", "P1", state.materials.get("aluminum_6061_t6").unwrap().clone());
        state.parts.insert(part.id.clone(), part);

        let temp_dir = std::env::temp_dir().join(format!("mcpcad_test_{}", uuid::Uuid::new_v4()));
        std::fs::create_dir_all(&temp_dir).unwrap();
        let file_path = temp_dir.join("corrupted.json");
        std::fs::write(&file_path, "{ broken json ...").unwrap();

        let res = load_project(&json!({ "path": file_path.to_str().unwrap() }), &mut state);
        assert!(res.is_err());

        // State remains intact!
        assert_eq!(state.parts.len(), 1);
        assert!(state.parts.contains_key("p1"));

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_load_incompatible_schema_version() {
        let mut state = test_engine_state();
        let temp_dir = std::env::temp_dir().join(format!("mcpcad_test_{}", uuid::Uuid::new_v4()));
        std::fs::create_dir_all(&temp_dir).unwrap();
        let file_path = temp_dir.join("v2_project.json");
        std::fs::write(
            &file_path,
            json!({
                "schema_version": "2.0.0",
                "project": "Future Project",
                "length_unit": "mm",
                "parts": [],
                "joints": []
            })
            .to_string(),
        )
        .unwrap();

        let err = load_project(&json!({ "path": file_path.to_str().unwrap() }), &mut state).unwrap_err();
        let body = err.to_error_body();
        assert_eq!(body.code, "PROJECT_SCHEMA_MISMATCH");
        assert_eq!(body.param.as_deref(), Some("schema_version"));

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_p2_t26_load_project_joints_limits_axis_and_ratio() {
        let mut state = test_engine_state();
        let al_mat = state.materials.get("aluminum_6061_t6").unwrap().clone();

        for (id, x_m) in [("p_a", 0.0), ("p_b", 0.05), ("p_c", 0.10)] {
            let mut p = Part::new(id, id, al_mat.clone());
            p.dag.add_feature(
                FeatureOp::AddBox {
                    width: 0.02,
                    height: 0.02,
                    depth: 0.02,
                    position: Some([x_m, 0.0, 0.0]),
                    rotation_deg: Some([0.0, 0.0, 0.0]),
                },
                None,
            );
            p.rebuild().expect("rebuild part");
            state.physics_world.add_part(&p, true).expect("add part");
            state.parts.insert(p.id.clone(), p);
        }

        // 1. Revolute joint with limits [-45 deg, +90 deg] (stored in radians) and motor
        state
            .physics_world
            .add_joint(
                "j_1_rev",
                "ground",
                "p_a",
                CadJointType::Revolute {
                    anchor_a: [0.0, 0.01, 0.0],
                    anchor_b: [0.0, 0.0, 0.0],
                    axis: [0.0, 0.0, 1.0],
                    limits: Some([(-45.0_f64).to_radians(), 90.0_f64.to_radians()]),
                },
                Some(MotorConfig::new(3.5, 25.0)),
            )
            .unwrap();

        // 2. Prismatic joint with limits [-0.01 m, +0.025 m] -> [-10 mm, +25 mm] in default "mm"
        state
            .physics_world
            .add_joint(
                "j_2_prism",
                "p_a",
                "p_b",
                CadJointType::Prismatic {
                    anchor_a: [0.02, 0.0, 0.0],
                    anchor_b: [-0.02, 0.0, 0.0],
                    axis: [1.0, 0.0, 0.0],
                    limits: Some([-0.01, 0.025]),
                },
                None,
            )
            .unwrap();

        // 3. Gear joint with ratio = -2.5
        state
            .physics_world
            .add_joint(
                "j_3_gear",
                "p_a",
                "p_c",
                CadJointType::Gear {
                    ratio: -2.5,
                    axis_a: [0.0, 0.0, 1.0],
                    axis_b: [0.0, 0.0, 1.0],
                },
                None,
            )
            .unwrap();

        let temp_dir = std::env::temp_dir().join(format!("mcpcad_p2t26_{}", uuid::Uuid::new_v4()));
        let file_path = temp_dir.join("joints_project.json");
        let path_str = file_path.to_str().unwrap();

        save_project(&json!({ "path": path_str, "project_name": "Joints P2-T26" }), &mut state)
            .expect("save_project");

        let mut loaded_state = test_engine_state();
        let load_res = load_project(&json!({ "path": path_str }), &mut loaded_state)
            .expect("load_project");

        let joints = load_res["joints"].as_array().expect("joints array");
        assert_eq!(joints.len(), 3);

        // j_1_rev
        let j_rev = &joints[0];
        assert_eq!(j_rev["joint_id"], "j_1_rev");
        assert_eq!(j_rev["joint_type"], "revolute");
        assert_eq!(j_rev["axis"], json!([0.0, 0.0, 1.0]));
        assert_eq!(j_rev["anchor_a"], json!([0.0, 10.0, 0.0]));
        assert_eq!(j_rev["limits_unit"], "deg");
        let rev_limits = j_rev["limits"].as_array().unwrap();
        assert!((rev_limits[0].as_f64().unwrap() - (-45.0)).abs() < 1e-6);
        assert!((rev_limits[1].as_f64().unwrap() - 90.0).abs() < 1e-6);
        assert!(j_rev["ratio"].is_null());
        assert_eq!(j_rev["has_motor"], true);
        assert_eq!(j_rev["motor"]["target_velocity"], 3.5);
        assert_eq!(j_rev["motor"]["max_force"], 25.0);

        // j_2_prism
        let j_prism = &joints[1];
        assert_eq!(j_prism["joint_id"], "j_2_prism");
        assert_eq!(j_prism["joint_type"], "prismatic");
        assert_eq!(j_prism["axis"], json!([1.0, 0.0, 0.0]));
        assert_eq!(j_prism["anchor_a"], json!([20.0, 0.0, 0.0]));
        assert_eq!(j_prism["anchor_b"], json!([-20.0, 0.0, 0.0]));
        assert_eq!(j_prism["limits_unit"], "mm");
        let prism_limits = j_prism["limits"].as_array().unwrap();
        assert!((prism_limits[0].as_f64().unwrap() - (-10.0)).abs() < 1e-6);
        assert!((prism_limits[1].as_f64().unwrap() - 25.0).abs() < 1e-6);
        assert!(j_prism["ratio"].is_null());
        assert_eq!(j_prism["has_motor"], false);

        // j_3_gear
        let j_gear = &joints[2];
        assert_eq!(j_gear["joint_id"], "j_3_gear");
        assert_eq!(j_gear["joint_type"], "gear");
        assert_eq!(j_gear["axis"], json!([0.0, 0.0, 1.0]));
        assert_eq!(j_gear["axis_a"], json!([0.0, 0.0, 1.0]));
        assert_eq!(j_gear["axis_b"], json!([0.0, 0.0, 1.0]));
        assert_eq!(j_gear["ratio"], -2.5);
        assert!(j_gear["limits"].is_null());
        assert!(j_gear["limits_unit"].is_null());

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_opt04_clear_scene_defaults_and_optional_resets() {
        let mut state = test_engine_state();
        state.length_unit = LengthUnit::M;

        let custom_mat = Material::new("custom_clear_mat", 120.0, 0.3, 500.0, 4000.0, "Custom");
        state.materials.register(custom_mat.clone());

        let mut p = Part::new("box_c", "Box C", custom_mat);
        p.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.05,
                height: 0.05,
                depth: 0.05,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        p.rebuild().unwrap();
        state.physics_world.add_part(&p, true).unwrap();
        state.parts.insert(p.id.clone(), p);
        state
            .physics_world
            .add_joint(
                "j_c",
                "ground",
                "box_c",
                CadJointType::Fixed {
                    anchor_a: [0.0; 3],
                    anchor_b: [0.0; 3],
                },
                None,
            )
            .unwrap();
        state.requirements.auto_check = true;
        state.last_simulation = Some(state.physics_world.simulate(0.05, 0.01));

        // Invalid boolean arguments must fail without clearing state
        let err = clear_scene(&json!({ "clear_custom_materials": "yes" }), &mut state).unwrap_err();
        assert_eq!(err.to_error_body().code, "INVALID_ARGUMENT");
        assert_eq!(state.parts.len(), 1);

        // Default clear preserves custom materials and active units
        let res_default = clear_scene(&json!({}), &mut state).unwrap();
        assert_eq!(res_default["status"], "cleared");
        assert_eq!(res_default["parts_count"], 0);
        assert_eq!(res_default["joints_count"], 0);
        assert_eq!(res_default["length_unit"], "m");
        assert!(state.parts.is_empty());
        assert!(state.physics_world.joints().is_empty());
        assert!(state.last_simulation.is_none());
        assert!(state.requirements.is_empty());
        assert!(state.materials.contains("custom_clear_mat"));
        assert_eq!(state.physics_world.gravity(), [0.0, 0.0, -9.81]);

        // Clear with clear_custom_materials=true & reset_units=true
        let res_full = clear_scene(
            &json!({ "clear_custom_materials": true, "reset_units": true }),
            &mut state,
        )
        .unwrap();
        assert_eq!(res_full["length_unit"], "mm");
        assert!(!state.materials.contains("custom_clear_mat"));
    }

    #[test]
    fn test_save_and_load_project_preserves_fea_physics_and_coupled_sim() {
        use crate::tools::coupled_sim::{
            BakedFrameCache, BakedPartFrame, BakedPartTopology, BakedSimulationRecord,
            CoupledAccuracyLevel,
        };
        use mcp_cad_fea::dynamics::DynamicEnergyBalance;
        use mcp_cad_fea::fracture::FractureTopologyMode;
        use mcp_cad_fea::result::{FeaDiagnostics, FeaReport};
        use mcp_cad_fea::tetra_mesh::{TetElement, TetNode, TetrahedralMesh};

        let mut state = test_engine_state();
        let mat = state.materials.get("aluminum_6061_t6").unwrap().clone();
        let mut p = Part::new("beam_fea", "Cantilever Beam", mat);
        p.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.1,
                height: 0.02,
                depth: 0.02,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        p.rebuild().unwrap();
        state.physics_world.set_gravity([0.0, 0.0, -3.71]);
        state.physics_world.add_part(&p, true).unwrap();
        state.parts.insert(p.id.clone(), p.clone());

        // Populate FEA cache (report + named load case + tet mesh)
        let rep = FeaReport {
            part_id: "beam_fea".to_string(),
            element_order: 1,
            node_count: 4,
            element_count: 1,
            max_displacement_m: 0.00025,
            max_stress_von_mises_pa: 45.0e6,
            yield_strength_pa: 276.0e6,
            factor_of_safety: 6.13,
            verdict: "PASS".to_string(),
            confidence: "high".to_string(),
            diagnostics: FeaDiagnostics::default(),
            accuracy: None,
            source: None,
            nonlinear: None,
            critical_node_displacement: 1,
            critical_node_stress: 0,
            nodal_displacements: vec![[0.0, 0.0, -0.00025]; 4],
            nodal_von_mises_stresses: vec![45.0e6; 4],
            normalized_stresses: vec![1.0; 4],
            computation_time_ms: 2.5,
        };

        let tet_mesh = TetrahedralMesh::new(
            vec![
                TetNode { id: 0, position: [0.0, 0.0, 0.0] },
                TetNode { id: 1, position: [0.02, 0.0, 0.0] },
                TetNode { id: 2, position: [0.0, 0.02, 0.0] },
                TetNode { id: 3, position: [0.0, 0.0, 0.02] },
            ],
            vec![TetElement {
                id: 0,
                node_indices: [0, 1, 2, 3],
            }],
        );
        state
            .fea
            .record("beam_fea", p.revision, Some("peak_load"), rep, tet_mesh);

        // Populate rigid-body physics summary
        state.last_simulation = Some(state.physics_world.simulate(0.02, 0.01));

        // Populate coupled HHT-α simulation cache
        let sim_record = BakedSimulationRecord {
            simulation_id: "sim_persist_1".to_string(),
            job_id: "job_persist_1".to_string(),
            accuracy_level: CoupledAccuracyLevel::Standard,
            part_ids: vec!["beam_fea".to_string()],
            duration_s: 0.01,
            topologies: vec![BakedPartTopology {
                part_id: "beam_fea".to_string(),
                node_count: 4,
                element_count: 1,
                element_order: "TET4".to_string(),
                reference_positions_m: vec![[0.0, 0.0, 0.0], [0.02, 0.0, 0.0], [0.0, 0.02, 0.0], [0.0, 0.0, 0.02]],
            }],
            surface_topologies: Vec::new(),
            fragment_meshes: Vec::new(),
            frames: vec![BakedFrameCache {
                frame_index: 0,
                time_s: 0.0,
                dt_used_s: 0.001,
                newton_iterations: 2,
                parts: vec![BakedPartFrame {
                    part_id: "beam_fea".to_string(),
                    node_count: 4,
                    deformed_positions_m: vec![[0.0, 0.0, 0.0]; 4],
                    displacements_m: vec![[0.0, 0.0, -0.0001]; 4],
                    nodal_von_mises_mpa: vec![12.0; 4],
                    nodal_equiv_plastic_strain: vec![0.0; 4],
                    nodal_damage: vec![0.0; 4],
                    eroded_element_indices: Vec::new(),
                    active_element_count: 1,
                    max_displacement_mm: 0.1,
                    max_von_mises_mpa: 12.0,
                    max_equiv_plastic_strain: 0.0,
                    max_damage: 0.0,
                    split_face_count: 0,
                    max_crack_self_penetration_m: 0.0,
                    crack_self_contact_force_n: 0.0,
                    surface_topology_index: 0,
                }],
                contact_forces: Vec::new(),
                detached_fragments: Vec::new(),
                energy: DynamicEnergyBalance::default(),
                hub_reactions: Vec::new(),
            }],
            events: Vec::new(),
            total_steps: 10,
            total_newton_iterations: 20,
            total_bisections: 0,
            min_dt_used_s: 0.001,
            max_dt_used_s: 0.001,
            cfl_critical_dt_s: 0.002,
            cfl_ratio_max: 0.5,
            initial_total_energy_j: 1.0,
            final_total_energy_j: 0.99,
            max_energy_drift_pct: 1.0,
            cancelled: false,
            elapsed_ms: 12.0,
            fracture_topology_mode: FractureTopologyMode::ElementErosion,
            total_split_faces: 0,
            max_crack_self_penetration_m: 0.0,
            applied_joint_couplings: Vec::new(),
            applied_gear_couplings: Vec::new(),
        };
        state
            .coupled_sim
            .write()
            .finish_job_with_record("job_persist_1", sim_record);

        let temp_dir = std::env::temp_dir().join(format!("mcpcad_sim_proj_{}", uuid::Uuid::new_v4()));
        let proj_path = temp_dir.join("full_sim_project.json");
        let path_str = proj_path.to_str().unwrap();

        let save_res = save_project(
            &json!({ "path": path_str, "project_name": "Full CAE Project" }),
            &mut state,
        )
        .expect("save_project");
        assert_eq!(save_res["fea_reports_count"], 1);
        assert_eq!(save_res["has_physics_simulation"], true);
        assert_eq!(save_res["coupled_simulations_count"], 1);

        let mut loaded_state = test_engine_state();
        let load_res = load_project(&json!({ "path": path_str }), &mut loaded_state)
            .expect("load_project");
        assert_eq!(load_res["fea_reports_count"], 1);
        assert_eq!(load_res["has_physics_simulation"], true);
        assert_eq!(load_res["coupled_simulations_count"], 1);
        assert_eq!(loaded_state.physics_world.gravity(), [0.0, 0.0, -3.71]);

        let (restored_rep, restored_rev) = loaded_state
            .fea
            .lookup_case_or_latest("beam_fea", Some("peak_load"))
            .expect("FEA case report restored");
        assert_eq!(restored_rev, p.revision);
        assert!((restored_rep.max_stress_von_mises_pa - 45.0e6).abs() < 1e-3);
        assert!(loaded_state.fea.has_heatmap_data("beam_fea"));
        assert!(loaded_state.last_simulation.is_some());

        let restored_sim = loaded_state
            .coupled_sim
            .read()
            .get_simulation(Some("sim_persist_1"))
            .expect("coupled simulation restored");
        assert_eq!(restored_sim.frames.len(), 1);
        assert_eq!(restored_sim.part_ids, vec!["beam_fea".to_string()]);

        let _ = std::fs::remove_dir_all(temp_dir);
    }

    #[test]
    fn test_session_autosave_and_restore_roundtrip() {
        let mut state = test_engine_state();
        let mat = state.materials.get("steel_structural_aisi1020").unwrap().clone();
        let mut p = Part::new("shaft_1", "Drive Shaft", mat);
        p.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.015,
                height: 0.12,
                segments: 32,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        p.rebuild().unwrap();
        state.physics_world.add_part(&p, true).unwrap();
        state.parts.insert(p.id.clone(), p);
        state.length_unit = LengthUnit::M;

        let temp_dir = std::env::temp_dir().join(format!("mcpcad_sess_{}", uuid::Uuid::new_v4()));
        let dirs = vec![temp_dir.clone()];

        save_session_to_dirs(&mut state, &dirs);
        assert!(temp_dir.join(SESSION_FILE_NAME).exists());

        let mut resumed_state = test_engine_state();
        let restored = restore_session_from_dirs(&mut resumed_state, &dirs)
            .expect("restore_session_from_dirs");
        assert!(restored);
        assert_eq!(resumed_state.length_unit, LengthUnit::M);
        assert!(resumed_state.parts.contains_key("shaft_1"));
        assert!(!resumed_state.parts["shaft_1"].mesh.vertices.is_empty());

        let _ = std::fs::remove_dir_all(temp_dir);
    }
}

