//! Server state management and in-memory CAD engine registries.

use std::collections::HashMap;
use std::sync::Arc;
use parking_lot::RwLock;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use mcp_cad_core::material::MaterialRegistry;
use mcp_cad_core::part::Part;
use mcp_cad_core::topology::TriangleMesh;
use mcp_cad_fea::result::FeaReport;
use mcp_cad_fea::tetra_mesh::TetrahedralMesh;
use mcp_cad_physics::simulator::PhysicsWorld;
use mcp_cad_physics::telemetry::SimulationSummary;
use mcp_cad_viewer::offscreen::OffscreenRenderer;
use mcp_cad_viewer::window::{GuiEvent, GuiProxy};
use tokio::sync::broadcast;

use crate::error::ServerError;
use crate::live_sync::LiveSyncTracker;
use crate::tools::coupled_sim::{
    CoupledSimSseEvent, CoupledSimulationManager, SharedCoupledSimManager,
};

/// Tool exposure profile controlling which tools are advertised via `tools/list` (`OPT-02`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ToolProfile {
    /// All available CAD, FEA, Physics, Coupled Simulation, and Sculpting tools.
    #[default]
    Full,
    /// Engineering subset (CAD + FEA + Kinematics + Assembly, omitting organic sculpting tools).
    Engineering,
    /// Minimal CAD modeling subset (~18 core geometry/validation/export tools for small local LLM contexts).
    CadBasic,
}

impl ToolProfile {
    /// Parses `"full"`, `"engineering"`, or `"cad_basic"` (case-insensitive).
    pub fn parse(s: &str) -> Result<Self, ServerError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "full" | "all" => Ok(Self::Full),
            "engineering" | "eng" => Ok(Self::Engineering),
            "cad_basic" | "basic" | "cad" => Ok(Self::CadBasic),
            other => Err(ServerError::InvalidArgument(format!(
                "Unsupported tool_profile '{other}'. Expected 'full', 'engineering', or 'cad_basic'."
            ))),
        }
    }
}

/// Active linear dimension unit for the MCP boundary contract (`[DECISION-UNITS-1]`).
/// Internal CAD/FEA/Physics kernels strictly operate in SI (`m`, `Pa`, `N`, `kg`, `s`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LengthUnit {
    #[default]
    #[serde(rename = "mm")]
    Mm,
    #[serde(rename = "m")]
    M,
}

fn json_value_kind(v: &Value) -> &'static str {
    match v {
        Value::Null => "null",
        Value::Bool(_) => "boolean",
        Value::Number(_) => "number",
        Value::String(_) => "string",
        Value::Array(_) => "array",
        Value::Object(_) => "object",
    }
}

impl LengthUnit {
    /// Parses `"mm"` or `"m"` (case-insensitive) into a `LengthUnit`.
    pub fn parse(s: &str) -> Result<Self, ServerError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "mm" | "millimeter" | "millimeters" | "millimetre" | "millimetres" => Ok(Self::Mm),
            "m" | "meter" | "meters" | "metre" | "metres" => Ok(Self::M),
            other => Err(ServerError::InvalidArgument(format!(
                "Unsupported length_unit '{other}'. Supported values are 'mm' and 'm'."
            ))),
        }
    }

    /// Resolves the effective `LengthUnit` from `args["length_unit"]`, falling back to
    /// `default_unit` only when `"length_unit"` is absent or JSON `null`.
    pub fn resolve_from_args(args: &Value, default_unit: Self) -> Result<Self, ServerError> {
        match args.get("length_unit") {
            None | Some(Value::Null) => Ok(default_unit),
            Some(Value::String(u_str)) => Self::parse(u_str),
            Some(other) => Err(ServerError::InvalidArgument(format!(
                "Invalid 'length_unit': must be a string ('mm' or 'm'), got {}",
                json_value_kind(other)
            ))),
        }
    }

    /// Canonical string identifier (`"mm"` or `"m"`).
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Mm => "mm",
            Self::M => "m",
        }
    }

    /// Canonical area unit string (`"mm²"` or `"m²"`).
    pub fn area_str(&self) -> &'static str {
        match self {
            Self::Mm => "mm²",
            Self::M => "m²",
        }
    }

    /// Canonical volume unit string (`"mm³"` or `"m³"`).
    pub fn volume_str(&self) -> &'static str {
        match self {
            Self::Mm => "mm³",
            Self::M => "m³",
        }
    }

    /// Multiplicative factor to convert a linear dimension from `self` into internal SI meters (`m`).
    pub fn to_meters_factor(&self) -> f64 {
        match self {
            Self::Mm => 1e-3,
            Self::M => 1.0,
        }
    }

    /// Multiplicative factor to convert a linear dimension from internal SI meters (`m`) into `self`.
    pub fn from_meters_factor(&self) -> f64 {
        match self {
            Self::Mm => 1e3,
            Self::M => 1.0,
        }
    }

    /// Returns the full JSON `"units"` contract object for MCP tool responses.
    pub fn units_metadata(&self) -> Value {
        json!({
            "length": self.as_str(),
            "area": self.area_str(),
            "volume": self.volume_str(),
            "volume_si": "m³",
            "mass": "kg",
            "density": "kg/m³",
            "force": "N",
            "torque": "N·m",
            "stress": "MPa",
            "stress_output": "MPa",
            "young_modulus": "GPa",
            "displacement": "mm",
            "displacement_output": "mm",
            "angle": "deg",
            "angular_velocity": "rad/s",
            "linear_velocity": "m/s",
            "time": "s"
        })
    }
}

/// Synchronized in-memory FEA results cache keeping reports, part revisions, named load cases,
/// and tetrahedral heatmap meshes consistent across mutations and rollbacks.
#[derive(Debug, Default, Clone)]
pub struct FeaCache {
    /// Latest FEA analysis reports keyed by `part_id`.
    pub reports: HashMap<String, FeaReport>,
    /// Part geometry `revision` at the time each entry in `reports` was computed.
    pub revisions: HashMap<String, u64>,
    /// Named FEA load cases keyed by `(part_id, fea_case)` storing `(FeaReport, part_revision)`.
    pub case_reports: HashMap<(String, String), (FeaReport, u64)>,
    /// Tetrahedral meshes associated with the last FEA analysis for heatmaps.
    pub meshes: HashMap<String, TetrahedralMesh>,
}

impl FeaCache {
    /// Records a completed FEA solve atomically across latest report, revision, optional named case, and tet mesh.
    pub fn record(
        &mut self,
        part_id: &str,
        part_revision: u64,
        fea_case: Option<&str>,
        report: FeaReport,
        tet_mesh: TetrahedralMesh,
    ) {
        self.reports.insert(part_id.to_string(), report.clone());
        self.revisions.insert(part_id.to_string(), part_revision);
        if let Some(case_name) = fea_case {
            self.case_reports.insert(
                (part_id.to_string(), case_name.to_string()),
                (report, part_revision),
            );
        }
        self.meshes.insert(part_id.to_string(), tet_mesh);
    }

    /// Removes all cached FEA reports, revisions, named load cases, and meshes for `part_id`.
    pub fn remove_part(&mut self, part_id: &str) {
        self.reports.remove(part_id);
        self.revisions.remove(part_id);
        self.case_reports.retain(|(pid, _), _| pid != part_id);
        self.meshes.remove(part_id);
    }

    /// Clears all cached FEA entries across every map.
    pub fn clear(&mut self) {
        self.reports.clear();
        self.revisions.clear();
        self.case_reports.clear();
        self.meshes.clear();
    }

    /// Returns true if both a report and tetrahedral mesh exist for rendering a heatmap.
    pub fn has_heatmap_data(&self, part_id: &str) -> bool {
        self.reports.contains_key(part_id) && self.meshes.contains_key(part_id)
    }

    /// Returns the latest FEA report for `part_id` together with the part revision at solve time.
    pub fn report_with_revision(&self, part_id: &str) -> Option<(&FeaReport, u64)> {
        self.reports.get(part_id).map(|rep| {
            let rev = self.revisions.get(part_id).copied().unwrap_or(0);
            (rep, rev)
        })
    }

    /// Looks up a named FEA load case for `part_id`, returning `None` if a specific case was
    /// requested and has not been run yet (preventing an unrelated case from masking `STALE`).
    /// When `fea_case` is `None`, falls back to the latest report for `part_id`.
    pub fn lookup_case_or_latest(
        &self,
        part_id: &str,
        fea_case: Option<&str>,
    ) -> Option<(&FeaReport, u64)> {
        if let Some(case_name) = fea_case {
            return self
                .case_reports
                .get(&(part_id.to_string(), case_name.to_string()))
                .map(|(rep, rev)| (rep, *rev));
        }
        self.report_with_revision(part_id)
    }
}

/// Transactional snapshot of mutable engineering project state for atomic batch/recipe rollback.
#[derive(Clone)]
pub struct EngineSnapshot {
    pub length_unit: LengthUnit,
    pub parts: HashMap<String, Part>,
    pub materials: MaterialRegistry,
    pub physics_world: PhysicsWorld,
    pub fea: FeaCache,
    pub last_simulation: Option<SimulationSummary>,
    pub requirements: crate::tools::requirements::RequirementsState,
}

/// In-memory state of the MCP-CAD engine.
pub struct EngineState {
    /// Active linear length unit at the MCP boundary (defaults to `LengthUnit::Mm`).
    pub length_unit: LengthUnit,
    /// Tool visibility profile for `tools/list` (`OPT-02`).
    pub tool_profile: ToolProfile,
    /// Engineering materials database (AISI 1020, Al 6061-T6, Ti-6Al-4V, PLA, etc.).
    pub materials: MaterialRegistry,
    /// Active CAD parts keyed by `part_id`.
    pub parts: HashMap<String, Part>,
    /// Double-precision (`f64`) DAE physics and kinematics simulation world.
    pub physics_world: PhysicsWorld,
    /// Synchronized FEA reports, revisions, named load cases, and tetrahedral heatmap meshes.
    pub fea: FeaCache,
    /// Most recent physics simulation results and telemetry.
    pub last_simulation: Option<SimulationSummary>,
    /// Declared engineering requirements (`set_requirements` / `check_requirements`) and `auto_check` config.
    pub requirements: crate::tools::requirements::RequirementsState,
    /// Headless WGPU offscreen renderer for capturing PNG snapshots and stress heatmaps.
    pub offscreen_renderer: Arc<OffscreenRenderer>,
    /// Optional Winit event loop proxy for sending mesh and FEA updates to the interactive GUI window.
    pub gui_proxy: Option<GuiProxy>,
    /// Server-side coupled implicit HHT-α simulation manager, active job cancel flags, and frame cache (`P5-T6`).
    pub coupled_sim: SharedCoupledSimManager,
    /// Broadcast channel streaming real-time coupled simulation progress and lifecycle SSE events (`P5-T6`).
    pub coupled_sim_events_tx: broadcast::Sender<CoupledSimSseEvent>,
    /// Cross-process live-sync tracker (exported STL revision cache + recent MCP tool feed).
    pub live_sync: LiveSyncTracker,
    /// Broadcast channel notifying connected SSE clients whenever the CAD scene changes.
    pub live_scene_events_tx: broadcast::Sender<u64>,
}

/// Thread-safe shared handle to the engine state.
pub type SharedState = Arc<RwLock<EngineState>>;

impl EngineState {
    /// Initializes a new engine state with default material database and WGPU renderer.
    pub fn new() -> Result<Self, ServerError> {
        let offscreen_renderer = OffscreenRenderer::shared()?;
        Ok(Self::with_renderer(offscreen_renderer))
    }

    /// Initializes engine state with an existing offscreen renderer instance.
    pub fn with_renderer(renderer: Arc<OffscreenRenderer>) -> Self {
        Self {
            length_unit: LengthUnit::Mm,
            tool_profile: ToolProfile::Full,
            materials: MaterialRegistry::new(),
            parts: HashMap::new(),
            physics_world: PhysicsWorld::new(),
            fea: FeaCache::default(),
            last_simulation: None,
            requirements: crate::tools::requirements::RequirementsState::default(),
            offscreen_renderer: renderer,
            gui_proxy: None,
            coupled_sim: Arc::new(RwLock::new(CoupledSimulationManager::new())),
            coupled_sim_events_tx: broadcast::channel(256).0,
            live_sync: LiveSyncTracker::default(),
            live_scene_events_tx: broadcast::channel(128).0,
        }
    }

    /// Captures a rollback snapshot of all mutable CAD/FEA/physics/requirements project state.
    pub fn capture_snapshot(&self) -> EngineSnapshot {
        EngineSnapshot {
            length_unit: self.length_unit,
            parts: self.parts.clone(),
            materials: self.materials.clone(),
            physics_world: self.physics_world.clone(),
            fea: self.fea.clone(),
            last_simulation: self.last_simulation.clone(),
            requirements: self.requirements.clone(),
        }
    }

    /// Restores a previously captured [`EngineSnapshot`] atomically.
    pub fn restore_snapshot(&mut self, snapshot: EngineSnapshot) {
        self.length_unit = snapshot.length_unit;
        self.parts = snapshot.parts;
        self.materials = snapshot.materials;
        self.physics_world = snapshot.physics_world;
        self.fea = snapshot.fea;
        self.last_simulation = snapshot.last_simulation;
        self.requirements = snapshot.requirements;
    }

    /// Resolves the effective `LengthUnit` for a tool invocation: uses optional `"length_unit"` override
    /// in `args` if provided, otherwise falls back to `self.length_unit`.
    /// Rejects non-null, non-string `"length_unit"` values with `ServerError::InvalidArgument`.
    pub fn resolve_length_unit(&self, args: &Value) -> Result<LengthUnit, ServerError> {
        LengthUnit::resolve_from_args(args, self.length_unit)
    }

    /// Resolves `"length_unit"` from `params` when non-null, otherwise from `args`, falling back to `self.length_unit`.
    pub fn resolve_nested_length_unit(
        &self,
        params: &Value,
        args: &Value,
    ) -> Result<LengthUnit, ServerError> {
        if params.get("length_unit").is_some_and(|v| !v.is_null()) {
            self.resolve_length_unit(params)
        } else {
            self.resolve_length_unit(args)
        }
    }

    /// Checks a part's internal SI dimensions and explicit feature dimensions (in meters)
    /// against engineering sanity heuristics (`docs/UNITS.md`) and returns any warnings.
    pub fn check_scale_sanity(
        &self,
        part: &Part,
        extra_dims_m: &[f64],
        wheel_rim_diameter_m: Option<f64>,
        unit: LengthUnit,
    ) -> Vec<String> {
        let mut warnings = Vec::new();
        let aabb = part.bounding_box();
        let dims = aabb.dimensions();
        let extents_m = [dims[0].max(0.0), dims[1].max(0.0), dims[2].max(0.0)];

        let max_extent_m = extents_m
            .iter()
            .copied()
            .chain(extra_dims_m.iter().copied().map(|d| d.abs()))
            .fold(0.0_f64, f64::max);

        let min_positive_dim_m = extents_m
            .iter()
            .copied()
            .chain(extra_dims_m.iter().copied().map(|d| d.abs()))
            .filter(|&d| d > 0.0)
            .fold(f64::INFINITY, f64::min);

        let u_str = unit.as_str();
        let k_from_m = unit.from_meters_factor();

        if max_extent_m > 10.0 {
            warnings.push(format!(
                "SCALE_TOO_LARGE: Characteristic dimension is {:.4} m ({:.2} {u_str}) > 10.0 m. Check whether values were passed in millimeters while length_unit='m', or represent an oversized structure.",
                max_extent_m,
                max_extent_m * k_from_m
            ));
        }

        if min_positive_dim_m.is_finite() && min_positive_dim_m < 1e-4 {
            warnings.push(format!(
                "SCALE_TOO_SMALL: Characteristic dimension is {:.6e} m ({:.6} {u_str}) < 0.1 mm (1e-4 m). Check whether values were passed in meters while length_unit='mm'.",
                min_positive_dim_m,
                min_positive_dim_m * k_from_m
            ));
        }

        let vol_m3 = part.volume();
        if vol_m3 > 0.0 && !(1e-10..=100.0).contains(&vol_m3) {
            warnings.push(format!(
                "SCALE_EXTREME_VOLUME: Part volume is {:.6e} m^3 (outside [1e-10, 100.0] m^3). Verify length_unit ('{u_str}') and input dimensions.",
                vol_m3
            ));
        }

        if let Some(rim_d_m) = wheel_rim_diameter_m {
            if rim_d_m < 0.15 {
                warnings.push(format!(
                    "WHEEL_RIM_SCALE: rim_diameter is {:.4} m ({:.2} {u_str}) < 0.15 m (150 mm), which is abnormally small for a wheel rim.",
                    rim_d_m,
                    rim_d_m * k_from_m
                ));
            }
        }

        warnings
    }

    /// Attaches an interactive GUI event loop proxy to the state.
    pub fn with_gui_proxy(mut self, proxy: GuiProxy) -> Self {
        self.gui_proxy = Some(proxy);
        self
    }

    /// Configures the advertised `tools/list` profile (`OPT-02`).
    pub fn with_tool_profile(mut self, profile: ToolProfile) -> Self {
        self.tool_profile = profile;
        self
    }

    /// Sends an updated CAD solid mesh to the interactive GUI preview window if active.
    pub fn send_gui_mesh(&self, mesh: &TriangleMesh) {
        if let Some(proxy) = &self.gui_proxy {
            let _ = proxy.send_event(GuiEvent::UpdateMesh(mesh.clone()));
        }
    }

    /// Sends multi-part colored CAD meshes to the interactive GUI preview window if active.
    pub fn send_gui_colored_meshes(&self, parts: Vec<(TriangleMesh, [f32; 4])>) {
        if let Some(proxy) = &self.gui_proxy {
            if !parts.is_empty() {
                let _ = proxy.send_event(GuiEvent::UpdateColoredMeshes(parts));
            }
        }
    }

    /// Sends FEA stress colormap data and surface mesh to the interactive GUI preview window if active.
    pub fn send_gui_fea(&self, mesh: &TriangleMesh, stresses: &[f32]) {
        if let Some(proxy) = &self.gui_proxy {
            let _ = proxy.send_event(GuiEvent::UpdateFea {
                mesh: mesh.clone(),
                stresses: stresses.to_vec(),
            });
        }
    }

    /// Sends multi-body physics simulation animation frames to the interactive GUI preview window for real-time playback.
    pub fn send_gui_animation(&self, frames: Vec<TriangleMesh>, fps: f32) {
        if let Some(proxy) = &self.gui_proxy {
            let _ = proxy.send_event(GuiEvent::SetAnimation { frames, fps });
        }
    }

    /// Wraps this state into an `Arc<RwLock<EngineState>>`.
    pub fn into_shared(self) -> SharedState {
        Arc::new(RwLock::new(self))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_p5_t115_resolve_length_unit_rejects_non_string_and_allows_null_or_absent() {
        let state = EngineState::new().expect("EngineState init");
        assert_eq!(state.length_unit, LengthUnit::Mm);

        // Absent or null falls back to session default
        assert_eq!(state.resolve_length_unit(&json!({})).unwrap(), LengthUnit::Mm);
        assert_eq!(
            state.resolve_length_unit(&json!({ "length_unit": null })).unwrap(),
            LengthUnit::Mm
        );

        // Valid strings (case-insensitive)
        assert_eq!(
            state.resolve_length_unit(&json!({ "length_unit": "m" })).unwrap(),
            LengthUnit::M
        );
        assert_eq!(
            state.resolve_length_unit(&json!({ "length_unit": "MM" })).unwrap(),
            LengthUnit::Mm
        );

        // Non-null non-string values must fail with InvalidArgument
        for bad in [
            json!(["mm"]),
            json!(["m"]),
            json!(123),
            json!(true),
            json!(false),
            json!({ "unit": "mm" }),
        ] {
            let err = state
                .resolve_length_unit(&json!({ "length_unit": bad }))
                .expect_err("Expected non-string length_unit to fail");
            assert!(
                matches!(err, ServerError::InvalidArgument(_)),
                "Expected InvalidArgument, got {err:?}"
            );
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("length_unit"));
        }

        // Unsupported strings still fail with InvalidArgument
        for bad_str in ["", "   ", "inch", "cm"] {
            let err = state
                .resolve_length_unit(&json!({ "length_unit": bad_str }))
                .expect_err("Expected unsupported string length_unit to fail");
            let body = err.to_error_body();
            assert_eq!(body.code, "INVALID_ARGUMENT");
            assert_eq!(body.param.as_deref(), Some("length_unit"));
        }

        // resolve_nested_length_unit: params.length_unit=null falls through to args.length_unit
        assert_eq!(
            state
                .resolve_nested_length_unit(
                    &json!({ "length_unit": null }),
                    &json!({ "length_unit": "m" })
                )
                .unwrap(),
            LengthUnit::M
        );
        let nested_err = state
            .resolve_nested_length_unit(
                &json!({ "length_unit": null }),
                &json!({ "length_unit": ["mm"] }),
            )
            .expect_err("Expected non-string outer length_unit to fail when params.length_unit is null");
        assert_eq!(nested_err.to_error_body().code, "INVALID_ARGUMENT");
    }

    #[test]
    fn test_major15_fea_cache_lookup_explicit_missing_case_returns_none() {
        let mesh = TetrahedralMesh::from_box([0.0, 0.0, 0.0], [0.01, 0.01, 0.01], 1, 1, 1).unwrap();
        let mat = mcp_cad_core::material::MaterialRegistry::new()
            .get("steel_1045")
            .unwrap()
            .clone();
        let mut bc = mcp_cad_fea::BoundaryConditions::new();
        bc.dirichlet.push(mcp_cad_fea::DirichletConstraint::FixedAabbFace {
            face: mcp_cad_fea::AabbFace::MinX,
            tolerance: 1e-6,
            components: mcp_cad_fea::DofComponent::All,
        });
        bc.neumann.push(mcp_cad_fea::NeumannLoad::AreaForce {
            origin: [0.01, 0.005, 0.005],
            normal: [1.0, 0.0, 0.0],
            tolerance: 1e-6,
            total_force: [100.0, 0.0, 0.0],
        });
        let report = mcp_cad_fea::analyze_mesh("p1", &mesh, &mat, &bc, None).unwrap();

        let mut cache = FeaCache::default();
        cache.record("p1", 3, Some("case_a"), report, mesh);

        // Explicit existing case resolves cleanly
        assert_eq!(
            cache.lookup_case_or_latest("p1", Some("case_a")).map(|(_, rev)| rev),
            Some(3)
        );
        // Implicit (None) falls back to latest case
        assert_eq!(
            cache.lookup_case_or_latest("p1", None).map(|(_, rev)| rev),
            Some(3)
        );
        // Explicit missing case must return None (STALE), never silently substitute "case_a"
        assert!(
            cache.lookup_case_or_latest("p1", Some("case_b")).is_none(),
            "Requesting an un-run explicit fea_case must return None instead of another case"
        );
    }
}

