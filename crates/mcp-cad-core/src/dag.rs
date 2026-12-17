//! Parametric Feature Tree (DAG) for solid modeling history and re-evaluation.

use std::collections::BTreeMap;
use std::time::{SystemTime, UNIX_EPOCH};
use nalgebra::{Rotation3, Unit, Vector3};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

use crate::csg::{csg_difference, csg_intersection, csg_union};
use crate::error::CadError;
use crate::finishing::{
    add_rib_to_mesh, chamfer_mesh_edges, draft_mesh_faces, fillet_mesh_edges_advanced,
    shell_mesh_part, split_mesh_by_plane, FilletRadiusProfile, SplitKeepMode,
};
use crate::loft_sweep::{
    create_loft_mesh, create_sweep_mesh, create_thicken_surface_mesh, LoftParams, SweepParams,
};
use crate::pattern::{
    apply_circular_pattern_to_mesh, apply_linear_pattern_to_mesh, combine_meshes_disjoint_or_union,
    mirror_mesh_across_plane, normalize_dir3, rotate_point_and_dir_around_axis,
};
use crate::primitives::{
    create_box, create_cone, create_cylinder, create_helical_cutter_with_settings,
    create_helix_with_settings, create_internal_gear_with_settings, create_polygon_prism,
    create_revolve, create_sphere, create_spline_with_settings, create_spur_gear_with_settings,
    create_wheel_rim_with_settings, cut_hole_with_settings, cut_metric_thread_with_settings,
};
use crate::remesh::{create_curve_tube_with_cap_style, voxel_remesh_mesh, CurveTubeCapStyle};
use crate::sculpt::{
    apply_sculpt_stroke_to_mesh, create_sculpt_bust_blank_with_options,
    create_sculpt_clay_sphere, subdivide_mesh_watertight, SculptBrushConfig, SculptBrushType,
    SculptDyntopoConfig, SculptDyntopoMode, SculptFalloffType, SculptMaskShape, SculptStrokePoint,
    SculptSymmetryConfig,
};
use crate::sketch::{
    create_extrude_sketch_resolved, DatumPlane, ExtrudeSketchParams, ResolvedSketchPlane,
    SketchBooleanOp, SketchPlane, SketchSegment, VertexFillet,
};
use crate::tessellation::TessellationSettings;
use crate::topology::TriangleMesh;

/// Individual modeling feature operation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FeatureOp {
    /// Add a box centered at the origin.
    AddBox {
        width: f64,
        height: f64,
        depth: f64,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a cylinder centered along Z.
    AddCylinder {
        radius: f64,
        height: f64,
        #[serde(default = "default_segments")]
        segments: usize,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a regular polygonal prism (e.g. Hexagonal nut/bolt head) centered along Z.
    AddPolygonPrism {
        #[serde(default = "default_polygon_sides")]
        sides: usize,
        height: f64,
        #[serde(default)]
        width_across_flats: Option<f64>,
        #[serde(default)]
        radius: Option<f64>,
        #[serde(default)]
        chamfer: Option<f64>,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a UV sphere centered at the origin.
    AddSphere {
        radius: f64,
        #[serde(default = "default_sectors")]
        sectors: usize,
        #[serde(default = "default_stacks")]
        stacks: usize,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a cone or frustum centered along Z.
    AddCone {
        radius_bottom: f64,
        radius_top: f64,
        height: f64,
        #[serde(default = "default_segments")]
        segments: usize,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a parametric involute spur gear centered along Z.
    AddSpurGear {
        module: f64,
        teeth: usize,
        #[serde(default = "default_pressure_angle_deg")]
        pressure_angle_deg: f64,
        face_width: f64,
        #[serde(default)]
        bore_radius: Option<f64>,
        #[serde(default)]
        keyway_width: Option<f64>,
        #[serde(default)]
        keyway_depth: Option<f64>,
        #[serde(default)]
        hub_diameter: Option<f64>,
        #[serde(default)]
        hub_length: Option<f64>,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a parametric internal involute ring gear (ISO 53 / DIN 867) centered along Z.
    AddInternalGear {
        module: f64,
        teeth: usize,
        #[serde(default = "default_pressure_angle_deg")]
        pressure_angle_deg: f64,
        face_width: f64,
        #[serde(default)]
        outer_radius: Option<f64>,
        #[serde(default)]
        backlash: f64,
        #[serde(default)]
        profile_shift: f64,
        #[serde(default)]
        phase_angle_deg: f64,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a parametric involute (DIN 5480 / ISO 4156) or straight (DIN 5462) spline shaft or internal sleeve centered along Z.
    AddSpline {
        teeth: usize,
        length: f64,
        #[serde(default)]
        is_internal: bool,
        #[serde(default = "default_spline_profile")]
        profile: String,
        #[serde(default)]
        module: Option<f64>,
        #[serde(default)]
        major_radius: Option<f64>,
        #[serde(default)]
        minor_radius: Option<f64>,
        #[serde(default = "default_spline_pressure_angle_deg")]
        pressure_angle_deg: f64,
        #[serde(default)]
        tooth_width: Option<f64>,
        #[serde(default)]
        outer_radius: Option<f64>,
        #[serde(default)]
        bore_radius: Option<f64>,
        #[serde(default)]
        clearance: f64,
        #[serde(default)]
        phase_angle_deg: f64,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add or cut a solid of revolution generated by revolving a 2D profile [r, z] around the Z axis.
    AddRevolve {
        profile: Vec<[f64; 2]>,
        #[serde(default = "default_revolve_angle")]
        angle_deg: f64,
        #[serde(default = "default_segments")]
        segments: usize,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
        #[serde(default)]
        operation: SketchBooleanOp,
    },
    /// Add a parametric automotive wheel rim with stepped barrel, central hub, PCD bolt pattern, and spokes.
    AddWheelRim {
        rim_diameter: f64,
        rim_width: f64,
        #[serde(default)]
        flange_diameter: Option<f64>,
        #[serde(default)]
        hub_diameter: Option<f64>,
        #[serde(default)]
        hub_bore_diameter: Option<f64>,
        #[serde(default)]
        pcd_diameter: Option<f64>,
        #[serde(default = "default_bolt_holes_count")]
        bolt_holes_count: Option<usize>,
        #[serde(default = "default_bolt_hole_diameter")]
        bolt_hole_diameter: Option<f64>,
        #[serde(default = "default_spokes_count")]
        spokes_count: Option<usize>,
        #[serde(default)]
        spoke_width: Option<f64>,
        #[serde(default)]
        spoke_thickness: Option<f64>,
        #[serde(default)]
        offset_et: Option<f64>,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a watertight 3D helical wire / coil spring solid centered along Z.
    AddHelix {
        helix_radius: f64,
        wire_radius: f64,
        pitch: f64,
        height: f64,
        #[serde(default = "default_helix_starts")]
        starts: usize,
        #[serde(default = "default_right_hand")]
        is_right_hand: bool,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Cut a cylindrical hole from the current solid, with optional DIN 6885 keyway.
    CutHole {
        center: [f64; 3],
        normal: [f64; 3],
        radius: f64,
        depth: f64,
        #[serde(default)]
        keyway_width: Option<f64>,
        #[serde(default)]
        keyway_depth: Option<f64>,
    },
    /// Cut a helical groove (flute) into the solid.
    CutHelicalGroove {
        helix_radius: f64,
        groove_radius: f64,
        pitch: f64,
        height: f64,
        start_z: f64,
        #[serde(default = "default_starts")]
        starts: usize,
        #[serde(default = "default_right_hand")]
        is_right_hand: bool,
        #[serde(default = "default_profile_type")]
        profile_type: String,
    },
    /// Cut a real ISO 68-1 60° metric thread (external or internal) with optional 45° lead-in/lead-out chamfers.
    CutMetricThread {
        nominal_diameter: f64,
        pitch: f64,
        height: f64,
        start_z: f64,
        #[serde(default)]
        is_internal: bool,
        #[serde(default = "default_right_hand")]
        is_right_hand: bool,
        #[serde(default)]
        clearance: f64,
        #[serde(default)]
        lead_in_chamfer: Option<f64>,
        #[serde(default)]
        lead_out_chamfer: Option<f64>,
    },
    /// Subtract an arbitrary tool mesh from the solid.
    BooleanDifferenceMesh {
        tool_mesh: TriangleMesh,
    },
    /// Union an arbitrary tool mesh with the solid.
    BooleanUnionMesh {
        tool_mesh: TriangleMesh,
    },
    /// Intersect an arbitrary tool mesh with the solid.
    BooleanIntersectionMesh {
        tool_mesh: TriangleMesh,
    },
    /// Base or additive imported boundary mesh (e.g. from `import_stl`).
    ImportedMesh {
        mesh: TriangleMesh,
    },
    /// Add an isotropic subdivided icosphere clay blank for sculpting.
    AddSculptClaySphere {
        radius: f64,
        #[serde(default = "default_sculpt_subdivisions")]
        subdivisions: usize,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add an organic Z-Bust clay blank for sculpting.
    AddSculptBustBlank {
        scale: f64,
        #[serde(default = "default_sculpt_subdivisions")]
        subdivisions: usize,
        #[serde(default)]
        include_shoulders: bool,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Add a watertight swept Catmull-Rom curve tube / hair strand primitive.
    AddCurveTube {
        points: Vec<[f64; 3]>,
        #[serde(default)]
        radii: Vec<f64>,
        radius: f64,
        #[serde(default)]
        radius_end: Option<f64>,
        #[serde(default = "default_one")]
        profile_flatten: f64,
        #[serde(default = "default_curve_segments")]
        segments: usize,
        #[serde(default)]
        cap_style: CurveTubeCapStyle,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Watertight 1-to-4 subdivision with optional Taubin smoothing.
    SubdivideMesh {
        #[serde(default = "default_subdivide_iterations")]
        iterations: usize,
        #[serde(default)]
        smooth_factor: f64,
    },
    /// Watertight Surface-Nets Voxel Remesh (uniform triangles, merges overlapping geometry).
    RemeshMesh {
        voxel_size: f64,
        #[serde(default = "default_remesh_smooth")]
        smooth_iterations: usize,
        #[serde(default = "default_remesh_reproject")]
        reproject_strength: f64,
    },
    /// Apply a parametric organic sculpting brush stroke with optional Dyntopo remeshing.
    SculptStroke {
        brush: SculptBrushType,
        radius: f64,
        #[serde(default = "default_sculpt_strength")]
        strength: f64,
        #[serde(default)]
        invert: bool,
        #[serde(default)]
        falloff: SculptFalloffType,
        #[serde(default = "default_true")]
        symmetry_x: bool,
        #[serde(default)]
        symmetry_y: bool,
        #[serde(default)]
        symmetry_z: bool,
        #[serde(default = "default_radial_count")]
        radial_count: usize,
        #[serde(default = "default_true")]
        auto_subdivide: bool,
        #[serde(default = "default_true")]
        dyntopo_enabled: bool,
        #[serde(default)]
        dyntopo_mode: SculptDyntopoMode,
        #[serde(default = "default_dyntopo_detail_ratio")]
        dyntopo_detail_ratio: f64,
        #[serde(default = "default_dyntopo_constant_detail_m")]
        dyntopo_constant_detail_m: f64,
        #[serde(default = "default_dyntopo_split_factor")]
        dyntopo_split_factor: f64,
        #[serde(default = "default_dyntopo_collapse_factor")]
        dyntopo_collapse_factor: f64,
        points: Vec<SculptStrokePoint>,
        #[serde(default)]
        masks: Vec<SculptMaskShape>,
    },
    /// Apply spatial translation, rotation (RPY degrees), and scale factors.
    Transform {
        #[serde(default)]
        translation: [f64; 3],
        #[serde(default)]
        rotation_deg: [f64; 3],
        #[serde(default = "default_scale")]
        scale: [f64; 3],
    },
    /// Extrude (add, cut, or intersect) a closed 2D sketch profile (polygon or rich curve segments)
    /// with optional holes, per-vertex corner fillets, draft angle, and axial twist.
    ExtrudeSketch {
        #[serde(default)]
        profile: Vec<[f64; 2]>,
        #[serde(default)]
        segments: Vec<SketchSegment>,
        #[serde(default)]
        holes: Vec<Vec<[f64; 2]>>,
        #[serde(default)]
        hole_segments: Vec<Vec<SketchSegment>>,
        depth: f64,
        #[serde(default)]
        plane: SketchPlane,
        #[serde(default)]
        corner_fillet_radius: f64,
        #[serde(default)]
        vertex_fillets: Vec<VertexFillet>,
        #[serde(default)]
        centered: bool,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
        #[serde(default)]
        operation: SketchBooleanOp,
        #[serde(default)]
        draft_angle_deg: f64,
        #[serde(default)]
        twist_deg: f64,
        #[serde(default)]
        through_all: bool,
    },
    /// Pattern the current solid (or a specific preceding feature) along 1 or 2 linear directions.
    LinearPattern {
        direction: [f64; 3],
        count: usize,
        spacing: f64,
        #[serde(default)]
        direction_2: Option<[f64; 3]>,
        #[serde(default)]
        count_2: Option<usize>,
        #[serde(default)]
        spacing_2: Option<f64>,
        #[serde(default)]
        feature_id: Option<Uuid>,
    },
    /// Pattern the current solid (or a specific preceding feature) circularly around a 3D axis.
    CircularPattern {
        #[serde(default)]
        axis_origin: [f64; 3],
        axis_direction: [f64; 3],
        count: usize,
        #[serde(default = "default_revolve_angle")]
        total_angle_deg: f64,
        #[serde(default)]
        feature_id: Option<Uuid>,
    },
    /// Mirror the current solid across a 3D plane (optionally unioning with the original solid).
    Mirror {
        #[serde(default)]
        plane_origin: [f64; 3],
        plane_normal: [f64; 3],
        #[serde(default)]
        keep_original: bool,
    },
    /// Round (fillet) edges of the current solid with a constant or variable circular radius.
    FilletEdges {
        #[serde(default)]
        face_a: Option<String>,
        #[serde(default)]
        face_b: Option<String>,
        radius: f64,
        #[serde(default)]
        radius_end: Option<f64>,
        #[serde(default)]
        radius_points: Vec<[f64; 2]>,
        #[serde(default = "default_fillet_segments")]
        segments: usize,
    },
    /// Bevel (chamfer) edges of the current solid with a symmetric setback distance.
    ChamferEdges {
        #[serde(default)]
        face_a: Option<String>,
        #[serde(default)]
        face_b: Option<String>,
        distance: f64,
    },
    /// Hollow out the current solid leaving uniform wall thickness with selected faces opened.
    ShellPart {
        #[serde(default)]
        open_faces: Vec<String>,
        wall_thickness: f64,
    },
    /// Multi-section 3D lofted solid (optionally added, cut, or intersected with current solid).
    Loft {
        params: LoftParams,
        #[serde(default)]
        operation: SketchBooleanOp,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// 3D trajectory sweep of a closed 2D profile (optionally added, cut, or intersected).
    Sweep {
        params: SweepParams,
        #[serde(default)]
        operation: SketchBooleanOp,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Thickens an open parametric `(u, v)` 3D surface grid into a watertight solid.
    ThickenSurface {
        points_grid: Vec<Vec<[f64; 3]>>,
        thickness: f64,
        #[serde(default)]
        thickness_grid: Option<Vec<Vec<f64>>>,
        #[serde(default = "default_true")]
        symmetric: bool,
        #[serde(default)]
        operation: SketchBooleanOp,
        #[serde(default)]
        position: Option<[f64; 3]>,
        #[serde(default)]
        rotation_deg: Option<[f64; 3]>,
    },
    /// Applies mold-release draft angle to selected faces relative to a neutral plane and pull vector.
    DraftFaces {
        face_selectors: Vec<String>,
        angle_deg: f64,
        neutral_origin: [f64; 3],
        pull_direction: [f64; 3],
    },
    /// Adds a structural rib along an open 2D polyline on a sketch plane.
    AddRib {
        path_2d: Vec<[f64; 2]>,
        #[serde(default)]
        plane: SketchPlane,
        thickness: f64,
        depth: f64,
        #[serde(default)]
        draft_angle_deg: f64,
        #[serde(default)]
        centered: bool,
    },
    /// Splits the current solid by a plane and keeps the specified half-space.
    SplitBody {
        plane_origin: [f64; 3],
        plane_normal: [f64; 3],
        #[serde(default)]
        keep: SplitKeepMode,
    },
    /// Evaluates a standalone primitive/feature operation and applies a CSG boolean (`add`, `cut`, `intersect`).
    PrimitiveBoolean {
        inner: Box<FeatureOp>,
        operation: SketchBooleanOp,
    },
}

fn default_sculpt_subdivisions() -> usize {
    4
}

fn default_subdivide_iterations() -> usize {
    1
}

fn default_sculpt_strength() -> f64 {
    0.5
}

fn default_true() -> bool {
    true
}

fn default_radial_count() -> usize {
    1
}

fn default_dyntopo_detail_ratio() -> f64 {
    0.22
}

fn default_dyntopo_constant_detail_m() -> f64 {
    0.0018
}

fn default_dyntopo_split_factor() -> f64 {
    1.48
}

fn default_dyntopo_collapse_factor() -> f64 {
    0.48
}

fn default_revolve_angle() -> f64 {
    360.0
}

fn default_bolt_holes_count() -> Option<usize> {
    Some(5)
}

fn default_bolt_hole_diameter() -> Option<f64> {
    None
}

fn default_spokes_count() -> Option<usize> {
    Some(5)
}

fn default_polygon_sides() -> usize {
    6
}

fn default_pressure_angle_deg() -> f64 {
    20.0
}

fn default_spline_profile() -> String {
    "involute".to_string()
}

fn default_spline_pressure_angle_deg() -> f64 {
    30.0
}

fn default_profile_type() -> String {
    "circular".to_string()
}

fn default_segments() -> usize {
    32
}

fn default_sectors() -> usize {
    32
}

fn default_stacks() -> usize {
    16
}

fn default_starts() -> usize {
    2
}

fn default_helix_starts() -> usize {
    1
}

fn default_right_hand() -> bool {
    true
}

fn default_scale() -> [f64; 3] {
    [1.0, 1.0, 1.0]
}

fn default_fillet_segments() -> usize {
    8
}

fn default_one() -> f64 {
    1.0
}

fn default_curve_segments() -> usize {
    14
}

fn default_remesh_smooth() -> usize {
    3
}

fn default_remesh_reproject() -> f64 {
    0.25
}

#[inline]
pub(crate) fn resolve_radial_segments(
    explicit_segments: usize,
    radius: f64,
    min_segs: usize,
    settings: &TessellationSettings,
) -> usize {
    let auto_segs = settings.calculate_segments(radius);
    if explicit_segments == 0 {
        return auto_segs.max(min_segs);
    }
    let default_settings = TessellationSettings::default();
    if *settings == default_settings {
        explicit_segments.max(min_segs)
    } else if explicit_segments == default_segments() {
        auto_segs.max(min_segs)
    } else {
        let base_segs = default_settings.calculate_segments(radius).max(1);
        let scaled = ((explicit_segments as f64) * (auto_segs as f64 / base_segs as f64)).round() as usize;
        scaled.max(min_segs)
    }
}

#[inline]
pub(crate) fn resolve_revolve_segments(
    explicit_segments: usize,
    max_r: f64,
    angle_deg: f64,
    settings: &TessellationSettings,
) -> usize {
    let arc_rad = angle_deg * std::f64::consts::PI / 180.0;
    let auto_segs = settings.calculate_segments_arc(max_r, arc_rad);
    if explicit_segments == 0 {
        return auto_segs.max(3);
    }
    let default_settings = TessellationSettings::default();
    if *settings == default_settings {
        explicit_segments.max(3)
    } else if explicit_segments == default_segments() {
        auto_segs.max(3)
    } else {
        let base_segs = default_settings.calculate_segments_arc(max_r, arc_rad).max(1);
        let scaled = ((explicit_segments as f64) * (auto_segs as f64 / base_segs as f64)).round() as usize;
        scaled.max(3)
    }
}

#[inline]
pub(crate) fn resolve_sphere_resolution(
    explicit_sectors: usize,
    explicit_stacks: usize,
    radius: f64,
    settings: &TessellationSettings,
) -> (usize, usize) {
    let (auto_sec, auto_stk) = settings.calculate_sphere_resolution(radius);
    let default_settings = TessellationSettings::default();
    let (def_sec, def_stk) = default_settings.calculate_sphere_resolution(radius);

    let sec = if explicit_sectors == 0 {
        auto_sec.max(3)
    } else if *settings == default_settings {
        explicit_sectors.max(3)
    } else if explicit_sectors == default_sectors() {
        auto_sec.max(3)
    } else {
        let scaled = ((explicit_sectors as f64) * (auto_sec as f64 / def_sec.max(1) as f64)).round() as usize;
        scaled.max(3)
    };

    let stk = if explicit_stacks == 0 {
        auto_stk.max(2)
    } else if *settings == default_settings {
        explicit_stacks.max(2)
    } else if explicit_stacks == default_stacks() {
        auto_stk.max(2)
    } else {
        let scaled = ((explicit_stacks as f64) * (auto_stk as f64 / def_stk.max(1) as f64)).round() as usize;
        scaled.max(2)
    };

    (sec, stk)
}

#[inline]
fn apply_pos_rot(
    mesh: &mut TriangleMesh,
    position: &Option<[f64; 3]>,
    rotation_deg: &Option<[f64; 3]>,
) {
    let pos = position.unwrap_or([0.0, 0.0, 0.0]);
    let rot = rotation_deg.unwrap_or([0.0, 0.0, 0.0]);
    if pos != [0.0, 0.0, 0.0] || rot != [0.0, 0.0, 0.0] {
        mesh.transform(pos, rot);
    }
}

fn normalize_feature_slug(name: &str) -> String {
    let mut slug = String::with_capacity(name.len());
    let mut prev_underscore = true;
    for ch in name.chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !prev_underscore {
            slug.push('_');
            prev_underscore = true;
        }
    }
    while slug.ends_with('_') {
        slug.pop();
    }
    slug
}

fn push_unique_alias(aliases: &mut Vec<String>, candidate: String) {
    if !aliases.iter().any(|a| a.eq_ignore_ascii_case(&candidate)) {
        aliases.push(candidate);
    }
}

fn tag_node_faces(mesh: &mut TriangleMesh, node: &FeatureNode, node_idx: usize) {
    if mesh.faces.is_empty() {
        return;
    }
    let uuid_str = node.id.to_string();
    let idx_prefix = format!("feat_{node_idx}");
    let slug = normalize_feature_slug(&node.name);

    for face in &mut mesh.faces {
        face.origin_feature = Some(uuid_str.clone());
        let role = face.role.clone();
        if node_idx == 0 {
            face.name = role.clone();
        } else {
            push_unique_alias(&mut face.aliases, role.clone());
            face.name = format!("{idx_prefix}:{role}");
        }
        push_unique_alias(&mut face.aliases, format!("{idx_prefix}:{role}"));
        if !slug.is_empty() {
            push_unique_alias(&mut face.aliases, format!("{slug}:{role}"));
        }
        push_unique_alias(&mut face.aliases, format!("{uuid_str}:{role}"));
    }
}

fn tag_new_cutter_faces(
    mesh: &mut TriangleMesh,
    prev_max_id: u32,
    node: &FeatureNode,
    node_idx: usize,
) {
    let uuid_str = node.id.to_string();
    let idx_prefix = format!("feat_{node_idx}");
    let slug = normalize_feature_slug(&node.name);

    for face in &mut mesh.faces {
        if face.id <= prev_max_id {
            continue;
        }
        if face.origin_feature.is_none() {
            face.origin_feature = Some(uuid_str.clone());
        }
        let role = face.role.clone();
        push_unique_alias(&mut face.aliases, role.clone());
        push_unique_alias(&mut face.aliases, format!("{role}:{idx_prefix}"));
        push_unique_alias(&mut face.aliases, format!("{idx_prefix}:{role}"));
        push_unique_alias(&mut face.aliases, format!("{role}:{node_idx}"));
        push_unique_alias(&mut face.aliases, format!("cut:{idx_prefix}:{role}"));
        if !slug.is_empty() {
            push_unique_alias(&mut face.aliases, format!("{role}:{slug}"));
            push_unique_alias(&mut face.aliases, format!("{slug}:{role}"));
        }
        push_unique_alias(&mut face.aliases, format!("{role}:{uuid_str}"));
        push_unique_alias(&mut face.aliases, format!("{uuid_str}:{role}"));

        if role.starts_with("hole_") || role.starts_with("keyway_") || role.starts_with("helical_")
        {
            face.name = format!("{role}:{idx_prefix}");
        }
    }
}

/// Evaluates a standalone primitive/sketch feature op into `(mesh, boolean_op)`,
/// returning `Ok(None)` for non-primitive operations.
fn build_standalone_feature_mesh(
    op: &FeatureOp,
    settings: &TessellationSettings,
    datums: Option<&BTreeMap<String, DatumPlane>>,
    current_mesh: Option<&TriangleMesh>,
) -> Result<Option<(TriangleMesh, SketchBooleanOp)>, CadError> {
    match op {
        FeatureOp::AddBox {
            width,
            height,
            depth,
            position,
            rotation_deg,
        } => {
            if !width.is_finite()
                || !height.is_finite()
                || !depth.is_finite()
                || *width <= 0.0
                || *height <= 0.0
                || *depth <= 0.0
            {
                return Err(CadError::InvalidParameter(format!(
                    "Box dimensions must be positive, got: {}x{}x{}",
                    width, height, depth
                )));
            }
            let mut mesh = create_box(*width, *height, *depth);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::AddCylinder {
            radius,
            height,
            segments,
            position,
            rotation_deg,
        } => {
            if !radius.is_finite() || !height.is_finite() || *radius <= 0.0 || *height <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Cylinder radius and height must be positive, got: r={}, h={}",
                    radius, height
                )));
            }
            let segs = resolve_radial_segments(*segments, *radius, 8, settings);
            let mut mesh = create_cylinder(*radius, *height, segs);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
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
            if *sides < 3 {
                return Err(CadError::InvalidParameter(format!(
                    "Polygon prism sides must be at least 3, got: {}",
                    sides
                )));
            }
            if !height.is_finite() || *height <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Polygon prism height must be positive, got: {}",
                    height
                )));
            }
            if let Some(w) = width_across_flats {
                if !w.is_finite() || *w <= 0.0 {
                    return Err(CadError::InvalidParameter(format!(
                        "Polygon prism width_across_flats must be positive, got: {}",
                        w
                    )));
                }
            }
            if let Some(r) = radius {
                if !r.is_finite() || *r <= 0.0 {
                    return Err(CadError::InvalidParameter(format!(
                        "Polygon prism radius must be positive, got: {}",
                        r
                    )));
                }
            }
            if let Some(c) = chamfer {
                if !c.is_finite() || *c < 0.0 {
                    return Err(CadError::InvalidParameter(format!(
                        "Polygon prism chamfer must be non-negative, got: {}",
                        c
                    )));
                }
            }
            let has_waf = width_across_flats.map(|w| w > 0.0).unwrap_or(false);
            let has_r = radius.map(|r| r > 0.0).unwrap_or(false);
            if !has_waf && !has_r {
                return Err(CadError::InvalidParameter(
                    "Polygon prism requires either positive width_across_flats or radius".into(),
                ));
            }
            let mut mesh =
                create_polygon_prism(*sides, *height, *width_across_flats, *radius, *chamfer);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::AddSphere {
            radius,
            sectors,
            stacks,
            position,
            rotation_deg,
        } => {
            if !radius.is_finite() || *radius <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Sphere radius must be positive, got: r={}",
                    radius
                )));
            }
            let (sec, stk) = resolve_sphere_resolution(*sectors, *stacks, *radius, settings);
            let mut mesh = create_sphere(*radius, sec, stk);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::AddCone {
            radius_bottom,
            radius_top,
            height,
            segments,
            position,
            rotation_deg,
        } => {
            if !height.is_finite()
                || !radius_bottom.is_finite()
                || !radius_top.is_finite()
                || *height <= 0.0
                || (*radius_bottom <= 0.0 && *radius_top <= 0.0)
                || *radius_bottom < 0.0
                || *radius_top < 0.0
            {
                return Err(CadError::InvalidParameter(format!(
                    "Cone dimensions invalid: r_bot={}, r_top={}, h={}",
                    radius_bottom, radius_top, height
                )));
            }
            let max_r = radius_bottom.max(*radius_top);
            let segs = resolve_radial_segments(*segments, max_r, 3, settings);
            let mut mesh = create_cone(*radius_bottom, *radius_top, *height, segs);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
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
            if !module.is_finite()
                || !face_width.is_finite()
                || !pressure_angle_deg.is_finite()
                || *module <= 0.0
                || *teeth < 3
                || *face_width <= 0.0
            {
                return Err(CadError::InvalidParameter(format!(
                    "Spur gear parameters invalid: module={}, teeth={}, face_width={}",
                    module, teeth, face_width
                )));
            }
            // P5-T126: same range as the MCP contract in `cad.rs` (no silent 20 deg fallback).
            if *pressure_angle_deg <= 0.0 || *pressure_angle_deg >= 90.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Spur gear parameter 'pressure_angle_deg' must be in range (0.0, 90.0) degrees, got {}",
                    pressure_angle_deg
                )));
            }
            let mut mesh = create_spur_gear_with_settings(
                *module,
                *teeth,
                *pressure_angle_deg,
                *face_width,
                *bore_radius,
                *keyway_width,
                *keyway_depth,
                *hub_diameter,
                *hub_length,
                settings,
            );
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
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
            if !module.is_finite()
                || !face_width.is_finite()
                || !pressure_angle_deg.is_finite()
                || *module <= 0.0
                || *teeth < 6
                || *face_width <= 0.0
            {
                return Err(CadError::InvalidParameter(format!(
                    "Internal gear parameters invalid: module={}, teeth={} (>= 6), face_width={}",
                    module, teeth, face_width
                )));
            }
            if *pressure_angle_deg <= 0.0 || *pressure_angle_deg >= 90.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Internal gear parameter 'pressure_angle_deg' must be in (0.0, 90.0) degrees, got {}",
                    pressure_angle_deg
                )));
            }
            let mut mesh = create_internal_gear_with_settings(
                *module,
                *teeth,
                *pressure_angle_deg,
                *face_width,
                *outer_radius,
                *backlash,
                *profile_shift,
                *phase_angle_deg,
                settings,
            );
            if mesh.is_empty() {
                return Err(CadError::InvalidParameter(
                    "Internal gear parameters produced empty geometry (check outer_radius > root_radius)".into(),
                ));
            }
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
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
            if !length.is_finite() || *length <= 0.0 || *teeth < 3 {
                return Err(CadError::InvalidParameter(format!(
                    "Spline parameters invalid: teeth={} (>= 3), length={} (> 0)",
                    teeth, length
                )));
            }
            let mut mesh = create_spline_with_settings(
                *teeth,
                *length,
                *is_internal,
                profile,
                *module,
                *major_radius,
                *minor_radius,
                *pressure_angle_deg,
                *tooth_width,
                *outer_radius,
                *bore_radius,
                *clearance,
                *phase_angle_deg,
                settings,
            );
            if mesh.is_empty() {
                return Err(CadError::InvalidParameter(
                    "Spline parameters produced empty geometry (check module or major_radius/minor_radius)".into(),
                ));
            }
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::AddRevolve {
            profile,
            angle_deg,
            segments,
            position,
            rotation_deg,
            operation,
        } => {
            if profile.len() < 3 {
                return Err(CadError::InvalidParameter(
                    "Revolve profile must contain at least 3 points [r, z]".into(),
                ));
            }
            if !angle_deg.is_finite() || *angle_deg <= 0.0 || *angle_deg > 360.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Revolve angle_deg must be in (0, 360], got: {}",
                    angle_deg
                )));
            }
            if *segments != 0 && *segments < 3 {
                return Err(CadError::InvalidParameter(format!(
                    "Revolve segments must be >= 3 (or 0 for auto), got: {}",
                    segments
                )));
            }
            if profile
                .iter()
                .any(|p| !p[0].is_finite() || !p[1].is_finite() || p[0] < -1e-9)
            {
                return Err(CadError::InvalidParameter(
                    "Revolve profile radius r must be non-negative (r >= 0)".into(),
                ));
            }
            let n_pts = profile.len();
            let segments_intersect_2d =
                |a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]| -> bool {
                    let ccw = |p1: [f64; 2], p2: [f64; 2], p3: [f64; 2]| -> f64 {
                        (p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0])
                    };
                    let d1 = ccw(a, b, c);
                    let d2 = ccw(a, b, d);
                    let d3 = ccw(c, d, a);
                    let d4 = ccw(c, d, b);
                    ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12))
                        && ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12))
                };
            for i in 0..n_pts {
                let i_next = (i + 1) % n_pts;
                for j in (i + 2)..n_pts {
                    let j_next = (j + 1) % n_pts;
                    if i == 0 && j_next == 0 {
                        continue;
                    }
                    if segments_intersect_2d(
                        profile[i],
                        profile[i_next],
                        profile[j],
                        profile[j_next],
                    ) {
                        return Err(CadError::InvalidParameter(
                            "Revolve 2D profile is self-intersecting in the (r, z) plane".into(),
                        ));
                    }
                }
            }
            let max_r = profile.iter().map(|p| p[0].abs()).fold(0.0, f64::max);
            let segs = resolve_revolve_segments(*segments, max_r, *angle_deg, settings);
            let mut mesh = create_revolve(profile, *angle_deg, segs);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, *operation)))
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
            if !rim_diameter.is_finite()
                || !rim_width.is_finite()
                || *rim_diameter <= 0.0
                || *rim_width <= 0.0
            {
                return Err(CadError::InvalidParameter(format!(
                    "Wheel rim diameter and width must be positive: dia={}, width={}",
                    rim_diameter, rim_width
                )));
            }
            let mut mesh = create_wheel_rim_with_settings(
                *rim_diameter,
                *rim_width,
                *flange_diameter,
                *hub_diameter,
                *hub_bore_diameter,
                *pcd_diameter,
                *bolt_holes_count,
                *bolt_hole_diameter,
                *spokes_count,
                *spoke_width,
                *spoke_thickness,
                *offset_et,
                settings,
            );
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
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
            if !helix_radius.is_finite()
                || !wire_radius.is_finite()
                || !pitch.is_finite()
                || !height.is_finite()
                || *helix_radius <= 0.0
                || *wire_radius <= 0.0
                || *pitch <= 0.0
                || *height <= 0.0
            {
                return Err(CadError::InvalidParameter(format!(
                    "Helix parameters must be positive and finite: helix_radius={}, wire_radius={}, pitch={}, height={}",
                    helix_radius, wire_radius, pitch, height
                )));
            }
            let num_starts = (*starts).max(1);
            if *wire_radius >= *helix_radius - 1e-9 {
                return Err(CadError::InvalidParameter(format!(
                    "Helix wire_radius ({}) must be strictly smaller than helix_radius ({}) to avoid inner self-intersection",
                    wire_radius, helix_radius
                )));
            }
            let pitch_per_start = *pitch / (num_starts as f64);
            if 2.0 * *wire_radius >= pitch_per_start - 1e-9 {
                return Err(CadError::InvalidParameter(format!(
                    "Helix pitch per start ({:.6} m) must be strictly greater than wire diameter 2*wire_radius ({:.6} m) to avoid coil self-intersection",
                    pitch_per_start,
                    2.0 * *wire_radius
                )));
            }
            let mut mesh = create_helix_with_settings(
                *helix_radius,
                *wire_radius,
                *pitch,
                *height,
                num_starts,
                *is_right_hand,
                settings,
            );
            if mesh.is_empty() {
                return Err(CadError::EvaluationError(
                    "Helix generator produced an empty mesh".into(),
                ));
            }
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::AddSculptClaySphere {
            radius,
            subdivisions,
            position,
            rotation_deg,
        } => {
            if !radius.is_finite() || *radius <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Sculpt clay sphere radius must be positive, got: {radius}"
                )));
            }
            let mut mesh = create_sculpt_clay_sphere(*radius, *subdivisions);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::AddSculptBustBlank {
            scale,
            subdivisions,
            include_shoulders,
            position,
            rotation_deg,
        } => {
            if !scale.is_finite() || *scale <= 0.0 {
                return Err(CadError::InvalidParameter(format!(
                    "Sculpt bust blank scale must be positive, got: {scale}"
                )));
            }
            let mut mesh =
                create_sculpt_bust_blank_with_options(*scale, *subdivisions, *include_shoulders);
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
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
            let mut mesh = create_curve_tube_with_cap_style(
                points,
                radii,
                *radius,
                *radius_end,
                *profile_flatten,
                *segments,
                8,
                *cap_style,
            )?;
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, SketchBooleanOp::Add)))
        }
        FeatureOp::PrimitiveBoolean { inner, operation } => {
            if let Some((mesh, _)) =
                build_standalone_feature_mesh(inner, settings, datums, current_mesh)?
            {
                Ok(Some((mesh, *operation)))
            } else {
                Err(CadError::InvalidParameter(
                    "PrimitiveBoolean inner operation must be a standalone geometry feature".into(),
                ))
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
            let mut resolved_plane = plane.resolve(datums, current_mesh)?;
            let mut eff_depth = *depth;
            let mut eff_centered = *centered;

            if *operation == SketchBooleanOp::Cut && *through_all {
                let target = current_mesh.ok_or_else(|| {
                    CadError::EvaluationError("Cannot perform through_all ExtrudeCut on empty solid".into())
                })?;
                if target.vertices.is_empty() {
                    return Err(CadError::EvaluationError(
                        "Cannot perform through_all ExtrudeCut on empty solid".into(),
                    ));
                }
                let origin = resolved_plane.origin();
                let normal = resolved_plane.normal();
                let mut w_min = f64::INFINITY;
                let mut w_max = f64::NEG_INFINITY;
                for v in &target.vertices {
                    let w = (v.position[0] - origin[0]) * normal[0]
                        + (v.position[1] - origin[1]) * normal[1]
                        + (v.position[2] - origin[2]) * normal[2];
                    w_min = w_min.min(w);
                    w_max = w_max.max(w);
                }
                let span = (w_max - w_min).max(1e-4);
                let margin = (span * 0.05).max(1e-3);
                let shifted = resolved_plane.to_datum_plane().offset(w_min - margin);
                resolved_plane = ResolvedSketchPlane::Datum(shifted);
                eff_depth = span + 2.0 * margin;
                eff_centered = false;
            } else if *operation == SketchBooleanOp::Cut
                && !*centered
                && matches!(plane, SketchPlane::FaceRef { .. })
            {
                let margin_eps = (eff_depth * 0.01).clamp(1e-5, 5e-4);
                let shifted = resolved_plane.to_datum_plane().offset(-eff_depth);
                resolved_plane = ResolvedSketchPlane::Datum(shifted);
                eff_depth += margin_eps;
                eff_centered = false;
            }

            let mut mesh = create_extrude_sketch_resolved(
                &ExtrudeSketchParams {
                    profile,
                    segments,
                    holes,
                    hole_segments,
                    depth: eff_depth,
                    resolved_plane,
                    corner_fillet_radius: *corner_fillet_radius,
                    vertex_fillets,
                    centered: eff_centered,
                    draft_angle_deg: *draft_angle_deg,
                    twist_deg: *twist_deg,
                },
                settings,
            )?;
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, *operation)))
        }
        FeatureOp::Loft {
            params,
            operation,
            position,
            rotation_deg,
        } => {
            let mut mesh = create_loft_mesh(params, datums, current_mesh, settings)?;
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, *operation)))
        }
        FeatureOp::Sweep {
            params,
            operation,
            position,
            rotation_deg,
        } => {
            let mut mesh = create_sweep_mesh(params, settings)?;
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, *operation)))
        }
        FeatureOp::ThickenSurface {
            points_grid,
            thickness,
            thickness_grid,
            symmetric,
            operation,
            position,
            rotation_deg,
        } => {
            let mut mesh = create_thicken_surface_mesh(
                points_grid,
                *thickness,
                thickness_grid.as_deref(),
                *symmetric,
            )?;
            apply_pos_rot(&mut mesh, position, rotation_deg);
            Ok(Some((mesh, *operation)))
        }
        _ => Ok(None),
    }
}

fn resolve_pattern_target_node(
    nodes: &[FeatureNode],
    current_idx: usize,
    target_id: Uuid,
) -> Result<&FeatureNode, CadError> {
    if let Some(target) = nodes[..current_idx].iter().find(|n| n.id == target_id) {
        if !target.enabled {
            return Err(CadError::InvalidParameter(format!(
                "Pattern target feature_id '{}' ({}) is disabled",
                target.name, target_id
            )));
        }
        return Ok(target);
    }
    if nodes[current_idx..].iter().any(|n| n.id == target_id) {
        return Err(CadError::InvalidParameter(format!(
            "Pattern target feature_id '{target_id}' must precede the pattern feature in the DAG"
        )));
    }
    Err(CadError::FeatureNotFound(target_id))
}

fn validate_linear_pattern_grid(
    dir1: [f64; 3],
    count1: usize,
    spacing1: f64,
    dir2: Option<[f64; 3]>,
    count2: Option<usize>,
    spacing2: Option<f64>,
) -> Result<(Vector3<f64>, Vector3<f64>, usize, f64), CadError> {
    if count1 < 2 {
        return Err(CadError::InvalidParameter(format!(
            "Linear pattern count must be >= 2, got {count1}"
        )));
    }
    if !spacing1.is_finite() || spacing1 <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "Linear pattern spacing must be finite and > 0, got {spacing1}"
        )));
    }
    let u1 = normalize_dir3(dir1, "Linear pattern direction")?;
    let (u2, c2, s2) = match (dir2, count2, spacing2) {
        (None, None, None) => (Vector3::zeros(), 1usize, 0.0),
        (Some(d2), Some(n2), Some(sp2)) => {
            if n2 < 2 {
                return Err(CadError::InvalidParameter(format!(
                    "Linear pattern count_2 must be >= 2, got {n2}"
                )));
            }
            if !sp2.is_finite() || sp2 <= 1e-12 {
                return Err(CadError::InvalidParameter(format!(
                    "Linear pattern spacing_2 must be finite and > 0, got {sp2}"
                )));
            }
            (normalize_dir3(d2, "Linear pattern direction_2")?, n2, sp2)
        }
        _ => {
            return Err(CadError::InvalidParameter(
                "Linear pattern 2D grid requires all of direction_2, count_2, and spacing_2".into(),
            ));
        }
    };
    Ok((u1, u2, c2, s2))
}

#[allow(clippy::too_many_arguments)]
fn evaluate_targeted_linear_pattern(
    nodes: &[FeatureNode],
    current_idx: usize,
    pattern_node: &FeatureNode,
    pattern_node_idx: usize,
    mesh: &TriangleMesh,
    target_id: Uuid,
    dir1: [f64; 3],
    count1: usize,
    spacing1: f64,
    dir2: Option<[f64; 3]>,
    count2: Option<usize>,
    spacing2: Option<f64>,
    settings: &TessellationSettings,
    datums: Option<&BTreeMap<String, DatumPlane>>,
) -> Result<TriangleMesh, CadError> {
    let target = resolve_pattern_target_node(nodes, current_idx, target_id)?;
    let (u1, u2, c2, s2) =
        validate_linear_pattern_grid(dir1, count1, spacing1, dir2, count2, spacing2)?;

    if let FeatureOp::CutHole {
        center,
        normal,
        radius,
        depth,
        keyway_width,
        keyway_depth,
    } = &target.op
    {
        let mut out_mesh = mesh.clone();
        let prev_max_id = out_mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
        for j in 0..c2 {
            for i in 0..count1 {
                if i == 0 && j == 0 {
                    continue;
                }
                let offset = u1 * ((i as f64) * spacing1) + u2 * ((j as f64) * s2);
                let new_center = [
                    center[0] + offset.x,
                    center[1] + offset.y,
                    center[2] + offset.z,
                ];
                out_mesh = cut_hole_with_settings(
                    &out_mesh,
                    new_center,
                    *normal,
                    *radius,
                    *depth,
                    *keyway_width,
                    *keyway_depth,
                    settings,
                );
            }
        }
        tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
        return Ok(out_mesh);
    }

    let collect_translated_copies = |base: &TriangleMesh| -> TriangleMesh {
        let mut acc = TriangleMesh::empty();
        for j in 0..c2 {
            for i in 0..count1 {
                if i == 0 && j == 0 {
                    continue;
                }
                let offset = u1 * ((i as f64) * spacing1) + u2 * ((j as f64) * s2);
                let mut copy = base.clone();
                copy.translate([offset.x, offset.y, offset.z]);
                acc = combine_meshes_disjoint_or_union(&acc, &copy);
            }
        }
        acc
    };

    if let Some((base_mesh, bool_op)) =
        build_standalone_feature_mesh(&target.op, settings, datums, Some(mesh))?
    {
        let mut copies = collect_translated_copies(&base_mesh);
        return match bool_op {
            SketchBooleanOp::Add => {
                tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
                Ok(csg_union(mesh, &copies))
            }
            SketchBooleanOp::Cut => {
                let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
                let mut out_mesh = csg_difference(mesh, &copies);
                tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
                Ok(out_mesh)
            }
            SketchBooleanOp::Intersect => {
                let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
                let mut out_mesh = csg_intersection(mesh, &copies);
                tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
                Ok(out_mesh)
            }
        };
    }

    match &target.op {
        FeatureOp::BooleanUnionMesh { tool_mesh } | FeatureOp::ImportedMesh { mesh: tool_mesh } => {
            let mut copies = collect_translated_copies(tool_mesh);
            tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
            Ok(csg_union(mesh, &copies))
        }
        FeatureOp::BooleanDifferenceMesh { tool_mesh } => {
            let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
            let mut copies = collect_translated_copies(tool_mesh);
            tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
            let mut out_mesh = csg_difference(mesh, &copies);
            tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
            Ok(out_mesh)
        }
        FeatureOp::CutHelicalGroove {
            helix_radius,
            groove_radius,
            pitch,
            height,
            start_z,
            starts,
            is_right_hand,
            profile_type,
        } => {
            let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
            let turns = *height / *pitch;
            let tool = create_helical_cutter_with_settings(
                *helix_radius,
                *groove_radius,
                *pitch,
                *height,
                *start_z,
                *starts,
                *is_right_hand,
                turns,
                profile_type,
                settings,
            );
            let mut copies = collect_translated_copies(&tool);
            tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
            let mut out_mesh = csg_difference(mesh, &copies);
            tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
            Ok(out_mesh)
        }
        _ => Err(CadError::InvalidParameter(format!(
            "Feature '{}' ({}) cannot be individually patterned; omit feature_id to pattern the entire solid",
            target.name, target_id
        ))),
    }
}

#[allow(clippy::too_many_arguments)]
fn evaluate_targeted_circular_pattern(
    nodes: &[FeatureNode],
    current_idx: usize,
    pattern_node: &FeatureNode,
    pattern_node_idx: usize,
    mesh: &TriangleMesh,
    target_id: Uuid,
    axis_origin: [f64; 3],
    axis_direction: [f64; 3],
    count: usize,
    total_angle_deg: f64,
    settings: &TessellationSettings,
    datums: Option<&BTreeMap<String, DatumPlane>>,
) -> Result<TriangleMesh, CadError> {
    let target = resolve_pattern_target_node(nodes, current_idx, target_id)?;
    if count < 2 {
        return Err(CadError::InvalidParameter(format!(
            "Circular pattern count must be >= 2, got {count}"
        )));
    }
    if axis_origin.iter().any(|v| !v.is_finite()) {
        return Err(CadError::InvalidParameter(
            "Circular pattern axis_origin contains non-finite coordinates".into(),
        ));
    }
    if !total_angle_deg.is_finite()
        || total_angle_deg.abs() <= 1e-9
        || total_angle_deg.abs() > 360.0 + 1e-9
    {
        return Err(CadError::InvalidParameter(format!(
            "Circular pattern total_angle_deg must be in (0, 360] degrees (or [-360, 0)), got {total_angle_deg}"
        )));
    }
    let axis_unit = Unit::new_normalize(normalize_dir3(
        axis_direction,
        "Circular pattern axis_direction",
    )?);
    let origin = Vector3::new(axis_origin[0], axis_origin[1], axis_origin[2]);
    let full_circle = (total_angle_deg.abs() - 360.0).abs() <= 1e-6;
    let step_deg = if full_circle {
        total_angle_deg / (count as f64)
    } else {
        total_angle_deg / ((count - 1) as f64)
    };

    if let FeatureOp::CutHole {
        center,
        normal,
        radius,
        depth,
        keyway_width,
        keyway_depth,
    } = &target.op
    {
        let mut out_mesh = mesh.clone();
        let prev_max_id = out_mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
        for k in 1..count {
            let angle_rad = ((k as f64) * step_deg).to_radians();
            let (new_center, new_normal) = rotate_point_and_dir_around_axis(
                *center,
                *normal,
                axis_origin,
                &axis_unit,
                angle_rad,
            );
            out_mesh = cut_hole_with_settings(
                &out_mesh,
                new_center,
                new_normal,
                *radius,
                *depth,
                *keyway_width,
                *keyway_depth,
                settings,
            );
        }
        tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
        return Ok(out_mesh);
    }

    let collect_rotated_copies = |base: &TriangleMesh| -> TriangleMesh {
        let mut acc = TriangleMesh::empty();
        for k in 1..count {
            let angle_rad = ((k as f64) * step_deg).to_radians();
            let rot = Rotation3::from_axis_angle(&axis_unit, angle_rad);
            let shift = origin - rot * origin;
            let mut copy = base.clone();
            copy.apply_rot_and_shift(&rot, &shift);
            acc = combine_meshes_disjoint_or_union(&acc, &copy);
        }
        acc
    };

    if let Some((base_mesh, bool_op)) =
        build_standalone_feature_mesh(&target.op, settings, datums, Some(mesh))?
    {
        let mut copies = collect_rotated_copies(&base_mesh);
        return match bool_op {
            SketchBooleanOp::Add => {
                tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
                Ok(csg_union(mesh, &copies))
            }
            SketchBooleanOp::Cut => {
                let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
                let mut out_mesh = csg_difference(mesh, &copies);
                tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
                Ok(out_mesh)
            }
            SketchBooleanOp::Intersect => {
                let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
                let mut out_mesh = csg_intersection(mesh, &copies);
                tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
                Ok(out_mesh)
            }
        };
    }

    match &target.op {
        FeatureOp::BooleanUnionMesh { tool_mesh } | FeatureOp::ImportedMesh { mesh: tool_mesh } => {
            let mut copies = collect_rotated_copies(tool_mesh);
            tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
            Ok(csg_union(mesh, &copies))
        }
        FeatureOp::BooleanDifferenceMesh { tool_mesh } => {
            let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
            let mut copies = collect_rotated_copies(tool_mesh);
            tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
            let mut out_mesh = csg_difference(mesh, &copies);
            tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
            Ok(out_mesh)
        }
        FeatureOp::CutHelicalGroove {
            helix_radius,
            groove_radius,
            pitch,
            height,
            start_z,
            starts,
            is_right_hand,
            profile_type,
        } => {
            let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
            let turns = *height / *pitch;
            let tool = create_helical_cutter_with_settings(
                *helix_radius,
                *groove_radius,
                *pitch,
                *height,
                *start_z,
                *starts,
                *is_right_hand,
                turns,
                profile_type,
                settings,
            );
            let mut copies = collect_rotated_copies(&tool);
            tag_node_faces(&mut copies, pattern_node, pattern_node_idx);
            let mut out_mesh = csg_difference(mesh, &copies);
            tag_new_cutter_faces(&mut out_mesh, prev_max_id, pattern_node, pattern_node_idx);
            Ok(out_mesh)
        }
        _ => Err(CadError::InvalidParameter(format!(
            "Feature '{}' ({}) cannot be individually patterned; omit feature_id to pattern the entire solid",
            target.name, target_id
        ))),
    }
}

/// A node in the parametric history tree.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureNode {
    /// Unique identifier for this feature node.
    pub id: Uuid,
    /// User-friendly label or name of the operation.
    pub name: String,
    /// The operation and its geometric parameters.
    pub op: FeatureOp,
    /// Creation timestamp (Unix epoch seconds).
    pub created_at: u64,
    /// Whether this feature is currently active during DAG evaluation.
    pub enabled: bool,
}

impl FeatureNode {
    /// Creates a new feature node with an auto-generated UUID v4.
    pub fn new(name: impl Into<String>, op: FeatureOp) -> Self {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);

        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            op,
            created_at: now,
            enabled: true,
        }
    }
}

/// Parametric history DAG (Feature Tree) of a CAD part.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FeatureTree {
    /// Sequential list of parametric operations.
    pub nodes: Vec<FeatureNode>,
}

fn default_feature_name(op: &FeatureOp) -> String {
    match op {
        FeatureOp::AddBox { .. } => "Box".to_string(),
        FeatureOp::AddCylinder { .. } => "Cylinder".to_string(),
        FeatureOp::AddPolygonPrism { .. } => "Polygon Prism".to_string(),
        FeatureOp::AddSphere { .. } => "Sphere".to_string(),
        FeatureOp::AddCone { .. } => "Cone".to_string(),
        FeatureOp::AddSpurGear { .. } => "Spur Gear".to_string(),
        FeatureOp::AddInternalGear { .. } => "Internal Gear".to_string(),
        FeatureOp::AddSpline { is_internal, .. } => {
            if *is_internal {
                "Internal Spline".to_string()
            } else {
                "External Spline".to_string()
            }
        }
        FeatureOp::AddRevolve { .. } => "Revolve".to_string(),
        FeatureOp::AddWheelRim { .. } => "Wheel Rim".to_string(),
        FeatureOp::AddHelix { .. } => "Helix".to_string(),
        FeatureOp::CutHole { .. } => "Cut Hole".to_string(),
        FeatureOp::CutHelicalGroove { .. } => "Cut Helical Groove".to_string(),
        FeatureOp::CutMetricThread {
            nominal_diameter,
            pitch,
            ..
        } => format!(
            "Metric Thread (M{:.3}x{:.3})",
            nominal_diameter * 1000.0,
            pitch * 1000.0
        ),
        FeatureOp::BooleanDifferenceMesh { .. } => "Boolean Difference Mesh".to_string(),
        FeatureOp::BooleanUnionMesh { .. } => "Boolean Union Mesh".to_string(),
        FeatureOp::BooleanIntersectionMesh { .. } => "Boolean Intersection Mesh".to_string(),
        FeatureOp::ImportedMesh { .. } => "Imported Mesh".to_string(),
        FeatureOp::AddSculptClaySphere { .. } => "Sculpt Clay Sphere".to_string(),
        FeatureOp::AddSculptBustBlank { .. } => "Sculpt Bust Blank".to_string(),
        FeatureOp::AddCurveTube { .. } => "Curve Tube".to_string(),
        FeatureOp::SubdivideMesh { .. } => "Subdivide Mesh".to_string(),
        FeatureOp::RemeshMesh { .. } => "Voxel Remesh".to_string(),
        FeatureOp::SculptStroke { .. } => "Sculpt Stroke".to_string(),
        FeatureOp::Transform { .. } => "Transform".to_string(),
        FeatureOp::ExtrudeSketch { .. } => "Extrude Sketch".to_string(),
        FeatureOp::LinearPattern { .. } => "Linear Pattern".to_string(),
        FeatureOp::CircularPattern { .. } => "Circular Pattern".to_string(),
        FeatureOp::Mirror { .. } => "Mirror".to_string(),
        FeatureOp::FilletEdges { .. } => "Fillet Edges".to_string(),
        FeatureOp::ChamferEdges { .. } => "Chamfer Edges".to_string(),
        FeatureOp::ShellPart { .. } => "Shell Part".to_string(),
        FeatureOp::Loft { .. } => "Loft".to_string(),
        FeatureOp::Sweep { .. } => "Sweep".to_string(),
        FeatureOp::ThickenSurface { .. } => "Thicken Surface".to_string(),
        FeatureOp::DraftFaces { .. } => "Draft Faces".to_string(),
        FeatureOp::AddRib { .. } => "Add Rib".to_string(),
        FeatureOp::SplitBody { .. } => "Split Body".to_string(),
        FeatureOp::PrimitiveBoolean { inner, operation } => {
            let inner_name = default_feature_name(inner);
            match operation {
                SketchBooleanOp::Add => inner_name,
                SketchBooleanOp::Cut => format!("Cut {inner_name}"),
                SketchBooleanOp::Intersect => format!("Intersect {inner_name}"),
            }
        }
    }
}

impl FeatureTree {
    /// Creates a new empty feature tree.
    pub fn new() -> Self {
        Self { nodes: Vec::new() }
    }

    /// Appends a new feature operation to the history tree, returning its unique ID.
    pub fn add_feature(&mut self, op: FeatureOp, name: Option<String>) -> Uuid {
        let default_name = default_feature_name(&op);
        let node_name = name.unwrap_or(default_name);
        let node = FeatureNode::new(node_name, op);
        let id = node.id;
        self.nodes.push(node);
        id
    }

    /// Appends a pre-constructed [`FeatureNode`] to the history tree, returning its unique ID.
    pub fn add_node(&mut self, node: FeatureNode) -> Uuid {
        let id = node.id;
        self.nodes.push(node);
        id
    }

    /// Modifies an existing feature operation by ID without altering other history steps.
    pub fn modify_feature(&mut self, id: Uuid, new_op: FeatureOp) -> Result<(), CadError> {
        let node = self
            .nodes
            .iter_mut()
            .find(|n| n.id == id)
            .ok_or(CadError::FeatureNotFound(id))?;
        node.op = new_op;
        Ok(())
    }

    /// Removes a feature node from the tree by ID.
    pub fn remove_feature(&mut self, id: Uuid) -> Result<FeatureNode, CadError> {
        let index = self
            .nodes
            .iter()
            .position(|n| n.id == id)
            .ok_or(CadError::FeatureNotFound(id))?;
        Ok(self.nodes.remove(index))
    }

    /// Finds a feature node by ID.
    pub fn get_feature(&self, id: Uuid) -> Option<&FeatureNode> {
        self.nodes.iter().find(|n| n.id == id)
    }

    /// Finds a feature node by ID (mutable).
    pub fn get_feature_mut(&mut self, id: Uuid) -> Option<&mut FeatureNode> {
        self.nodes.iter_mut().find(|n| n.id == id)
    }

    /// Enables or disables a feature step.
    pub fn set_feature_enabled(&mut self, id: Uuid, enabled: bool) -> Result<(), CadError> {
        let node = self.get_feature_mut(id).ok_or(CadError::FeatureNotFound(id))?;
        node.enabled = enabled;
        Ok(())
    }

    /// Evaluates the complete feature history tree with adaptive tessellation settings.
    pub fn evaluate_with_settings(&self, settings: &TessellationSettings) -> Result<TriangleMesh, CadError> {
        self.evaluate_with_context(settings, None)
    }

    /// Evaluates the complete feature history tree with adaptive tessellation settings and optional datum planes.
    pub fn evaluate_with_context(
        &self,
        settings: &TessellationSettings,
        datums: Option<&BTreeMap<String, DatumPlane>>,
    ) -> Result<TriangleMesh, CadError> {
        self.evaluate_from_prefix(None, 0, 0, settings, datums)
    }

    /// Incrementally evaluates feature nodes starting at `start_enum_idx` on top of an already-evaluated
    /// `prefix_mesh` (with `start_active_idx` enabled nodes preceding it). Avoids $O(K^2)$ full DAG replay
    /// when appending booleans, holes, or primitives sequentially.
    pub fn evaluate_from_prefix(
        &self,
        prefix_mesh: Option<TriangleMesh>,
        start_enum_idx: usize,
        start_active_idx: usize,
        settings: &TessellationSettings,
        datums: Option<&BTreeMap<String, DatumPlane>>,
    ) -> Result<TriangleMesh, CadError> {
        let mut current_mesh: Option<TriangleMesh> = prefix_mesh;
        let mut active_node_idx = start_active_idx;

        for (enum_idx, node) in self.nodes.iter().enumerate().skip(start_enum_idx) {
            if !node.enabled {
                continue;
            }
            let node_idx = active_node_idx;
            active_node_idx += 1;

            if let Some((mut prim_mesh, bool_op)) =
                build_standalone_feature_mesh(&node.op, settings, datums, current_mesh.as_ref())?
            {
                match bool_op {
                    SketchBooleanOp::Add => {
                        tag_node_faces(&mut prim_mesh, node, node_idx);
                        current_mesh = match current_mesh {
                            Some(m) => Some(csg_union(&m, &prim_mesh)),
                            None => Some(prim_mesh),
                        };
                    }
                    SketchBooleanOp::Cut => {
                        let mesh = current_mesh.ok_or_else(|| {
                            CadError::EvaluationError("Cannot cut feature from an empty solid".into())
                        })?;
                        let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                        tag_node_faces(&mut prim_mesh, node, node_idx);
                        let mut out_mesh = csg_difference(&mesh, &prim_mesh);
                        tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                        current_mesh = Some(out_mesh);
                    }
                    SketchBooleanOp::Intersect => {
                        let mesh = current_mesh.ok_or_else(|| {
                            CadError::EvaluationError("Cannot intersect feature with an empty solid".into())
                        })?;
                        let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                        tag_node_faces(&mut prim_mesh, node, node_idx);
                        let mut out_mesh = csg_intersection(&mesh, &prim_mesh);
                        tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                        current_mesh = Some(out_mesh);
                    }
                }
                continue;
            }

            match &node.op {
                FeatureOp::CutHole {
                    center,
                    normal,
                    radius,
                    depth,
                    keyway_width,
                    keyway_depth,
                } => {
                    if !radius.is_finite() || !depth.is_finite() || *radius <= 0.0 || *depth <= 0.0 {
                        return Err(CadError::InvalidParameter(format!(
                            "Cut hole radius and depth must be positive, got: r={}, d={}",
                            radius, depth
                        )));
                    }
                    let norm_len_sq =
                        normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
                    if !norm_len_sq.is_finite() || norm_len_sq <= 1e-18 {
                        return Err(CadError::InvalidParameter(
                            "Cut hole normal must be a non-zero 3D vector".into(),
                        ));
                    }
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot cut hole in empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut out_mesh = cut_hole_with_settings(
                        &mesh,
                        *center,
                        *normal,
                        *radius,
                        *depth,
                        *keyway_width,
                        *keyway_depth,
                        settings,
                    );
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::CutHelicalGroove {
                    helix_radius,
                    groove_radius,
                    pitch,
                    height,
                    start_z,
                    starts,
                    is_right_hand,
                    profile_type,
                } => {
                    if !helix_radius.is_finite()
                        || !groove_radius.is_finite()
                        || !pitch.is_finite()
                        || !height.is_finite()
                        || !start_z.is_finite()
                        || *helix_radius <= 0.0
                        || *groove_radius <= 0.0
                        || *pitch <= 0.0
                        || *height <= 0.0
                        || *starts == 0
                    {
                        return Err(CadError::InvalidParameter(format!(
                            "Helical groove parameters must be positive: r_helix={}, r_groove={}, pitch={}, height={}, starts={}",
                            helix_radius, groove_radius, pitch, height, starts
                        )));
                    }
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot cut helical groove in empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let turns = *height / *pitch;
                    let tool = create_helical_cutter_with_settings(
                        *helix_radius,
                        *groove_radius,
                        *pitch,
                        *height,
                        *start_z,
                        *starts,
                        *is_right_hand,
                        turns,
                        profile_type,
                        settings,
                    );
                    let mut out_mesh = csg_difference(&mesh, &tool);
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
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
                    if !nominal_diameter.is_finite()
                        || !pitch.is_finite()
                        || !height.is_finite()
                        || !start_z.is_finite()
                        || *nominal_diameter <= 0.0
                        || *pitch <= 0.0
                        || *height <= 0.0
                    {
                        return Err(CadError::InvalidParameter(format!(
                            "Metric thread parameters must be positive: D={}, pitch={}, height={}",
                            nominal_diameter, pitch, height
                        )));
                    }
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot cut metric thread in empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut out_mesh = cut_metric_thread_with_settings(
                        &mesh,
                        *nominal_diameter,
                        *pitch,
                        *height,
                        *start_z,
                        *is_internal,
                        *is_right_hand,
                        *clearance,
                        *lead_in_chamfer,
                        *lead_out_chamfer,
                        settings,
                    );
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::BooleanDifferenceMesh { tool_mesh } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot perform boolean difference on empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut tagged_tool = tool_mesh.clone();
                    if tagged_tool.faces.iter().all(|f| f.origin_feature.is_none()) {
                        tag_node_faces(&mut tagged_tool, node, node_idx);
                    }
                    let mut out_mesh = csg_difference(&mesh, &tagged_tool);
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::BooleanUnionMesh { tool_mesh } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot perform boolean union on empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut tagged_tool = tool_mesh.clone();
                    if tagged_tool.faces.iter().all(|f| f.origin_feature.is_none()) {
                        tag_node_faces(&mut tagged_tool, node, node_idx);
                    }
                    let mut out_mesh = csg_union(&mesh, &tagged_tool);
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::BooleanIntersectionMesh { tool_mesh } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot perform boolean intersection on empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut tagged_tool = tool_mesh.clone();
                    if tagged_tool.faces.iter().all(|f| f.origin_feature.is_none()) {
                        tag_node_faces(&mut tagged_tool, node, node_idx);
                    }
                    let mut out_mesh = csg_intersection(&mesh, &tagged_tool);
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::ImportedMesh { mesh } => {
                    if mesh.vertices.is_empty() {
                        return Err(CadError::InvalidParameter(
                            "ImportedMesh cannot have an empty vertex buffer".into(),
                        ));
                    }
                    let mut imported = mesh.clone();
                    if imported.faces.iter().all(|f| f.origin_feature.is_none()) {
                        tag_node_faces(&mut imported, node, node_idx);
                    }
                    current_mesh = match current_mesh {
                        Some(m) => Some(csg_union(&m, &imported)),
                        None => Some(imported),
                    };
                }
                FeatureOp::SubdivideMesh {
                    iterations,
                    smooth_factor,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot subdivide an empty solid".into())
                    })?;
                    let mut out_mesh = subdivide_mesh_watertight(&mesh, *iterations, *smooth_factor)?;
                    tag_node_faces(&mut out_mesh, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::RemeshMesh {
                    voxel_size,
                    smooth_iterations,
                    reproject_strength,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot remesh an empty solid".into())
                    })?;
                    let mut out_mesh = voxel_remesh_mesh(
                        &mesh,
                        *voxel_size,
                        *smooth_iterations,
                        *reproject_strength,
                    )?;
                    tag_node_faces(&mut out_mesh, node, node_idx);
                    current_mesh = Some(out_mesh);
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
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot sculpt an empty solid".into())
                    })?;
                    let cfg = SculptBrushConfig {
                        brush: *brush,
                        radius_m: *radius,
                        strength: *strength,
                        invert: *invert,
                        falloff: *falloff,
                        symmetry: SculptSymmetryConfig {
                            x: *symmetry_x,
                            y: *symmetry_y,
                            z: *symmetry_z,
                            radial_count: *radial_count,
                        },
                        auto_subdivide: *auto_subdivide,
                        dyntopo: SculptDyntopoConfig {
                            enabled: *dyntopo_enabled,
                            mode: *dyntopo_mode,
                            detail_ratio: *dyntopo_detail_ratio,
                            constant_detail_m: *dyntopo_constant_detail_m,
                            split_factor: *dyntopo_split_factor,
                            collapse_factor: *dyntopo_collapse_factor,
                        },
                        masks: masks.clone(),
                    };
                    let (mut out_mesh, _) = apply_sculpt_stroke_to_mesh(&mesh, points, &cfg)?;
                    tag_node_faces(&mut out_mesh, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::Transform { translation, rotation_deg, scale } => {
                    let mut mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot transform empty solid".into())
                    })?;
                    if scale[0] == 0.0
                        || scale[1] == 0.0
                        || scale[2] == 0.0
                        || scale.iter().any(|s| !s.is_finite())
                        || translation.iter().any(|t| !t.is_finite())
                        || rotation_deg.iter().any(|r| !r.is_finite())
                    {
                        return Err(CadError::InvalidParameter("Scale components cannot be zero".into()));
                    }
                    mesh.scale(*scale);
                    mesh.rotate_rpy_deg(rotation_deg[0], rotation_deg[1], rotation_deg[2]);
                    mesh.translate(*translation);
                    current_mesh = Some(mesh);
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
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError(
                            "Cannot apply linear pattern to an empty solid".into(),
                        )
                    })?;
                    let out_mesh = match feature_id {
                        None => apply_linear_pattern_to_mesh(
                            &mesh,
                            *direction,
                            *count,
                            *spacing,
                            *direction_2,
                            *count_2,
                            *spacing_2,
                        )?,
                        Some(target_id) => evaluate_targeted_linear_pattern(
                            &self.nodes,
                            enum_idx,
                            node,
                            node_idx,
                            &mesh,
                            *target_id,
                            *direction,
                            *count,
                            *spacing,
                            *direction_2,
                            *count_2,
                            *spacing_2,
                            settings,
                            datums,
                        )?,
                    };
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::CircularPattern {
                    axis_origin,
                    axis_direction,
                    count,
                    total_angle_deg,
                    feature_id,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError(
                            "Cannot apply circular pattern to an empty solid".into(),
                        )
                    })?;
                    let out_mesh = match feature_id {
                        None => apply_circular_pattern_to_mesh(
                            &mesh,
                            *axis_origin,
                            *axis_direction,
                            *count,
                            *total_angle_deg,
                        )?,
                        Some(target_id) => evaluate_targeted_circular_pattern(
                            &self.nodes,
                            enum_idx,
                            node,
                            node_idx,
                            &mesh,
                            *target_id,
                            *axis_origin,
                            *axis_direction,
                            *count,
                            *total_angle_deg,
                            settings,
                            datums,
                        )?,
                    };
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::Mirror {
                    plane_origin,
                    plane_normal,
                    keep_original,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot mirror an empty solid".into())
                    })?;
                    let mirrored = mirror_mesh_across_plane(&mesh, *plane_origin, *plane_normal)?;
                    let out_mesh = if *keep_original {
                        combine_meshes_disjoint_or_union(&mesh, &mirrored)
                    } else {
                        mirrored
                    };
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::FilletEdges {
                    face_a,
                    face_b,
                    radius,
                    radius_end,
                    radius_points,
                    segments,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot fillet edges of an empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let profile = FilletRadiusProfile::from_params(
                        *radius,
                        *radius_end,
                        radius_points,
                    );
                    let mut out_mesh = fillet_mesh_edges_advanced(
                        &mesh,
                        &profile,
                        *segments,
                        face_a.as_deref(),
                        face_b.as_deref(),
                    )?;
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::ChamferEdges {
                    face_a,
                    face_b,
                    distance,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot chamfer edges of an empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut out_mesh = chamfer_mesh_edges(
                        &mesh,
                        *distance,
                        face_a.as_deref(),
                        face_b.as_deref(),
                    )?;
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::ShellPart {
                    open_faces,
                    wall_thickness,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot shell an empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut out_mesh = shell_mesh_part(&mesh, open_faces, *wall_thickness)?;
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::DraftFaces {
                    face_selectors,
                    angle_deg,
                    neutral_origin,
                    pull_direction,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot draft faces of an empty solid".into())
                    })?;
                    let out_mesh = draft_mesh_faces(
                        &mesh,
                        face_selectors,
                        *angle_deg,
                        *neutral_origin,
                        *pull_direction,
                    )?;
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::AddRib {
                    path_2d,
                    plane,
                    thickness,
                    depth,
                    draft_angle_deg,
                    centered,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot add rib to an empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut out_mesh = add_rib_to_mesh(
                        &mesh,
                        path_2d,
                        plane,
                        *thickness,
                        *depth,
                        *draft_angle_deg,
                        *centered,
                        datums,
                        settings,
                    )?;
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                FeatureOp::SplitBody {
                    plane_origin,
                    plane_normal,
                    keep,
                } => {
                    let mesh = current_mesh.ok_or_else(|| {
                        CadError::EvaluationError("Cannot split an empty solid".into())
                    })?;
                    let prev_max_id = mesh.faces.iter().map(|f| f.id).max().unwrap_or(0);
                    let mut out_mesh =
                        split_mesh_by_plane(&mesh, *plane_origin, *plane_normal, *keep)?;
                    tag_new_cutter_faces(&mut out_mesh, prev_max_id, node, node_idx);
                    current_mesh = Some(out_mesh);
                }
                // Standalone ops are handled before this match.
                FeatureOp::AddBox { .. }
                | FeatureOp::AddCylinder { .. }
                | FeatureOp::AddPolygonPrism { .. }
                | FeatureOp::AddSphere { .. }
                | FeatureOp::AddCone { .. }
                | FeatureOp::AddSpurGear { .. }
                | FeatureOp::AddInternalGear { .. }
                | FeatureOp::AddSpline { .. }
                | FeatureOp::AddRevolve { .. }
                | FeatureOp::AddWheelRim { .. }
                | FeatureOp::AddHelix { .. }
                | FeatureOp::AddSculptClaySphere { .. }
                | FeatureOp::AddSculptBustBlank { .. }
                | FeatureOp::AddCurveTube { .. }
                | FeatureOp::PrimitiveBoolean { .. }
                | FeatureOp::ExtrudeSketch { .. }
                | FeatureOp::Loft { .. }
                | FeatureOp::Sweep { .. }
                | FeatureOp::ThickenSurface { .. } => unreachable!(),
            }
        }

        Ok(current_mesh.unwrap_or_else(TriangleMesh::empty))
    }

    /// Evaluates the complete feature history tree and returns the resulting 3D boundary mesh.
    ///
    /// Uses default `TessellationSettings::default()` for backward compatibility.
    pub fn evaluate(&self) -> Result<TriangleMesh, CadError> {
        self.evaluate_with_settings(&TessellationSettings::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_tree_add_modify_evaluate() {
        let mut tree = FeatureTree::new();
        let box_id = tree.add_feature(
            FeatureOp::AddBox {
                width: 10.0,
                height: 10.0,
                depth: 10.0,
                position: None,
                rotation_deg: None,
            },
            Some("Base Cube".into()),
        );

        let mesh1 = tree.evaluate().unwrap();
        assert!((mesh1.volume() - 1000.0).abs() < 1e-4);

        // Modify height to 20.0
        tree.modify_feature(
            box_id,
            FeatureOp::AddBox {
                width: 10.0,
                height: 20.0,
                depth: 10.0,
                position: None,
                rotation_deg: None,
            },
        ).unwrap();

        let mesh2 = tree.evaluate().unwrap();
        assert!((mesh2.volume() - 2000.0).abs() < 1e-4);
    }

    #[test]
    fn test_tree_boolean_union_and_intersection_mesh() {
        // Base box: 10 x 10 x 10, volume = 1000
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::AddBox {
                width: 10.0,
                height: 10.0,
                depth: 10.0,
                position: None,
                rotation_deg: None,
            },
            Some("Base".into()),
        );

        // Tool box: 10 x 10 x 10 shifted by x = 5 (overlaps from x = 0 to 5)
        // Overlap: 5 x 10 x 10 = 500
        let mut tool = create_box(10.0, 10.0, 10.0);
        tool.translate([5.0, 0.0, 0.0]);

        // Intersection: base ([-5, 5]) ∩ tool ([0, 10]) => [0, 5] x [-5, 5] x [-5, 5], volume = 500
        let mut intersect_tree = tree.clone();
        intersect_tree.add_feature(
            FeatureOp::BooleanIntersectionMesh { tool_mesh: tool.clone() },
            Some("Intersect Tool".into()),
        );
        let intersect_mesh = intersect_tree.evaluate().unwrap();
        assert!((intersect_mesh.volume() - 500.0).abs() < 1e-2);

        // Union: base ∪ tool => [-5, 10] x [-5, 5] x [-5, 5], volume = 1500
        let mut union_tree = tree;
        union_tree.add_feature(
            FeatureOp::BooleanUnionMesh { tool_mesh: tool },
            Some("Union Tool".into()),
        );
        let union_mesh = union_tree.evaluate().unwrap();
        assert!((union_mesh.volume() - 1500.0).abs() < 1e-2);
    }

    #[test]
    fn test_tree_transform_feature() {
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::AddBox {
                width: 2.0,
                height: 4.0,
                depth: 6.0,
                position: None,
                rotation_deg: None,
            },
            Some("Box".into()),
        );

        // Scale 2x along X, rotate 90 deg around Z, translate by [10, 20, 30]
        tree.add_feature(
            FeatureOp::Transform {
                scale: [2.0, 1.0, 1.0],
                rotation_deg: [0.0, 0.0, 90.0],
                translation: [10.0, 20.0, 30.0],
            },
            Some("Transform".into()),
        );

        let mesh = tree.evaluate().unwrap();
        // Original volume = 2 * 4 * 6 = 48. After scale 2x = 96.
        assert!((mesh.volume() - 96.0).abs() < 1e-4);

        let aabb = mesh.bounding_box();
        // Original X: [-1, 1] scaled 2x -> [-2, 2]
        // Original Y: [-2, 2]
        // Rotated 90 deg around Z:
        // x' = -y in [-2, 2], y' = x in [-2, 2]
        // Translated by [10, 20, 30]:
        // X in [8, 12], Y in [18, 22], Z in [27, 33]
        let center = aabb.center();
        assert!((center[0] - 10.0).abs() < 1e-4);
        assert!((center[1] - 20.0).abs() < 1e-4);
        assert!((center[2] - 30.0).abs() < 1e-4);
    }

    #[test]
    fn test_tree_explicit_segments_and_resolution_honored() {
        // 1. Cylinder: explicit segments 16 vs 64 must produce distinct triangle counts matching create_cylinder
        let mut cyl_tree_16 = FeatureTree::new();
        cyl_tree_16.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.02,
                height: 0.04,
                segments: 16,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let mut cyl_tree_64 = FeatureTree::new();
        cyl_tree_64.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.02,
                height: 0.04,
                segments: 64,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let cyl_16 = cyl_tree_16.evaluate().unwrap();
        let cyl_64 = cyl_tree_64.evaluate().unwrap();
        assert_eq!(
            cyl_16.triangle_count(),
            create_cylinder(0.02, 0.04, 16).triangle_count()
        );
        assert_eq!(
            cyl_64.triangle_count(),
            create_cylinder(0.02, 0.04, 64).triangle_count()
        );
        assert!(cyl_64.triangle_count() > cyl_16.triangle_count());

        // 2. Cone: explicit segments 12 vs 48
        let mut cone_tree_12 = FeatureTree::new();
        cone_tree_12.add_feature(
            FeatureOp::AddCone {
                radius_bottom: 0.03,
                radius_top: 0.01,
                height: 0.05,
                segments: 12,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let mut cone_tree_48 = FeatureTree::new();
        cone_tree_48.add_feature(
            FeatureOp::AddCone {
                radius_bottom: 0.03,
                radius_top: 0.01,
                height: 0.05,
                segments: 48,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let cone_12 = cone_tree_12.evaluate().unwrap();
        let cone_48 = cone_tree_48.evaluate().unwrap();
        assert_eq!(
            cone_12.triangle_count(),
            create_cone(0.03, 0.01, 0.05, 12).triangle_count()
        );
        assert_eq!(
            cone_48.triangle_count(),
            create_cone(0.03, 0.01, 0.05, 48).triangle_count()
        );
        assert!(cone_48.triangle_count() > cone_12.triangle_count());

        // 3. Sphere: explicit sectors/stacks (12, 8) vs (48, 24)
        let mut sph_tree_low = FeatureTree::new();
        sph_tree_low.add_feature(
            FeatureOp::AddSphere {
                radius: 0.025,
                sectors: 12,
                stacks: 8,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let mut sph_tree_high = FeatureTree::new();
        sph_tree_high.add_feature(
            FeatureOp::AddSphere {
                radius: 0.025,
                sectors: 48,
                stacks: 24,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let sph_low = sph_tree_low.evaluate().unwrap();
        let sph_high = sph_tree_high.evaluate().unwrap();
        assert_eq!(
            sph_low.triangle_count(),
            create_sphere(0.025, 12, 8).triangle_count()
        );
        assert_eq!(
            sph_high.triangle_count(),
            create_sphere(0.025, 48, 24).triangle_count()
        );
        assert!(sph_high.triangle_count() > sph_low.triangle_count());

        // 4. Revolve: explicit segments 12 vs 48
        let profile = vec![[0.01, -0.02], [0.03, -0.02], [0.03, 0.02], [0.01, 0.02]];
        let mut rev_tree_12 = FeatureTree::new();
        rev_tree_12.add_feature(
            FeatureOp::AddRevolve {
                profile: profile.clone(),
                angle_deg: 360.0,
                segments: 12,
                operation: SketchBooleanOp::Add,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let mut rev_tree_48 = FeatureTree::new();
        rev_tree_48.add_feature(
            FeatureOp::AddRevolve {
                profile: profile.clone(),
                angle_deg: 360.0,
                segments: 48,
                operation: SketchBooleanOp::Add,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let rev_12 = rev_tree_12.evaluate().unwrap();
        let rev_48 = rev_tree_48.evaluate().unwrap();
        assert_eq!(
            rev_12.triangle_count(),
            create_revolve(&profile, 360.0, 12).triangle_count()
        );
        assert_eq!(
            rev_48.triangle_count(),
            create_revolve(&profile, 360.0, 48).triangle_count()
        );
        assert!(rev_48.triangle_count() > rev_12.triangle_count());
    }

    #[test]
    fn test_p2_t33_imported_mesh_and_transform_evaluation() {
        let base_mesh = create_box(0.02, 0.03, 0.04);
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::ImportedMesh {
                mesh: base_mesh.clone(),
            },
            Some("Imported STL Cube".into()),
        );
        tree.add_feature(
            FeatureOp::Transform {
                translation: [0.10, -0.05, 0.02],
                rotation_deg: [0.0, 0.0, 0.0],
                scale: [2.0, 2.0, 2.0],
            },
            None,
        );
        let evaluated = tree.evaluate().unwrap();
        let expected_vol = (0.02 * 0.03 * 0.04) * 8.0;
        assert!((evaluated.volume() - expected_vol).abs() < 1e-9);
        let bbox = evaluated.bounding_box();
        let center = bbox.center();
        assert!((center[0] - 0.10).abs() < 1e-6);
        assert!((center[1] - (-0.05)).abs() < 1e-6);
        assert!((center[2] - 0.02).abs() < 1e-6);
    }

    #[test]
    fn test_dag_extrude_sketch_and_union() {
        let mut tree = FeatureTree::new();
        let profile = vec![[0.0, 0.0], [0.04, 0.0], [0.04, 0.02], [0.0, 0.02]];
        tree.add_feature(
            FeatureOp::ExtrudeSketch {
                profile,
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.01,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: false,
                position: None,
                rotation_deg: None,
                operation: SketchBooleanOp::Add,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
            },
            None,
        );
        // Add a second sketch extrusion on top (overlapping z=0.005..0.020 -> union)
        tree.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![[0.0, 0.0], [0.02, 0.0], [0.02, 0.02], [0.0, 0.02]],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.01,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: false,
                position: Some([0.0, 0.0, 0.01]),
                rotation_deg: None,
                operation: SketchBooleanOp::Add,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
            },
            None,
        );
        let mesh = tree.evaluate().unwrap();
        let rep = crate::diagnostics::validate_mesh(&mesh, None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        let expected = 0.04 * 0.02 * 0.01 + 0.02 * 0.02 * 0.01;
        assert!((mesh.volume() - expected).abs() < 1e-8);
    }

    #[test]
    fn test_dag_targeted_hole_patterns_and_mirror() {
        // Flange plate with a bolt hole patterned circularly around Z, then mirrored with keep_original
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.05,
                height: 0.01,
                segments: 32,
                position: None,
                rotation_deg: None,
            },
            Some("Flange".into()),
        );
        let hole_id = tree.add_feature(
            FeatureOp::CutHole {
                center: [0.035, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                radius: 0.005,
                depth: 0.02,
                keyway_width: None,
                keyway_depth: None,
            },
            Some("BoltHole".into()),
        );
        tree.add_feature(
            FeatureOp::CircularPattern {
                axis_origin: [0.0, 0.0, 0.0],
                axis_direction: [0.0, 0.0, 1.0],
                count: 4,
                total_angle_deg: 360.0,
                feature_id: Some(hole_id),
            },
            Some("BoltCircle".into()),
        );
        let patterned = tree.evaluate().unwrap();
        let rep = crate::diagnostics::validate_mesh(&patterned, None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert_eq!(rep.topology.genus.round() as i32, 4);

        // Mirror with keep_original across X = 0.10 -> 2 symmetric flanges
        tree.add_feature(
            FeatureOp::Mirror {
                plane_origin: [0.10, 0.0, 0.0],
                plane_normal: [1.0, 0.0, 0.0],
                keep_original: true,
            },
            Some("MirrorPair".into()),
        );
        let mirrored_pair = tree.evaluate().unwrap();
        let rep_m = crate::diagnostics::validate_mesh(&mirrored_pair, None);
        assert_eq!(rep_m.status, "PASS", "issues: {:?}", rep_m.issues);
        assert_eq!(rep_m.topology.connected_components, 2);
        assert!((mirrored_pair.volume() - 2.0 * patterned.volume()).abs() < 1e-8);
    }

    #[test]
    fn test_dag_targeted_linear_pattern_additive_boss() {
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::AddBox {
                width: 0.10,
                height: 0.04,
                depth: 0.01,
                position: None,
                rotation_deg: None,
            },
            Some("BasePlate".into()),
        );
        let boss_id = tree.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.008,
                height: 0.01,
                segments: 16,
                position: Some([-0.03, 0.0, 0.01]),
                rotation_deg: None,
            },
            Some("Boss".into()),
        );
        tree.add_feature(
            FeatureOp::LinearPattern {
                direction: [1.0, 0.0, 0.0],
                count: 3,
                spacing: 0.03,
                direction_2: None,
                count_2: None,
                spacing_2: None,
                feature_id: Some(boss_id),
            },
            Some("BossArray".into()),
        );
        let mesh = tree.evaluate().unwrap();
        let rep = crate::diagnostics::validate_mesh(&mesh, None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        let base_vol = 0.10 * 0.04 * 0.01;
        let cyl_vol = create_cylinder(0.008, 0.01, 16).volume();
        assert!((mesh.volume() - (base_vol + 3.0 * cyl_vol)).abs() < 1e-8);
    }

    #[test]
    fn test_cad02_cad03_dag_extrude_cut_face_ref_datum_through_all_and_revolve_cut() {
        use crate::sketch::{DatumPlane, PrincipalPlane, SketchBooleanOp, SketchPlane};
        use crate::tessellation::TessellationSettings;
        use std::collections::BTreeMap;

        let settings = TessellationSettings::default();
        let mut datums = BTreeMap::new();
        datums.insert(
            "offset_z5".to_string(),
            DatumPlane::from_principal(PrincipalPlane::Xy, 0.005),
        );

        let mut tree = FeatureTree::new();
        // 1. Base block 80x60x20 mm centered at origin => Z in [-0.01, +0.01]
        tree.add_feature(
            FeatureOp::AddBox {
                width: 0.08,
                height: 0.06,
                depth: 0.02,
                position: None,
                rotation_deg: None,
            },
            Some("Base".into()),
        );
        // 2. DatumRef additive boss centered at z=0.005..0.015
        tree.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![[-0.015, -0.015], [0.015, -0.015], [0.015, 0.015], [-0.015, 0.015]],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.010,
                plane: SketchPlane::DatumRef {
                    name: "offset_z5".to_string(),
                    offset: 0.0,
                },
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: false,
                operation: SketchBooleanOp::Add,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
                position: None,
                rotation_deg: None,
            },
            Some("DatumBoss".into()),
        );
        let after_boss = tree.evaluate_with_context(&settings, Some(&datums)).unwrap();
        let boss_rep = crate::diagnostics::validate_mesh(&after_boss, None);
        assert_eq!(boss_rep.status, "PASS", "boss issues: {:?}", boss_rep.issues);
        assert!(after_boss.volume() > 0.08 * 0.06 * 0.02 + 0.004e-3);

        // 3. FaceRef pocket cut inward on top face of DatumBoss (`feat_1:cap_top`)
        tree.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![[-0.008, -0.008], [0.008, -0.008], [0.008, 0.008], [-0.008, 0.008]],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.006,
                plane: SketchPlane::FaceRef {
                    face_selector: "feat_1:cap_top".to_string(),
                    offset: 0.0,
                },
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: false,
                operation: SketchBooleanOp::Cut,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: false,
                position: None,
                rotation_deg: None,
            },
            Some("FacePocket".into()),
        );
        let after_pocket = tree.evaluate_with_context(&settings, Some(&datums)).unwrap();
        assert!(after_pocket.volume() < after_boss.volume() - 0.016 * 0.016 * 0.005);

        // 4. through_all XY cut at offset (-0.034, 0.0)
        tree.add_feature(
            FeatureOp::ExtrudeSketch {
                profile: vec![[-0.003, -0.004], [0.003, -0.004], [0.003, 0.004], [-0.003, 0.004]],
                segments: vec![],
                holes: vec![],
                hole_segments: vec![],
                depth: 0.001,
                plane: SketchPlane::Xy,
                corner_fillet_radius: 0.0,
                vertex_fillets: vec![],
                centered: false,
                operation: SketchBooleanOp::Cut,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
                through_all: true,
                position: Some([-0.034, 0.0, 0.0]),
                rotation_deg: None,
            },
            Some("ThroughSlot".into()),
        );
        let after_through = tree.evaluate_with_context(&settings, Some(&datums)).unwrap();
        assert!(after_through.volume() < after_pocket.volume() - 0.006 * 0.008 * 0.019);

        // 5. Revolve cut annular groove on top face
        tree.add_feature(
            FeatureOp::AddRevolve {
                profile: vec![[0.022, 0.006], [0.026, 0.006], [0.026, 0.012], [0.022, 0.012]],
                angle_deg: 360.0,
                segments: 24,
                operation: SketchBooleanOp::Cut,
                position: None,
                rotation_deg: None,
            },
            Some("RevolveGroove".into()),
        );
        let final_mesh = tree.evaluate_with_context(&settings, Some(&datums)).unwrap();
        let final_rep = crate::diagnostics::validate_mesh(&final_mesh, Some(1));
        assert_eq!(final_rep.status, "PASS", "final issues: {:?}", final_rep.issues);
        assert_eq!(final_rep.topology.boundary_edges_count, 0);
        assert!(final_mesh.volume() < after_through.volume());
    }

    #[test]
    fn test_cad04_cad06_dag_loft_circular_pattern_draft_split() {
        use crate::loft_sweep::{LoftInterpolation, LoftSection, SeamAlignment};
        use crate::sketch::{PrincipalPlane, SketchBooleanOp, SketchPlane, SketchSegment};

        let mut tree = FeatureTree::new();
        // 1. Cylindrical hub along Z
        tree.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.015,
                height: 0.025,
                segments: 32,
                position: None,
                rotation_deg: None,
            },
            Some("Hub".into()),
        );
        // 2. Radial NACA blade lofted from r=0.012 to r=0.042 along X using Yz planes
        let b0 = LoftSection {
            profile: vec![],
            segments: vec![SketchSegment::NacaAirfoil {
                code: "0012".into(),
                chord: 0.018,
                origin: [-0.009, 0.0],
                angle_deg: -12.0,
                points: 18,
                thickness_scale: None,
            }],
            holes: vec![],
            hole_segments: vec![],
            plane: SketchPlane::OffsetPrincipal {
                base: PrincipalPlane::Yz,
                offset: 0.012,
            },
            corner_fillet_radius: 0.0,
            vertex_fillets: vec![],
            twist_deg: 0.0,
            scale: 1.0,
            pivot: None,
        };
        let b1 = LoftSection {
            plane: SketchPlane::OffsetPrincipal {
                base: PrincipalPlane::Yz,
                offset: 0.042,
            },
            scale: 0.75,
            twist_deg: 20.0,
            ..b0.clone()
        };
        let blade_id = tree.add_feature(
            FeatureOp::Loft {
                params: LoftParams {
                    sections: vec![b0, b1],
                    guide_curves: vec![],
                    interpolation: LoftInterpolation::SmoothSpline,
                    seam_alignment: SeamAlignment::AutoMinTwist,
                    wall_thickness: 0.0,
                    u_samples: None,
                    v_substeps: Some(4),
                    closed_caps: true,
                },
                operation: SketchBooleanOp::Add,
                position: None,
                rotation_deg: None,
            },
            Some("Blade".into()),
        );
        // 3. Targeted circular pattern 5x blades around Z
        tree.add_feature(
            FeatureOp::CircularPattern {
                axis_origin: [0.0, 0.0, 0.0],
                axis_direction: [0.0, 0.0, 1.0],
                count: 5,
                total_angle_deg: 360.0,
                feature_id: Some(blade_id),
            },
            Some("BladePattern".into()),
        );
        let mesh = tree.evaluate().unwrap();
        let rep = crate::diagnostics::validate_mesh(&mesh, Some(0));
        assert_eq!(rep.status, "PASS", "dag blade rotor issues: {:?}", rep.issues);
        assert!(mesh.volume() > create_cylinder(0.015, 0.025, 32).volume());
    }

    #[test]
    fn test_add_curve_tube_flat_cap_bounds_and_validates() {
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::AddCurveTube {
                points: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.1]],
                radii: vec![],
                radius: 0.01,
                radius_end: None,
                profile_flatten: 1.0,
                segments: 16,
                cap_style: CurveTubeCapStyle::Flat,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let mesh = tree.evaluate().unwrap();
        let rep = crate::diagnostics::validate_mesh(&mesh, Some(0));
        assert_eq!(rep.status, "PASS", "flat cap tube issues: {:?}", rep.issues);
        let bbox = mesh.bounding_box();
        assert!((bbox.min[2] - 0.0).abs() < 1e-9, "min_z = {}", bbox.min[2]);
        assert!((bbox.max[2] - 0.1).abs() < 1e-9, "max_z = {}", bbox.max[2]);
    }

    #[test]
    fn test_primitive_boolean_cut_box_validates() {
        let mut tree = FeatureTree::new();
        tree.add_feature(
            FeatureOp::AddBox {
                width: 0.10,
                height: 0.10,
                depth: 0.10,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        let cut_id = tree.add_feature(
            FeatureOp::PrimitiveBoolean {
                inner: Box::new(FeatureOp::AddBox {
                    width: 0.04,
                    height: 0.04,
                    depth: 0.12,
                    position: None,
                    rotation_deg: None,
                }),
                operation: SketchBooleanOp::Cut,
            },
            None,
        );
        assert_eq!(tree.nodes.last().unwrap().id, cut_id);
        assert_eq!(tree.nodes.last().unwrap().name, "Cut Box");

        let mesh = tree.evaluate().unwrap();
        let rep = crate::diagnostics::validate_mesh(&mesh, Some(1));
        assert_eq!(rep.status, "PASS", "primitive boolean cut issues: {:?}", rep.issues);
        let expected_vol = 0.10_f64.powi(3) - 0.04 * 0.04 * 0.10;
        assert!(
            (mesh.volume() - expected_vol).abs() < 1e-6,
            "volume = {}, expected = {expected_vol}",
            mesh.volume()
        );
    }
}
