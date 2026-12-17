//! Core geometric types and engine functionality for MCP-CAD.
#![deny(unsafe_code)]

pub mod error;
pub mod material;
pub mod tessellation;
pub mod topology;
pub mod primitives;
pub mod csg;
#[cfg(feature = "kernel_manifold")]
pub mod manifold_adapter;
pub mod dag;
pub mod part;
pub mod export_stl;
pub mod import_stl;
pub mod diagnostics;
pub mod query_optimizer;
pub mod gear_strength;
pub mod sculpt;
pub mod sculpt_dyntopo;
pub mod remesh;
pub mod sketch;
pub mod loft_sweep;
pub mod pattern;
pub mod finishing;

pub use error::CadError;
pub use material::{FailureMode, Material, MaterialRegistry, MaterialSpec};
pub use tessellation::{TessellationQuality, TessellationSettings};
pub use topology::{BoundingBox, FaceInfo, FaceKind, GeometryInspection, PlanarFaceInfo, TriangleMesh, Vertex};
pub use diagnostics::{
    validate_mesh, AngleStatistics, ComponentSummary, GeometryMetrics, MeshValidationReport,
    SelfIntersectionDetails, SelfIntersectionSample, TopologyMetrics,
};
pub use query_optimizer::{
    estimate_dag_cost, optimize_feature_tree_dag, AppliedRewriteRule, CadExecutionPlan,
    CadOptimizationReport, CadPlanCostBreakdown, CadRewriteRuleId, EquivalenceVerification,
};
pub use primitives::{
    create_box, create_cone, create_cone_with_settings, create_cylinder,
    create_cylinder_oriented, create_cylinder_oriented_with_settings,
    create_cylinder_with_settings, create_helical_cutter,
    create_helical_cutter_with_settings, create_helix, create_helix_with_settings,
    create_internal_gear, create_internal_gear_with_settings, create_polygon_prism, create_revolve,
    create_revolve_with_settings, create_sphere, create_sphere_with_settings, create_spline,
    create_spline_with_settings, create_spur_gear, create_spur_gear_with_settings,
    create_wheel_rim, create_wheel_rim_with_settings, cut_hole, cut_hole_with_settings,
    cut_metric_thread_with_settings, iso_metric_coarse_pitch_mm, parse_iso_metric_thread_spec,
};
pub use dag::{FeatureNode, FeatureOp, FeatureTree};
pub use part::Part;
pub use export_stl::{
    export_part_stl_with_quality, export_stl_ascii, export_stl_ascii_scaled, export_stl_binary,
    export_stl_binary_scaled, write_part_stl_with_quality, write_stl_ascii_file,
    write_stl_ascii_file_scaled, write_stl_binary_file, write_stl_binary_file_scaled,
};
pub use import_stl::{import_stl, import_stl_ascii, import_stl_binary, import_stl_file, weld_vertices};
pub use gear_strength::{
    barth_dynamic_factor_si, evaluate_gear_strength, hertz_contact_stress_pa,
    hertz_elastic_coefficient_pa, lewis_bending_stress_pa, lewis_form_factor,
    transmitted_tangential_force, GearManufacturingMethod, GearStrengthCalculationParams,
    GearStrengthReport, LEWIS_Y_RACK_20_DEG, LEWIS_Y_TABLE_20_DEG,
};
pub use sculpt::{
    apply_sculpt_stroke_to_mesh, compute_dyntopo_edge_thresholds, create_sculpt_bust_blank,
    create_sculpt_bust_blank_with_options, create_sculpt_clay_sphere, evaluate_sculpt_falloff,
    expand_symmetry_stroke_points, resolve_sculpt_dyntopo_config, subdivide_mesh_watertight,
    SculptBrushConfig, SculptBrushType, SculptDyntopoConfig, SculptDyntopoMode,
    SculptFalloffType, SculptMaskShape, SculptStrokePoint, SculptStrokeSession,
    SculptSymmetryConfig,
};
pub use sculpt_dyntopo::{DynamicSculptMesh, DyntopoPassStats, DyntopoRemeshParams};
pub use remesh::{
    closest_point_on_mesh, create_curve_tube, create_curve_tube_with_cap_style, raycast_mesh,
    surface_nets_from_sdf, voxel_remesh_mesh, CurveTubeCapStyle, MeshBvh, SurfaceHit,
};
pub use sketch::{
    create_extrude_sketch, create_extrude_sketch_resolved, create_extrude_sketch_with_settings,
    resolve_single_face_on_mesh, signed_area_2d, DatumAxis, DatumPlane, ExtrudeSketchParams,
    PrincipalPlane, ResolvedSketchPlane, SketchBooleanOp, SketchPlane, SketchSegment, VertexFillet,
};
pub use pattern::{
    apply_circular_pattern_to_mesh, apply_linear_pattern_to_mesh,
    combine_meshes_disjoint_or_union, mirror_mesh_across_plane, normalize_dir3,
    rotate_point_and_dir_around_axis,
};
pub use finishing::{
    add_rib_to_mesh, chamfer_mesh_edges, draft_mesh_faces, fillet_mesh_edges,
    fillet_mesh_edges_advanced, shell_mesh_part, split_mesh_by_plane, FilletRadiusProfile,
    SplitKeepMode,
};
pub use loft_sweep::{
    create_loft_mesh, create_sweep_mesh, create_thicken_surface_mesh, LoftInterpolation,
    LoftParams, LoftSection, SeamAlignment, SweepOrientation, SweepParams, SweepPath,
};
