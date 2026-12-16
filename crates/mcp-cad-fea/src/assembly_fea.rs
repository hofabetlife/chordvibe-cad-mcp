//! Multi-part static linear Finite Element Analysis (FEA) with tied contact interfaces (`OPT-14`).
//!
//! Couples multiple meshed solid parts into a single global stiffness system
//! $\mathbf{K}_{\text{global}} \mathbf{u} = \mathbf{F}_{\text{global}}$, enforcing displacement
//! continuity across tied interfaces via symmetric barycentric node-to-triangle penalty
//! constraints (`k_tie * C^T * C`) and verifying global force/moment equilibrium across
//! the entire assembly.

use std::collections::{HashMap, HashSet};
use std::time::Instant;

use nalgebra::{Matrix6, Vector3, Vector6};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use mcp_cad_core::material::Material;
use mcp_cad_core::topology::{BoundingBox, TriangleMesh};

use crate::boundary::{
    match_surface_nodes_and_weights, BoundaryConditions, DirichletConstraint, NeumannLoad,
    ResolvedBoundary,
};
use crate::conforming_mesh::{AccuracyMode, ConformingMeshOptions};
use crate::elasticity::elasticity_matrix_from_material;
use crate::element::{Tet10Element, Tet4Element, Vector12, Vector30};
use crate::error::FeaError;
use crate::result::{
    compute_fea_results_with_boundary, compute_fea_results_with_boundary_tet10, FeaReport,
};
use crate::solver::{CsrMatrix, SolverOptions};
use crate::sparse_solver::{solve_linear_robust, LinearSolverKind};
use crate::tetra_mesh::{ElementOrder, MeshDensity, TetrahedralMesh};

/// Minimum element count before switching element evaluation loops to `rayon` multi-threading.
const PARALLEL_ELEMENT_THRESHOLD: usize = 64;

/// Default penalty stiffness multiplier relative to `max(E_a, E_b) * h_char`.
const DEFAULT_PENALTY_SCALE: f64 = 1000.0;

/// Input specification for a single part participating in a multi-part static FEA assembly.
#[derive(Debug, Clone)]
pub struct AssemblyPartInput {
    /// Unique identifier of the part.
    pub part_id: String,
    /// Closed watertight boundary surface mesh in meters.
    pub surface_mesh: TriangleMesh,
    /// Isotropic linear-elastic material for this part.
    pub material: Material,
    /// Dirichlet kinematic constraints applied directly to this part.
    pub fixed_conditions: Vec<DirichletConstraint>,
    /// Neumann mechanical loads applied directly to this part.
    pub load_conditions: Vec<NeumannLoad>,
}

impl AssemblyPartInput {
    /// Constructs a new `AssemblyPartInput` with empty boundary conditions.
    pub fn new(part_id: impl Into<String>, surface_mesh: TriangleMesh, material: Material) -> Self {
        Self {
            part_id: part_id.into(),
            surface_mesh,
            material,
            fixed_conditions: Vec::new(),
            load_conditions: Vec::new(),
        }
    }
}

/// Specification of a tied (bonded) interface between two parts in an assembly.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TiedContactSpec {
    /// First part ID.
    pub part_a: String,
    /// CAD surface triangles `[v0, v1, v2]` (in meters) defining the tied face on `part_a`.
    /// When empty, all exterior surface triangles of `part_a` within `tolerance_m` of `part_b` are eligible.
    pub face_a_triangles: Vec<[[f64; 3]; 3]>,
    /// Second part ID.
    pub part_b: String,
    /// CAD surface triangles `[v0, v1, v2]` (in meters) defining the tied face on `part_b`.
    /// When empty, all exterior surface triangles of `part_b` within `tolerance_m` of `part_a` are eligible.
    pub face_b_triangles: Vec<[[f64; 3]; 3]>,
    /// Maximum cross-interface gap tolerance in meters (`<= 0.0` triggers automatic mesh-scaled tolerance).
    pub tolerance_m: f64,
}

/// Solver and meshing configuration for [`solve_multi_part_static_fea`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AssemblyFeaOptions {
    /// Target tetrahedral mesh density profile.
    pub density: MeshDensity,
    /// Element polynomial order (`Linear` = `TET4`, `Quadratic` = `TET10`).
    pub element_order: ElementOrder,
    /// Meshing accuracy preset (`Fast`, `Standard`, or `High`).
    pub accuracy_mode: AccuracyMode,
    /// Linear solver tolerance and iteration options.
    pub solver_options: SolverOptions,
    /// Optional override tolerance in meters when auto-detecting tied contacts (`None` = mesh-scaled).
    pub auto_detect_tolerance_m: Option<f64>,
    /// Multiplier for tied-contact penalty stiffness `k_tie = penalty_scale * max(E_a, E_b) * h_char`.
    pub penalty_scale: f64,
}

impl Default for AssemblyFeaOptions {
    fn default() -> Self {
        Self {
            density: MeshDensity::Coarse,
            element_order: ElementOrder::Quadratic,
            accuracy_mode: AccuracyMode::Standard,
            solver_options: SolverOptions::default(),
            auto_detect_tolerance_m: None,
            penalty_scale: DEFAULT_PENALTY_SCALE,
        }
    }
}

/// Per-part stress, displacement, reaction, and cached `FeaReport` + `TetrahedralMesh` result.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssemblyPartResult {
    /// Part identifier.
    pub part_id: String,
    /// Maximum equivalent von Mises stress on this part (MPa).
    pub max_von_mises_mpa: f64,
    /// Maximum von Mises stress excluding the 1-element constraint singularity zone (MPa).
    pub max_stress_excluding_constraint_zone_mpa: f64,
    /// Maximum displacement magnitude on this part (mm).
    pub max_displacement_mm: f64,
    /// Material yield strength (MPa).
    pub yield_strength_mpa: f64,
    /// Minimum Factor of Safety on this part.
    pub safety_factor: f64,
    /// Safety verdict (`"PASS"` or `"FAIL"`).
    pub verdict: String,
    /// Total support reaction force `[Rx, Ry, Rz]` (N) at this part's Dirichlet supports.
    pub reaction_force: [f64; 3],
    /// Net force `[Fx, Fy, Fz]` (N) transmitted onto this part across all tied contact interfaces.
    pub interface_force_n: [f64; 3],
    /// Node count in this part's tetrahedral mesh.
    pub node_count: usize,
    /// Element count in this part's tetrahedral mesh.
    pub element_count: usize,
    /// Full single-part `FeaReport` (populated with this part's displacements, stresses, and normalized heatmap scalars).
    pub report: FeaReport,
    /// Generated tetrahedral mesh for this part (skipped during JSON serialization; used to populate `FeaCache`).
    #[serde(skip, default = "TetrahedralMesh::empty")]
    pub tet_mesh: TetrahedralMesh,
}

/// Summary metrics for a single active tied-contact interface between two parts.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssemblyTiedInterfaceSummary {
    /// First part ID.
    pub part_a: String,
    /// Second part ID.
    pub part_b: String,
    /// Total number of node-to-triangle tied constraints coupled across this interface.
    pub tied_node_pairs: usize,
    /// Maximum initial geometric gap (m) across coupled interface nodes.
    pub max_gap_m: f64,
    /// Maximum post-solve relative displacement jump / slip (mm) across coupled interface nodes.
    pub max_slip_mm: f64,
    /// Effective penalty spring stiffness per tied node (N/m).
    pub penalty_stiffness_n_per_m: f64,
    /// Resultant force `[Fx, Fy, Fz]` (N) transmitted from `part_b` onto `part_a` across this interface.
    pub transmitted_force_n: [f64; 3],
    /// True if this interface was discovered via geometric auto-detection fallback.
    pub auto_detected: bool,
}

/// Global equilibrium, tied-contact, and mesh diagnostics for the multi-part assembly solve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssemblyFeaDiagnostics {
    /// Global relative force equilibrium error in percent: `||ΣR + ΣF|| / max(||ΣF||, Σ||f_i||, ε) * 100`.
    pub equilibrium_error_pct: f64,
    /// Dimensionless global relative force equilibrium error.
    pub equilibrium_relative_error: f64,
    /// Global relative moment equilibrium error about the assembly center of mass in percent.
    pub moment_equilibrium_error_pct: f64,
    /// Total external applied force across all parts `[Fx, Fy, Fz]` (N).
    pub applied_total: [f64; 3],
    /// Total support reaction force across all parts `[Rx, Ry, Rz]` (N).
    pub reaction_total: [f64; 3],
    /// Total number of tied node-to-triangle pairs across all interfaces.
    pub tied_node_pairs: usize,
    /// Number of active tied interfaces.
    pub tied_interfaces_count: usize,
    /// Maximum relative displacement slip across all tied interfaces (mm).
    pub max_interface_slip_mm: f64,
    /// True if every connected component's Dirichlet constraints suppress all 6 rigid-body modes.
    pub constrained_rigid_body_modes_ok: bool,
    /// Total tetrahedral nodes across all parts.
    pub total_nodes: usize,
    /// Total tetrahedral elements across all parts.
    pub total_elements: usize,
    /// Finite element order (`1` = `TET4`, `2` = `TET10`).
    pub element_order: u8,
    /// Per-interface coupling and force transfer summaries.
    pub interfaces: Vec<AssemblyTiedInterfaceSummary>,
    /// Diagnostic warnings and notes.
    pub notes: Vec<String>,
}

/// Complete multi-part static linear FEA report across all coupled parts.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssemblyFeaReport {
    /// Ordered list of part IDs analyzed.
    pub part_ids: Vec<String>,
    /// Per-part results in the same order as `part_ids`.
    pub per_part_results: Vec<AssemblyPartResult>,
    /// Global peak equivalent von Mises stress across all parts (MPa).
    pub max_von_mises_mpa: f64,
    /// Global peak displacement magnitude across all parts (mm).
    pub max_displacement_mm: f64,
    /// Minimum Factor of Safety across all parts.
    pub min_safety_factor: f64,
    /// Global verdict (`"PASS"` if `min_safety_factor >= 1.0`, else `"FAIL"`).
    pub verdict: String,
    /// Assembly-level equilibrium and tied-contact diagnostics.
    pub diagnostics: AssemblyFeaDiagnostics,
    /// Total assembly solve wall-clock time in milliseconds.
    pub computation_time_ms: f64,
}

/// Internal representation of a single node-to-triangle barycentric tied constraint:
/// `u[master_node] == sum_{k=0..3} weights[k] * u[slave_nodes[k]]`.
#[derive(Debug, Clone, Copy)]
struct TiedNodeConstraint {
    interface_idx: usize,
    master_part: usize,
    master_node: usize,
    slave_nodes: [usize; 3],
    weights: [f64; 3],
    k_tie: f64,
    gap_m: f64,
}

enum PartElements {
    Tet4(Vec<Tet4Element>),
    Tet10(Vec<Tet10Element>),
}

/// Meshes a surface triangle mesh into a `TetrahedralMesh` honoring accuracy mode, density, and element order.
fn generate_part_tet_mesh(
    surface_mesh: &TriangleMesh,
    options: &AssemblyFeaOptions,
) -> Result<TetrahedralMesh, FeaError> {
    if surface_mesh.vertices.is_empty() || surface_mesh.indices.is_empty() {
        return Err(FeaError::EmptyMesh);
    }
    let mesh = match options.accuracy_mode {
        AccuracyMode::Standard | AccuracyMode::High => {
            let mut opts = ConformingMeshOptions::for_accuracy_mode(
                options.accuracy_mode,
                options.density,
            );
            opts.element_order = options.element_order;
            TetrahedralMesh::from_mesh_conforming(surface_mesh, &opts)?
        }
        AccuracyMode::Fast => {
            let base = TetrahedralMesh::from_mesh(surface_mesh, options.density)?;
            if base.is_empty() {
                return Err(FeaError::EmptyMesh);
            }
            match options.element_order {
                ElementOrder::Linear => base,
                ElementOrder::Quadratic => base.to_tet10(),
            }
        }
    };
    if mesh.is_empty() {
        return Err(FeaError::EmptyMesh);
    }
    Ok(mesh)
}

/// Estimates the characteristic element edge length `h_char` (in meters) of a tetrahedral mesh.
fn estimate_mesh_char_length(mesh: &TetrahedralMesh) -> f64 {
    if mesh.elements.is_empty() {
        let dims = mesh.bounding_box().dimensions();
        return dims[0].max(dims[1]).max(dims[2]).max(1e-4) * 0.1;
    }
    let sample_step = (mesh.elements.len() / 256).max(1);
    let mut sum_edge = 0.0;
    let mut count = 0usize;
    for elem in mesh.elements.iter().step_by(sample_step) {
        let p0 = mesh.nodes[elem.node_indices[0]].pos_vec();
        let p1 = mesh.nodes[elem.node_indices[1]].pos_vec();
        let p2 = mesh.nodes[elem.node_indices[2]].pos_vec();
        let p3 = mesh.nodes[elem.node_indices[3]].pos_vec();
        sum_edge += (p1 - p0).norm()
            + (p2 - p0).norm()
            + (p3 - p0).norm()
            + (p2 - p1).norm()
            + (p3 - p1).norm()
            + (p3 - p2).norm();
        count += 6;
    }
    if count > 0 {
        (sum_edge / count as f64).max(1e-5)
    } else {
        1e-3
    }
}

/// Computes the closest point `q` on triangle `(a, b, c)`, its Euclidean distance to `p`,
/// and the barycentric coordinates `[w0, w1, w2]` (`w0 + w1 + w2 == 1.0`, `w_k >= 0.0`) of `q`.
fn closest_point_and_barycentric_on_triangle(
    p: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> ([f64; 3], f64, [f64; 3]) {
    let vp = Vector3::from(p);
    let va = Vector3::from(a);
    let vb = Vector3::from(b);
    let vc = Vector3::from(c);

    let ab = vb - va;
    let ac = vc - va;
    let ap = vp - va;

    let d1 = ab.dot(&ap);
    let d2 = ac.dot(&ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, (vp - va).norm(), [1.0, 0.0, 0.0]);
    }

    let bp = vp - vb;
    let d3 = ab.dot(&bp);
    let d4 = ac.dot(&bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, (vp - vb).norm(), [0.0, 1.0, 0.0]);
    }

    let vc_reg = d1 * d4 - d3 * d2;
    if vc_reg <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denom = d1 - d3;
        let v = if denom.abs() > 1e-18 { d1 / denom } else { 0.0 };
        let v = v.clamp(0.0, 1.0);
        let q = va + ab * v;
        return ([q.x, q.y, q.z], (vp - q).norm(), [1.0 - v, v, 0.0]);
    }

    let cp = vp - vc;
    let d5 = ab.dot(&cp);
    let d6 = ac.dot(&cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, (vp - vc).norm(), [0.0, 0.0, 1.0]);
    }

    let vb_reg = d5 * d2 - d1 * d6;
    if vb_reg <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denom = d2 - d6;
        let w = if denom.abs() > 1e-18 { d2 / denom } else { 0.0 };
        let w = w.clamp(0.0, 1.0);
        let q = va + ac * w;
        return ([q.x, q.y, q.z], (vp - q).norm(), [1.0 - w, 0.0, w]);
    }

    let va_reg = d3 * d6 - d5 * d4;
    if va_reg <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denom = (d4 - d3) + (d5 - d6);
        let w = if denom.abs() > 1e-18 {
            (d4 - d3) / denom
        } else {
            0.0
        };
        let w = w.clamp(0.0, 1.0);
        let q = vb + (vc - vb) * w;
        return ([q.x, q.y, q.z], (vp - q).norm(), [0.0, 1.0 - w, w]);
    }

    let denom = va_reg + vb_reg + vc_reg;
    if denom.abs() <= 1e-24 {
        return (a, (vp - va).norm(), [1.0, 0.0, 0.0]);
    }
    let inv = 1.0 / denom;
    let v = (vb_reg * inv).clamp(0.0, 1.0);
    let w = (vc_reg * inv).clamp(0.0, 1.0);
    let u = (1.0 - v - w).max(0.0);
    let sum = (u + v + w).max(1e-18);
    let weights = [u / sum, v / sum, w / sum];
    let q = va * weights[0] + vb * weights[1] + vc * weights[2];
    ([q.x, q.y, q.z], (vp - q).norm(), weights)
}

/// Computes an expanded bounding box from a triangle's vertices.
fn triangle_aabb_expanded(mesh: &TetrahedralMesh, tri: [usize; 3], pad: f64) -> ([f64; 3], [f64; 3]) {
    let p0 = mesh.nodes[tri[0]].position;
    let p1 = mesh.nodes[tri[1]].position;
    let p2 = mesh.nodes[tri[2]].position;
    let min = [
        p0[0].min(p1[0]).min(p2[0]) - pad,
        p0[1].min(p1[1]).min(p2[1]) - pad,
        p0[2].min(p1[2]).min(p2[2]) - pad,
    ];
    let max = [
        p0[0].max(p1[0]).max(p2[0]) + pad,
        p0[1].max(p1[1]).max(p2[1]) + pad,
        p0[2].max(p1[2]).max(p2[2]) + pad,
    ];
    (min, max)
}

#[inline]
fn point_in_aabb(p: [f64; 3], min: [f64; 3], max: [f64; 3]) -> bool {
    p[0] >= min[0]
        && p[0] <= max[0]
        && p[1] >= min[1]
        && p[1] <= max[1]
        && p[2] >= min[2]
        && p[2] <= max[2]
}

#[inline]
fn aabbs_overlap(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> bool {
    a_min[0] <= b_max[0]
        && a_max[0] >= b_min[0]
        && a_min[1] <= b_max[1]
        && a_max[1] >= b_min[1]
        && a_min[2] <= b_max[2]
        && a_max[2] >= b_min[2]
}

/// Selects the exterior surface nodes and triangles of `mesh` matching `cad_triangles`
/// (or all exterior surface nodes/triangles when `cad_triangles` is empty).
fn resolve_interface_nodes_and_triangles(
    mesh: &TetrahedralMesh,
    all_surf_tris: &[[usize; 3]],
    cad_triangles: &[[[f64; 3]; 3]],
) -> Result<(Vec<usize>, Vec<[usize; 3]>), FeaError> {
    if cad_triangles.is_empty() {
        let mut node_set = HashSet::new();
        for &[a, b, c] in all_surf_tris {
            node_set.insert(a);
            node_set.insert(b);
            node_set.insert(c);
        }
        let mut nodes: Vec<usize> = node_set.into_iter().collect();
        nodes.sort_unstable();
        return Ok((nodes, all_surf_tris.to_vec()));
    }

    let matched = match_surface_nodes_and_weights(mesh, cad_triangles, 0.0);
    if matched.is_empty() {
        return Err(FeaError::NoBoundaryNodesMatched { tolerance: 1e-4 });
    }
    let node_set: HashSet<usize> = matched.iter().map(|m| m.node_id).collect();
    let mut nodes: Vec<usize> = node_set.iter().copied().collect();
    nodes.sort_unstable();

    let mut tris: Vec<[usize; 3]> = all_surf_tris
        .iter()
        .copied()
        .filter(|&[a, b, c]| node_set.contains(&a) && node_set.contains(&b) && node_set.contains(&c))
        .collect();

    if tris.is_empty() {
        tris = all_surf_tris
            .iter()
            .copied()
            .filter(|&[a, b, c]| {
                let hits = usize::from(node_set.contains(&a))
                    + usize::from(node_set.contains(&b))
                    + usize::from(node_set.contains(&c));
                hits >= 2
            })
            .collect();
    }

    Ok((nodes, tris))
}

/// Projects nodes `nodes_src` of `mesh_src` onto surface triangles `tris_dst` of `mesh_dst`
/// within `cross_tol_m`, emitting barycentric tied-contact constraints.
#[allow(clippy::too_many_arguments)]
#[allow(clippy::too_many_arguments)]
fn project_side_onto_triangles(
    interface_idx: usize,
    src_part: usize,
    src_offset: usize,
    mesh_src: &TetrahedralMesh,
    nodes_src: &[usize],
    src_node_normals: Option<&HashMap<usize, Vector3<f64>>>,
    dst_offset: usize,
    mesh_dst: &TetrahedralMesh,
    tris_dst: &[[usize; 3]],
    cross_tol_m: f64,
    k_tie: f64,
    out: &mut Vec<TiedNodeConstraint>,
) -> (usize, f64) {
    if nodes_src.is_empty() || tris_dst.is_empty() {
        return (0, 0.0);
    }

    let tri_aabbs: Vec<([f64; 3], [f64; 3])> = tris_dst
        .iter()
        .map(|&tri| triangle_aabb_expanded(mesh_dst, tri, cross_tol_m))
        .collect();
    let tri_normals: Vec<Vector3<f64>> = tris_dst
        .iter()
        .map(|&tri| {
            let a = mesh_dst.nodes[tri[0]].pos_vec();
            let b = mesh_dst.nodes[tri[1]].pos_vec();
            let c = mesh_dst.nodes[tri[2]].pos_vec();
            let cross = (b - a).cross(&(c - a));
            let nrm = cross.norm();
            if nrm > 1e-18 {
                cross / nrm
            } else {
                Vector3::zeros()
            }
        })
        .collect();

    let mut matched_count = 0usize;
    let mut max_gap = 0.0_f64;

    for &ns in nodes_src {
        let p = mesh_src.nodes[ns].position;
        let src_n = src_node_normals.and_then(|map| map.get(&ns).copied());
        let mut best_dist = f64::INFINITY;
        let mut best_tri = [0usize; 3];
        let mut best_w = [0.0f64; 3];

        for (t_idx, &tri) in tris_dst.iter().enumerate() {
            let (tmin, tmax) = tri_aabbs[t_idx];
            if !point_in_aabb(p, tmin, tmax) {
                continue;
            }
            // In auto-detect mode, reject mating triangles whose outward normal is not opposing
            // the source node's outward normal (prevents gluing perpendicular side walls).
            if let Some(sn) = src_n {
                let tn = tri_normals[t_idx];
                if tn.norm_squared() > 0.5 && sn.dot(&tn) > -0.15 {
                    continue;
                }
            }
            let a = mesh_dst.nodes[tri[0]].position;
            let b = mesh_dst.nodes[tri[1]].position;
            let c = mesh_dst.nodes[tri[2]].position;
            let (_, dist, w) = closest_point_and_barycentric_on_triangle(p, a, b, c);
            if dist < best_dist {
                best_dist = dist;
                best_tri = tri;
                best_w = w;
            }
        }

        if best_dist <= cross_tol_m {
            matched_count += 1;
            if best_dist > max_gap {
                max_gap = best_dist;
            }
            out.push(TiedNodeConstraint {
                interface_idx,
                master_part: src_part,
                master_node: src_offset + ns,
                slave_nodes: [
                    dst_offset + best_tri[0],
                    dst_offset + best_tri[1],
                    dst_offset + best_tri[2],
                ],
                weights: best_w,
                k_tie,
                gap_m: best_dist,
            });
        }
    }

    (matched_count, max_gap)
}

/// Checks whether a set of global Dirichlet DOFs suppresses all 6 3D rigid-body modes
/// for a connected assembly component.
fn check_component_rigid_body_modes(
    part_indices: &[usize],
    meshes: &[TetrahedralMesh],
    node_offsets: &[usize],
    global_fixed_dofs: &HashMap<usize, f64>,
) -> bool {
    let mut weighted_com = Vector3::<f64>::zeros();
    let mut node_total = 0usize;
    let mut min_pt = [f64::INFINITY; 3];
    let mut max_pt = [f64::NEG_INFINITY; 3];

    for &p_idx in part_indices {
        for node in &meshes[p_idx].nodes {
            weighted_com += node.pos_vec();
            node_total += 1;
            for axis in 0..3 {
                min_pt[axis] = min_pt[axis].min(node.position[axis]);
                max_pt[axis] = max_pt[axis].max(node.position[axis]);
            }
        }
    }
    if node_total == 0 {
        return false;
    }

    let com = weighted_com / (node_total as f64);
    let l_char = (max_pt[0] - min_pt[0])
        .max(max_pt[1] - min_pt[1])
        .max(max_pt[2] - min_pt[2])
        .max(1e-6);
    let inv_l = 1.0 / l_char;

    let mut gtg = Matrix6::<f64>::zeros();
    let mut fixed_count = 0usize;

    for &p_idx in part_indices {
        let off = node_offsets[p_idx];
        let n_p = meshes[p_idx].node_count();
        for local_n in 0..n_p {
            let pos = meshes[p_idx].nodes[local_n].pos_vec();
            let g_node = off + local_n;
            for axis in 0..3 {
                let g_dof = 3 * g_node + axis;
                if global_fixed_dofs.contains_key(&g_dof) {
                    fixed_count += 1;
                    let mut e = Vector3::<f64>::zeros();
                    e[axis] = 1.0;
                    let r = (pos - com) * inv_l;
                    let rot = r.cross(&e);
                    let row = Vector6::new(e.x, e.y, e.z, rot.x, rot.y, rot.z);
                    gtg += row * row.transpose();
                }
            }
        }
    }

    if fixed_count < 6 {
        return false;
    }

    let eigs = gtg.symmetric_eigenvalues();
    let max_eig = eigs.iter().copied().fold(0.0_f64, f64::max);
    let min_eig = eigs.iter().copied().fold(f64::INFINITY, f64::min);
    max_eig > 1e-12 && min_eig > max_eig * 1e-9
}

fn uf_find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

fn uf_union(parent: &mut [usize], a: usize, b: usize) {
    let ra = uf_find(parent, a);
    let rb = uf_find(parent, b);
    if ra != rb {
        parent[rb] = ra;
    }
}

/// Computes `K_part * u_part` for a single part's elements (`TET4` or `TET10`).
fn compute_part_ku(
    mesh: &TetrahedralMesh,
    elements: &PartElements,
    d_matrix: &Matrix6<f64>,
    u_part: &[f64],
) -> Vec<[f64; 3]> {
    let n_nodes = mesh.node_count();
    let mut ku = vec![[0.0f64; 3]; n_nodes];

    match elements {
        PartElements::Tet4(elems) => {
            for elem in elems {
                let mut u_elem = Vector12::zeros();
                for (li, &gn) in elem.node_indices.iter().enumerate() {
                    u_elem[3 * li] = u_part[3 * gn];
                    u_elem[3 * li + 1] = u_part[3 * gn + 1];
                    u_elem[3 * li + 2] = u_part[3 * gn + 2];
                }
                let stress = elem.compute_stress(d_matrix, &u_elem);
                let f_int = (elem.b_matrix.transpose() * stress) * elem.volume;
                for (li, &gn) in elem.node_indices.iter().enumerate() {
                    ku[gn][0] += f_int[3 * li];
                    ku[gn][1] += f_int[3 * li + 1];
                    ku[gn][2] += f_int[3 * li + 2];
                }
            }
        }
        PartElements::Tet10(elems) => {
            for elem in elems {
                let mut u_elem = Vector30::zeros();
                for (li, &gn) in elem.node_indices.iter().enumerate() {
                    u_elem[3 * li] = u_part[3 * gn];
                    u_elem[3 * li + 1] = u_part[3 * gn + 1];
                    u_elem[3 * li + 2] = u_part[3 * gn + 2];
                }
                let f_int = elem.compute_internal_forces(d_matrix, &u_elem);
                for (li, &gn) in elem.node_indices.iter().enumerate() {
                    ku[gn][0] += f_int[3 * li];
                    ku[gn][1] += f_int[3 * li + 1];
                    ku[gn][2] += f_int[3 * li + 2];
                }
            }
        }
    }

    ku
}

/// Solves a coupled multi-part linear-elastic static FEA assembly with explicit or auto-detected
/// tied contact interfaces (`OPT-14`).
pub fn solve_multi_part_static_fea(
    parts: &[AssemblyPartInput],
    tied_contacts: &[TiedContactSpec],
    options: Option<AssemblyFeaOptions>,
) -> Result<AssemblyFeaReport, FeaError> {
    let start_time = Instant::now();
    if parts.is_empty() {
        return Err(FeaError::EmptyMesh);
    }

    let opts = options.unwrap_or_default();
    let num_parts = parts.len();
    let mut part_id_to_idx: HashMap<String, usize> = HashMap::with_capacity(num_parts);
    for (idx, part) in parts.iter().enumerate() {
        let trimmed = part.part_id.trim();
        if trimmed.is_empty() {
            return Err(FeaError::General("Part ID cannot be empty in assembly FEA".to_string()));
        }
        if part_id_to_idx.insert(part.part_id.clone(), idx).is_some() {
            return Err(FeaError::General(format!(
                "Duplicate part_id '{}' in multi-part FEA",
                part.part_id
            )));
        }
    }

    // 1. Mesh each part, build element stiffness data, and resolve per-part BCs
    let mut tet_meshes: Vec<TetrahedralMesh> = Vec::with_capacity(num_parts);
    let mut d_matrices: Vec<Matrix6<f64>> = Vec::with_capacity(num_parts);
    let mut part_elements: Vec<PartElements> = Vec::with_capacity(num_parts);
    let mut resolved_bcs: Vec<ResolvedBoundary> = Vec::with_capacity(num_parts);
    let mut surf_tris_per_part: Vec<Vec<[usize; 3]>> = Vec::with_capacity(num_parts);
    let mut h_char_per_part: Vec<f64> = Vec::with_capacity(num_parts);
    let mut node_offsets: Vec<usize> = Vec::with_capacity(num_parts);
    let mut total_nodes = 0usize;
    let mut total_elements = 0usize;

    for part in parts {
        let d_mat = elasticity_matrix_from_material(&part.material)?;
        let tet_mesh = generate_part_tet_mesh(&part.surface_mesh, &opts)?;
        let bc = BoundaryConditions {
            dirichlet: part.fixed_conditions.clone(),
            neumann: part.load_conditions.clone(),
        };
        let resolved_bc = bc.resolve_allowing_unconstrained(&tet_mesh)?;

        let elems = if tet_mesh.is_tet10() {
            let mut list = Vec::with_capacity(tet_mesh.tet10_elements.len());
            for (id, &node_indices) in tet_mesh.tet10_elements.iter().enumerate() {
                let mut pos = [[0.0f64; 3]; 10];
                for (k, &nid) in node_indices.iter().enumerate() {
                    pos[k] = tet_mesh.nodes[nid].position;
                }
                list.push(Tet10Element::new(id, node_indices, pos)?);
            }
            PartElements::Tet10(list)
        } else {
            let mut list = Vec::with_capacity(tet_mesh.elements.len());
            for elem in &tet_mesh.elements {
                let p0 = tet_mesh.nodes[elem.node_indices[0]].position;
                let p1 = tet_mesh.nodes[elem.node_indices[1]].position;
                let p2 = tet_mesh.nodes[elem.node_indices[2]].position;
                let p3 = tet_mesh.nodes[elem.node_indices[3]].position;
                list.push(Tet4Element::new(elem.id, elem.node_indices, [p0, p1, p2, p3])?);
            }
            PartElements::Tet4(list)
        };

        let surf_tris = tet_mesh.extract_surface_triangles();
        let h_char = estimate_mesh_char_length(&tet_mesh);

        node_offsets.push(total_nodes);
        total_nodes += tet_mesh.node_count();
        total_elements += tet_mesh.elements.len();

        tet_meshes.push(tet_mesh);
        d_matrices.push(d_mat);
        part_elements.push(elems);
        resolved_bcs.push(resolved_bc);
        surf_tris_per_part.push(surf_tris);
        h_char_per_part.push(h_char);
    }

    // 2. Resolve tied contact interfaces (explicit or geometric auto-detection fallback)
    let mut tied_constraints: Vec<TiedNodeConstraint> = Vec::new();
    let mut interface_specs_meta: Vec<(usize, usize, f64, bool)> = Vec::new(); // (idx_a, idx_b, k_tie, auto_detected)
    let penalty_scale = if opts.penalty_scale.is_finite() && opts.penalty_scale > 0.0 {
        opts.penalty_scale
    } else {
        DEFAULT_PENALTY_SCALE
    };

    if !tied_contacts.is_empty() {
        for spec in tied_contacts {
            let &idx_a = part_id_to_idx.get(&spec.part_a).ok_or_else(|| {
                FeaError::General(format!(
                    "Tied contact references unknown part_a '{}'",
                    spec.part_a
                ))
            })?;
            let &idx_b = part_id_to_idx.get(&spec.part_b).ok_or_else(|| {
                FeaError::General(format!(
                    "Tied contact references unknown part_b '{}'",
                    spec.part_b
                ))
            })?;
            if idx_a == idx_b {
                return Err(FeaError::General(format!(
                    "Tied contact cannot connect part '{}' to itself",
                    spec.part_a
                )));
            }

            let h_max = h_char_per_part[idx_a].max(h_char_per_part[idx_b]);
            let cross_tol = if spec.tolerance_m > 0.0 && spec.tolerance_m.is_finite() {
                spec.tolerance_m
            } else {
                (0.35 * h_max).max(5e-4)
            };

            let (nodes_a, tris_a) = resolve_interface_nodes_and_triangles(
                &tet_meshes[idx_a],
                &surf_tris_per_part[idx_a],
                &spec.face_a_triangles,
            )?;
            let (nodes_b, tris_b) = resolve_interface_nodes_and_triangles(
                &tet_meshes[idx_b],
                &surf_tris_per_part[idx_b],
                &spec.face_b_triangles,
            )?;

            let e_max = parts[idx_a]
                .material
                .youngs_modulus_pa()
                .max(parts[idx_b].material.youngs_modulus_pa());
            let h_avg = 0.5 * (h_char_per_part[idx_a] + h_char_per_part[idx_b]);
            let k_tie = penalty_scale * e_max * h_avg;
            let iface_idx = interface_specs_meta.len();

            let (cnt_ab, _) = project_side_onto_triangles(
                iface_idx,
                idx_a,
                node_offsets[idx_a],
                &tet_meshes[idx_a],
                &nodes_a,
                None,
                node_offsets[idx_b],
                &tet_meshes[idx_b],
                &tris_b,
                cross_tol,
                k_tie,
                &mut tied_constraints,
            );
            let (cnt_ba, _) = project_side_onto_triangles(
                iface_idx,
                idx_b,
                node_offsets[idx_b],
                &tet_meshes[idx_b],
                &nodes_b,
                None,
                node_offsets[idx_a],
                &tet_meshes[idx_a],
                &tris_a,
                cross_tol,
                k_tie,
                &mut tied_constraints,
            );

            if cnt_ab + cnt_ba == 0 {
                return Err(FeaError::NoBoundaryNodesMatched {
                    tolerance: cross_tol,
                });
            }
            interface_specs_meta.push((idx_a, idx_b, k_tie, false));
        }
    } else if num_parts > 1 {
        // Auto-detection fallback: discover touching part pairs within geometric tolerance
        let part_aabbs: Vec<BoundingBox> = tet_meshes.iter().map(TetrahedralMesh::bounding_box).collect();

        for i in 0..num_parts {
            for j in (i + 1)..num_parts {
                let h_max = h_char_per_part[i].max(h_char_per_part[j]);
                let auto_tol = opts
                    .auto_detect_tolerance_m
                    .filter(|&t| t.is_finite() && t > 0.0)
                    .unwrap_or_else(|| (0.35 * h_max).max(5e-4));

                let a_min = [
                    part_aabbs[i].min[0] - auto_tol,
                    part_aabbs[i].min[1] - auto_tol,
                    part_aabbs[i].min[2] - auto_tol,
                ];
                let a_max = [
                    part_aabbs[i].max[0] + auto_tol,
                    part_aabbs[i].max[1] + auto_tol,
                    part_aabbs[i].max[2] + auto_tol,
                ];
                let b_min = [
                    part_aabbs[j].min[0] - auto_tol,
                    part_aabbs[j].min[1] - auto_tol,
                    part_aabbs[j].min[2] - auto_tol,
                ];
                let b_max = [
                    part_aabbs[j].max[0] + auto_tol,
                    part_aabbs[j].max[1] + auto_tol,
                    part_aabbs[j].max[2] + auto_tol,
                ];

                if !aabbs_overlap(a_min, a_max, b_min, b_max) {
                    continue;
                }

                // Prefilter exterior triangles near the overlap region
                let tris_i: Vec<[usize; 3]> = surf_tris_per_part[i]
                    .iter()
                    .copied()
                    .filter(|&tri| {
                        let (tmin, tmax) = triangle_aabb_expanded(&tet_meshes[i], tri, auto_tol);
                        aabbs_overlap(tmin, tmax, b_min, b_max)
                    })
                    .collect();
                let tris_j: Vec<[usize; 3]> = surf_tris_per_part[j]
                    .iter()
                    .copied()
                    .filter(|&tri| {
                        let (tmin, tmax) = triangle_aabb_expanded(&tet_meshes[j], tri, auto_tol);
                        aabbs_overlap(tmin, tmax, a_min, a_max)
                    })
                    .collect();

                if tris_i.is_empty() || tris_j.is_empty() {
                    continue;
                }

                let mut nodes_i_set = HashSet::new();
                for &[a, b, c] in &tris_i {
                    nodes_i_set.insert(a);
                    nodes_i_set.insert(b);
                    nodes_i_set.insert(c);
                }
                let mut nodes_i: Vec<usize> = nodes_i_set.into_iter().collect();
                nodes_i.sort_unstable();

                let mut nodes_j_set = HashSet::new();
                for &[a, b, c] in &tris_j {
                    nodes_j_set.insert(a);
                    nodes_j_set.insert(b);
                    nodes_j_set.insert(c);
                }
                let mut nodes_j: Vec<usize> = nodes_j_set.into_iter().collect();
                nodes_j.sort_unstable();

                let e_max = parts[i]
                    .material
                    .youngs_modulus_pa()
                    .max(parts[j].material.youngs_modulus_pa());
                let h_avg = 0.5 * (h_char_per_part[i] + h_char_per_part[j]);
                let k_tie = penalty_scale * e_max * h_avg;
                let iface_idx = interface_specs_meta.len();
                let before_len = tied_constraints.len();

                let mut normals_i: HashMap<usize, Vector3<f64>> = HashMap::new();
                for &[a, b, c] in &tris_i {
                    let pa = tet_meshes[i].nodes[a].pos_vec();
                    let pb = tet_meshes[i].nodes[b].pos_vec();
                    let pc = tet_meshes[i].nodes[c].pos_vec();
                    let cross = (pb - pa).cross(&(pc - pa));
                    for nid in [a, b, c] {
                        *normals_i.entry(nid).or_insert_with(Vector3::zeros) += cross;
                    }
                }
                for n in normals_i.values_mut() {
                    let len = n.norm();
                    if len > 1e-18 {
                        *n /= len;
                    }
                }
                let mut normals_j: HashMap<usize, Vector3<f64>> = HashMap::new();
                for &[a, b, c] in &tris_j {
                    let pa = tet_meshes[j].nodes[a].pos_vec();
                    let pb = tet_meshes[j].nodes[b].pos_vec();
                    let pc = tet_meshes[j].nodes[c].pos_vec();
                    let cross = (pb - pa).cross(&(pc - pa));
                    for nid in [a, b, c] {
                        *normals_j.entry(nid).or_insert_with(Vector3::zeros) += cross;
                    }
                }
                for n in normals_j.values_mut() {
                    let len = n.norm();
                    if len > 1e-18 {
                        *n /= len;
                    }
                }

                let (cnt_ij, _) = project_side_onto_triangles(
                    iface_idx,
                    i,
                    node_offsets[i],
                    &tet_meshes[i],
                    &nodes_i,
                    Some(&normals_i),
                    node_offsets[j],
                    &tet_meshes[j],
                    &tris_j,
                    auto_tol,
                    k_tie,
                    &mut tied_constraints,
                );
                let (cnt_ji, _) = project_side_onto_triangles(
                    iface_idx,
                    j,
                    node_offsets[j],
                    &tet_meshes[j],
                    &nodes_j,
                    Some(&normals_j),
                    node_offsets[i],
                    &tet_meshes[i],
                    &tris_i,
                    auto_tol,
                    k_tie,
                    &mut tied_constraints,
                );

                if cnt_ij + cnt_ji > 0 {
                    interface_specs_meta.push((i, j, k_tie, true));
                } else {
                    tied_constraints.truncate(before_len);
                }
            }
        }
    }

    // 3. Build global Dirichlet map and verify component connectivity & rigid-body constraints
    let total_dofs = total_nodes * 3;
    let mut global_fixed_dofs: HashMap<usize, f64> = HashMap::new();
    for (p_idx, bc) in resolved_bcs.iter().enumerate() {
        let dof_off = node_offsets[p_idx] * 3;
        for (&local_dof, &val) in &bc.fixed_dofs {
            global_fixed_dofs.insert(dof_off + local_dof, val);
        }
    }
    if global_fixed_dofs.is_empty() {
        return Err(FeaError::UnconstrainedModel);
    }

    let mut uf_parent: Vec<usize> = (0..num_parts).collect();
    for &(idx_a, idx_b, _, _) in &interface_specs_meta {
        uf_union(&mut uf_parent, idx_a, idx_b);
    }
    let mut components: HashMap<usize, Vec<usize>> = HashMap::new();
    for p_idx in 0..num_parts {
        let root = uf_find(&mut uf_parent, p_idx);
        components.entry(root).or_default().push(p_idx);
    }

    let mut global_rbm_ok = true;
    for comp_parts in components.values() {
        let has_any_fixed = comp_parts
            .iter()
            .any(|&p| !resolved_bcs[p].fixed_dofs.is_empty());
        if !has_any_fixed {
            return Err(FeaError::UnconstrainedModel);
        }
        if !check_component_rigid_body_modes(
            comp_parts,
            &tet_meshes,
            &node_offsets,
            &global_fixed_dofs,
        ) {
            global_rbm_ok = false;
        }
    }

    // 4. Assemble global K * u = F over free DOFs
    let mut global_to_free = vec![None; total_dofs];
    let mut free_to_global = Vec::with_capacity(total_dofs);
    let mut num_free = 0usize;
    for (d, slot) in global_to_free.iter_mut().enumerate().take(total_dofs) {
        if !global_fixed_dofs.contains_key(&d) {
            *slot = Some(num_free);
            free_to_global.push(d);
            num_free += 1;
        }
    }

    let mut u_global = vec![0.0; total_dofs];
    if num_free == 0 {
        for (&d, &val) in &global_fixed_dofs {
            u_global[d] = val;
        }
    } else {
        let mut f_free = vec![0.0; num_free];
        for (p_idx, bc) in resolved_bcs.iter().enumerate() {
            let off = node_offsets[p_idx];
            for (local_n, &force) in bc.nodal_forces.iter().enumerate() {
                let g_node = off + local_n;
                for axis in 0..3 {
                    if let Some(f_idx) = global_to_free[3 * g_node + axis] {
                        f_free[f_idx] += force[axis];
                    }
                }
            }
        }

        let mut row_entries: Vec<Vec<(usize, f64)>> = vec![Vec::with_capacity(48); num_free];

        // Assemble each part's elastic stiffness matrix into the global free system
        for (p_idx, elems) in part_elements.iter().enumerate() {
            let off = node_offsets[p_idx];
            let d_mat = &d_matrices[p_idx];
            match elems {
                PartElements::Tet4(tet4s) => {
                    let elem_stiffnesses: Vec<([usize; 12], crate::element::Matrix12<f64>)> =
                        if tet4s.len() >= PARALLEL_ELEMENT_THRESHOLD {
                            tet4s
                                .par_iter()
                                .map(|elem| {
                                    let ke = elem.stiffness_matrix(d_mat);
                                    let mut dofs = [0usize; 12];
                                    for (li, &ln) in elem.node_indices.iter().enumerate() {
                                        let gn = off + ln;
                                        dofs[3 * li] = 3 * gn;
                                        dofs[3 * li + 1] = 3 * gn + 1;
                                        dofs[3 * li + 2] = 3 * gn + 2;
                                    }
                                    (dofs, ke)
                                })
                                .collect()
                        } else {
                            tet4s
                                .iter()
                                .map(|elem| {
                                    let ke = elem.stiffness_matrix(d_mat);
                                    let mut dofs = [0usize; 12];
                                    for (li, &ln) in elem.node_indices.iter().enumerate() {
                                        let gn = off + ln;
                                        dofs[3 * li] = 3 * gn;
                                        dofs[3 * li + 1] = 3 * gn + 1;
                                        dofs[3 * li + 2] = 3 * gn + 2;
                                    }
                                    (dofs, ke)
                                })
                                .collect()
                        };

                    for (dofs, ke) in &elem_stiffnesses {
                        for a in 0..12 {
                            let da = dofs[a];
                            if let Some(free_a) = global_to_free[da] {
                                let row_vec = &mut row_entries[free_a];
                                for b in 0..12 {
                                    let db = dofs[b];
                                    let val = ke[(a, b)];
                                    if val.abs() <= 1e-25 {
                                        continue;
                                    }
                                    if let Some(free_b) = global_to_free[db] {
                                        row_vec.push((free_b, val));
                                    } else if let Some(&u_pres) = global_fixed_dofs.get(&db) {
                                        if u_pres.abs() > 1e-15 {
                                            f_free[free_a] -= val * u_pres;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                PartElements::Tet10(tet10s) => {
                    let elem_stiffnesses: Vec<([usize; 30], crate::element::Matrix30<f64>)> =
                        if tet10s.len() >= PARALLEL_ELEMENT_THRESHOLD {
                            tet10s
                                .par_iter()
                                .map(|elem| {
                                    let ke = elem.stiffness_matrix(d_mat);
                                    let mut dofs = [0usize; 30];
                                    for (li, &ln) in elem.node_indices.iter().enumerate() {
                                        let gn = off + ln;
                                        dofs[3 * li] = 3 * gn;
                                        dofs[3 * li + 1] = 3 * gn + 1;
                                        dofs[3 * li + 2] = 3 * gn + 2;
                                    }
                                    (dofs, ke)
                                })
                                .collect()
                        } else {
                            tet10s
                                .iter()
                                .map(|elem| {
                                    let ke = elem.stiffness_matrix(d_mat);
                                    let mut dofs = [0usize; 30];
                                    for (li, &ln) in elem.node_indices.iter().enumerate() {
                                        let gn = off + ln;
                                        dofs[3 * li] = 3 * gn;
                                        dofs[3 * li + 1] = 3 * gn + 1;
                                        dofs[3 * li + 2] = 3 * gn + 2;
                                    }
                                    (dofs, ke)
                                })
                                .collect()
                        };

                    for (dofs, ke) in &elem_stiffnesses {
                        for a in 0..30 {
                            let da = dofs[a];
                            if let Some(free_a) = global_to_free[da] {
                                let row_vec = &mut row_entries[free_a];
                                for b in 0..30 {
                                    let db = dofs[b];
                                    let val = ke[(a, b)];
                                    if val.abs() <= 1e-25 {
                                        continue;
                                    }
                                    if let Some(free_b) = global_to_free[db] {
                                        row_vec.push((free_b, val));
                                    } else if let Some(&u_pres) = global_fixed_dofs.get(&db) {
                                        if u_pres.abs() > 1e-15 {
                                            f_free[free_a] -= val * u_pres;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Assemble tied-contact penalty coupling blocks (0.5 * k_tie * ||u_m - sum w_k u_sk||^2)
        for tc in &tied_constraints {
            let nodes4 = [
                tc.master_node,
                tc.slave_nodes[0],
                tc.slave_nodes[1],
                tc.slave_nodes[2],
            ];
            let coeffs = [1.0, -tc.weights[0], -tc.weights[1], -tc.weights[2]];
            for axis in 0..3 {
                for a in 0..4 {
                    let da = 3 * nodes4[a] + axis;
                    if let Some(free_a) = global_to_free[da] {
                        let row_vec = &mut row_entries[free_a];
                        for b in 0..4 {
                            let db = 3 * nodes4[b] + axis;
                            let val = tc.k_tie * coeffs[a] * coeffs[b];
                            if val.abs() <= 1e-25 {
                                continue;
                            }
                            if let Some(free_b) = global_to_free[db] {
                                row_vec.push((free_b, val));
                            } else if let Some(&u_pres) = global_fixed_dofs.get(&db) {
                                if u_pres.abs() > 1e-15 {
                                    f_free[free_a] -= val * u_pres;
                                }
                            }
                        }
                    }
                }
            }
        }

        let k_free = CsrMatrix::from_row_entries(num_free, num_free, row_entries);
        let u_free = solve_linear_robust(
            &k_free,
            &f_free,
            LinearSolverKind::Auto,
            opts.solver_options,
        )?;
        if u_free.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::SolverConvergenceFailed {
                iterations: 0,
                residual: f64::NAN,
                tolerance: opts.solver_options.tolerance,
            });
        }

        for (free_idx, &g_dof) in free_to_global.iter().enumerate() {
            u_global[g_dof] = u_free[free_idx];
        }
        for (&g_dof, &val) in &global_fixed_dofs {
            u_global[g_dof] = val;
        }
    }

    // 5. Compute tied-interface penalty forces (K_tie * u), interface slips, and per-part reactions
    let mut f_tie_global = vec![[0.0f64; 3]; total_nodes];
    let num_ifaces = interface_specs_meta.len();
    let mut iface_pair_counts = vec![0usize; num_ifaces];
    let mut iface_max_gap_m = vec![0.0_f64; num_ifaces];
    let mut iface_max_slip_m = vec![0.0_f64; num_ifaces];
    // Force exerted by part_b onto part_a across interface `iface_idx`
    let mut iface_force_on_a = vec![Vector3::<f64>::zeros(); num_ifaces];

    for tc in &tied_constraints {
        let iface_idx = tc.interface_idx;
        let (idx_a, _, _, _) = interface_specs_meta[iface_idx];
        iface_pair_counts[iface_idx] += 1;
        iface_max_gap_m[iface_idx] = iface_max_gap_m[iface_idx].max(tc.gap_m);

        let nodes4 = [
            tc.master_node,
            tc.slave_nodes[0],
            tc.slave_nodes[1],
            tc.slave_nodes[2],
        ];
        let coeffs = [1.0, -tc.weights[0], -tc.weights[1], -tc.weights[2]];

        let mut jump = [0.0f64; 3];
        for axis in 0..3 {
            jump[axis] = u_global[3 * tc.master_node + axis]
                - (tc.weights[0] * u_global[3 * tc.slave_nodes[0] + axis]
                    + tc.weights[1] * u_global[3 * tc.slave_nodes[1] + axis]
                    + tc.weights[2] * u_global[3 * tc.slave_nodes[2] + axis]);
        }
        let slip_mag = (jump[0] * jump[0] + jump[1] * jump[1] + jump[2] * jump[2]).sqrt();
        iface_max_slip_m[iface_idx] = iface_max_slip_m[iface_idx].max(slip_mag);

        // Penalty nodal force (K_tie_c * u) on nodes4
        for a in 0..4 {
            let gn = nodes4[a];
            for axis in 0..3 {
                f_tie_global[gn][axis] += tc.k_tie * coeffs[a] * jump[axis];
            }
        }

        // Force exerted on part_a by part_b = -(K_tie_c * u)|_{part_a}
        let jump_vec = Vector3::new(jump[0], jump[1], jump[2]);
        if tc.master_part == idx_a {
            iface_force_on_a[iface_idx] -= jump_vec * tc.k_tie;
        } else {
            // master is part_b, slave nodes belong to part_a with coeffs = -weights
            let w_sum = tc.weights[0] + tc.weights[1] + tc.weights[2];
            iface_force_on_a[iface_idx] += jump_vec * (tc.k_tie * w_sum);
        }
    }

    // 6. Compute global assembly center of mass for global moment equilibrium
    let mut global_com_weighted = Vector3::<f64>::zeros();
    let mut global_node_count = 0usize;
    let mut g_min = [f64::INFINITY; 3];
    let mut g_max = [f64::NEG_INFINITY; 3];
    for mesh in &tet_meshes {
        for node in &mesh.nodes {
            global_com_weighted += node.pos_vec();
            global_node_count += 1;
            for axis in 0..3 {
                g_min[axis] = g_min[axis].min(node.position[axis]);
                g_max[axis] = g_max[axis].max(node.position[axis]);
            }
        }
    }
    let global_com = if global_node_count > 0 {
        global_com_weighted / (global_node_count as f64)
    } else {
        Vector3::zeros()
    };
    let global_l_char = (g_max[0] - g_min[0])
        .max(g_max[1] - g_min[1])
        .max(g_max[2] - g_min[2])
        .max(1e-6);

    // 7. Post-process each part's stresses, displacements, reactions, and FeaReport
    let mut per_part_results = Vec::with_capacity(num_parts);
    let mut global_f_sum = Vector3::<f64>::zeros();
    let mut global_r_sum = Vector3::<f64>::zeros();
    let mut global_mf_sum = Vector3::<f64>::zeros();
    let mut global_mr_sum = Vector3::<f64>::zeros();
    let mut global_f_abs_sum = 0.0_f64;

    let mut global_max_vm_mpa = 0.0_f64;
    let mut global_max_disp_mm = 0.0_f64;
    let mut global_min_fos = f64::INFINITY;

    let elapsed_ms = start_time.elapsed().as_secs_f64() * 1000.0;

    for p_idx in 0..num_parts {
        let part = &parts[p_idx];
        let mesh = &tet_meshes[p_idx];
        let off = node_offsets[p_idx];
        let n_p = mesh.node_count();
        let u_part = &u_global[3 * off..3 * (off + n_p)];
        let d_mat = &d_matrices[p_idx];
        let bc = &resolved_bcs[p_idx];

        let mut report = match &part_elements[p_idx] {
            PartElements::Tet4(elems) => compute_fea_results_with_boundary(
                &part.part_id,
                mesh,
                elems,
                d_mat,
                Some(bc),
                u_part,
                part.material.yield_strength_pa(),
                elapsed_ms,
            ),
            PartElements::Tet10(elems) => compute_fea_results_with_boundary_tet10(
                &part.part_id,
                mesh,
                elems,
                d_mat,
                Some(bc),
                u_part,
                part.material.yield_strength_pa(),
                elapsed_ms,
            ),
        };

        // Reconcile per-part reaction, applied force, and tied interface force balance
        let ku_part = compute_part_ku(mesh, &part_elements[p_idx], d_mat, u_part);
        let mut part_f_sum = Vector3::<f64>::zeros();
        let mut part_r_sum = Vector3::<f64>::zeros();
        let mut part_iface_on_p = Vector3::<f64>::zeros();
        let mut part_mf_sum = Vector3::<f64>::zeros();
        let mut part_mr_sum = Vector3::<f64>::zeros();
        let mut part_miface_on_p = Vector3::<f64>::zeros();
        let mut part_f_abs_sum = 0.0_f64;
        let mut part_iface_abs_sum = 0.0_f64;

        for local_n in 0..n_p {
            let fn_vec = Vector3::from(bc.nodal_forces[local_n]);
            let tie_vec = Vector3::from(f_tie_global[off + local_n]);
            let arm = mesh.nodes[local_n].pos_vec() - global_com;

            part_f_sum += fn_vec;
            part_f_abs_sum += fn_vec.norm();
            part_iface_on_p -= tie_vec;
            part_iface_abs_sum += tie_vec.norm();
            part_mf_sum += arm.cross(&fn_vec);
            part_miface_on_p -= arm.cross(&tie_vec);

            global_f_sum += fn_vec;
            global_f_abs_sum += fn_vec.norm();
            global_mf_sum += arm.cross(&fn_vec);

            let mut r_node = Vector3::<f64>::zeros();
            for axis in 0..3 {
                let local_dof = 3 * local_n + axis;
                if bc.fixed_dofs.contains_key(&local_dof) {
                    r_node[axis] = ku_part[local_n][axis] + tie_vec[axis] - fn_vec[axis];
                }
            }
            part_r_sum += r_node;
            part_mr_sum += arm.cross(&r_node);
            global_r_sum += r_node;
            global_mr_sum += arm.cross(&r_node);
        }

        let part_f_ref = part_f_sum
            .norm()
            .max(part_f_abs_sum)
            .max(part_iface_on_p.norm())
            .max(part_iface_abs_sum)
            .max(1e-12);
        let part_imb = (part_r_sum + part_f_sum + part_iface_on_p).norm();
        let part_eq_rel = part_imb / part_f_ref;
        let part_eq_pct = part_eq_rel * 100.0;

        let part_dims = mesh.bounding_box().dimensions();
        let part_l_char = part_dims[0].max(part_dims[1]).max(part_dims[2]).max(1e-6);
        let part_m_ref = part_mf_sum
            .norm()
            .max(part_mr_sum.norm())
            .max(part_miface_on_p.norm())
            .max(part_f_ref * part_l_char)
            .max(1e-12);
        let part_mom_imb = (part_mr_sum + part_mf_sum + part_miface_on_p).norm();
        let part_mom_pct = (part_mom_imb / part_m_ref) * 100.0;

        report.diagnostics.applied_total = [part_f_sum.x, part_f_sum.y, part_f_sum.z];
        report.diagnostics.reaction_total = [part_r_sum.x, part_r_sum.y, part_r_sum.z];
        report.diagnostics.applied_moment_total = [part_mf_sum.x, part_mf_sum.y, part_mf_sum.z];
        report.diagnostics.reaction_moment_total = [part_mr_sum.x, part_mr_sum.y, part_mr_sum.z];
        report.diagnostics.equilibrium_relative_error = part_eq_rel;
        report.diagnostics.equilibrium_error_pct = part_eq_pct;
        report.diagnostics.moment_equilibrium_error_pct = part_mom_pct;
        report.diagnostics.constrained_rigid_body_modes_ok = global_rbm_ok;
        report.diagnostics.notes.retain(|n| {
            !n.contains("[EQUILIBRIUM_RESIDUAL]") && !n.contains("[RIGID_BODY_MODES]")
        });
        if part_eq_pct > 1.0 {
            report.diagnostics.notes.push(format!(
                "Warning [EQUILIBRIUM_RESIDUAL]: Static force equilibrium error ({part_eq_pct:.4}%) exceeds 1.0% threshold."
            ));
        }
        if !global_rbm_ok {
            report.diagnostics.notes.push(
                "Warning [RIGID_BODY_MODES]: Assembly Dirichlet boundary conditions do not kinematically constrain all 6 3D rigid-body modes.".to_string(),
            );
        }
        report.confidence = if !report.diagnostics.mesh_closed
            || !global_rbm_ok
            || part_eq_pct > 1.0
            || report.diagnostics.critical_node_near_constraint
            || report.diagnostics.element_quality.min < 0.05
        {
            "low".to_string()
        } else if part_eq_pct > 0.01
            || report.diagnostics.element_quality.min < 0.25
            || report.element_count < 200
        {
            "medium".to_string()
        } else {
            "high".to_string()
        };

        let vm_mpa = report.max_stress_von_mises_pa / 1.0e6;
        let disp_mm = report.max_displacement_m * 1000.0;
        let excl_mpa = report.diagnostics.max_stress_excluding_constraint_zone / 1.0e6;
        let yield_mpa = report.yield_strength_pa / 1.0e6;

        global_max_vm_mpa = global_max_vm_mpa.max(vm_mpa);
        global_max_disp_mm = global_max_disp_mm.max(disp_mm);
        global_min_fos = global_min_fos.min(report.factor_of_safety);

        per_part_results.push(AssemblyPartResult {
            part_id: part.part_id.clone(),
            max_von_mises_mpa: vm_mpa,
            max_stress_excluding_constraint_zone_mpa: excl_mpa,
            max_displacement_mm: disp_mm,
            yield_strength_mpa: yield_mpa,
            safety_factor: report.factor_of_safety,
            verdict: report.verdict.clone(),
            reaction_force: [part_r_sum.x, part_r_sum.y, part_r_sum.z],
            interface_force_n: [part_iface_on_p.x, part_iface_on_p.y, part_iface_on_p.z],
            node_count: report.node_count,
            element_count: report.element_count,
            report,
            tet_mesh: mesh.clone(),
        });
    }

    // 8. Global diagnostics & report
    let global_f_ref = global_f_sum.norm().max(global_f_abs_sum).max(1e-12);
    let global_eq_rel = (global_r_sum + global_f_sum).norm() / global_f_ref;
    let global_eq_pct = global_eq_rel * 100.0;

    let global_m_ref = global_mf_sum
        .norm()
        .max(global_f_ref * global_l_char)
        .max(1e-12);
    let global_mom_pct = ((global_mr_sum + global_mf_sum).norm() / global_m_ref) * 100.0;

    let mut interfaces = Vec::with_capacity(num_ifaces);
    let mut total_tied_pairs = 0usize;
    let mut max_iface_slip_mm = 0.0_f64;
    for (idx, &(idx_a, idx_b, k_tie, auto_detected)) in interface_specs_meta.iter().enumerate() {
        let pairs = iface_pair_counts[idx];
        let slip_mm = iface_max_slip_m[idx] * 1000.0;
        let f_on_a = iface_force_on_a[idx];
        total_tied_pairs += pairs;
        max_iface_slip_mm = max_iface_slip_mm.max(slip_mm);
        interfaces.push(AssemblyTiedInterfaceSummary {
            part_a: parts[idx_a].part_id.clone(),
            part_b: parts[idx_b].part_id.clone(),
            tied_node_pairs: pairs,
            max_gap_m: iface_max_gap_m[idx],
            max_slip_mm: slip_mm,
            penalty_stiffness_n_per_m: k_tie,
            transmitted_force_n: [f_on_a.x, f_on_a.y, f_on_a.z],
            auto_detected,
        });
    }

    let mut notes = Vec::new();
    if global_eq_pct > 1.0 {
        notes.push(format!(
            "Warning [EQUILIBRIUM_RESIDUAL]: Global assembly force equilibrium error ({global_eq_pct:.4}%) exceeds 1.0% threshold."
        ));
    }
    if !global_rbm_ok {
        notes.push(
            "Warning [RIGID_BODY_MODES]: Assembly Dirichlet boundary conditions do not constrain all 6 3D rigid-body modes.".to_string(),
        );
    }

    if !global_min_fos.is_finite() {
        global_min_fos = 999.0;
    }
    let verdict = if global_min_fos >= 1.0 {
        "PASS".to_string()
    } else {
        "FAIL".to_string()
    };

    let part_ids: Vec<String> = parts.iter().map(|p| p.part_id.clone()).collect();

    Ok(AssemblyFeaReport {
        part_ids,
        per_part_results,
        max_von_mises_mpa: global_max_vm_mpa,
        max_displacement_mm: global_max_disp_mm,
        min_safety_factor: global_min_fos,
        verdict,
        diagnostics: AssemblyFeaDiagnostics {
            equilibrium_error_pct: global_eq_pct,
            equilibrium_relative_error: global_eq_rel,
            moment_equilibrium_error_pct: global_mom_pct,
            applied_total: [global_f_sum.x, global_f_sum.y, global_f_sum.z],
            reaction_total: [global_r_sum.x, global_r_sum.y, global_r_sum.z],
            tied_node_pairs: total_tied_pairs,
            tied_interfaces_count: interfaces.len(),
            max_interface_slip_mm: max_iface_slip_mm,
            constrained_rigid_body_modes_ok: global_rbm_ok,
            total_nodes,
            total_elements,
            element_order: opts.element_order.as_u8(),
            interfaces,
            notes,
        },
        computation_time_ms: start_time.elapsed().as_secs_f64() * 1000.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boundary::{extract_face_triangles, AabbFace};
    use mcp_cad_core::material::MaterialRegistry;
    use mcp_cad_core::topology::{TriangleMesh, Vertex};

    /// Helper: builds a closed box `TriangleMesh` with named faces (`face_ids`) covering
    /// `[min_x, max_x] x [min_y, max_y] x [min_z, max_z]` in meters.
    fn make_box_mesh(min: [f64; 3], max: [f64; 3]) -> TriangleMesh {
        let corners = [
            [min[0], min[1], min[2]], // 0
            [max[0], min[1], min[2]], // 1
            [max[0], max[1], min[2]], // 2
            [min[0], max[1], min[2]], // 3
            [min[0], min[1], max[2]], // 4
            [max[0], min[1], max[2]], // 5
            [max[0], max[1], max[2]], // 6
            [min[0], max[1], max[2]], // 7
        ];
        // Outward-oriented 12 triangles (2 per face)
        let tris = [
            // -Z (0)
            ([0, 3, 2], [0.0, 0.0, -1.0], 0u32),
            ([0, 2, 1], [0.0, 0.0, -1.0], 0u32),
            // +Z (1)
            ([4, 5, 6], [0.0, 0.0, 1.0], 1u32),
            ([4, 6, 7], [0.0, 0.0, 1.0], 1u32),
            // -X (2)
            ([0, 4, 7], [-1.0, 0.0, 0.0], 2u32),
            ([0, 7, 3], [-1.0, 0.0, 0.0], 2u32),
            // +X (3)
            ([1, 2, 6], [1.0, 0.0, 0.0], 3u32),
            ([1, 6, 5], [1.0, 0.0, 0.0], 3u32),
            // -Y (4)
            ([0, 1, 5], [0.0, -1.0, 0.0], 4u32),
            ([0, 5, 4], [0.0, -1.0, 0.0], 4u32),
            // +Y (5)
            ([3, 7, 6], [0.0, 1.0, 0.0], 5u32),
            ([3, 6, 2], [0.0, 1.0, 0.0], 5u32),
        ];

        let vertices: Vec<Vertex> = corners
            .iter()
            .map(|&p| Vertex::new(p, [0.0, 1.0, 0.0]))
            .collect();
        let mut indices = Vec::with_capacity(12);
        let mut face_ids = Vec::with_capacity(12);
        for (tri, _, fid) in tris {
            indices.push(tri);
            face_ids.push(fid);
        }
        let mut mesh = TriangleMesh::new(vertices, indices);
        mesh.face_ids = face_ids;
        mesh
    }

    #[test]
    fn test_opt14_two_part_tied_cantilever_explicit_and_equilibrium() {
        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").unwrap().clone();
        let mesh_a = make_box_mesh([0.0, -0.01, -0.01], [0.05, 0.01, 0.01]);
        let mesh_b = make_box_mesh([0.05, -0.01, -0.01], [0.10, 0.01, 0.01]);

        let face_a_max_x = extract_face_triangles(&mesh_a, &[3]);
        let face_b_min_x = extract_face_triangles(&mesh_b, &[2]);
        assert_eq!(face_a_max_x.len(), 2);
        assert_eq!(face_b_min_x.len(), 2);

        let mut part_a = AssemblyPartInput::new("support_a", mesh_a, steel.clone());
        part_a.fixed_conditions.push(DirichletConstraint::FixedAabbFace {
            face: AabbFace::MinX,
            tolerance: 1e-4,
            components: crate::boundary::DofComponent::All,
        });

        let applied_fy = -1000.0;
        let mut part_b = AssemblyPartInput::new("cantilever_b", mesh_b, steel);
        part_b.load_conditions.push(NeumannLoad::AabbFaceForce {
            face: AabbFace::MaxX,
            tolerance: 1e-4,
            total_force: [0.0, applied_fy, 0.0],
        });

        let tied = TiedContactSpec {
            part_a: "support_a".to_string(),
            face_a_triangles: face_a_max_x,
            part_b: "cantilever_b".to_string(),
            face_b_triangles: face_b_min_x,
            tolerance_m: 1e-3,
        };

        let opts = AssemblyFeaOptions {
            density: MeshDensity::Coarse,
            element_order: ElementOrder::Quadratic,
            accuracy_mode: AccuracyMode::Standard,
            ..AssemblyFeaOptions::default()
        };

        let report = solve_multi_part_static_fea(&[part_a, part_b], &[tied], Some(opts))
            .expect("Two-part tied cantilever FEA must succeed");

        assert_eq!(report.part_ids, vec!["support_a", "cantilever_b"]);
        assert_eq!(report.per_part_results.len(), 2);
        assert!(
            report.diagnostics.tied_node_pairs >= 9,
            "Expected tied nodes across 20x20mm interface, got {}",
            report.diagnostics.tied_node_pairs
        );
        assert!(
            report.diagnostics.equilibrium_error_pct < 1e-3,
            "Global equilibrium error must be < 0.001%, got {:.6}%",
            report.diagnostics.equilibrium_error_pct
        );
        assert!(
            report.diagnostics.max_interface_slip_mm < 1e-3,
            "Interface slip must be negligible, got {} mm",
            report.diagnostics.max_interface_slip_mm
        );
        assert!(report.diagnostics.constrained_rigid_body_modes_ok);

        let res_a = &report.per_part_results[0];
        let res_b = &report.per_part_results[1];

        // Load must transfer across x=50mm interface into support_a
        assert!(
            res_a.max_von_mises_mpa > 10.0,
            "support_a must carry bending stress from cantilever_b, got {} MPa",
            res_a.max_von_mises_mpa
        );
        assert!(
            res_b.max_von_mises_mpa > 1.0,
            "cantilever_b must carry bending stress, got {} MPa",
            res_b.max_von_mises_mpa
        );
        assert!(
            (res_a.reaction_force[1] + applied_fy).abs() < 1e-2,
            "support_a reaction_force[1] ({}) must balance applied_fy ({})",
            res_a.reaction_force[1],
            applied_fy
        );
        assert!(
            res_b.reaction_force[1].abs() < 1e-6,
            "cantilever_b has no fixed BCs so reaction_force must be ~0, got {:?}",
            res_b.reaction_force
        );

        // Compare tip deflection against Euler-Bernoulli cantilever L=100mm, b=h=20mm, E=200GPa, F=1000N:
        // delta = F * L^3 / (3 * E * I) = 1000 * 0.1^3 / (3 * 200e9 * (0.02^4/12)) = 0.125 mm
        let analytical_disp_mm = 0.125;
        let disp_err_pct =
            ((res_b.max_displacement_mm - analytical_disp_mm).abs() / analytical_disp_mm) * 100.0;
        assert!(
            disp_err_pct < 10.0,
            "Two-part tied cantilever tip displacement ({:.4} mm) must match monolithic analytical ({:.4} mm) within 10%, err = {:.2}%",
            res_b.max_displacement_mm,
            analytical_disp_mm,
            disp_err_pct
        );
    }

    #[test]
    fn test_opt14_auto_detect_tied_contact_and_nonmatching_meshes() {
        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").unwrap().clone();
        let alu = reg.get("aluminum_6061_t6").unwrap().clone();
        // Bracket part_a [0, 50mm] x [-15, 15mm] x [-15, 15mm] and narrower arm part_b [50, 100mm] x [-10, 10mm] x [-10, 10mm]
        let mesh_a = make_box_mesh([0.0, -0.015, -0.015], [0.05, 0.015, 0.015]);
        let mesh_b = make_box_mesh([0.05, -0.010, -0.010], [0.10, 0.010, 0.010]);

        let mut part_a = AssemblyPartInput::new("bracket", mesh_a, steel);
        part_a.fixed_conditions.push(DirichletConstraint::FixedAabbFace {
            face: AabbFace::MinX,
            tolerance: 1e-4,
            components: crate::boundary::DofComponent::All,
        });

        let mut part_b = AssemblyPartInput::new("arm", mesh_b, alu);
        part_b.load_conditions.push(NeumannLoad::AabbFaceForce {
            face: AabbFace::MaxX,
            tolerance: 1e-4,
            total_force: [500.0, -500.0, 0.0],
        });

        // Omit tied_contacts -> triggers geometric auto-detection fallback
        let opts = AssemblyFeaOptions {
            density: MeshDensity::Coarse,
            element_order: ElementOrder::Linear,
            accuracy_mode: AccuracyMode::Standard,
            ..AssemblyFeaOptions::default()
        };

        let report = solve_multi_part_static_fea(&[part_a, part_b], &[], Some(opts))
            .expect("Auto-detected multi-part FEA must succeed");

        assert_eq!(report.diagnostics.tied_interfaces_count, 1);
        assert!(report.diagnostics.interfaces[0].auto_detected);
        assert!(report.diagnostics.tied_node_pairs > 0);
        assert!(report.diagnostics.equilibrium_error_pct < 1e-3);
        let r_a = report.per_part_results[0].reaction_force;
        assert!((r_a[0] + 500.0).abs() < 1e-2);
        assert!((r_a[1] - 500.0).abs() < 1e-2);
    }

    #[test]
    fn test_opt14_rejects_disconnected_unconstrained_part() {
        let reg = MaterialRegistry::new();
        let steel = reg.get("steel_structural_aisi1020").unwrap().clone();
        let mesh_a = make_box_mesh([0.0, -0.01, -0.01], [0.05, 0.01, 0.01]);
        // Separated by 20mm gap -> auto-detect finds 0 tied pairs
        let mesh_b = make_box_mesh([0.07, -0.01, -0.01], [0.12, 0.01, 0.01]);

        let mut part_a = AssemblyPartInput::new("a", mesh_a, steel.clone());
        part_a.fixed_conditions.push(DirichletConstraint::FixedAabbFace {
            face: AabbFace::MinX,
            tolerance: 1e-4,
            components: crate::boundary::DofComponent::All,
        });

        let mut part_b = AssemblyPartInput::new("b", mesh_b, steel);
        part_b.load_conditions.push(NeumannLoad::AabbFaceForce {
            face: AabbFace::MaxX,
            tolerance: 1e-4,
            total_force: [0.0, -100.0, 0.0],
        });

        let opts = AssemblyFeaOptions {
            element_order: ElementOrder::Linear,
            ..AssemblyFeaOptions::default()
        };
        let err = solve_multi_part_static_fea(&[part_a, part_b], &[], Some(opts))
            .expect_err("Disconnected unconstrained part must fail with UnconstrainedModel");
        assert!(matches!(err, FeaError::UnconstrainedModel));
    }
}
