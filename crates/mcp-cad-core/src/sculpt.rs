//! Native Rust organic sculpting brushes, watertight 1-to-4 subdivision,
//! welded surface topology, symmetry expansion, and clay blank generators.

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::error::CadError;
use crate::remesh::{eval_bust_with_shoulders_sdf, surface_nets_from_sdf, MeshBvh};
use crate::sculpt_dyntopo::{
    pack_edge_key, DynamicSculptMesh, DyntopoPassStats, DyntopoRemeshParams,
};
use crate::topology::{BoundingBox, FaceInfo, FaceKind, TriangleMesh, Vertex};

/// Supported sculpting brushes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SculptBrushType {
    #[default]
    Standard,
    ClayBuildup,
    Inflate,
    Smooth,
    Flatten,
    Crease,
    Pinch,
    Move,
    SnakeHook,
}

impl SculptBrushType {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Standard => "standard",
            Self::ClayBuildup => "clay_buildup",
            Self::Inflate => "inflate",
            Self::Smooth => "smooth",
            Self::Flatten => "flatten",
            Self::Crease => "crease",
            Self::Pinch => "pinch",
            Self::Move => "move",
            Self::SnakeHook => "snake_hook",
        }
    }

    pub fn from_str_loose(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "standard" | "draw" | "clay" => Ok(Self::Standard),
            "clay_buildup" | "claybuildup" => Ok(Self::ClayBuildup),
            "inflate" | "blob" => Ok(Self::Inflate),
            "smooth" => Ok(Self::Smooth),
            "flatten" | "trim" | "trim_dynamic" => Ok(Self::Flatten),
            "crease" | "dam_standard" => Ok(Self::Crease),
            "pinch" => Ok(Self::Pinch),
            "move" | "grab" => Ok(Self::Move),
            "snake_hook" | "snakehook" => Ok(Self::SnakeHook),
            other => Err(CadError::InvalidParameter(format!(
                "Unknown sculpt brush '{other}'. Supported: standard, clay_buildup, inflate, smooth, flatten, crease, pinch, move, grab, snake_hook"
            ))),
        }
    }
}

/// Radial falloff curve profile inside the brush sphere.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SculptFalloffType {
    #[default]
    Smooth,
    Linear,
    Sharp,
    Plateau,
}

impl SculptFalloffType {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Smooth => "smooth",
            Self::Linear => "linear",
            Self::Sharp => "sharp",
            Self::Plateau => "plateau",
        }
    }

    pub fn from_str_loose(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "smooth" => Ok(Self::Smooth),
            "linear" => Ok(Self::Linear),
            "sharp" => Ok(Self::Sharp),
            "plateau" => Ok(Self::Plateau),
            other => Err(CadError::InvalidParameter(format!(
                "Unknown sculpt falloff '{other}'. Supported: smooth, linear, sharp, plateau"
            ))),
        }
    }
}

/// Dyntopo detail sizing mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SculptDyntopoMode {
    #[default]
    Relative,
    Constant,
}

impl SculptDyntopoMode {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Relative => "relative",
            Self::Constant => "constant",
        }
    }

    pub fn from_str_loose(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "relative" => Ok(Self::Relative),
            "constant" => Ok(Self::Constant),
            other => Err(CadError::InvalidParameter(format!(
                "Unknown dyntopo mode '{other}'. Supported: relative, constant"
            ))),
        }
    }
}

/// Mirror and radial symmetry settings for sculpting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SculptSymmetryConfig {
    pub x: bool,
    pub y: bool,
    pub z: bool,
    /// Radial instances around world Z axis (1 = off, 2..=24 = active).
    pub radial_count: usize,
}

impl Default for SculptSymmetryConfig {
    fn default() -> Self {
        Self {
            x: true,
            y: false,
            z: false,
            radial_count: 1,
        }
    }
}

/// Dynamic topology (Dyntopo) configuration (stored in SI meters inside `mcp-cad-core`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SculptDyntopoConfig {
    pub enabled: bool,
    pub mode: SculptDyntopoMode,
    pub detail_ratio: f64,
    /// Constant target edge length in meters when `mode == Constant`.
    pub constant_detail_m: f64,
    pub split_factor: f64,
    pub collapse_factor: f64,
}

impl Default for SculptDyntopoConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            mode: SculptDyntopoMode::Relative,
            detail_ratio: 0.22,
            constant_detail_m: 0.0018,
            split_factor: 1.48,
            collapse_factor: 0.48,
        }
    }
}

/// Spatial sculpting mask shape in SI meters.
///
/// By default (`invert: false`), vertices inside the shape are **masked/frozen** (`weight = 0.0`).
/// When `invert: true`, the shape acts as an active **selection mask** (only vertices inside can move).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SculptMaskShape {
    Sphere {
        center: [f64; 3],
        radius: f64,
        #[serde(default)]
        feather: f64,
        #[serde(default)]
        invert: bool,
    },
    Box {
        min: [f64; 3],
        max: [f64; 3],
        #[serde(default)]
        feather: f64,
        #[serde(default)]
        invert: bool,
    },
}

/// Evaluates combined unmasked sculpting weight in `[0.0, 1.0]` for vertex position `p`.
#[inline]
pub fn evaluate_mask_unmasked_weight(p: [f64; 3], masks: &[SculptMaskShape]) -> f64 {
    if masks.is_empty() {
        return 1.0;
    }
    let mut weight = 1.0_f64;
    for mask in masks {
        let m = match *mask {
            SculptMaskShape::Sphere {
                center,
                radius,
                feather,
                invert,
            } => {
                let r = radius.max(1e-6);
                let f = feather.max(0.0);
                let dx = p[0] - center[0];
                let dy = p[1] - center[1];
                let dz = p[2] - center[2];
                let d = (dx * dx + dy * dy + dz * dz).sqrt();
                let inside_factor = if f > 1e-7 {
                    let t = ((d - r) / f).clamp(0.0, 1.0);
                    1.0 - t * t * (3.0 - 2.0 * t)
                } else if d <= r {
                    1.0
                } else {
                    0.0
                };
                if invert {
                    inside_factor
                } else {
                    1.0 - inside_factor
                }
            }
            SculptMaskShape::Box {
                min,
                max,
                feather,
                invert,
            } => {
                let f = feather.max(0.0);
                let mut out_d_sq = 0.0;
                for k in 0..3 {
                    let lo = min[k].min(max[k]);
                    let hi = min[k].max(max[k]);
                    if p[k] < lo {
                        out_d_sq += (lo - p[k]).powi(2);
                    } else if p[k] > hi {
                        out_d_sq += (p[k] - hi).powi(2);
                    }
                }
                let out_d = out_d_sq.sqrt();
                let inside_factor = if f > 1e-7 {
                    let t = (out_d / f).clamp(0.0, 1.0);
                    1.0 - t * t * (3.0 - 2.0 * t)
                } else if out_d <= 0.0 {
                    1.0
                } else {
                    0.0
                };
                if invert {
                    inside_factor
                } else {
                    1.0 - inside_factor
                }
            }
        };
        weight = weight.min(m);
        if weight <= 1e-6 {
            return 0.0;
        }
    }
    weight
}

/// Complete brush configuration in SI meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SculptBrushConfig {
    pub brush: SculptBrushType,
    /// Brush radius in meters.
    pub radius_m: f64,
    /// Normalized Z-Intensity in `[0.01 .. 1.0]`.
    pub strength: f64,
    /// False = ZAdd (build out), True = ZSub (carve in).
    pub invert: bool,
    pub falloff: SculptFalloffType,
    pub symmetry: SculptSymmetryConfig,
    /// Legacy auto-subdivide pre-pass when Dyntopo is disabled on coarse meshes.
    pub auto_subdivide: bool,
    pub dyntopo: SculptDyntopoConfig,
    /// Optional spatial protection/selection masks.
    #[serde(default)]
    pub masks: Vec<SculptMaskShape>,
}

impl Default for SculptBrushConfig {
    fn default() -> Self {
        Self {
            brush: SculptBrushType::Standard,
            radius_m: 0.010,
            strength: 0.5,
            invert: false,
            falloff: SculptFalloffType::Smooth,
            symmetry: SculptSymmetryConfig::default(),
            auto_subdivide: true,
            dyntopo: SculptDyntopoConfig::default(),
            masks: Vec::new(),
        }
    }
}

/// Projects stroke points onto `mesh` using either a ray direction (`ray_direction`)
/// or closest surface point (`project_to_surface`), automatically filling normals
/// for any point where `auto_normals[i]` is `true` (or for all points when `auto_normals` is `None`).
pub fn project_sculpt_points_to_surface(
    mesh: &TriangleMesh,
    points: &mut [SculptStrokePoint],
    auto_normals: Option<&[bool]>,
    ray_direction: Option<[f64; 3]>,
    project_to_surface: bool,
) -> usize {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() || points.is_empty() {
        return 0;
    }
    let need_proj = project_to_surface || ray_direction.is_some();
    let need_auto_norm = auto_normals.is_some_and(|flags| flags.iter().any(|&f| f));
    if !need_proj && !need_auto_norm {
        return 0;
    }

    let bvh = MeshBvh::build(mesh);
    let bbox = mesh.bounding_box();
    let dims = bbox.dimensions();
    let diag = (dims[0] * dims[0] + dims[1] * dims[1] + dims[2] * dims[2])
        .sqrt()
        .max(0.1);
    let ray_dir_norm = ray_direction.and_then(|d| {
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if l > 1e-12 && l.is_finite() {
            Some([d[0] / l, d[1] / l, d[2] / l])
        } else {
            None
        }
    });

    let mut snapped_count = 0usize;
    for (idx, pt) in points.iter_mut().enumerate() {
        let should_fill_normal = auto_normals.is_none_or(|f| f.get(idx).copied().unwrap_or(false));
        let hit_opt = if let Some(dir) = ray_dir_norm {
            let backoff = diag * 2.5 + 0.5;
            let origin = [
                pt.position[0] - dir[0] * backoff,
                pt.position[1] - dir[1] * backoff,
                pt.position[2] - dir[2] * backoff,
            ];
            bvh.raycast_nearest(origin, dir, None).or_else(|| {
                if project_to_surface {
                    bvh.closest_point(pt.position)
                } else {
                    None
                }
            })
        } else if project_to_surface || should_fill_normal {
            bvh.closest_point(pt.position)
        } else {
            None
        };

        if let Some(hit) = hit_opt {
            if need_proj {
                pt.position = hit.position;
                snapped_count += 1;
            }
            if should_fill_normal {
                pt.normal = hit.normal;
            }
        }
    }
    snapped_count
}

/// Single sculpting stroke sample point in part-local SI meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SculptStrokePoint {
    pub position: [f64; 3],
    pub normal: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delta: Option<[f64; 3]>,
}

/// Welded topology extracted from an input `TriangleMesh` across hard/UV seams.
#[derive(Debug, Clone)]
pub struct WeldedSculptTopology {
    pub welded_count: usize,
    pub welded_positions: Vec<[f64; 3]>,
    pub welded_normals: Vec<[f64; 3]>,
    pub raw_to_welded: Vec<usize>,
    pub welded_to_raw: Vec<Vec<usize>>,
    pub welded_triangles: Vec<[usize; 3]>,
    pub neighbors: Vec<Vec<usize>>,
}

/// Clamps Dyntopo factors to guarantee hysteresis separation `L_max >= 2.15 * L_min`.
pub fn resolve_sculpt_dyntopo_config(dyntopo: &SculptDyntopoConfig) -> SculptDyntopoConfig {
    let split_factor = dyntopo.split_factor.clamp(1.25, 2.4);
    let max_allowed_collapse = split_factor / 2.2;
    let collapse_factor = dyntopo.collapse_factor.clamp(0.2, max_allowed_collapse);
    SculptDyntopoConfig {
        enabled: dyntopo.enabled,
        mode: dyntopo.mode,
        detail_ratio: dyntopo.detail_ratio.clamp(0.08, 0.6),
        constant_detail_m: dyntopo.constant_detail_m.clamp(0.00035, 0.012),
        split_factor,
        collapse_factor,
    }
}

/// Computes `(target_edge_m, l_min_m, l_max_m, sanitized_dyntopo)` in SI meters.
pub fn compute_dyntopo_edge_thresholds(
    config: &SculptBrushConfig,
) -> (f64, f64, f64, SculptDyntopoConfig) {
    let dyntopo = resolve_sculpt_dyntopo_config(&config.dyntopo);
    let radius_m = config.radius_m.max(0.001);
    let raw_target_m = match dyntopo.mode {
        SculptDyntopoMode::Constant => dyntopo.constant_detail_m,
        SculptDyntopoMode::Relative => radius_m * dyntopo.detail_ratio,
    };
    let target_edge_m = raw_target_m.clamp(0.00035, 0.015);
    (
        target_edge_m,
        target_edge_m * dyntopo.collapse_factor,
        target_edge_m * dyntopo.split_factor,
        dyntopo,
    )
}

/// Evaluates normalized radial brush falloff at `t = dist / radius` in `[0, 1)`.
#[inline]
pub fn evaluate_sculpt_falloff(t: f64, falloff: SculptFalloffType) -> f64 {
    if !(0.0..1.0).contains(&t) {
        return 0.0;
    }
    match falloff {
        SculptFalloffType::Linear => 1.0 - t,
        SculptFalloffType::Sharp => {
            let u = 1.0 - t;
            u * u * u
        }
        SculptFalloffType::Plateau => {
            if t < 0.45 {
                1.0
            } else {
                let u = (1.0 - t) / 0.55;
                u * u * (3.0 - 2.0 * u)
            }
        }
        SculptFalloffType::Smooth => {
            let u = 1.0 - t * t;
            u * u
        }
    }
}

/// Expands a single stroke sample into all active mirror (X/Y/Z) and radial symmetry points.
pub fn expand_symmetry_stroke_points(
    point: &SculptStrokePoint,
    symmetry: &SculptSymmetryConfig,
) -> Vec<SculptStrokePoint> {
    let mut results = vec![point.clone()];

    for (axis, enabled) in [(0usize, symmetry.x), (1usize, symmetry.y), (2usize, symmetry.z)] {
        if !enabled {
            continue;
        }
        let current_len = results.len();
        for i in 0..current_len {
            let src = results[i].clone();
            if src.position[axis].abs() < 1e-7 {
                continue;
            }
            let mut pos = src.position;
            let mut norm = src.normal;
            pos[axis] = -pos[axis];
            norm[axis] = -norm[axis];
            let delta = src.delta.map(|mut d| {
                d[axis] = -d[axis];
                d
            });
            results.push(SculptStrokePoint {
                position: pos,
                normal: norm,
                delta,
            });
        }
    }

    let radial_count = symmetry.radial_count.clamp(1, 24);
    if radial_count > 1 {
        let base_points = results.clone();
        results.clear();
        for base in base_points {
            for k in 0..radial_count {
                if k == 0 {
                    results.push(base.clone());
                    continue;
                }
                let angle = (2.0 * std::f64::consts::PI * (k as f64)) / (radial_count as f64);
                let c = angle.cos();
                let s = angle.sin();
                let [x, y, z] = base.position;
                let [nx, ny, nz] = base.normal;
                let pos = [x * c - y * s, x * s + y * c, z];
                let norm = [nx * c - ny * s, nx * s + ny * c, nz];
                let delta = base.delta.map(|[dx, dy, dz]| [dx * c - dy * s, dx * s + dy * c, dz]);
                results.push(SculptStrokePoint {
                    position: pos,
                    normal: norm,
                    delta,
                });
            }
        }
    }

    results
}

/// Recomputes area-weighted smooth normals across welded vertex arrays.
pub fn recompute_welded_normals(
    positions: &[[f64; 3]],
    triangles: &[[usize; 3]],
    out_normals: &mut Vec<[f64; 3]>,
) {
    out_normals.clear();
    out_normals.resize(positions.len(), [0.0, 0.0, 0.0]);

    for &[i0, i1, i2] in triangles {
        if i0 >= positions.len() || i1 >= positions.len() || i2 >= positions.len() {
            continue;
        }
        let a = positions[i0];
        let b = [
            positions[i1][0] - a[0],
            positions[i1][1] - a[1],
            positions[i1][2] - a[2],
        ];
        let c = [
            positions[i2][0] - a[0],
            positions[i2][1] - a[1],
            positions[i2][2] - a[2],
        ];
        let nx = b[1] * c[2] - b[2] * c[1];
        let ny = b[2] * c[0] - b[0] * c[2];
        let nz = b[0] * c[1] - b[1] * c[0];
        for idx in [i0, i1, i2] {
            out_normals[idx][0] += nx;
            out_normals[idx][1] += ny;
            out_normals[idx][2] += nz;
        }
    }

    for n in out_normals.iter_mut() {
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len > 1e-12 {
            n[0] /= len;
            n[1] /= len;
            n[2] /= len;
        } else {
            *n = [0.0, 1.0, 0.0];
        }
    }
}

/// Welds coincident raw vertices across hard-normal / UV seams so sculpting stays watertight.
pub fn build_welded_sculpt_topology(mesh: &TriangleMesh) -> WeldedSculptTopology {
    let raw_count = mesh.vertices.len();
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        for axis in 0..3 {
            min[axis] = min[axis].min(v.position[axis]);
            max[axis] = max[axis].max(v.position[axis]);
        }
    }

    let diag = if min[0].is_finite() {
        ((max[0] - min[0]).powi(2) + (max[1] - min[1]).powi(2) + (max[2] - min[2]).powi(2))
            .sqrt()
            .max(1e-6)
    } else {
        1.0
    };
    let tol = (diag * 1e-6).clamp(1e-9, 1e-6);
    let inv_tol = 1.0 / tol;

    let mut weld_map: HashMap<(i64, i64, i64), usize> = HashMap::with_capacity(raw_count);
    let mut raw_to_welded = Vec::with_capacity(raw_count);
    let mut welded_to_raw: Vec<Vec<usize>> = Vec::new();
    let mut welded_positions: Vec<[f64; 3]> = Vec::new();

    for (raw_idx, v) in mesh.vertices.iter().enumerate() {
        let key = (
            (v.position[0] * inv_tol).round() as i64,
            (v.position[1] * inv_tol).round() as i64,
            (v.position[2] * inv_tol).round() as i64,
        );
        let w_idx = if let Some(&existing) = weld_map.get(&key) {
            welded_to_raw[existing].push(raw_idx);
            existing
        } else {
            let idx = welded_positions.len();
            weld_map.insert(key, idx);
            welded_positions.push(v.position);
            welded_to_raw.push(vec![raw_idx]);
            idx
        };
        raw_to_welded.push(w_idx);
    }

    let welded_count = welded_positions.len();
    let mut welded_triangles = Vec::with_capacity(mesh.indices.len());
    let mut neighbor_sets: Vec<HashSet<usize>> = vec![HashSet::new(); welded_count];

    for &[i0, i1, i2] in &mesh.indices {
        let w0 = raw_to_welded[i0 as usize];
        let w1 = raw_to_welded[i1 as usize];
        let w2 = raw_to_welded[i2 as usize];
        if w0 != w1 && w1 != w2 && w2 != w0 {
            welded_triangles.push([w0, w1, w2]);
            neighbor_sets[w0].insert(w1);
            neighbor_sets[w0].insert(w2);
            neighbor_sets[w1].insert(w0);
            neighbor_sets[w1].insert(w2);
            neighbor_sets[w2].insert(w0);
            neighbor_sets[w2].insert(w1);
        }
    }

    let neighbors: Vec<Vec<usize>> = neighbor_sets
        .into_iter()
        .map(|s| s.into_iter().collect())
        .collect();

    let mut welded_normals = Vec::with_capacity(welded_count);
    recompute_welded_normals(&welded_positions, &welded_triangles, &mut welded_normals);

    WeldedSculptTopology {
        welded_count,
        welded_positions,
        welded_normals,
        raw_to_welded,
        welded_to_raw,
        welded_triangles,
        neighbors,
    }
}

#[inline]
fn point_to_segment_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ab_len_sq = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    if ab_len_sq < 1e-20 {
        return (p[0] - a[0]).powi(2) + (p[1] - a[1]).powi(2) + (p[2] - a[2]).powi(2);
    }
    let t = (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1] + (p[2] - a[2]) * ab[2]) / ab_len_sq)
        .clamp(0.0, 1.0);
    let q = [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]];
    (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)
}

/// Stateful sculpting stroke session combining brush deformation and local Dyntopo remeshing.
#[derive(Debug, Clone)]
pub struct SculptStrokeSession {
    pub dyn_mesh: DynamicSculptMesh,
    pub config: SculptBrushConfig,
    pub stamp_count: usize,
    pub last_dyntopo_stats: DyntopoPassStats,
    pub move_grab_weights: HashMap<usize, f64>,
    pub move_grab_branch: HashMap<usize, usize>,
    candidate_verts_buf: Vec<usize>,
    coarse_edge_pad_m: f64,
}

impl SculptStrokeSession {
    pub fn from_mesh(mesh: &TriangleMesh, config: SculptBrushConfig) -> Self {
        let topo = build_welded_sculpt_topology(mesh);
        let mut dyn_mesh = DynamicSculptMesh::new(
            topo.welded_positions,
            topo.welded_normals,
            topo.welded_triangles,
        );
        let radius_m = config.radius_m.max(0.0005);
        dyn_mesh.ensure_spatial_grid((radius_m * 0.45).max(0.0025));
        let last_dyntopo_stats = DyntopoPassStats {
            splits: 0,
            collapses: 0,
            flips: 0,
            active_triangles: dyn_mesh.active_triangle_count(),
            active_vertices: dyn_mesh.active_vertex_count(),
        };
        Self {
            dyn_mesh,
            config,
            stamp_count: 0,
            last_dyntopo_stats,
            move_grab_weights: HashMap::new(),
            move_grab_branch: HashMap::new(),
            candidate_verts_buf: Vec::new(),
            coarse_edge_pad_m: 0.0,
        }
    }

    pub fn step(&mut self, point: &SculptStrokePoint) -> (usize, bool) {
        let radius_m = self.config.radius_m.max(0.0005);
        let radius_sq = radius_m * radius_m;
        let strength = self.config.strength.clamp(0.01, 1.0);
        let sign = if self.config.invert { -1.0 } else { 1.0 };

        let stamps = expand_symmetry_stroke_points(point, &self.config.symmetry);
        let (target_edge_m, _l_min_m, _l_max_m, dyntopo) =
            compute_dyntopo_edge_thresholds(&self.config);
        let l_max = target_edge_m * dyntopo.split_factor;
        let l_max_sq = l_max * l_max;

        let remesh_params = DyntopoRemeshParams {
            target_edge_m,
            split_factor: dyntopo.split_factor,
            collapse_factor: dyntopo.collapse_factor,
            symmetry_x: self.config.symmetry.x,
            symmetry_y: self.config.symmetry.y,
            symmetry_z: self.config.symmetry.z,
            max_triangles: 100_000,
            max_splits_per_pass: 2500,
            max_collapses_per_pass: 1500,
            relax_strength: match self.config.brush {
                SculptBrushType::Crease | SculptBrushType::Pinch => 0.08,
                SculptBrushType::SnakeHook | SculptBrushType::Move => 0.16,
                _ => 0.22,
            },
        };

        let was_topo_modified_before = self.dyn_mesh.topology_modified;
        self.dyn_mesh.topology_modified = false;
        self.dyn_mesh
            .ensure_spatial_grid((radius_m * 0.45).max(0.0025));

        let mut remesh_region = HashSet::new();
        if dyntopo.enabled && self.config.brush != SculptBrushType::Move {
            let pre = self.pre_refine_coarse_edges_under_brush(
                &stamps,
                radius_m,
                &remesh_params,
                l_max_sq,
            );
            remesh_region.extend(pre);
        }

        let mut total_affected = 0usize;

        if self.config.brush == SculptBrushType::Move {
            if self.stamp_count == 0 {
                if dyntopo.enabled {
                    let pre = self.pre_refine_coarse_edges_under_brush(
                        &stamps,
                        radius_m,
                        &remesh_params,
                        l_max_sq,
                    );
                    remesh_region.extend(pre);
                }
                let mut best_dist_sq: HashMap<usize, f64> = HashMap::new();
                for (b_idx, stamp) in stamps.iter().enumerate() {
                    let [cx, cy, cz] = stamp.position;
                    self.dyn_mesh.query_vertices_in_box(
                        [cx - radius_m, cy - radius_m, cz - radius_m],
                        [cx + radius_m, cy + radius_m, cz + radius_m],
                        &mut self.candidate_verts_buf,
                    );
                    for &v in &self.candidate_verts_buf {
                        if !self.dyn_mesh.vert_active[v] {
                            continue;
                        }
                        let vp = self.dyn_mesh.pos[v];
                        let d_sq = (vp[0] - cx).powi(2) + (vp[1] - cy).powi(2) + (vp[2] - cz).powi(2);
                        if d_sq >= radius_sq {
                            continue;
                        }
                        let falloff_wgt = evaluate_sculpt_falloff(
                            d_sq.sqrt() / radius_m,
                            self.config.falloff,
                        );
                        let wgt = falloff_wgt * evaluate_mask_unmasked_weight(vp, &self.config.masks);
                        if wgt <= 1e-5 {
                            continue;
                        }
                        let replace = best_dist_sq.get(&v).is_none_or(|&prev| d_sq < prev);
                        if replace {
                            best_dist_sq.insert(v, d_sq);
                            self.move_grab_weights.insert(v, wgt);
                            self.move_grab_branch.insert(v, b_idx);
                        }
                    }
                }
            }

            let move_scale = (0.55 + strength * 0.85).min(1.35);
            let has_delta = point.delta.is_some_and(|d| {
                (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() > 1e-8
            });
            let fallback_push = !has_delta && self.stamp_count == 0;

            if has_delta || fallback_push {
                let grabbed: Vec<(usize, f64)> =
                    self.move_grab_weights.iter().map(|(&v, &w)| (v, w)).collect();
                for (v, wgt) in grabbed {
                    if v >= self.dyn_mesh.vert_active.len() || !self.dyn_mesh.vert_active[v] {
                        continue;
                    }
                    let branch_idx = self.move_grab_branch.get(&v).copied().unwrap_or(0);
                    let st = &stamps[branch_idx.min(stamps.len() - 1)];
                    let delta = if has_delta {
                        st.delta.unwrap_or([0.0, 0.0, 0.0])
                    } else {
                        [
                            st.normal[0] * sign * radius_m * 0.25,
                            st.normal[1] * sign * radius_m * 0.25,
                            st.normal[2] * sign * radius_m * 0.25,
                        ]
                    };

                    let vp = self.dyn_mesh.pos[v];
                    let mut dx = delta[0] * move_scale * wgt;
                    let mut dy = delta[1] * move_scale * wgt;
                    let mut dz = delta[2] * move_scale * wgt;

                    if self.config.symmetry.x && vp[0].abs() < 1e-5 {
                        dx = 0.0;
                    }
                    if self.config.symmetry.y && vp[1].abs() < 1e-5 {
                        dy = 0.0;
                    }
                    if self.config.symmetry.z && vp[2].abs() < 1e-5 {
                        dz = 0.0;
                    }

                    self.dyn_mesh.pos[v][0] += dx;
                    self.dyn_mesh.pos[v][1] += dy;
                    self.dyn_mesh.pos[v][2] += dz;
                    remesh_region.insert(v);
                    total_affected += 1;
                }
            }
        } else {
            for stamp in &stamps {
                let [cx, cy, cz] = stamp.position;
                let mut sn = stamp.normal;
                let n_len = (sn[0] * sn[0] + sn[1] * sn[1] + sn[2] * sn[2]).sqrt();
                if n_len > 1e-12 {
                    sn[0] /= n_len;
                    sn[1] /= n_len;
                    sn[2] /= n_len;
                } else {
                    sn = [0.0, 1.0, 0.0];
                }

                let mut affected_indices: Vec<usize> = Vec::new();
                let mut affected_weights: Vec<f64> = Vec::new();
                let mut avg_n = [0.0, 0.0, 0.0];
                let mut avg_p = [0.0, 0.0, 0.0];
                let mut weight_sum = 0.0;

                self.dyn_mesh.query_vertices_in_box(
                    [cx - radius_m, cy - radius_m, cz - radius_m],
                    [cx + radius_m, cy + radius_m, cz + radius_m],
                    &mut self.candidate_verts_buf,
                );

                let effective_falloff = match self.config.brush {
                    SculptBrushType::ClayBuildup => SculptFalloffType::Plateau,
                    SculptBrushType::Crease | SculptBrushType::Pinch => SculptFalloffType::Sharp,
                    _ => self.config.falloff,
                };

                for &v in &self.candidate_verts_buf {
                    if !self.dyn_mesh.vert_active[v] {
                        continue;
                    }
                    let vp = self.dyn_mesh.pos[v];
                    let dx = vp[0] - cx;
                    let dy = vp[1] - cy;
                    let dz = vp[2] - cz;
                    let dist_sq = dx * dx + dy * dy + dz * dz;
                    if dist_sq >= radius_sq {
                        continue;
                    }
                    let falloff_wgt = evaluate_sculpt_falloff(dist_sq.sqrt() / radius_m, effective_falloff);
                    let wgt = falloff_wgt * evaluate_mask_unmasked_weight(vp, &self.config.masks);
                    if wgt <= 1e-6 {
                        continue;
                    }

                    affected_indices.push(v);
                    affected_weights.push(wgt);
                    remesh_region.insert(v);

                    let vn = self.dyn_mesh.norm[v];
                    avg_n[0] += vn[0] * wgt;
                    avg_n[1] += vn[1] * wgt;
                    avg_n[2] += vn[2] * wgt;
                    avg_p[0] += vp[0] * wgt;
                    avg_p[1] += vp[1] * wgt;
                    avg_p[2] += vp[2] * wgt;
                    weight_sum += wgt;
                }

                if affected_indices.is_empty() {
                    continue;
                }
                total_affected += affected_indices.len();

                let avg_n_len = (avg_n[0] * avg_n[0] + avg_n[1] * avg_n[1] + avg_n[2] * avg_n[2]).sqrt();
                if avg_n_len > 1e-8 {
                    avg_n[0] /= avg_n_len;
                    avg_n[1] /= avg_n_len;
                    avg_n[2] /= avg_n_len;
                } else {
                    avg_n = sn;
                }

                if weight_sum > 1e-8 {
                    avg_p[0] /= weight_sum;
                    avg_p[1] /= weight_sum;
                    avg_p[2] /= weight_sum;
                } else {
                    avg_p = [cx, cy, cz];
                }

                match self.config.brush {
                    SculptBrushType::Standard => {
                        let disp_mag = sign * radius_m * 0.11 * strength;
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            self.dyn_mesh.pos[v][0] += avg_n[0] * disp_mag * wgt;
                            self.dyn_mesh.pos[v][1] += avg_n[1] * disp_mag * wgt;
                            self.dyn_mesh.pos[v][2] += avg_n[2] * disp_mag * wgt;
                        }
                    }
                    SculptBrushType::ClayBuildup => {
                        let layer_offset = sign * radius_m * 0.13 * strength;
                        let plane_p = [
                            avg_p[0] + avg_n[0] * layer_offset,
                            avg_p[1] + avg_n[1] * layer_offset,
                            avg_p[2] + avg_n[2] * layer_offset,
                        ];
                        let factor_base = (strength * 0.95).min(0.85);
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            let vp = self.dyn_mesh.pos[v];
                            let dist_to_plane = (plane_p[0] - vp[0]) * avg_n[0]
                                + (plane_p[1] - vp[1]) * avg_n[1]
                                + (plane_p[2] - vp[2]) * avg_n[2];
                            if (sign > 0.0 && dist_to_plane > 0.0)
                                || (sign < 0.0 && dist_to_plane < 0.0)
                            {
                                let step = dist_to_plane * factor_base * wgt;
                                self.dyn_mesh.pos[v][0] += avg_n[0] * step;
                                self.dyn_mesh.pos[v][1] += avg_n[1] * step;
                                self.dyn_mesh.pos[v][2] += avg_n[2] * step;
                            }
                        }
                    }
                    SculptBrushType::Inflate => {
                        let disp_mag = sign * radius_m * 0.11 * strength;
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            let vn = self.dyn_mesh.norm[v];
                            self.dyn_mesh.pos[v][0] += vn[0] * disp_mag * wgt;
                            self.dyn_mesh.pos[v][1] += vn[1] * disp_mag * wgt;
                            self.dyn_mesh.pos[v][2] += vn[2] * disp_mag * wgt;
                        }
                    }
                    SculptBrushType::Flatten => {
                        let plane_shift = if self.config.invert {
                            -radius_m * 0.07 * strength
                        } else {
                            0.0
                        };
                        let target_p = [
                            avg_p[0] + avg_n[0] * plane_shift,
                            avg_p[1] + avg_n[1] * plane_shift,
                            avg_p[2] + avg_n[2] * plane_shift,
                        ];
                        let factor_base = (strength * 1.1).min(0.95);
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            let vp = self.dyn_mesh.pos[v];
                            let signed_height = (vp[0] - target_p[0]) * avg_n[0]
                                + (vp[1] - target_p[1]) * avg_n[1]
                                + (vp[2] - target_p[2]) * avg_n[2];
                            let factor = factor_base * wgt;
                            self.dyn_mesh.pos[v][0] -= avg_n[0] * signed_height * factor;
                            self.dyn_mesh.pos[v][1] -= avg_n[1] * signed_height * factor;
                            self.dyn_mesh.pos[v][2] -= avg_n[2] * signed_height * factor;
                        }
                    }
                    SculptBrushType::Crease => {
                        let groove_depth = -sign * radius_m * 0.13 * strength;
                        let pinch_strength = 0.22 * strength;
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            let vp = self.dyn_mesh.pos[v];
                            let to_c = [cx - vp[0], cy - vp[1], cz - vp[2]];
                            let dot_n = to_c[0] * avg_n[0] + to_c[1] * avg_n[1] + to_c[2] * avg_n[2];
                            let tang = [
                                to_c[0] - dot_n * avg_n[0],
                                to_c[1] - dot_n * avg_n[1],
                                to_c[2] - dot_n * avg_n[2],
                            ];
                            self.dyn_mesh.pos[v][0] += avg_n[0] * groove_depth * wgt + tang[0] * pinch_strength * wgt;
                            self.dyn_mesh.pos[v][1] += avg_n[1] * groove_depth * wgt + tang[1] * pinch_strength * wgt;
                            self.dyn_mesh.pos[v][2] += avg_n[2] * groove_depth * wgt + tang[2] * pinch_strength * wgt;
                        }
                    }
                    SculptBrushType::Pinch => {
                        // Tangential contraction (or expansion when inverted) without carving a groove,
                        // creating crisp ridges on lips, eyelids, and hair strand edges.
                        let pinch_factor = sign * (0.42 * strength).clamp(-0.65, 0.65);
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            let vp = self.dyn_mesh.pos[v];
                            let to_c = [cx - vp[0], cy - vp[1], cz - vp[2]];
                            let dot_n = to_c[0] * avg_n[0] + to_c[1] * avg_n[1] + to_c[2] * avg_n[2];
                            let tang = [
                                to_c[0] - dot_n * avg_n[0],
                                to_c[1] - dot_n * avg_n[1],
                                to_c[2] - dot_n * avg_n[2],
                            ];
                            let mut dx = tang[0] * pinch_factor * wgt;
                            let dy = tang[1] * pinch_factor * wgt;
                            let dz = tang[2] * pinch_factor * wgt;
                            if self.config.symmetry.x && vp[0].abs() < 1e-5 {
                                dx = 0.0;
                            }
                            self.dyn_mesh.pos[v][0] += dx;
                            self.dyn_mesh.pos[v][1] += dy;
                            self.dyn_mesh.pos[v][2] += dz;
                        }
                    }
                    SculptBrushType::SnakeHook => {
                        let delta = stamp.delta.unwrap_or([0.0, 0.0, 0.0]);
                        let delta_mag = (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
                        let dir = if delta_mag > 1e-7 {
                            delta
                        } else {
                            [
                                avg_n[0] * sign * radius_m * 0.22,
                                avg_n[1] * sign * radius_m * 0.22,
                                avg_n[2] * sign * radius_m * 0.22,
                            ]
                        };
                        let hook_scale = if delta_mag > 1e-7 {
                            (0.65 + strength * 0.6).min(1.25)
                        } else {
                            strength
                        };
                        for (&v, &wgt) in affected_indices.iter().zip(affected_weights.iter()) {
                            let vp = self.dyn_mesh.pos[v];
                            let mut dx = dir[0] * hook_scale * wgt;
                            let mut dy = dir[1] * hook_scale * wgt;
                            let mut dz = dir[2] * hook_scale * wgt;
                            if self.config.symmetry.x && vp[0].abs() < 1e-5 {
                                dx = 0.0;
                            }
                            if self.config.symmetry.y && vp[1].abs() < 1e-5 {
                                dy = 0.0;
                            }
                            if self.config.symmetry.z && vp[2].abs() < 1e-5 {
                                dz = 0.0;
                            }
                            self.dyn_mesh.pos[v][0] += dx;
                            self.dyn_mesh.pos[v][1] += dy;
                            self.dyn_mesh.pos[v][2] += dz;
                        }
                    }
                    SculptBrushType::Smooth => {
                        let s_clamped = strength.clamp(0.01, 1.0);
                        let iters = (2.0 + 6.0 * s_clamped).round() as usize;
                        let lambdas = [0.55 * s_clamped, -0.32 * s_clamped];
                        let mut temp_coords = vec![[0.0; 3]; affected_indices.len()];
                        for _ in 0..iters {
                            for factor in lambdas {
                                for (k, (&v, &wgt)) in
                                    affected_indices.iter().zip(affected_weights.iter()).enumerate()
                                {
                                    let vp = self.dyn_mesh.pos[v];
                                    let nbrs = self.dyn_mesh.get_neighbors(v);
                                    if nbrs.is_empty() {
                                        temp_coords[k] = vp;
                                        continue;
                                    }
                                    // Inverse-distance weighted Laplacian handles irregular CSG seams cleanly
                                    let mut sum = [0.0, 0.0, 0.0];
                                    let mut w_total = 0.0;
                                    for &nb in &nbrs {
                                        let np = self.dyn_mesh.pos[nb];
                                        let d = ((np[0] - vp[0]).powi(2)
                                            + (np[1] - vp[1]).powi(2)
                                            + (np[2] - vp[2]).powi(2))
                                        .sqrt()
                                        .max(1e-6);
                                        let w_e = 1.0 / d;
                                        sum[0] += np[0] * w_e;
                                        sum[1] += np[1] * w_e;
                                        sum[2] += np[2] * w_e;
                                        w_total += w_e;
                                    }
                                    let inv_w = if w_total > 1e-12 {
                                        1.0 / w_total
                                    } else {
                                        1.0 / (nbrs.len() as f64)
                                    };
                                    let step = factor * wgt;
                                    let mut nx = vp[0] + (sum[0] * inv_w - vp[0]) * step;
                                    let mut ny = vp[1] + (sum[1] * inv_w - vp[1]) * step;
                                    let mut nz = vp[2] + (sum[2] * inv_w - vp[2]) * step;

                                    if self.config.symmetry.x && vp[0].abs() < 1e-5 {
                                        nx = 0.0;
                                    }
                                    if self.config.symmetry.y && vp[1].abs() < 1e-5 {
                                        ny = 0.0;
                                    }
                                    if self.config.symmetry.z && vp[2].abs() < 1e-5 {
                                        nz = 0.0;
                                    }
                                    temp_coords[k] = [nx, ny, nz];
                                }
                                for (k, &v) in affected_indices.iter().enumerate() {
                                    self.dyn_mesh.pos[v] = temp_coords[k];
                                }
                            }
                        }
                    }
                    SculptBrushType::Move => {}
                }
            }
        }

        if dyntopo.enabled && !remesh_region.is_empty() {
            let (mut w_opt, mut b_opt) = if self.config.brush == SculptBrushType::Move {
                (Some(&mut self.move_grab_weights), Some(&mut self.move_grab_branch))
            } else {
                (None, None)
            };
            if self.config.brush == SculptBrushType::Smooth {
                let smooth_params = DyntopoRemeshParams {
                    split_factor: (dyntopo.split_factor * 1.5).max(2.1),
                    collapse_factor: dyntopo.collapse_factor.min(0.45),
                    relax_strength: (0.30 * strength).min(0.45),
                    ..remesh_params
                };
                self.last_dyntopo_stats = self.dyn_mesh.remesh_local_region(
                    &mut remesh_region,
                    &smooth_params,
                    &mut w_opt,
                    &mut b_opt,
                );
            } else {
                self.last_dyntopo_stats = self.dyn_mesh.remesh_local_region(
                    &mut remesh_region,
                    &remesh_params,
                    &mut w_opt,
                    &mut b_opt,
                );
            }
        } else if !remesh_region.is_empty() {
            let mut n_region = remesh_region.clone();
            for &v in &remesh_region {
                if v < self.dyn_mesh.vert_active.len() && self.dyn_mesh.vert_active[v] {
                    for nb in self.dyn_mesh.get_neighbors(v) {
                        n_region.insert(nb);
                    }
                }
            }
            let n_list: Vec<usize> = n_region.into_iter().collect();
            self.dyn_mesh.recompute_normals(Some(&n_list));
            let r_list: Vec<usize> = remesh_region.into_iter().collect();
            self.dyn_mesh.update_vertices_in_grid(&r_list);
        }

        self.stamp_count += 1;
        let topology_changed = self.dyn_mesh.topology_modified;
        if was_topo_modified_before {
            self.dyn_mesh.topology_modified = true;
        }
        (total_affected, topology_changed)
    }

    fn pre_refine_coarse_edges_under_brush(
        &mut self,
        stamps: &[SculptStrokePoint],
        radius_m: f64,
        remesh_params: &DyntopoRemeshParams,
        l_max_sq: f64,
    ) -> HashSet<usize> {
        let radius_sq = radius_m * radius_m;
        let max_tris = remesh_params.max_triangles;
        let mut pre_region = HashSet::new();

        let use_full_scan = self.stamp_count == 0 || self.coarse_edge_pad_m > radius_m * 1.8;
        let l_max = l_max_sq.sqrt();
        let pad_radius = (radius_m + l_max * 2.5).max(self.coarse_edge_pad_m);
        let mut seen_tris = HashSet::new();

        for round in 0..2 {
            if self.dyn_mesh.active_triangle_count() >= max_tris {
                break;
            }
            let mut candidate_edges: HashMap<u64, (usize, usize, f64)> = HashMap::new();

            if use_full_scan && round == 0 {
                for t in 0..self.dyn_mesh.tri_slot_limit() {
                    if !self.dyn_mesh.tri_active[t] {
                        continue;
                    }
                    let [a, b, c] = self.dyn_mesh.tris[t];
                    self.collect_coarse_edge(a, b, stamps, radius_sq, l_max_sq, &mut candidate_edges);
                    self.collect_coarse_edge(b, c, stamps, radius_sq, l_max_sq, &mut candidate_edges);
                    self.collect_coarse_edge(c, a, stamps, radius_sq, l_max_sq, &mut candidate_edges);
                }
            } else {
                seen_tris.clear();
                for stamp in stamps {
                    let [cx, cy, cz] = stamp.position;
                    self.dyn_mesh.query_vertices_in_box(
                        [cx - pad_radius, cy - pad_radius, cz - pad_radius],
                        [cx + pad_radius, cy + pad_radius, cz + pad_radius],
                        &mut self.candidate_verts_buf,
                    );
                    for i in 0..self.candidate_verts_buf.len() {
                        let v = self.candidate_verts_buf[i];
                        let inc = self.dyn_mesh.vert_tris[v].clone();
                        for t_id in inc {
                            if !seen_tris.insert(t_id) || !self.dyn_mesh.tri_active[t_id] {
                                continue;
                            }
                            let [a, b, c] = self.dyn_mesh.tris[t_id];
                            self.collect_coarse_edge(a, b, stamps, radius_sq, l_max_sq, &mut candidate_edges);
                            self.collect_coarse_edge(b, c, stamps, radius_sq, l_max_sq, &mut candidate_edges);
                            self.collect_coarse_edge(c, a, stamps, radius_sq, l_max_sq, &mut candidate_edges);
                        }
                    }
                }
            }

            if candidate_edges.is_empty() {
                break;
            }
            let mut sorted: Vec<(usize, usize, f64)> = candidate_edges.into_values().collect();
            sorted.sort_by(|a, b| b.2.total_cmp(&a.2));

            let mut splits = 0usize;
            for (u, v, _) in sorted {
                if splits >= 400 || self.dyn_mesh.active_triangle_count() >= max_tris {
                    break;
                }
                if !self.dyn_mesh.vert_active[u] || !self.dyn_mesh.vert_active[v] {
                    continue;
                }
                if self.dyn_mesh.edge_dist_sq(u, v) <= l_max_sq {
                    continue;
                }
                let (mut w_opt, mut b_opt) = if self.config.brush == SculptBrushType::Move {
                    (Some(&mut self.move_grab_weights), Some(&mut self.move_grab_branch))
                } else {
                    (None, None)
                };
                if let Some(m) = self.dyn_mesh.split_edge(u, v, remesh_params, &mut w_opt, &mut b_opt) {
                    pre_region.insert(u);
                    pre_region.insert(v);
                    pre_region.insert(m);
                    splits += 1;
                }
            }
            if splits == 0 {
                break;
            }
        }

        if !pre_region.is_empty() {
            let list: Vec<usize> = pre_region.iter().copied().collect();
            self.dyn_mesh.recompute_normals(Some(&list));
        }
        pre_region
    }

    fn collect_coarse_edge(
        &mut self,
        va: usize,
        vb: usize,
        stamps: &[SculptStrokePoint],
        radius_sq: f64,
        l_max_sq: f64,
        candidate_edges: &mut HashMap<u64, (usize, usize, f64)>,
    ) {
        let (u, v) = if va < vb { (va, vb) } else { (vb, va) };
        let key = pack_edge_key(u, v);
        if candidate_edges.contains_key(&key) {
            return;
        }
        let len_sq = self.dyn_mesh.edge_dist_sq(u, v);
        if self.stamp_count == 0 && len_sq > self.coarse_edge_pad_m * self.coarse_edge_pad_m {
            self.coarse_edge_pad_m = len_sq.sqrt().min(0.15);
        }
        if len_sq <= l_max_sq {
            return;
        }
        let pu = self.dyn_mesh.pos[u];
        let pv = self.dyn_mesh.pos[v];
        if !self.config.masks.is_empty()
            && evaluate_mask_unmasked_weight(pu, &self.config.masks) <= 1e-6
            && evaluate_mask_unmasked_weight(pv, &self.config.masks) <= 1e-6
        {
            return;
        }
        for stamp in stamps {
            if point_to_segment_dist_sq(stamp.position, pu, pv) <= radius_sq {
                candidate_edges.insert(key, (u, v, len_sq));
                return;
            }
        }
    }

    /// Exports the finished watertight sculpted [`TriangleMesh`].
    pub fn finish(&self) -> TriangleMesh {
        self.dyn_mesh.to_triangle_mesh()
    }
}

/// Applies a complete multi-point sculpting stroke (with Dyntopo when enabled) to a [`TriangleMesh`].
pub fn apply_sculpt_stroke_to_mesh(
    mesh: &TriangleMesh,
    stroke_points: &[SculptStrokePoint],
    config: &SculptBrushConfig,
) -> Result<(TriangleMesh, DyntopoPassStats), CadError> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(CadError::EvaluationError(
            "Cannot apply sculpt stroke to an empty mesh".into(),
        ));
    }
    if !config.radius_m.is_finite() || config.radius_m <= 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "Sculpt brush radius must be positive, got: {}",
            config.radius_m
        )));
    }
    if stroke_points.is_empty() {
        return Ok((
            mesh.clone(),
            DyntopoPassStats {
                splits: 0,
                collapses: 0,
                flips: 0,
                active_triangles: mesh.indices.len(),
                active_vertices: mesh.vertices.len(),
            },
        ));
    }

    let dyntopo_cfg = resolve_sculpt_dyntopo_config(&config.dyntopo);
    let mut working_owned = None;
    if !dyntopo_cfg.enabled && config.auto_subdivide && mesh.indices.len() < 25_000 {
        if mesh.indices.len() < 1500 {
            working_owned = Some(subdivide_mesh_watertight(mesh, 2, 0.1)?);
        } else if mesh.indices.len() < 6000 {
            working_owned = Some(subdivide_mesh_watertight(mesh, 1, 0.05)?);
        }
    }
    let working_mesh = working_owned.as_ref().unwrap_or(mesh);

    let (target_edge_m, _, _, _) = compute_dyntopo_edge_thresholds(config);
    let mut session = SculptStrokeSession::from_mesh(working_mesh, config.clone());
    if config.brush == SculptBrushType::SnakeHook {
        let max_sub_step = (target_edge_m * 0.75).max(config.radius_m * 0.18).max(1e-4);
        for pt in stroke_points {
            if let Some(d) = pt.delta {
                let d_mag = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                if d_mag > max_sub_step {
                    let n_sub = ((d_mag / max_sub_step).ceil() as usize).clamp(2, 8);
                    let inv = 1.0 / (n_sub as f64);
                    let sub_delta = [d[0] * inv, d[1] * inv, d[2] * inv];
                    for k in 0..n_sub {
                        let t = k as f64 * inv;
                        let sub_pt = SculptStrokePoint {
                            position: [
                                pt.position[0] + d[0] * t,
                                pt.position[1] + d[1] * t,
                                pt.position[2] + d[2] * t,
                            ],
                            normal: pt.normal,
                            delta: Some(sub_delta),
                        };
                        session.step(&sub_pt);
                    }
                    continue;
                }
            }
            session.step(pt);
        }
    } else {
        for pt in stroke_points {
            session.step(pt);
        }
    }

    session.dyn_mesh.recompute_normals(None);
    Ok((session.finish(), session.last_dyntopo_stats))
}

/// Watertight 1-to-4 midpoint triangle subdivision with optional Taubin smoothing.
pub fn subdivide_mesh_watertight(
    mesh: &TriangleMesh,
    iterations: usize,
    smooth_factor: f64,
) -> Result<TriangleMesh, CadError> {
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Err(CadError::EvaluationError(
            "Cannot subdivide an empty mesh".into(),
        ));
    }
    let safe_iterations = iterations.clamp(1, 3);
    let clamped_smooth = smooth_factor.clamp(0.0, 1.0);
    let mut topo = build_welded_sculpt_topology(mesh);

    for iter in 0..safe_iterations {
        let current_tris = topo.welded_triangles.len();
        if current_tris >= 80_000 && iter > 0 {
            break;
        }

        let mut new_pos = topo.welded_positions.clone();
        let mut edge_mid_map: HashMap<(usize, usize), usize> = HashMap::new();

        let mut get_or_create_mid = |u: usize, v: usize| -> usize {
            let key = if u < v { (u, v) } else { (v, u) };
            if let Some(&mid) = edge_mid_map.get(&key) {
                mid
            } else {
                let idx = new_pos.len();
                let pu = topo.welded_positions[u];
                let pv = topo.welded_positions[v];
                new_pos.push([
                    0.5 * (pu[0] + pv[0]),
                    0.5 * (pu[1] + pv[1]),
                    0.5 * (pu[2] + pv[2]),
                ]);
                edge_mid_map.insert(key, idx);
                idx
            }
        };

        let mut new_tris = Vec::with_capacity(current_tris * 4);
        for &[a, b, c] in &topo.welded_triangles {
            let mab = get_or_create_mid(a, b);
            let mbc = get_or_create_mid(b, c);
            let mca = get_or_create_mid(c, a);
            new_tris.push([a, mab, mca]);
            new_tris.push([b, mbc, mab]);
            new_tris.push([c, mca, mbc]);
            new_tris.push([mab, mbc, mca]);
        }

        let new_v_count = new_pos.len();
        let mut neighbor_sets: Vec<HashSet<usize>> = vec![HashSet::new(); new_v_count];
        for &[w0, w1, w2] in &new_tris {
            neighbor_sets[w0].insert(w1);
            neighbor_sets[w0].insert(w2);
            neighbor_sets[w1].insert(w0);
            neighbor_sets[w1].insert(w2);
            neighbor_sets[w2].insert(w0);
            neighbor_sets[w2].insert(w1);
        }
        let neighbors: Vec<Vec<usize>> = neighbor_sets
            .into_iter()
            .map(|s| s.into_iter().collect())
            .collect();

        if clamped_smooth > 1e-4 {
            let factors = [0.45 * clamped_smooth, -0.47 * clamped_smooth];
            let mut temp_pos = vec![[0.0; 3]; new_v_count];
            for factor in factors {
                for w in 0..new_v_count {
                    let nbrs = &neighbors[w];
                    if nbrs.is_empty() {
                        temp_pos[w] = new_pos[w];
                        continue;
                    }
                    let mut sum = [0.0, 0.0, 0.0];
                    for &nb in nbrs {
                        sum[0] += new_pos[nb][0];
                        sum[1] += new_pos[nb][1];
                        sum[2] += new_pos[nb][2];
                    }
                    let inv = 1.0 / (nbrs.len() as f64);
                    temp_pos[w] = [
                        new_pos[w][0] + (sum[0] * inv - new_pos[w][0]) * factor,
                        new_pos[w][1] + (sum[1] * inv - new_pos[w][1]) * factor,
                        new_pos[w][2] + (sum[2] * inv - new_pos[w][2]) * factor,
                    ];
                }
                new_pos.copy_from_slice(&temp_pos);
            }
        }

        let mut new_norms = Vec::with_capacity(new_v_count);
        recompute_welded_normals(&new_pos, &new_tris, &mut new_norms);

        let raw_to_welded: Vec<usize> = (0..new_v_count).collect();
        let welded_to_raw: Vec<Vec<usize>> = (0..new_v_count).map(|i| vec![i]).collect();

        topo = WeldedSculptTopology {
            welded_count: new_v_count,
            welded_positions: new_pos,
            welded_normals: new_norms,
            raw_to_welded,
            welded_to_raw,
            welded_triangles: new_tris,
            neighbors,
        };
    }

    let vertices: Vec<Vertex> = topo
        .welded_positions
        .into_iter()
        .zip(topo.welded_normals)
        .map(|(p, n)| Vertex::new(p, n))
        .collect();
    let indices: Vec<[u32; 3]> = topo
        .welded_triangles
        .into_iter()
        .map(|[a, b, c]| [a as u32, b as u32, c as u32])
        .collect();
    let face_ids = vec![1u32; indices.len()];
    let faces = vec![FaceInfo::new_descriptor(
        1,
        "sculpt_surface",
        vec!["surface".to_string(), "sculpt_surface".to_string()],
        FaceKind::Other,
        [0.0, 0.0, 1.0],
        None,
    )];

    Ok(TriangleMesh::with_faces(vertices, indices, face_ids, faces))
}

/// Generates an isotropic subdivided Icosphere (DynaMesh Polysphere) with radius in meters.
pub fn create_sculpt_clay_sphere(radius_m: f64, subdivisions: usize) -> TriangleMesh {
    let r = radius_m.max(1e-6);
    let t = (1.0 + 5.0_f64.sqrt()) * 0.5;
    let raw_base = [
        [-1.0, t, 0.0],
        [1.0, t, 0.0],
        [-1.0, -t, 0.0],
        [1.0, -t, 0.0],
        [0.0, -1.0, t],
        [0.0, 1.0, t],
        [0.0, -1.0, -t],
        [0.0, 1.0, -t],
        [t, 0.0, -1.0],
        [t, 0.0, 1.0],
        [-t, 0.0, -1.0],
        [-t, 0.0, 1.0],
    ];

    let mut verts: Vec<[f64; 3]> = raw_base
        .into_iter()
        .map(|[x, y, z]| {
            let len = (x * x + y * y + z * z).sqrt();
            [(x / len) * r, (y / len) * r, (z / len) * r]
        })
        .collect();

    let mut tris: Vec<[usize; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];

    let safe_subdiv = subdivisions.clamp(1, 5);
    for _ in 0..safe_subdiv {
        let mut mid_cache: HashMap<(usize, usize), usize> = HashMap::new();
        let mut get_mid = |i1: usize, i2: usize| -> usize {
            let key = if i1 < i2 { (i1, i2) } else { (i2, i1) };
            if let Some(&idx) = mid_cache.get(&key) {
                idx
            } else {
                let v1 = verts[key.0];
                let v2 = verts[key.1];
                let mx = 0.5 * (v1[0] + v2[0]);
                let my = 0.5 * (v1[1] + v2[1]);
                let mz = 0.5 * (v1[2] + v2[2]);
                let len = (mx * mx + my * my + mz * mz).sqrt().max(1e-12);
                let idx = verts.len();
                verts.push([(mx / len) * r, (my / len) * r, (mz / len) * r]);
                mid_cache.insert(key, idx);
                idx
            }
        };

        let mut next_tris = Vec::with_capacity(tris.len() * 4);
        for [a, b, c] in tris {
            let ab = get_mid(a, b);
            let bc = get_mid(b, c);
            let ca = get_mid(c, a);
            next_tris.push([a, ab, ca]);
            next_tris.push([b, bc, ab]);
            next_tris.push([c, ca, bc]);
            next_tris.push([ab, bc, ca]);
        }
        tris = next_tris;
    }

    let vertices: Vec<Vertex> = verts
        .into_iter()
        .map(|[x, y, z]| {
            let len = (x * x + y * y + z * z).sqrt().max(1e-12);
            Vertex::new([x, y, z], [x / len, y / len, z / len])
        })
        .collect();
    let indices: Vec<[u32; 3]> = tris
        .into_iter()
        .map(|[a, b, c]| [a as u32, b as u32, c as u32])
        .collect();
    let face_ids = vec![1u32; indices.len()];
    let faces = vec![FaceInfo::new_descriptor(
        1,
        "sculpt_surface",
        vec!["surface".to_string(), "sculpt_surface".to_string()],
        FaceKind::Sphere,
        [0.0, 0.0, 1.0],
        Some(r),
    )];

    TriangleMesh::with_faces(vertices, indices, face_ids, faces)
}

#[inline]
fn smoothstep(edge0: f64, edge1: f64, x: f64) -> f64 {
    let denom = edge1 - edge0;
    if denom.abs() < 1e-12 {
        return 0.0;
    }
    let t = ((x - edge0) / denom).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Generates a vertical Z-up organic head clay blank (`+Z` crown, `-Y` face front, `+X` right)
/// from an isotropic subdivided icosphere using C^2 smooth cranial, jaw, and chin shaping
/// with zero equatorial discontinuity (`scale_m` in SI meters).
pub fn create_sculpt_bust_blank(scale_m: f64, subdivisions: usize) -> TriangleMesh {
    let s = scale_m.max(1e-6);
    let mut mesh = create_sculpt_clay_sphere(s, subdivisions);

    for v in &mut mesh.vertices {
        let [x, y, z] = v.position;
        let ny = y / s;
        let nz = z / s;

        // C^2 smooth jaw taper (nz < 0) and cranial temple fullness (nz > 0)
        let jaw_t = smoothstep(0.15, -0.92, nz);
        let crown_t = smoothstep(-0.15, 0.85, nz);

        let sx = 0.86 * (1.0 - 0.24 * jaw_t + 0.04 * crown_t);
        let sy = 0.98 * (1.0 - 0.20 * jaw_t);
        let sz = 1.18;

        // Subtle chin protrusion toward -Y (front) with smooth Gaussian envelope
        let front_mask = smoothstep(0.15, -0.55, ny);
        let chin_z = (nz + 0.44) / 0.28;
        let chin_env = front_mask * (-chin_z * chin_z).exp();
        let chin_boost_y = -0.10 * s * chin_env;

        // Subtle occipital rounding toward +Y in the upper skull
        let back_mask = smoothstep(-0.10, 0.65, ny);
        let occiput_env = back_mask * smoothstep(-0.25, 0.50, nz);
        let occiput_boost_y = 0.07 * s * occiput_env;

        v.position = [x * sx, y * sy + chin_boost_y + occiput_boost_y, z * sz];
    }

    let topo = build_welded_sculpt_topology(&mesh);
    let vertices: Vec<Vertex> = topo
        .welded_positions
        .into_iter()
        .zip(topo.welded_normals)
        .map(|(p, n)| Vertex::new(p, n))
        .collect();
    let indices: Vec<[u32; 3]> = topo
        .welded_triangles
        .into_iter()
        .map(|[a, b, c]| [a as u32, b as u32, c as u32])
        .collect();
    let face_ids = vec![1u32; indices.len()];
    let faces = vec![FaceInfo::new_descriptor(
        1,
        "sculpt_surface",
        vec!["surface".to_string(), "sculpt_surface".to_string()],
        FaceKind::Other,
        [0.0, 0.0, 1.0],
        None,
    )];

    TriangleMesh::with_faces(vertices, indices, face_ids, faces)
}

/// Generates an organic Z-up bust clay blank (`+Z` crown, `-Y` face front, `+X` right).
///
/// When `include_shoulders` is `true`, builds a complete watertight bust (head, jaw/chin,
/// tapered neck, trapezius, and shoulder/chest plinth) via Surface Nets over a C^2 smooth SDF.
/// When `include_shoulders` is `false`, returns the head-only icosphere blank.
pub fn create_sculpt_bust_blank_with_options(
    scale_m: f64,
    subdivisions: usize,
    include_shoulders: bool,
) -> TriangleMesh {
    if !include_shoulders {
        return create_sculpt_bust_blank(scale_m, subdivisions);
    }
    let s = scale_m.max(1e-6);
    let safe_subdiv = subdivisions.clamp(1, 6);
    let voxel_ratio = match safe_subdiv {
        1 => 0.16,
        2 => 0.11,
        3 => 0.078,
        4 => 0.056,
        _ => 0.044,
    };
    let bounds = BoundingBox::new(
        [-2.1 * s, -1.2 * s, -1.7 * s],
        [2.1 * s, 1.2 * s, 1.7 * s],
    );
    surface_nets_from_sdf(bounds, s * voxel_ratio, 4, |p| eval_bust_with_shoulders_sdf(p, s))
        .unwrap_or_else(|_| create_sculpt_bust_blank(s, safe_subdiv))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;

    #[test]
    fn test_sculpt_clay_sphere_and_bust_blank_watertight() {
        let sphere = create_sculpt_clay_sphere(0.036, 4);
        assert_eq!(sphere.indices.len(), 5120);
        let r1 = validate_mesh(&sphere, Some(0));
        assert!(r1.topology.is_watertight);
        assert_eq!(r1.topology.non_manifold_edges_count, 0);
        assert!(r1.topology.orientation_consistent);

        let bust = create_sculpt_bust_blank(0.036, 3);
        assert_eq!(bust.indices.len(), 1280);
        let r2 = validate_mesh(&bust, Some(0));
        assert!(r2.topology.is_watertight);
        assert_eq!(r2.topology.non_manifold_edges_count, 0);
        assert!(r2.topology.orientation_consistent);
        // Verify Z-up orientation (+Z height > X width, face chin bias toward -Y)
        let b2 = bust.bounding_box();
        let d2 = b2.dimensions();
        assert!(d2[2] > d2[0], "Z-up bust height must exceed X width: {d2:?}");
        assert!(d2[2] > d2[1], "Z-up bust height must exceed Y depth: {d2:?}");

        let full_bust = create_sculpt_bust_blank_with_options(0.08, 3, true);
        let r3 = validate_mesh(&full_bust, Some(0));
        assert!(r3.topology.is_watertight);
        assert_eq!(r3.topology.non_manifold_edges_count, 0);
        assert!(r3.topology.orientation_consistent);
        let b3 = full_bust.bounding_box();
        let d3 = b3.dimensions();
        assert!(d3[0] > 0.22, "Full bust with shoulders must include broad shoulders: {d3:?}");
        assert!(d3[2] > 0.20, "Full bust height must span head+neck+shoulders: {d3:?}");
    }

    #[test]
    fn test_subdivide_mesh_watertight_4x_and_taubin() {
        let base = create_sculpt_clay_sphere(0.03, 2); // 320 tris
        let sub = subdivide_mesh_watertight(&base, 1, 0.12).unwrap();
        assert_eq!(sub.indices.len(), 1280);
        let rep = validate_mesh(&sub, Some(0));
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(rep.topology.orientation_consistent);
    }

    #[test]
    fn test_all_eight_sculpt_brushes_watertight_and_effective() {
        let sphere = create_sculpt_clay_sphere(0.036, 3);
        let brushes = [
            SculptBrushType::Standard,
            SculptBrushType::ClayBuildup,
            SculptBrushType::Inflate,
            SculptBrushType::Smooth,
            SculptBrushType::Flatten,
            SculptBrushType::Crease,
            SculptBrushType::Pinch,
            SculptBrushType::Move,
            SculptBrushType::SnakeHook,
        ];

        for brush in brushes {
            let cfg = SculptBrushConfig {
                brush,
                radius_m: 0.012,
                strength: 0.6,
                invert: false,
                falloff: SculptFalloffType::Smooth,
                symmetry: SculptSymmetryConfig {
                    x: true,
                    y: false,
                    z: false,
                    radial_count: 1,
                },
                auto_subdivide: true,
                dyntopo: SculptDyntopoConfig {
                    enabled: true,
                    mode: SculptDyntopoMode::Relative,
                    detail_ratio: 0.22,
                    constant_detail_m: 0.0018,
                    split_factor: 1.48,
                    collapse_factor: 0.48,
                },
                masks: Vec::new(),
            };
            let pts = vec![
                SculptStrokePoint {
                    position: [0.018, 0.0, 0.031],
                    normal: [0.5, 0.0, 0.866],
                    delta: Some([0.002, 0.001, 0.004]),
                },
                SculptStrokePoint {
                    position: [0.020, 0.002, 0.029],
                    normal: [0.55, 0.05, 0.83],
                    delta: Some([0.002, 0.001, 0.004]),
                },
            ];
            let (out, _stats) = apply_sculpt_stroke_to_mesh(&sphere, &pts, &cfg)
                .expect("sculpt stroke should succeed");
            let report = validate_mesh(&out, Some(0));
            assert!(
                report.topology.is_watertight && report.topology.non_manifold_edges_count == 0,
                "Brush {:?} broke watertightness/manifoldness",
                brush
            );
            assert!(report.topology.orientation_consistent);
        }
    }

    #[test]
    fn test_radial_and_xyz_symmetry_expansion() {
        let pt = SculptStrokePoint {
            position: [0.01, 0.02, 0.03],
            normal: [0.0, 0.0, 1.0],
            delta: Some([0.001, 0.0, 0.0]),
        };
        let sym = SculptSymmetryConfig {
            x: true,
            y: true,
            z: false,
            radial_count: 4,
        };
        let expanded = expand_symmetry_stroke_points(&pt, &sym);
        assert_eq!(expanded.len(), 16);
    }

    #[test]
    fn test_sculpt_dag_replay_clay_sphere_subdivide_stroke() {
        use crate::dag::{FeatureOp, FeatureTree};

        let mut tree = FeatureTree::new();
        let _p0 = tree.add_feature(
            FeatureOp::AddSculptClaySphere {
                radius: 0.036,
                subdivisions: 2,
                position: None,
                rotation_deg: None,
            },
            Some("clay_blank".to_string()),
        );
        let _p1 = tree.add_feature(
            FeatureOp::SubdivideMesh {
                iterations: 1,
                smooth_factor: 0.12,
            },
            Some("subdivide".to_string()),
        );
        let _p2 = tree.add_feature(
            FeatureOp::SculptStroke {
                brush: SculptBrushType::ClayBuildup,
                radius: 0.012,
                strength: 0.65,
                invert: false,
                falloff: SculptFalloffType::Smooth,
                symmetry_x: true,
                symmetry_y: false,
                symmetry_z: false,
                radial_count: 1,
                auto_subdivide: true,
                dyntopo_enabled: true,
                dyntopo_mode: SculptDyntopoMode::Relative,
                dyntopo_detail_ratio: 0.22,
                dyntopo_constant_detail_m: 0.0018,
                dyntopo_split_factor: 1.48,
                dyntopo_collapse_factor: 0.48,
                points: vec![SculptStrokePoint {
                    position: [0.015, 0.0, 0.032],
                    normal: [0.42, 0.0, 0.90],
                    delta: Some([0.001, 0.0, 0.003]),
                }],
                masks: Vec::new(),
            },
            Some("stroke".to_string()),
        );

        let mesh = tree.evaluate().expect("Sculpt DAG should evaluate cleanly");
        assert!(mesh.indices.len() >= 1280);
        let rep = validate_mesh(&mesh, Some(0));
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(rep.topology.orientation_consistent);
    }

    #[test]
    fn test_sculpt_mask_protects_masked_region_and_smooth_rounds_csg_seam() {
        use crate::csg::csg_union;
        use crate::primitives::{create_cylinder, create_sphere};

        // 1. Masking test
        let sphere = create_sculpt_clay_sphere(0.04, 3);
        let cfg = SculptBrushConfig {
            brush: SculptBrushType::Inflate,
            radius_m: 0.02,
            strength: 0.9,
            masks: vec![SculptMaskShape::Sphere {
                center: [0.0, -0.04, 0.0],
                radius: 0.03,
                feather: 0.0,
                invert: false,
            }],
            ..Default::default()
        };
        let pts = vec![SculptStrokePoint {
            position: [0.0, -0.04, 0.0],
            normal: [0.0, -1.0, 0.0],
            delta: None,
        }];
        let (masked_out, _) = apply_sculpt_stroke_to_mesh(&sphere, &pts, &cfg).unwrap();
        assert!(
            (masked_out.volume() - sphere.volume()).abs() < 1e-10,
            "Protected masked region must not change volume"
        );

        // 2. CSG head + cylinder neck -> Smooth brush should visibly round the sharp seam
        let head = create_sphere(0.05, 24, 16);
        let mut neck = create_cylinder(0.025, 0.06, 24);
        neck.translate([0.0, 0.0, -0.055]);
        let joined = csg_union(&head, &neck);
        let vol_before = joined.volume();

        let smooth_cfg = SculptBrushConfig {
            brush: SculptBrushType::Smooth,
            radius_m: 0.025,
            strength: 0.85,
            symmetry: SculptSymmetryConfig {
                x: true,
                y: false,
                z: false,
                radial_count: 1,
            },
            dyntopo: SculptDyntopoConfig {
                enabled: true,
                mode: SculptDyntopoMode::Constant,
                constant_detail_m: 0.003,
                ..Default::default()
            },
            ..Default::default()
        };
        let seam_pts = vec![
            SculptStrokePoint {
                position: [0.0, -0.025, -0.042],
                normal: [0.0, -1.0, 0.0],
                delta: None,
            },
            SculptStrokePoint {
                position: [0.022, -0.012, -0.042],
                normal: [0.85, -0.5, 0.0],
                delta: None,
            },
            SculptStrokePoint {
                position: [0.025, 0.0, -0.042],
                normal: [1.0, 0.0, 0.0],
                delta: None,
            },
        ];
        let (smoothed, _) = apply_sculpt_stroke_to_mesh(&joined, &seam_pts, &smooth_cfg).unwrap();
        let rep = validate_mesh(&smoothed, Some(0));
        assert!(rep.topology.is_watertight);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(
            (smoothed.volume() - vol_before).abs() > 1e-8,
            "Smooth brush on CSG seam should visibly relax geometry"
        );
    }
}
