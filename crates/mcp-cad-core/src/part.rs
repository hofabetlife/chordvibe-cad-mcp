//! Part representation: combines geometry, parametric DAG history, and physical material.

use std::collections::BTreeMap;
use serde::{Deserialize, Serialize};
use crate::dag::FeatureTree;
use crate::error::CadError;
use crate::material::Material;
use crate::sketch::{DatumAxis, DatumPlane};
use crate::tessellation::{TessellationQuality, TessellationSettings};
use crate::topology::{BoundingBox, GeometryInspection, TriangleMesh};

/// Bounded per-revision multi-quality tessellation cache (`(revision, settings, mesh)`).
/// Ignored during serialization and `PartialEq` so structural equality across save/load is invariant.
#[derive(Debug, Clone, Default)]
pub struct TessellationLruCache(Vec<(u64, TessellationSettings, TriangleMesh)>);

impl PartialEq for TessellationLruCache {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

/// A complete CAD part comprising identity, material, parametric DAG, and generated boundary mesh.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Part {
    /// Unique part identifier (e.g. UUID string or user-defined part_id).
    pub id: String,
    /// User-friendly name of the part.
    pub name: String,
    /// Physical material assigned to this part.
    pub material: Material,
    /// Parametric history tree defining the part geometry.
    pub dag: FeatureTree,
    /// The currently evaluated triangular boundary surface mesh.
    #[serde(default)]
    pub mesh: TriangleMesh,
    /// Cached evaluation mesh for lazy tessellation.
    #[serde(default)]
    pub cached_mesh: Option<TriangleMesh>,
    /// Settings corresponding to cached_mesh.
    #[serde(default)]
    pub cached_settings: Option<TessellationSettings>,
    /// Multi-quality cache keyed by `(revision, settings)` so switching coarse/medium/fine avoids re-evaluating the DAG.
    #[serde(skip, default)]
    pub tessellation_cache: TessellationLruCache,
    /// Indicates whether the part should be treated as fixed/static in physics simulations.
    #[serde(default)]
    pub is_fixed: bool,
    /// Optional per-part visual color override (`#RRGGBB` or `#RRGGBBAA`, uppercase hex).
    /// When `None`, renderers and exporters derive the visual color from `material`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    /// Optional physics collider strategy override (`"auto"`, `"convex_hull"`, `"trimesh"`,
    /// `"compound"`, `"cube"`, `"sphere"`, `"cylinder"`). `None` or `"auto"` selects `TriMesh`
    /// automatically for concave/hollow dynamic parts and `ConvexHull` for convex ones.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub collider_type: Option<String>,
    /// Monotonically increasing revision counter incremented on each DAG/geometry rebuild or transform.
    #[serde(default)]
    pub revision: u64,
    /// Named 3D datum planes stored on this part for inclined/offset sketching (`CAD-02`).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub datum_planes: BTreeMap<String, DatumPlane>,
    /// Named 3D datum axes stored on this part (`CAD-02`).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub datum_axes: BTreeMap<String, DatumAxis>,
}

impl Part {
    /// Creates a new empty part with assigned material.
    pub fn new(id: impl Into<String>, name: impl Into<String>, material: Material) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            material,
            dag: FeatureTree::new(),
            mesh: TriangleMesh::empty(),
            cached_mesh: None,
            cached_settings: None,
            tessellation_cache: TessellationLruCache::default(),
            is_fixed: false,
            color: None,
            collider_type: None,
            revision: 0,
            datum_planes: BTreeMap::new(),
            datum_axes: BTreeMap::new(),
        }
    }

    /// Increments the part's geometry revision counter.
    #[inline]
    pub fn bump_revision(&mut self) {
        self.revision = self.revision.saturating_add(1);
        let rev = self.revision;
        self.tessellation_cache.0.retain(|(r, _, _)| *r == rev);
    }

    fn record_tessellation_cache(&mut self, settings: &TessellationSettings, mesh: TriangleMesh) {
        const MAX_CACHED_QUALITIES: usize = 4;
        let rev = self.revision;
        self.tessellation_cache
            .0
            .retain(|(r, s, _)| *r == rev && s != settings);
        if self.tessellation_cache.0.len() >= MAX_CACHED_QUALITIES {
            self.tessellation_cache.0.remove(0);
        }
        self.tessellation_cache
            .0
            .push((rev, settings.clone(), mesh));
    }

    /// Ensures that if a part has a non-empty boundary mesh (`!self.mesh.vertices.is_empty()`)
    /// but an empty parametric history DAG (`self.dag.nodes.is_empty()`), a synthetic root
    /// [`crate::dag::FeatureOp::ImportedMesh`] node is seeded into `self.dag` so subsequent
    /// operations (`transform_part`, `cut_hole`, `boolean_*`, `rebuild`, `optimize_dag`)
    /// evaluate against the imported solid instead of failing with `Cannot ... empty solid` (P2-T33).
    pub fn ensure_imported_mesh_in_dag(&mut self) {
        if self.dag.nodes.is_empty() && !self.mesh.vertices.is_empty() {
            self.dag.add_feature(
                crate::dag::FeatureOp::ImportedMesh {
                    mesh: self.mesh.clone(),
                },
                Some(format!("Imported Mesh ({})", self.name)),
            );
        }
    }

    /// Evaluates the parametric feature tree with the specified tessellation settings lazily.
    /// Returns a cached mesh if the requested settings match the cached settings.
    /// Does not increment `self.revision` because changing tessellation resolution (`coarse`/`medium`/`fine`)
    /// does not modify the part's parametric DAG or structural geometry.
    pub fn tessellate(&mut self, settings: &TessellationSettings) -> Result<&TriangleMesh, CadError> {
        self.ensure_imported_mesh_in_dag();
        if let Some(ref cached) = self.cached_mesh {
            if *cached != self.mesh {
                self.invalidate_cache();
            }
        }
        if let (Some(ref cached), Some(ref s)) = (&self.cached_mesh, &self.cached_settings) {
            if s == settings && *cached == self.mesh {
                return Ok(&self.mesh);
            }
        }
        if let Some(pos) = self
            .tessellation_cache
            .0
            .iter()
            .position(|(rev, s, _)| *rev == self.revision && s == settings)
        {
            let (_, _, cached_hit) = self.tessellation_cache.0.remove(pos);
            self.mesh = cached_hit.clone();
            self.cached_mesh = Some(cached_hit.clone());
            self.cached_settings = Some(settings.clone());
            self.tessellation_cache
                .0
                .push((self.revision, settings.clone(), cached_hit));
            return Ok(&self.mesh);
        }

        let evaluated = self
            .dag
            .evaluate_with_context(settings, Some(&self.datum_planes))?;
        self.mesh = evaluated.clone();
        self.cached_mesh = Some(evaluated.clone());
        self.cached_settings = Some(settings.clone());
        self.record_tessellation_cache(settings, evaluated);
        Ok(&self.mesh)
    }

    /// Evaluates the part geometry with a quality preset.
    pub fn tessellate_quality(&mut self, quality: TessellationQuality) -> Result<&TriangleMesh, CadError> {
        let settings = TessellationSettings::from(quality);
        self.tessellate(&settings)
    }

    /// Re-evaluates the parametric feature tree and updates the stored triangle mesh.
    /// Uses cached settings if available, otherwise defaults to `TessellationSettings::default()`.
    pub fn rebuild(&mut self) -> Result<(), CadError> {
        self.ensure_imported_mesh_in_dag();
        let settings = self.cached_settings.clone().unwrap_or_default();
        let evaluated = self
            .dag
            .evaluate_with_context(&settings, Some(&self.datum_planes))?;
        self.mesh = evaluated.clone();
        self.cached_mesh = Some(evaluated.clone());
        self.cached_settings = Some(settings.clone());
        self.revision = self.revision.saturating_add(1);
        let rev = self.revision;
        self.tessellation_cache.0.retain(|(r, _, _)| *r == rev);
        self.record_tessellation_cache(&settings, evaluated);
        Ok(())
    }

    /// Incrementally evaluates ONLY the newly appended last node of `self.dag` on top of the
    /// already-cached prefix mesh when valid (turning $O(K^2)$ sequential boolean/cut chains into $O(K)$),
    /// falling back transparently to a full [`Self::rebuild`] whenever the prefix cache is missing or stale.
    pub fn rebuild_appended(&mut self) -> Result<(), CadError> {
        self.ensure_imported_mesh_in_dag();
        let can_incremental = self.dag.nodes.len() >= 2
            && !self.mesh.vertices.is_empty()
            && self.cached_mesh.as_ref().is_some_and(|c| *c == self.mesh);
        if !can_incremental {
            return self.rebuild();
        }
        let last_idx = self.dag.nodes.len() - 1;
        let start_active_idx = self.dag.nodes[..last_idx]
            .iter()
            .filter(|n| n.enabled)
            .count();
        let settings = self.cached_settings.clone().unwrap_or_default();
        let evaluated = self.dag.evaluate_from_prefix(
            Some(self.mesh.clone()),
            last_idx,
            start_active_idx,
            &settings,
            Some(&self.datum_planes),
        )?;
        self.mesh = evaluated.clone();
        self.cached_mesh = Some(evaluated.clone());
        self.cached_settings = Some(settings.clone());
        self.revision = self.revision.saturating_add(1);
        let rev = self.revision;
        self.tessellation_cache.0.retain(|(r, _, _)| *r == rev);
        self.record_tessellation_cache(&settings, evaluated);
        Ok(())
    }

    /// Invalidates cached tessellation mesh (e.g. after modifying the DAG).
    pub fn invalidate_cache(&mut self) {
        self.cached_mesh = None;
        self.cached_settings = None;
        self.tessellation_cache.0.clear();
    }

    /// Runs the Cost-Based CAD Query Optimizer on this part's parametric FeatureTree (DAG).
    /// If `apply` is true, replaces `self.dag` with the optimized physical execution plan and rebuilds the mesh.
    pub fn optimize_dag(
        &mut self,
        apply: bool,
    ) -> Result<crate::query_optimizer::CadOptimizationReport, CadError> {
        self.ensure_imported_mesh_in_dag();
        let settings = self.cached_settings.clone().unwrap_or_default();
        let (report, optimized_tree) = crate::query_optimizer::optimize_feature_tree_dag(
            &self.id,
            &self.name,
            &self.dag,
            &settings,
            apply,
        )?;
        if apply {
            let dag_changed = !report.applied_rules.is_empty() || self.dag != optimized_tree;
            if dag_changed {
                let prev_dag = self.dag.clone();
                let prev_mesh = self.mesh.clone();
                let prev_cached_mesh = self.cached_mesh.clone();
                let prev_cached_settings = self.cached_settings.clone();
                let prev_revision = self.revision;
                self.dag = optimized_tree;
                self.invalidate_cache();
                if let Err(e) = self.rebuild() {
                    self.dag = prev_dag;
                    self.mesh = prev_mesh;
                    self.cached_mesh = prev_cached_mesh;
                    self.cached_settings = prev_cached_settings;
                    self.revision = prev_revision;
                    return Err(e);
                }
            } else if self.mesh.vertices.is_empty() && !self.dag.nodes.is_empty() {
                let _ = self.tessellate(&settings)?;
            }
        }
        Ok(report)
    }

    /// Reference to the current evaluated triangle mesh.
    ///
    /// Always returns `&self.mesh`, which is updated by [`Part::rebuild`] and
    /// [`Part::tessellate`] and also receives direct mutations (such as `part.mesh.vertices`).
    #[inline]
    pub fn mesh(&self) -> &TriangleMesh {
        &self.mesh
    }

    /// Mutable reference to the boundary mesh for legacy direct manipulations.
    ///
    /// Invalidates any cached tessellation snapshot so `cached_mesh`/`cached_settings`
    /// do not become stale after direct modification.
    #[inline]
    pub fn mesh_mut(&mut self) -> &mut TriangleMesh {
        self.invalidate_cache();
        &mut self.mesh
    }

    /// Volume of the evaluated mesh.
    /// In SI units (when coordinates are in meters), volume is in m³.
    #[inline]
    pub fn volume(&self) -> f64 {
        self.mesh().volume()
    }

    /// Total mass of the part in kilograms (assuming coordinates are in meters):
    /// mass = volume (m³) * density (kg/m³).
    #[inline]
    pub fn mass(&self) -> f64 {
        self.volume() * self.material.density_kg_m3
    }

    /// Mass in kilograms when the model is designed in millimeters (mm):
    /// 1 mm³ = 1e-9 m³.
    #[inline]
    pub fn mass_from_mm(&self) -> f64 {
        self.volume() * 1.0e-9 * self.material.density_kg_m3
    }

    /// Exact 3D center of mass [x, y, z] of the part.
    #[inline]
    pub fn center_of_mass(&self) -> [f64; 3] {
        self.mesh().center_of_mass()
    }

    /// Total surface area of the boundary mesh.
    #[inline]
    pub fn surface_area(&self) -> f64 {
        self.mesh().surface_area()
    }

    /// 3D Axis-Aligned Bounding Box (AABB) of the part.
    #[inline]
    pub fn bounding_box(&self) -> BoundingBox {
        self.mesh().bounding_box()
    }

    /// Detailed geometry inspection for CAD analysis and AI context.
    #[inline]
    pub fn inspect_geometry(&self) -> GeometryInspection {
        self.mesh().inspect_geometry()
    }

    /// Summary metadata for MCP / UI listings.
    pub fn summary(&self) -> PartSummary {
        let aabb = self.bounding_box();
        let mesh = self.mesh();
        PartSummary {
            id: self.id.clone(),
            name: self.name.clone(),
            material_name: self.material.name.clone(),
            volume: self.volume(),
            mass: self.mass(),
            triangle_count: mesh.triangle_count(),
            bounding_box_dimensions: aabb.dimensions(),
            is_fixed: self.is_fixed,
            revision: self.revision,
        }
    }
}

/// Lightweight summary metadata of a Part for API listings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartSummary {
    pub id: String,
    pub name: String,
    pub material_name: String,
    pub volume: f64,
    pub mass: f64,
    pub triangle_count: usize,
    pub bounding_box_dimensions: [f64; 3],
    #[serde(default)]
    pub is_fixed: bool,
    #[serde(default)]
    pub revision: u64,
}

/// Validates and normalizes an optional physics `collider_type` string.
/// Returns `Ok(None)` for `"auto"` / `"default"` (use automatic concavity detection),
/// or `Ok(Some(canonical_name))` for explicit collider shapes.
pub fn parse_collider_type_name(raw: &str) -> Result<Option<String>, CadError> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "" | "auto" | "default" => Ok(None),
        "convex_hull" | "convexhull" | "hull" => Ok(Some("convex_hull".to_string())),
        "trimesh" | "tri_mesh" | "mesh" | "exact" => Ok(Some("trimesh".to_string())),
        "compound" | "vhacd" => Ok(Some("compound".to_string())),
        "cube" | "box" | "aabb" => Ok(Some("cube".to_string())),
        "sphere" => Ok(Some("sphere".to_string())),
        "cylinder" => Ok(Some("cylinder".to_string())),
        other => Err(CadError::InvalidParameter(format!(
            "Unknown collider_type '{other}'. Supported values: auto, convex_hull, trimesh, compound, cube, sphere, cylinder"
        ))),
    }
}

/// Returns `true` if `raw` represents a keyword that clears a custom per-part color override.
pub fn is_reset_color_keyword(raw: &str) -> bool {
    matches!(
        raw.trim().to_ascii_lowercase().as_str(),
        "" | "default" | "none" | "reset" | "auto" | "material"
    )
}

/// Parses a hex color (`#RGB`, `#RGBA`, `#RRGGBB`, `#RRGGBBAA`, with or without leading `#`)
/// or common named color (`red`, `blue`, `gold`, etc.) into a canonical uppercase hex string
/// (`#RRGGBB` when opaque, or `#RRGGBBAA` when `alpha < 255`).
pub fn parse_part_color(raw: &str) -> Result<String, CadError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(CadError::InvalidParameter(
            "Color string cannot be empty".to_string(),
        ));
    }

    let named_rgb: Option<[u8; 3]> = match trimmed.to_ascii_lowercase().as_str() {
        "red" => Some([0xE5, 0x39, 0x35]),
        "crimson" => Some([0xDC, 0x14, 0x3C]),
        "coral" => Some([0xFF, 0x6F, 0x61]),
        "orange" => Some([0xF9, 0x73, 0x16]),
        "amber" => Some([0xF5, 0x9E, 0x0B]),
        "yellow" => Some([0xEA, 0xB3, 0x08]),
        "gold" => Some([0xD4, 0xAF, 0x37]),
        "lime" => Some([0x84, 0xCC, 0x16]),
        "green" => Some([0x22, 0xC5, 0x5E]),
        "emerald" => Some([0x10, 0xB9, 0x81]),
        "teal" => Some([0x14, 0xB8, 0xA6]),
        "cyan" | "aqua" => Some([0x06, 0xB6, 0xD4]),
        "sky" => Some([0x38, 0xBD, 0xF8]),
        "blue" => Some([0x3B, 0x82, 0xF6]),
        "navy" => Some([0x1E, 0x3A, 0x8A]),
        "indigo" => Some([0x63, 0x66, 0xF1]),
        "purple" | "violet" => Some([0xA8, 0x55, 0xF7]),
        "magenta" | "fuchsia" => Some([0xD9, 0x46, 0xEF]),
        "pink" => Some([0xEC, 0x48, 0x99]),
        "brown" => Some([0x8B, 0x5A, 0x2B]),
        "bronze" => Some([0xCD, 0x7F, 0x32]),
        "copper" => Some([0xD9, 0x73, 0x4D]),
        "white" => Some([0xFF, 0xFF, 0xFF]),
        "silver" => Some([0xC0, 0xC7, 0xD1]),
        "gray" | "grey" => Some([0x80, 0x88, 0x94]),
        "dark_gray" | "dark_grey" | "charcoal" => Some([0x3F, 0x46, 0x52]),
        "black" => Some([0x18, 0x1A, 0x1F]),
        _ => None,
    };

    if let Some([r, g, b]) = named_rgb {
        return Ok(format!("#{r:02X}{g:02X}{b:02X}"));
    }

    let hex = trimmed.strip_prefix('#').unwrap_or(trimmed);
    if !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(CadError::InvalidParameter(format!(
            "Invalid color '{raw}': expected #RRGGBB, #RRGGBBAA, #RGB, a named color (e.g. 'red', 'blue', 'gold'), or [r, g, b] in [0, 1]"
        )));
    }

    let (r, g, b, a) = match hex.len() {
        3 => {
            let b_bytes = hex.as_bytes();
            let nibble = |c: u8| -> u8 {
                let v = (c as char).to_digit(16).unwrap_or(0) as u8;
                (v << 4) | v
            };
            (
                nibble(b_bytes[0]),
                nibble(b_bytes[1]),
                nibble(b_bytes[2]),
                255u8,
            )
        }
        4 => {
            let b_bytes = hex.as_bytes();
            let nibble = |c: u8| -> u8 {
                let v = (c as char).to_digit(16).unwrap_or(0) as u8;
                (v << 4) | v
            };
            (
                nibble(b_bytes[0]),
                nibble(b_bytes[1]),
                nibble(b_bytes[2]),
                nibble(b_bytes[3]),
            )
        }
        6 => (
            u8::from_str_radix(&hex[0..2], 16).unwrap_or(0),
            u8::from_str_radix(&hex[2..4], 16).unwrap_or(0),
            u8::from_str_radix(&hex[4..6], 16).unwrap_or(0),
            255u8,
        ),
        8 => (
            u8::from_str_radix(&hex[0..2], 16).unwrap_or(0),
            u8::from_str_radix(&hex[2..4], 16).unwrap_or(0),
            u8::from_str_radix(&hex[4..6], 16).unwrap_or(0),
            u8::from_str_radix(&hex[6..8], 16).unwrap_or(255),
        ),
        _ => {
            return Err(CadError::InvalidParameter(format!(
                "Invalid hex color '{raw}': expected 3, 4, 6, or 8 hex digits"
            )));
        }
    };

    if a == 255 {
        Ok(format!("#{r:02X}{g:02X}{b:02X}"))
    } else {
        Ok(format!("#{r:02X}{g:02X}{b:02X}{a:02X}"))
    }
}

/// Converts normalized `[r, g, b]` or `[r, g, b, a]` components in `[0.0, 1.0]` into `#RRGGBB` / `#RRGGBBAA`.
pub fn parse_part_color_rgba_array(rgba: &[f64]) -> Result<String, CadError> {
    if rgba.len() != 3 && rgba.len() != 4 {
        return Err(CadError::InvalidParameter(
            "Color array must have 3 ([r, g, b]) or 4 ([r, g, b, a]) components in [0.0, 1.0]"
                .to_string(),
        ));
    }
    for (idx, &v) in rgba.iter().enumerate() {
        if !v.is_finite() || !(0.0..=1.0).contains(&v) {
            return Err(CadError::InvalidParameter(format!(
                "Color array component [{idx}] must be a finite number in [0.0, 1.0] (got {v})"
            )));
        }
    }
    let to_u8 = |v: f64| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    let r = to_u8(rgba[0]);
    let g = to_u8(rgba[1]);
    let b = to_u8(rgba[2]);
    let a = rgba.get(3).copied().map(to_u8).unwrap_or(255);
    if a == 255 {
        Ok(format!("#{r:02X}{g:02X}{b:02X}"))
    } else {
        Ok(format!("#{r:02X}{g:02X}{b:02X}{a:02X}"))
    }
}

/// Decodes a canonical `#RRGGBB` or `#RRGGBBAA` hex string into linear-range `[r, g, b, a]` in `[0.0, 1.0]`.
pub fn color_hex_to_rgba(hex_str: &str) -> Option<[f32; 4]> {
    let hex = hex_str.trim().strip_prefix('#').unwrap_or(hex_str.trim());
    match hex.len() {
        6 => {
            let r = u8::from_str_radix(&hex[0..2], 16).ok()? as f32 / 255.0;
            let g = u8::from_str_radix(&hex[2..4], 16).ok()? as f32 / 255.0;
            let b = u8::from_str_radix(&hex[4..6], 16).ok()? as f32 / 255.0;
            Some([r, g, b, 1.0])
        }
        8 => {
            let r = u8::from_str_radix(&hex[0..2], 16).ok()? as f32 / 255.0;
            let g = u8::from_str_radix(&hex[2..4], 16).ok()? as f32 / 255.0;
            let b = u8::from_str_radix(&hex[4..6], 16).ok()? as f32 / 255.0;
            let a = u8::from_str_radix(&hex[6..8], 16).ok()? as f32 / 255.0;
            Some([r, g, b, a])
        }
        _ => None,
    }
}

/// Formats `[r, g, b, a]` in `[0.0, 1.0]` as `#RRGGBB` (when opaque) or `#RRGGBBAA`.
pub fn rgba_to_color_hex(rgba: [f32; 4]) -> String {
    let to_u8 = |c: f32| (c.clamp(0.0, 1.0) * 255.0).round() as u8;
    let r = to_u8(rgba[0]);
    let g = to_u8(rgba[1]);
    let b = to_u8(rgba[2]);
    let a = to_u8(rgba[3]);
    if a == 255 {
        format!("#{r:02X}{g:02X}{b:02X}")
    } else {
        format!("#{r:02X}{g:02X}{b:02X}{a:02X}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dag::FeatureOp;
    use crate::material::MaterialRegistry;

    #[test]
    fn test_part_rebuild_and_mass() {
        let registry = MaterialRegistry::new();
        let aluminum = registry.get("aluminum_6061_t6").unwrap().clone();

        let mut part = Part::new("part-001", "Bracket Base", aluminum);
        assert_eq!(part.revision, 0);
        // Box: 0.1m x 0.2m x 0.05m = 0.001 m³
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.1,
                height: 0.2,
                depth: 0.05,
                position: None,
                rotation_deg: None,
            },
            None,
        );

        part.rebuild().unwrap();
        assert_eq!(part.revision, 1);

        let vol = part.volume();
        assert!((vol - 0.001).abs() < 1e-6);

        // Density of aluminum_6061_t6 is 2700 kg/m³
        // Mass = 0.001 * 2700 = 2.7 kg
        let mass = part.mass();
        assert!((mass - 2.7).abs() < 1e-3);

        // Re-tessellating at Coarse / Fine / Medium must not increment part.revision (P2-T24)
        part.tessellate_quality(TessellationQuality::Coarse).unwrap();
        assert_eq!(part.revision, 1);
        part.tessellate_quality(TessellationQuality::Fine).unwrap();
        assert_eq!(part.revision, 1);
        part.tessellate(&TessellationSettings::custom(0.0002, 5.0, None)).unwrap();
        assert_eq!(part.revision, 1);

        // Calling optimize_dag(true) when no rules apply must NOT increment part.revision (P2-T27)
        let rep_noop = part.optimize_dag(true).unwrap();
        assert!(rep_noop.applied_rules.is_empty());
        assert_eq!(part.revision, 1);
    }

    #[test]
    fn test_p2_t27_optimize_dag_only_bumps_revision_when_rules_applied() {
        let registry = MaterialRegistry::new();
        let steel = registry.get("steel_structural_aisi1020").unwrap().clone();

        let mut bushing = Part::new("bushing-p2t27", "Coaxial Bushing", steel);
        bushing.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.04,
                height: 0.06,
                segments: 32,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        bushing.rebuild().unwrap();
        assert_eq!(bushing.revision, 1);

        bushing.dag.add_feature(
            FeatureOp::CutHole {
                center: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                radius: 0.02,
                depth: 0.08,
                keyway_width: None,
                keyway_depth: None,
            },
            None,
        );
        bushing.rebuild().unwrap();
        assert_eq!(bushing.revision, 2);

        // Dry-run optimize_dag(false) must not bump revision
        let rep_dry = bushing.optimize_dag(false).unwrap();
        assert!(!rep_dry.applied_rules.is_empty());
        assert_eq!(bushing.revision, 2);

        // First optimize_dag(true) applies R4_COAXIAL_REVOLVE_REDUCTION -> bumps revision from 2 to 3
        let rep_applied = bushing.optimize_dag(true).unwrap();
        assert!(!rep_applied.applied_rules.is_empty());
        assert_eq!(bushing.revision, 3);
        assert_eq!(bushing.dag.nodes.len(), 1);

        // Second optimize_dag(true) on already-optimized single-node revolve has applied_rules.is_empty() -> revision stays 3
        let rep_second = bushing.optimize_dag(true).unwrap();
        assert!(rep_second.applied_rules.is_empty());
        assert_eq!(bushing.revision, 3);
    }

    #[test]
    fn test_p2_t33_ensure_imported_mesh_in_dag_allows_transform_on_mesh_only_part() {
        let registry = MaterialRegistry::new();
        let steel = registry.get("steel_structural_aisi1020").unwrap().clone();

        let mut part = Part::new("imported-stl-1", "Imported Housing", steel);
        part.mesh = crate::primitives::create_box(0.05, 0.04, 0.03);
        part.bump_revision();
        assert!(part.dag.nodes.is_empty());

        // Seed imported mesh before adding Transform
        part.ensure_imported_mesh_in_dag();
        assert_eq!(part.dag.nodes.len(), 1);
        part.dag.add_feature(
            FeatureOp::Transform {
                translation: [0.20, 0.10, -0.05],
                rotation_deg: [0.0, 0.0, 0.0],
                scale: [1.0, 1.0, 1.0],
            },
            None,
        );
        part.rebuild().unwrap();
        assert_eq!(part.dag.nodes.len(), 2);
        let center = part.bounding_box().center();
        assert!((center[0] - 0.20).abs() < 1e-6);
        assert!((center[1] - 0.10).abs() < 1e-6);
        assert!((center[2] - (-0.05)).abs() < 1e-6);
    }

    #[test]
    fn test_p4_t9_direct_mesh_mutation_after_rebuild_updates_part_queries() {
        let registry = MaterialRegistry::new();
        let steel = registry.get("steel_structural_aisi1020").unwrap().clone();

        let mut part = Part::new("p4t9-box", "Direct Mutation Box", steel);
        part.dag.add_feature(
            FeatureOp::AddBox {
                width: 0.20,
                height: 0.04,
                depth: 0.04,
                position: None,
                rotation_deg: None,
            },
            None,
        );
        part.rebuild().unwrap();
        assert!(part.cached_mesh.is_some());

        let base_vol = part.volume();
        assert!((base_vol - 0.20 * 0.04 * 0.04).abs() < 1e-12);

        // Mutate part.mesh.vertices directly after rebuild() WITHOUT calling invalidate_cache()
        for v in &mut part.mesh.vertices {
            v.position[0] = v.position[0] * 2.0 + 0.25;
            v.position[1] -= 0.05;
            v.position[2] += 0.10;
        }

        assert!(std::ptr::eq(part.mesh(), &part.mesh));
        let com = part.center_of_mass();
        assert!((com[0] - 0.25).abs() < 1e-12, "com[0]={}", com[0]);
        assert!((com[1] - (-0.05)).abs() < 1e-12, "com[1]={}", com[1]);
        assert!((com[2] - 0.10).abs() < 1e-12, "com[2]={}", com[2]);

        let aabb = part.bounding_box();
        assert!((aabb.min[0] - 0.05).abs() < 1e-12);
        assert!((aabb.max[0] - 0.45).abs() < 1e-12);
        assert!((aabb.min[1] - (-0.07)).abs() < 1e-12);
        assert!((aabb.max[1] - (-0.03)).abs() < 1e-12);

        assert!((part.volume() - base_vol * 2.0).abs() < 1e-12);
        let summary = part.summary();
        assert!((summary.volume - base_vol * 2.0).abs() < 1e-12);
        assert!((summary.bounding_box_dimensions[0] - 0.40).abs() < 1e-12);
    }

    #[test]
    fn test_p4_t9_mesh_mut_invalidates_cache_and_tessellate_detects_direct_mutation() {
        let registry = MaterialRegistry::new();
        let alu = registry.get("aluminum_6061_t6").unwrap().clone();

        let mut part = Part::new("p4t9-cyl", "Direct Mutation Cylinder", alu);
        part.dag.add_feature(
            FeatureOp::AddCylinder {
                radius: 0.02,
                height: 0.06,
                segments: 24,
                position: None,
                rotation_deg: None,
            },
            None,
        );

        let coarse = TessellationSettings::coarse();
        part.tessellate(&coarse).unwrap();
        assert!(part.cached_mesh.is_some());

        // Direct mutation of part.mesh without invalidate_cache()
        for v in &mut part.mesh.vertices {
            v.position[0] += 0.50;
        }
        assert!((part.center_of_mass()[0] - 0.50).abs() < 1e-12);

        // Calling tessellate(&coarse) must not serve stale cached_mesh
        let refreshed = part.tessellate(&coarse).unwrap();
        assert!(refreshed.center_of_mass()[0].abs() < 1e-12);
        assert!(part.center_of_mass()[0].abs() < 1e-12);

        // Calling mesh_mut() explicitly invalidates cached_mesh and cached_settings
        let mutable_mesh = part.mesh_mut();
        for v in &mut mutable_mesh.vertices {
            v.position[2] += 0.30;
        }
        assert!(part.cached_mesh.is_none());
        assert!(part.cached_settings.is_none());
        assert!((part.center_of_mass()[2] - 0.30).abs() < 1e-12);
    }

    #[test]
    fn test_part_color_parsing_and_conversion() {
        assert_eq!(parse_part_color("#ff00aa").unwrap(), "#FF00AA");
        assert_eq!(parse_part_color("0f8").unwrap(), "#00FF88");
        assert_eq!(parse_part_color("#11223380").unwrap(), "#11223380");
        assert_eq!(parse_part_color("red").unwrap(), "#E53935");
        assert_eq!(parse_part_color("GOLD").unwrap(), "#D4AF37");
        assert_eq!(
            parse_part_color_rgba_array(&[1.0, 0.0, 0.5]).unwrap(),
            "#FF0080"
        );
        assert_eq!(
            parse_part_color_rgba_array(&[1.0, 0.0, 0.0, 0.5]).unwrap(),
            "#FF000080"
        );
        assert_eq!(color_hex_to_rgba("#FF0000").unwrap(), [1.0, 0.0, 0.0, 1.0]);
        assert!(parse_part_color("not_a_color").is_err());
        assert!(parse_part_color_rgba_array(&[1.5, 0.0, 0.0]).is_err());
        assert!(is_reset_color_keyword("default"));
        assert!(is_reset_color_keyword("none"));
        assert!(!is_reset_color_keyword("red"));
    }
}
