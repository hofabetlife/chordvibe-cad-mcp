//! 2D parametric sketch validation, curves (arcs/Beziers/splines/NACA), datum planes,
//! per-vertex corner filleting, hole bridging, triangulation, and 3D extrusion (with draft & twist).

use std::collections::BTreeMap;
use std::f64::consts::PI;
use serde::{Deserialize, Serialize};

use crate::error::CadError;
use crate::tessellation::TessellationSettings;
use crate::topology::{FaceInfo, FaceKind, TriangleMesh, Vertex};

/// Principal coordinate plane on which a 2D sketch profile `(u, v)` is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PrincipalPlane {
    /// `(u, v) -> (x, y)`, extruded along `+Z` (`w -> z`).
    #[default]
    Xy,
    /// `(u, v) -> (x, z)`, extruded along `+Y` (`w -> y`).
    Xz,
    /// `(u, v) -> (y, z)`, extruded along `+X` (`w -> x`).
    Yz,
}

impl PrincipalPlane {
    /// Parses a principal plane name (`"xy"`, `"xz"`, `"yz"`, case-insensitive).
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "xy" => Ok(Self::Xy),
            "xz" => Ok(Self::Xz),
            "yz" => Ok(Self::Yz),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported principal plane '{other}'. Supported planes are 'xy', 'xz', and 'yz'."
            ))),
        }
    }

    /// Canonical lowercase string identifier.
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Xy => "xy",
            Self::Xz => "xz",
            Self::Yz => "yz",
        }
    }

    /// Maps `(u, v, w)` into 3D coordinates `(x, y, z)`.
    #[inline]
    pub fn map_point(&self, u: f64, v: f64, w: f64) -> [f64; 3] {
        match self {
            Self::Xy => [u, v, w],
            Self::Xz => [u, w, v],
            Self::Yz => [w, u, v],
        }
    }

    /// Maps a unit normal/direction `(nu, nv, nw)` into 3D coordinates `(nx, ny, nz)`.
    #[inline]
    pub fn map_dir(&self, nu: f64, nv: f64, nw: f64) -> [f64; 3] {
        self.map_point(nu, nv, nw)
    }

    #[inline]
    fn is_left_handed(&self) -> bool {
        matches!(self, Self::Xz)
    }

    fn cap_aliases(&self, is_top: bool) -> Vec<String> {
        match (self, is_top) {
            (Self::Xy, true) => vec!["top".into(), "max_z".into(), "+z".into()],
            (Self::Xy, false) => vec!["bottom".into(), "min_z".into(), "-z".into()],
            (Self::Xz, true) => vec!["top".into(), "max_y".into(), "+y".into()],
            (Self::Xz, false) => vec!["bottom".into(), "min_y".into(), "-y".into()],
            (Self::Yz, true) => vec!["top".into(), "max_x".into(), "+x".into()],
            (Self::Yz, false) => vec!["bottom".into(), "min_x".into(), "-x".into()],
        }
    }
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn mul3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn len3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn normalize3(a: [f64; 3], label: &str) -> Result<[f64; 3], CadError> {
    if !a[0].is_finite() || !a[1].is_finite() || !a[2].is_finite() {
        return Err(CadError::InvalidParameter(format!(
            "{label} must contain finite coordinates"
        )));
    }
    let l = len3(a);
    if l <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "{label} must be a non-zero 3D vector"
        )));
    }
    Ok([a[0] / l, a[1] / l, a[2] / l])
}

fn rotate_vec_around_axis(v: [f64; 3], k: [f64; 3], angle_rad: f64) -> [f64; 3] {
    let (s, c) = angle_rad.sin_cos();
    let kxv = cross3(k, v);
    let kdv = dot3(k, v);
    [
        v[0] * c + kxv[0] * s + k[0] * kdv * (1.0 - c),
        v[1] * c + kxv[1] * s + k[1] * kdv * (1.0 - c),
        v[2] * c + kxv[2] * s + k[2] * kdv * (1.0 - c),
    ]
}

/// Named 3D datum plane with orthonormal right-handed frame `(u_axis, v_axis = normal x u_axis, normal)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DatumPlane {
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    pub u_axis: [f64; 3],
}

impl DatumPlane {
    /// Builds a validated `DatumPlane` from `origin`, `normal`, and an optional `u_axis`.
    pub fn from_origin_normal(
        origin: [f64; 3],
        normal: [f64; 3],
        u_axis: Option<[f64; 3]>,
    ) -> Result<Self, CadError> {
        if origin.iter().any(|x| !x.is_finite()) {
            return Err(CadError::InvalidParameter(
                "DatumPlane origin must contain finite coordinates".into(),
            ));
        }
        let n = normalize3(normal, "DatumPlane normal")?;
        let u = if let Some(raw_u) = u_axis {
            if raw_u.iter().any(|x| !x.is_finite()) {
                return Err(CadError::InvalidParameter(
                    "DatumPlane u_axis must contain finite coordinates".into(),
                ));
            }
            let proj = sub3(raw_u, mul3(n, dot3(raw_u, n)));
            let plen = len3(proj);
            if plen <= 1e-12 {
                return Err(CadError::InvalidParameter(
                    "DatumPlane u_axis must not be collinear with normal".into(),
                ));
            }
            mul3(proj, 1.0 / plen)
        } else {
            let ref_ax = if n[0].abs() < 0.9 && n[1].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else if n[2].abs() < 0.9 {
                [0.0, 1.0, 0.0]
            } else {
                [1.0, 0.0, 0.0]
            };
            let proj = sub3(ref_ax, mul3(n, dot3(ref_ax, n)));
            let plen = len3(proj);
            if plen > 1e-12 {
                mul3(proj, 1.0 / plen)
            } else {
                let fallback = cross3([0.0, 1.0, 0.0], n);
                normalize3(fallback, "DatumPlane fallback u_axis")?
            }
        };
        Ok(Self {
            origin,
            normal: n,
            u_axis: u,
        })
    }

    /// Builds a `DatumPlane` passing through three non-collinear points `p0`, `p1`, `p2`.
    pub fn from_three_points(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3]) -> Result<Self, CadError> {
        if p0.iter().chain(p1.iter()).chain(p2.iter()).any(|x| !x.is_finite()) {
            return Err(CadError::InvalidParameter(
                "Three-point DatumPlane requires finite coordinates".into(),
            ));
        }
        let e1 = sub3(p1, p0);
        let e2 = sub3(p2, p0);
        let n = normalize3(cross3(e1, e2), "Three-point DatumPlane normal (points may be collinear)")?;
        let u = normalize3(e1, "Three-point DatumPlane p0->p1 edge")?;
        Ok(Self {
            origin: p0,
            normal: n,
            u_axis: u,
        })
    }

    /// Builds a `DatumPlane` from a principal plane and signed offset along its normal (meters).
    pub fn from_principal(base: PrincipalPlane, offset_m: f64) -> Self {
        match base {
            PrincipalPlane::Xy => Self {
                origin: [0.0, 0.0, offset_m],
                normal: [0.0, 0.0, 1.0],
                u_axis: [1.0, 0.0, 0.0],
            },
            PrincipalPlane::Xz => Self {
                origin: [0.0, offset_m, 0.0],
                normal: [0.0, 1.0, 0.0],
                u_axis: [1.0, 0.0, 0.0],
            },
            PrincipalPlane::Yz => Self {
                origin: [offset_m, 0.0, 0.0],
                normal: [1.0, 0.0, 0.0],
                u_axis: [0.0, 1.0, 0.0],
            },
        }
    }

    /// Returns a parallel `DatumPlane` shifted by `offset_m` along `self.normal`.
    pub fn offset(&self, offset_m: f64) -> Self {
        Self {
            origin: add3(self.origin, mul3(self.normal, offset_m)),
            normal: self.normal,
            u_axis: self.u_axis,
        }
    }

    /// Rotates this datum plane by `angle_deg` around the axis `(axis_origin, axis_dir)`.
    pub fn angled_around_axis(
        &self,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        angle_deg: f64,
    ) -> Result<Self, CadError> {
        if !angle_deg.is_finite() {
            return Err(CadError::InvalidParameter(
                "DatumPlane angle_deg must be finite".into(),
            ));
        }
        let k = normalize3(axis_dir, "DatumPlane rotation axis")?;
        let rad = angle_deg.to_radians();
        let rel_origin = sub3(self.origin, axis_origin);
        let new_origin = add3(axis_origin, rotate_vec_around_axis(rel_origin, k, rad));
        let new_normal = rotate_vec_around_axis(self.normal, k, rad);
        let new_u = rotate_vec_around_axis(self.u_axis, k, rad);
        Self::from_origin_normal(new_origin, new_normal, Some(new_u))
    }

    /// Orthogonal `v_axis = normal x u_axis` completing the right-handed frame.
    #[inline]
    pub fn v_axis(&self) -> [f64; 3] {
        cross3(self.normal, self.u_axis)
    }

    /// Maps local `(u, v, w)` into 3D coordinates `(x, y, z)`.
    #[inline]
    pub fn map_point(&self, u: f64, v: f64, w: f64) -> [f64; 3] {
        let v_ax = self.v_axis();
        [
            self.origin[0] + self.u_axis[0] * u + v_ax[0] * v + self.normal[0] * w,
            self.origin[1] + self.u_axis[1] * u + v_ax[1] * v + self.normal[1] * w,
            self.origin[2] + self.u_axis[2] * u + v_ax[2] * v + self.normal[2] * w,
        ]
    }

    /// Maps local direction `(nu, nv, nw)` into 3D coordinates `(nx, ny, nz)`.
    #[inline]
    pub fn map_dir(&self, nu: f64, nv: f64, nw: f64) -> [f64; 3] {
        let v_ax = self.v_axis();
        [
            self.u_axis[0] * nu + v_ax[0] * nv + self.normal[0] * nw,
            self.u_axis[1] * nu + v_ax[1] * nv + self.normal[1] * nw,
            self.u_axis[2] * nu + v_ax[2] * nv + self.normal[2] * nw,
        ]
    }
}

/// Named 3D datum axis defined by an origin and unit direction vector.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DatumAxis {
    pub origin: [f64; 3],
    pub direction: [f64; 3],
}

impl DatumAxis {
    /// Creates a validated `DatumAxis` with normalized direction.
    pub fn new(origin: [f64; 3], direction: [f64; 3]) -> Result<Self, CadError> {
        if origin.iter().any(|x| !x.is_finite()) {
            return Err(CadError::InvalidParameter(
                "DatumAxis origin must contain finite coordinates".into(),
            ));
        }
        let dir = normalize3(direction, "DatumAxis direction")?;
        Ok(Self {
            origin,
            direction: dir,
        })
    }
}

/// Concrete resolved 3D sketch frame used during mesh generation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ResolvedSketchPlane {
    Principal {
        plane: PrincipalPlane,
        offset: f64,
    },
    Datum(DatumPlane),
}

impl ResolvedSketchPlane {
    /// Maps `(u, v, w)` into 3D `(x, y, z)` coordinates.
    #[inline]
    pub fn map_point(&self, u: f64, v: f64, w: f64) -> [f64; 3] {
        match self {
            Self::Principal { plane, offset } => plane.map_point(u, v, w + offset),
            Self::Datum(d) => d.map_point(u, v, w),
        }
    }

    /// Maps `(nu, nv, nw)` into 3D `(nx, ny, nz)` direction.
    #[inline]
    pub fn map_dir(&self, nu: f64, nv: f64, nw: f64) -> [f64; 3] {
        match self {
            Self::Principal { plane, .. } => plane.map_dir(nu, nv, nw),
            Self::Datum(d) => d.map_dir(nu, nv, nw),
        }
    }

    #[inline]
    pub fn is_left_handed(&self) -> bool {
        match self {
            Self::Principal { plane, .. } => plane.is_left_handed(),
            Self::Datum(_) => false,
        }
    }

    pub fn cap_aliases(&self, is_top: bool) -> Vec<String> {
        match self {
            Self::Principal { plane, .. } => plane.cap_aliases(is_top),
            Self::Datum(_) => {
                if is_top {
                    vec!["top".into()]
                } else {
                    vec!["bottom".into()]
                }
            }
        }
    }

    pub fn origin(&self) -> [f64; 3] {
        match self {
            Self::Principal { plane, offset } => DatumPlane::from_principal(*plane, *offset).origin,
            Self::Datum(d) => d.origin,
        }
    }

    pub fn normal(&self) -> [f64; 3] {
        self.map_dir(0.0, 0.0, 1.0)
    }

    pub fn to_datum_plane(&self) -> DatumPlane {
        match self {
            Self::Principal { plane, offset } => DatumPlane::from_principal(*plane, *offset),
            Self::Datum(d) => *d,
        }
    }
}

/// Resolves a single topological face on `mesh` by exact name, role, alias, or `#id` / `face_id:N`.
pub fn resolve_single_face_on_mesh<'a>(
    mesh: &'a TriangleMesh,
    selector: &str,
) -> Result<&'a FaceInfo, CadError> {
    let trimmed = selector.trim();
    if trimmed.is_empty() {
        return Err(CadError::InvalidParameter(
            "Face selector cannot be empty".into(),
        ));
    }
    let lower = trimmed.to_ascii_lowercase();
    if let Some(id_str) = lower
        .strip_prefix("face_id:")
        .or_else(|| lower.strip_prefix('#'))
    {
        if let Ok(fid) = id_str.trim().parse::<u32>() {
            if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                return Ok(f);
            }
            return Err(CadError::InvalidParameter(format!(
                "Face ID {fid} not found on solid"
            )));
        }
    }
    let exact_name: Vec<&FaceInfo> = mesh
        .faces
        .iter()
        .filter(|f| f.name.eq_ignore_ascii_case(trimmed))
        .collect();
    if exact_name.len() == 1 {
        return Ok(exact_name[0]);
    }
    let matching: Vec<&FaceInfo> = mesh
        .faces
        .iter()
        .filter(|f| {
            f.name.eq_ignore_ascii_case(trimmed)
                || f.role.eq_ignore_ascii_case(trimmed)
                || f.aliases.iter().any(|a| a.eq_ignore_ascii_case(trimmed))
        })
        .collect();
    if matching.len() == 1 {
        return Ok(matching[0]);
    }
    if matching.is_empty() {
        let avail: Vec<&str> = mesh.faces.iter().map(|f| f.name.as_str()).collect();
        return Err(CadError::InvalidParameter(format!(
            "Face '{trimmed}' not found on solid (available: {avail:?})"
        )));
    }
    let names: Vec<&str> = matching.iter().map(|f| f.name.as_str()).collect();
    Err(CadError::InvalidParameter(format!(
        "Face selector '{trimmed}' is ambiguous ({names:?}); specify an exact face name"
    )))
}

/// Plane on which a 2D sketch profile `(u, v)` is drawn: principal, offset, custom 3D frame,
/// named datum plane reference, or topological face reference.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SketchPlane {
    /// `(u, v) -> (x, y)`, extruded along `+Z` (`w -> z`).
    #[default]
    Xy,
    /// `(u, v) -> (x, z)`, extruded along `+Y` (`w -> y`).
    Xz,
    /// `(u, v) -> (y, z)`, extruded along `+X` (`w -> x`).
    Yz,
    /// Principal plane shifted along its normal by `offset` (meters).
    OffsetPrincipal {
        base: PrincipalPlane,
        offset: f64,
    },
    /// Arbitrary 3D plane with `origin`, `normal`, and optional `u_axis` (meters).
    Custom {
        origin: [f64; 3],
        normal: [f64; 3],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        u_axis: Option<[f64; 3]>,
    },
    /// Reference to a named `DatumPlane` stored on the part, with optional normal offset (meters).
    DatumRef {
        name: String,
        #[serde(default)]
        offset: f64,
    },
    /// Reference to an existing CAD face on the part, with optional normal offset (meters).
    FaceRef {
        face_selector: String,
        #[serde(default)]
        offset: f64,
    },
}

impl SketchPlane {
    /// Parses a principal plane name (`"xy"`, `"xz"`, `"yz"`, case-insensitive).
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "xy" => Ok(Self::Xy),
            "xz" => Ok(Self::Xz),
            "yz" => Ok(Self::Yz),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported sketch plane '{other}'. Supported principal planes are 'xy', 'xz', and 'yz'."
            ))),
        }
    }

    /// Canonical string identifier for principal/custom planes.
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Xy => "xy",
            Self::Xz => "xz",
            Self::Yz => "yz",
            Self::OffsetPrincipal { base, .. } => base.as_str(),
            Self::Custom { .. } => "custom",
            Self::DatumRef { .. } => "datum",
            Self::FaceRef { .. } => "face",
        }
    }

    /// Resolves this `SketchPlane` against optional `datum_planes` and `current_mesh`.
    pub fn resolve(
        &self,
        datums: Option<&BTreeMap<String, DatumPlane>>,
        current_mesh: Option<&TriangleMesh>,
    ) -> Result<ResolvedSketchPlane, CadError> {
        match self {
            Self::Xy => Ok(ResolvedSketchPlane::Principal {
                plane: PrincipalPlane::Xy,
                offset: 0.0,
            }),
            Self::Xz => Ok(ResolvedSketchPlane::Principal {
                plane: PrincipalPlane::Xz,
                offset: 0.0,
            }),
            Self::Yz => Ok(ResolvedSketchPlane::Principal {
                plane: PrincipalPlane::Yz,
                offset: 0.0,
            }),
            Self::OffsetPrincipal { base, offset } => {
                if !offset.is_finite() {
                    return Err(CadError::InvalidParameter(
                        "SketchPlane offset must be finite".into(),
                    ));
                }
                Ok(ResolvedSketchPlane::Principal {
                    plane: *base,
                    offset: *offset,
                })
            }
            Self::Custom {
                origin,
                normal,
                u_axis,
            } => Ok(ResolvedSketchPlane::Datum(DatumPlane::from_origin_normal(
                *origin, *normal, *u_axis,
            )?)),
            Self::DatumRef { name, offset } => {
                if !offset.is_finite() {
                    return Err(CadError::InvalidParameter(
                        "DatumRef offset must be finite".into(),
                    ));
                }
                let datum_map = datums.ok_or_else(|| {
                    CadError::InvalidParameter(format!(
                        "Datum plane '{name}' referenced without datum registry"
                    ))
                })?;
                let plane = datum_map.get(name.trim()).ok_or_else(|| {
                    CadError::InvalidParameter(format!("Datum plane '{name}' not found on part"))
                })?;
                Ok(ResolvedSketchPlane::Datum(plane.offset(*offset)))
            }
            Self::FaceRef {
                face_selector,
                offset,
            } => {
                if !offset.is_finite() {
                    return Err(CadError::InvalidParameter(
                        "FaceRef offset must be finite".into(),
                    ));
                }
                let mesh = current_mesh.ok_or_else(|| {
                    CadError::EvaluationError(format!(
                        "Cannot reference face '{face_selector}' on an empty solid"
                    ))
                })?;
                let face = resolve_single_face_on_mesh(mesh, face_selector)?;
                if face.kind != FaceKind::Plane {
                    return Err(CadError::InvalidParameter(format!(
                        "Face '{}' ({:?}) is not planar; cannot place 2D sketch plane directly on it",
                        face.name, face.kind
                    )));
                }
                let base = DatumPlane::from_origin_normal(
                    face.sample_point,
                    face.normal_or_axis,
                    None,
                )?;
                Ok(ResolvedSketchPlane::Datum(base.offset(*offset)))
            }
        }
    }

    /// Returns a copy with all linear coordinates/offsets scaled by `factor`.
    pub fn scaled(&self, factor: f64) -> Self {
        match self {
            Self::Xy => Self::Xy,
            Self::Xz => Self::Xz,
            Self::Yz => Self::Yz,
            Self::OffsetPrincipal { base, offset } => Self::OffsetPrincipal {
                base: *base,
                offset: offset * factor,
            },
            Self::Custom {
                origin,
                normal,
                u_axis,
            } => Self::Custom {
                origin: [origin[0] * factor, origin[1] * factor, origin[2] * factor],
                normal: *normal,
                u_axis: *u_axis,
            },
            Self::DatumRef { name, offset } => Self::DatumRef {
                name: name.clone(),
                offset: offset * factor,
            },
            Self::FaceRef {
                face_selector,
                offset,
            } => Self::FaceRef {
                face_selector: face_selector.clone(),
                offset: offset * factor,
            },
        }
    }

    /// Maps `(u, v, w)` into 3D coordinates `(x, y, z)` for non-contextual planes.
    #[inline]
    pub fn map_point(&self, u: f64, v: f64, w: f64) -> [f64; 3] {
        match self.resolve(None, None) {
            Ok(resolved) => resolved.map_point(u, v, w),
            Err(_) => [u, v, w],
        }
    }

    /// Maps a unit normal/direction `(nu, nv, nw)` into 3D coordinates `(nx, ny, nz)`.
    #[inline]
    pub fn map_dir(&self, nu: f64, nv: f64, nw: f64) -> [f64; 3] {
        match self.resolve(None, None) {
            Ok(resolved) => resolved.map_dir(nu, nv, nw),
            Err(_) => [nu, nv, nw],
        }
    }
}

/// Boolean mode for `ExtrudeSketch` and `AddRevolve` within a single part's DAG (`CAD-03`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SketchBooleanOp {
    #[default]
    Add,
    Cut,
    Intersect,
}

impl SketchBooleanOp {
    /// Parses `"add"`, `"cut"`, or `"intersect"` (case-insensitive).
    pub fn from_str_ignore_case(s: &str) -> Result<Self, CadError> {
        match s.trim().to_ascii_lowercase().as_str() {
            "add" | "union" | "boss" => Ok(Self::Add),
            "cut" | "subtract" | "pocket" => Ok(Self::Cut),
            "intersect" | "common" => Ok(Self::Intersect),
            other => Err(CadError::InvalidParameter(format!(
                "Unsupported sketch operation '{other}'. Expected 'add', 'cut', or 'intersect'."
            ))),
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Add => "add",
            Self::Cut => "cut",
            Self::Intersect => "intersect",
        }
    }
}

/// Per-vertex circular corner fillet specification in a 2D polygon sketch (`CAD-01`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct VertexFillet {
    pub vertex_index: usize,
    pub radius: f64,
}

fn default_naca_points() -> usize {
    24
}

/// Parametric 2D curve/shape segment for rich 2D sketches (`CAD-01`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SketchSegment {
    /// Sets the pen start point without emitting an edge.
    MoveTo { to: [f64; 2] },
    /// Straight segment from current point to `to`.
    Line { to: [f64; 2] },
    /// Circular arc from current point to `to`, specified via `mid`, `center`, `bulge`, or `radius`.
    Arc {
        to: [f64; 2],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        radius: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        center: Option<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mid: Option<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bulge: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ccw: Option<bool>,
        #[serde(default)]
        large_arc: bool,
    },
    /// Cubic Bezier curve from current point through `(ctrl1, ctrl2)` to `to`.
    CubicBezier {
        ctrl1: [f64; 2],
        ctrl2: [f64; 2],
        to: [f64; 2],
    },
    /// Smooth centripetal Catmull-Rom spline through `points`.
    Spline {
        points: Vec<[f64; 2]>,
        #[serde(default)]
        closed: bool,
    },
    /// Standalone closed circle loop centered at `center` with `radius`.
    Circle { center: [f64; 2], radius: f64 },
    /// Standalone closed stadium slot from `start` to `end` with total `width`.
    Slot {
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
    },
    /// Standalone NACA 4-digit airfoil loop (e.g. `"2412"`, `"0012"`, `"4415"`).
    NacaAirfoil {
        code: String,
        chord: f64,
        #[serde(default)]
        origin: [f64; 2],
        #[serde(default)]
        angle_deg: f64,
        #[serde(default = "default_naca_points")]
        points: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thickness_scale: Option<f64>,
    },
}

impl SketchSegment {
    /// Returns a copy with all linear 2D coordinates/lengths scaled by `factor`.
    pub fn scaled(&self, factor: f64) -> Self {
        let s2 = |p: [f64; 2]| [p[0] * factor, p[1] * factor];
        match self {
            Self::MoveTo { to } => Self::MoveTo { to: s2(*to) },
            Self::Line { to } => Self::Line { to: s2(*to) },
            Self::Arc {
                to,
                radius,
                center,
                mid,
                bulge,
                ccw,
                large_arc,
            } => Self::Arc {
                to: s2(*to),
                radius: radius.map(|r| r * factor),
                center: center.map(s2),
                mid: mid.map(s2),
                bulge: *bulge,
                ccw: *ccw,
                large_arc: *large_arc,
            },
            Self::CubicBezier { ctrl1, ctrl2, to } => Self::CubicBezier {
                ctrl1: s2(*ctrl1),
                ctrl2: s2(*ctrl2),
                to: s2(*to),
            },
            Self::Spline { points, closed } => Self::Spline {
                points: points.iter().copied().map(s2).collect(),
                closed: *closed,
            },
            Self::Circle { center, radius } => Self::Circle {
                center: s2(*center),
                radius: radius * factor,
            },
            Self::Slot { start, end, width } => Self::Slot {
                start: s2(*start),
                end: s2(*end),
                width: width * factor,
            },
            Self::NacaAirfoil {
                code,
                chord,
                origin,
                angle_deg,
                points,
                thickness_scale,
            } => Self::NacaAirfoil {
                code: code.clone(),
                chord: chord * factor,
                origin: s2(*origin),
                angle_deg: *angle_deg,
                points: *points,
                thickness_scale: *thickness_scale,
            },
        }
    }
}

#[inline]
fn sub2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

#[inline]
fn add2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

#[inline]
fn mul2(a: [f64; 2], s: f64) -> [f64; 2] {
    [a[0] * s, a[1] * s]
}

#[inline]
fn dot2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

#[inline]
fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[inline]
fn len2(a: [f64; 2]) -> f64 {
    dot2(a, a).sqrt()
}

#[inline]
fn dist_sq2(a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = sub2(a, b);
    dot2(d, d)
}

#[inline]
fn orient2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    cross2(sub2(b, a), sub2(c, a))
}

/// Computes the signed area of a closed 2D polygon (`> 0` for CCW, `< 0` for CW).
pub fn signed_area_2d(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    let n = poly.len();
    for i in 0..n {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % n];
        sum += p0[0] * p1[1] - p1[0] * p0[1];
    }
    0.5 * sum
}

fn point_on_segment_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], eps: f64) -> bool {
    let min_x = a[0].min(b[0]) - eps;
    let max_x = a[0].max(b[0]) + eps;
    let min_y = a[1].min(b[1]) - eps;
    let max_y = a[1].max(b[1]) + eps;
    if p[0] < min_x || p[0] > max_x || p[1] < min_y || p[1] > max_y {
        return false;
    }
    let ab = sub2(b, a);
    let len = len2(ab);
    if len <= eps {
        return dist_sq2(p, a) <= eps * eps;
    }
    cross2(ab, sub2(p, a)).abs() / len <= eps
}

/// Returns true if closed segments `[a, b]` and `[c, d]` intersect (including collinear overlap or touching).
fn segments_intersect_or_touch(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let eps = 1e-11;
    if a[0].max(b[0]) + eps < c[0].min(d[0])
        || c[0].max(d[0]) + eps < a[0].min(b[0])
        || a[1].max(b[1]) + eps < c[1].min(d[1])
        || c[1].max(d[1]) + eps < a[1].min(b[1])
    {
        return false;
    }

    let o1 = orient2(a, b, c);
    let o2 = orient2(a, b, d);
    let o3 = orient2(c, d, a);
    let o4 = orient2(c, d, b);

    let ab_len = len2(sub2(b, a)).max(1e-12);
    let cd_len = len2(sub2(d, c)).max(1e-12);
    let tol_ab = eps * ab_len;
    let tol_cd = eps * cd_len;

    if ((o1 > tol_ab && o2 < -tol_ab) || (o1 < -tol_ab && o2 > tol_ab))
        && ((o3 > tol_cd && o4 < -tol_cd) || (o3 < -tol_cd && o4 > tol_cd))
    {
        return true;
    }

    if o1.abs() <= tol_ab && point_on_segment_2d(c, a, b, eps) {
        return true;
    }
    if o2.abs() <= tol_ab && point_on_segment_2d(d, a, b, eps) {
        return true;
    }
    if o3.abs() <= tol_cd && point_on_segment_2d(a, c, d, eps) {
        return true;
    }
    if o4.abs() <= tol_cd && point_on_segment_2d(b, c, d, eps) {
        return true;
    }
    false
}

/// Returns true if open segments `(a, b)` and `(c, d)` properly cross in their interiors.
fn segments_properly_cross(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let eps = 1e-12;
    let o1 = orient2(a, b, c);
    let o2 = orient2(a, b, d);
    let o3 = orient2(c, d, a);
    let o4 = orient2(c, d, b);
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
}

fn clean_and_validate_polygon(raw: &[[f64; 2]], label: &str) -> Result<Vec<[f64; 2]>, CadError> {
    if raw.len() < 3 {
        return Err(CadError::InvalidParameter(format!(
            "{label} must contain at least 3 points, got {}",
            raw.len()
        )));
    }
    for (idx, pt) in raw.iter().enumerate() {
        if !pt[0].is_finite() || !pt[1].is_finite() {
            return Err(CadError::InvalidParameter(format!(
                "{label} vertex [{idx}] contains non-finite coordinates"
            )));
        }
    }

    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(raw.len());
    for &pt in raw {
        if let Some(&prev) = pts.last() {
            if dist_sq2(prev, pt) <= 1e-22 {
                continue;
            }
        }
        pts.push(pt);
    }
    if pts.len() >= 2 && dist_sq2(pts[0], *pts.last().unwrap()) <= 1e-22 {
        pts.pop();
    }

    if pts.len() < 3 {
        return Err(CadError::InvalidParameter(format!(
            "{label} must contain at least 3 distinct points after removing duplicates"
        )));
    }

    let area = signed_area_2d(&pts);
    if area.abs() <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "{label} has degenerate zero area ({area:.3e})"
        )));
    }

    let n = pts.len();
    for i in 0..n {
        let p_prev = pts[(i + n - 1) % n];
        let p_curr = pts[i];
        let p_next = pts[(i + 1) % n];
        let e1 = sub2(p_prev, p_curr);
        let e2 = sub2(p_next, p_curr);
        let l1 = len2(e1);
        let l2 = len2(e2);
        if l1 <= 1e-12 || l2 <= 1e-12 {
            return Err(CadError::InvalidParameter(format!(
                "{label} contains zero-length edge near vertex {i}"
            )));
        }
        let u1 = mul2(e1, 1.0 / l1);
        let u2 = mul2(e2, 1.0 / l2);
        if dot2(u1, u2) > 1.0 - 1e-12 && cross2(u1, u2).abs() <= 1e-9 {
            return Err(CadError::InvalidParameter(format!(
                "{label} contains a zero-angle foldback spike at vertex {i}"
            )));
        }
    }

    for i in 0..n {
        let i_next = (i + 1) % n;
        for j in (i + 2)..n {
            let j_next = (j + 1) % n;
            if i == 0 && j_next == 0 {
                continue;
            }
            if segments_intersect_or_touch(pts[i], pts[i_next], pts[j], pts[j_next]) {
                return Err(CadError::InvalidParameter(format!(
                    "{label} is self-intersecting between edges {i} and {j}"
                )));
            }
        }
    }

    Ok(pts)
}

fn point_in_polygon_strict(pt: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    let mut inside = false;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if point_on_segment_2d(pt, a, b, 1e-10) {
            return false;
        }
        let cond = (a[1] > pt[1]) != (b[1] > pt[1]);
        if cond {
            let x_intersect = a[0] + (pt[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if pt[0] < x_intersect {
                inside = !inside;
            }
        }
    }
    inside
}

fn polygons_edges_intersect(a: &[[f64; 2]], b: &[[f64; 2]]) -> bool {
    for i in 0..a.len() {
        let a0 = a[i];
        let a1 = a[(i + 1) % a.len()];
        for j in 0..b.len() {
            let b0 = b[j];
            let b1 = b[(j + 1) % b.len()];
            if segments_intersect_or_touch(a0, a1, b0, b1) {
                return true;
            }
        }
    }
    false
}

pub(crate) fn validate_holes_against_outer(
    outer: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
) -> Result<(), CadError> {
    for (h_idx, hole) in holes.iter().enumerate() {
        if polygons_edges_intersect(outer, hole) {
            return Err(CadError::InvalidParameter(format!(
                "Hole {h_idx} intersects or touches the outer sketch boundary"
            )));
        }
        for &pt in hole {
            if !point_in_polygon_strict(pt, outer) {
                return Err(CadError::InvalidParameter(format!(
                    "Hole {h_idx} lies outside the outer sketch boundary"
                )));
            }
        }
        for (h2_idx, hole2) in holes.iter().enumerate().skip(h_idx + 1) {
            if polygons_edges_intersect(hole, hole2) {
                return Err(CadError::InvalidParameter(format!(
                    "Hole {h_idx} intersects or touches hole {h2_idx}"
                )));
            }
            if point_in_polygon_strict(hole[0], hole2) || point_in_polygon_strict(hole2[0], hole) {
                return Err(CadError::InvalidParameter(format!(
                    "Hole {h_idx} and hole {h2_idx} are nested inside one another"
                )));
            }
        }
    }
    Ok(())
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct LoopEdgeTag {
    start_idx: usize,
    end_idx: usize,
    is_arc: bool,
    arc_radius: Option<f64>,
    is_smooth_curve: bool,
    group_id: usize,
}

#[inline]
fn rot2(p: [f64; 2], cos_a: f64, sin_a: f64) -> [f64; 2] {
    [p[0] * cos_a - p[1] * sin_a, p[0] * sin_a + p[1] * cos_a]
}

fn eval_cubic_bezier(p0: [f64; 2], p1: [f64; 2], p2: [f64; 2], p3: [f64; 2], t: f64) -> [f64; 2] {
    let u = 1.0 - t;
    let u2 = u * u;
    let t2 = t * t;
    let b0 = u2 * u;
    let b1 = 3.0 * u2 * t;
    let b2 = 3.0 * u * t2;
    let b3 = t2 * t;
    [
        b0 * p0[0] + b1 * p1[0] + b2 * p2[0] + b3 * p3[0],
        b0 * p0[1] + b1 * p1[1] + b2 * p2[1] + b3 * p3[1],
    ]
}

/// Centripetal Catmull-Rom evaluation between `p1` and `p2` for parameter `u in [0, 1]`.
fn eval_centripetal_catmull_rom(
    p0: [f64; 2],
    p1: [f64; 2],
    p2: [f64; 2],
    p3: [f64; 2],
    u: f64,
) -> [f64; 2] {
    let dt = |a: [f64; 2], b: [f64; 2]| -> f64 { len2(sub2(b, a)).sqrt().max(1e-6) };
    let t0 = 0.0;
    let t1 = t0 + dt(p0, p1);
    let t2 = t1 + dt(p1, p2);
    let t3 = t2 + dt(p2, p3);
    let t = t1 + u * (t2 - t1);

    let lerp2 = |a: [f64; 2], b: [f64; 2], ta: f64, tb: f64, tt: f64| -> [f64; 2] {
        let denom = (tb - ta).max(1e-12);
        let w = (tt - ta) / denom;
        [a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w]
    };

    let a1 = lerp2(p0, p1, t0, t1, t);
    let a2 = lerp2(p1, p2, t1, t2, t);
    let a3 = lerp2(p2, p3, t2, t3, t);
    let b1 = lerp2(a1, a2, t0, t2, t);
    let b2 = lerp2(a2, a3, t1, t3, t);
    lerp2(b1, b2, t1, t2, t)
}

fn generate_naca_4digit_loop(
    code: &str,
    chord: f64,
    origin: [f64; 2],
    angle_deg: f64,
    points_per_side: usize,
    thickness_scale: Option<f64>,
) -> Result<Vec<[f64; 2]>, CadError> {
    let digits: Vec<u32> = code
        .trim()
        .chars()
        .filter_map(|c| c.to_digit(10))
        .collect();
    if digits.len() != 4 {
        return Err(CadError::InvalidParameter(format!(
            "NACA 4-digit code must have 4 digits (e.g. '2412'), got '{code}'"
        )));
    }
    if !chord.is_finite() || chord <= 1e-9 {
        return Err(CadError::InvalidParameter(format!(
            "NacaAirfoil chord must be positive and finite, got {chord}"
        )));
    }
    if origin.iter().any(|x| !x.is_finite()) || !angle_deg.is_finite() {
        return Err(CadError::InvalidParameter(
            "NacaAirfoil origin and angle_deg must be finite".into(),
        ));
    }
    let t_scale = thickness_scale.unwrap_or(1.0);
    if !t_scale.is_finite() || t_scale <= 0.05 {
        return Err(CadError::InvalidParameter(format!(
            "NacaAirfoil thickness_scale must be > 0.05, got {t_scale}"
        )));
    }

    let m = (digits[0] as f64) / 100.0;
    let p = (digits[1] as f64) / 10.0;
    let t_max = ((digits[2] * 10 + digits[3]) as f64) / 100.0 * t_scale;
    if t_max <= 1e-6 {
        return Err(CadError::InvalidParameter(format!(
            "NacaAirfoil '{code}' has zero thickness"
        )));
    }

    let n = points_per_side.clamp(8, 128);
    let mut upper: Vec<[f64; 2]> = Vec::with_capacity(n + 1);
    let mut lower: Vec<[f64; 2]> = Vec::with_capacity(n + 1);

    for i in 0..=n {
        let beta = PI * (i as f64) / (n as f64);
        let x = 0.5 * (1.0 - beta.cos());
        // Closed-TE thickness polynomial
        let yt = 5.0
            * t_max
            * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x
                - 0.1036 * x * x * x * x);

        let (yc, dyc) = if m > 1e-9 && p > 1e-6 && p < 1.0 - 1e-6 {
            if x < p {
                (
                    (m / (p * p)) * (2.0 * p * x - x * x),
                    (2.0 * m / (p * p)) * (p - x),
                )
            } else {
                let om = 1.0 - p;
                (
                    (m / (om * om)) * ((1.0 - 2.0 * p) + 2.0 * p * x - x * x),
                    (2.0 * m / (om * om)) * (p - x),
                )
            }
        } else {
            (0.0, 0.0)
        };
        let theta = dyc.atan();
        let (st, ct) = theta.sin_cos();

        upper.push([(x - yt * st) * chord, (yc + yt * ct) * chord]);
        lower.push([(x + yt * st) * chord, (yc - yt * ct) * chord]);
    }

    // Build closed CCW loop: TE (upper[n]) -> upper -> LE (upper[0]) -> lower -> TE (lower[n])
    let mut loop_pts = Vec::with_capacity(2 * n);
    for k in (1..=n).rev() {
        loop_pts.push(upper[k]);
    }
    loop_pts.push(upper[0]); // Leading edge at [0, 0]
    for pt in lower.iter().take(n).skip(1) {
        loop_pts.push(*pt);
    }

    let (sin_a, cos_a) = angle_deg.to_radians().sin_cos();
    for pt in &mut loop_pts {
        let r = rot2(*pt, cos_a, sin_a);
        pt[0] = origin[0] + r[0];
        pt[1] = origin[1] + r[1];
    }
    Ok(loop_pts)
}

#[allow(clippy::too_many_arguments)]
fn sample_arc_points(
    p_start: [f64; 2],
    p_end: [f64; 2],
    radius: Option<f64>,
    center: Option<[f64; 2]>,
    mid: Option<[f64; 2]>,
    bulge: Option<f64>,
    ccw: Option<bool>,
    large_arc: bool,
    settings: &TessellationSettings,
) -> Result<(Vec<[f64; 2]>, f64), CadError> {
    let chord_vec = sub2(p_end, p_start);
    let chord = len2(chord_vec);

    let (cx, cy, r, a_start, sweep) = if let Some(m) = mid {
        if m.iter().any(|x| !x.is_finite()) {
            return Err(CadError::InvalidParameter("Arc mid point must be finite".into()));
        }
        let d = 2.0
            * (p_start[0] * (m[1] - p_end[1])
                + m[0] * (p_end[1] - p_start[1])
                + p_end[0] * (p_start[1] - m[1]));
        if d.abs() <= 1e-14 {
            return Ok((vec![p_end], 0.0));
        }
        let s2 = dot2(p_start, p_start);
        let m2 = dot2(m, m);
        let e2 = dot2(p_end, p_end);
        let ux = (s2 * (m[1] - p_end[1]) + m2 * (p_end[1] - p_start[1]) + e2 * (p_start[1] - m[1])) / d;
        let uy = (s2 * (p_end[0] - m[0]) + m2 * (p_start[0] - p_end[0]) + e2 * (m[0] - p_start[0])) / d;
        let rad = len2(sub2(p_start, [ux, uy]));
        let a0 = (p_start[1] - uy).atan2(p_start[0] - ux);
        let am = (m[1] - uy).atan2(m[0] - ux);
        let a1 = (p_end[1] - uy).atan2(p_end[0] - ux);
        let norm_ang = |a: f64| -> f64 { a.rem_euclid(2.0 * PI) };
        let dm_ccw = norm_ang(am - a0);
        let d1_ccw = norm_ang(a1 - a0);
        let sw = if dm_ccw < d1_ccw {
            d1_ccw
        } else {
            d1_ccw - 2.0 * PI
        };
        (ux, uy, rad, a0, sw)
    } else if let Some(c) = center {
        if c.iter().any(|x| !x.is_finite()) {
            return Err(CadError::InvalidParameter("Arc center must be finite".into()));
        }
        let r0 = len2(sub2(p_start, c));
        let r1 = len2(sub2(p_end, c));
        if r0 <= 1e-12 || (r0 - r1).abs() > (r0.max(r1) * 0.02).max(1e-5) {
            return Err(CadError::InvalidParameter(format!(
                "Arc center is not equidistant from start ({r0:.6}) and end ({r1:.6})"
            )));
        }
        let rad = 0.5 * (r0 + r1);
        let a0 = (p_start[1] - c[1]).atan2(p_start[0] - c[0]);
        let a1 = (p_end[1] - c[1]).atan2(p_end[0] - c[0]);
        let is_ccw = ccw.unwrap_or(true);
        let mut sw = if is_ccw {
            (a1 - a0).rem_euclid(2.0 * PI)
        } else {
            -((a0 - a1).rem_euclid(2.0 * PI))
        };
        if sw.abs() <= 1e-9 {
            sw = if is_ccw { 2.0 * PI } else { -2.0 * PI };
        }
        (c[0], c[1], rad, a0, sw)
    } else if let Some(b) = bulge {
        if !b.is_finite() {
            return Err(CadError::InvalidParameter("Arc bulge must be finite".into()));
        }
        if b.abs() <= 1e-12 || chord <= 1e-12 {
            return Ok((vec![p_end], 0.0));
        }
        let theta = 4.0 * b.atan();
        let rad = chord / (2.0 * (theta * 0.5).abs().sin());
        let mid_pt = mul2(add2(p_start, p_end), 0.5);
        let perp = [-chord_vec[1] / chord, chord_vec[0] / chord];
        let h = rad * (theta * 0.5).cos() * b.signum();
        let c = add2(mid_pt, mul2(perp, h));
        let a0 = (p_start[1] - c[1]).atan2(p_start[0] - c[0]);
        (c[0], c[1], rad, a0, theta)
    } else if let Some(rad_in) = radius {
        if !rad_in.is_finite() || rad_in <= 0.0 {
            return Err(CadError::InvalidParameter(format!(
                "Arc radius must be positive and finite, got {rad_in}"
            )));
        }
        if chord <= 1e-12 {
            return Err(CadError::InvalidParameter(
                "Radius-based arc requires distinct start and end points".into(),
            ));
        }
        if rad_in * 2.0 < chord - 1e-9 {
            return Err(CadError::InvalidParameter(format!(
                "Arc radius ({rad_in:.6}) is smaller than half the chord ({:.6})",
                0.5 * chord
            )));
        }
        let rad = rad_in.max(0.5 * chord);
        let h = (rad * rad - 0.25 * chord * chord).max(0.0).sqrt();
        let mid_pt = mul2(add2(p_start, p_end), 0.5);
        let perp = [-chord_vec[1] / chord, chord_vec[0] / chord];
        let is_ccw = ccw.unwrap_or(true);
        let sign = if is_ccw ^ large_arc { 1.0 } else { -1.0 };
        let c = add2(mid_pt, mul2(perp, sign * h));
        let a0 = (p_start[1] - c[1]).atan2(p_start[0] - c[0]);
        let a1 = (p_end[1] - c[1]).atan2(p_end[0] - c[0]);
        let sw = if is_ccw {
            (a1 - a0).rem_euclid(2.0 * PI)
        } else {
            -((a0 - a1).rem_euclid(2.0 * PI))
        };
        (c[0], c[1], rad, a0, sw)
    } else {
        return Err(CadError::InvalidParameter(
            "Arc segment requires one of 'mid', 'center', 'bulge', or 'radius'".into(),
        ));
    };

    let n_seg = settings
        .calculate_segments_arc(r, sweep.abs())
        .clamp(4, 96);
    let mut pts = Vec::with_capacity(n_seg);
    for k in 1..n_seg {
        let ang = a_start + sweep * (k as f64) / (n_seg as f64);
        pts.push([cx + r * ang.cos(), cy + r * ang.sin()]);
    }
    pts.push(p_end);
    Ok((pts, r))
}

/// Evaluates a list of `SketchSegment`s into a closed polygon point loop and per-edge metadata.
fn evaluate_segments_to_loop(
    segments: &[SketchSegment],
    settings: &TessellationSettings,
    label: &str,
) -> Result<(Vec<[f64; 2]>, Vec<LoopEdgeTag>), CadError> {
    if segments.is_empty() {
        return Err(CadError::InvalidParameter(format!(
            "{label} segments cannot be empty"
        )));
    }

    // Check standalone closed primitives (Circle / Slot / NacaAirfoil / closed Spline)
    if segments.len() == 1 {
        match &segments[0] {
            SketchSegment::Circle { center, radius } => {
                if center.iter().any(|x| !x.is_finite()) || !radius.is_finite() || *radius <= 1e-9 {
                    return Err(CadError::InvalidParameter(format!(
                        "{label}: Circle requires finite center and positive radius"
                    )));
                }
                let n = settings.calculate_segments(*radius).clamp(12, 128);
                let mut pts = Vec::with_capacity(n);
                let mut tags = Vec::with_capacity(n);
                for i in 0..n {
                    let ang = 2.0 * PI * (i as f64) / (n as f64);
                    pts.push([center[0] + radius * ang.cos(), center[1] + radius * ang.sin()]);
                    tags.push(LoopEdgeTag {
                        start_idx: i,
                        end_idx: (i + 1) % n,
                        is_arc: true,
                        arc_radius: Some(*radius),
                        is_smooth_curve: true,
                        group_id: 0,
                    });
                }
                return Ok((pts, tags));
            }
            SketchSegment::Slot { start, end, width } => {
                if start.iter().any(|x| !x.is_finite())
                    || end.iter().any(|x| !x.is_finite())
                    || !width.is_finite()
                    || *width <= 1e-9
                {
                    return Err(CadError::InvalidParameter(format!(
                        "{label}: Slot requires finite endpoints and positive width"
                    )));
                }
                let r = 0.5 * *width;
                let dir = sub2(*end, *start);
                let dlen = len2(dir);
                if dlen <= 1e-9 {
                    return evaluate_segments_to_loop(
                        &[SketchSegment::Circle {
                            center: *start,
                            radius: r,
                        }],
                        settings,
                        label,
                    );
                }
                let ux = [dir[0] / dlen, dir[1] / dlen];
                let base_ang = ux[1].atan2(ux[0]);
                let n_arc = settings.calculate_segments_arc(r, PI).clamp(6, 48);
                let mut pts = Vec::with_capacity(2 * (n_arc + 1));
                let mut tags = Vec::with_capacity(2 * (n_arc + 1));
                let mut group_id = 0usize;

                // Arc around `end` from -PI/2 to +PI/2 relative to `ux`
                let a0_end = base_ang - 0.5 * PI;
                let arc1_start = pts.len();
                for k in 0..=n_arc {
                    let ang = a0_end + PI * (k as f64) / (n_arc as f64);
                    pts.push([end[0] + r * ang.cos(), end[1] + r * ang.sin()]);
                }
                for i in arc1_start..(pts.len() - 1) {
                    tags.push(LoopEdgeTag {
                        start_idx: i,
                        end_idx: i + 1,
                        is_arc: true,
                        arc_radius: Some(r),
                        is_smooth_curve: true,
                        group_id,
                    });
                }
                group_id += 1;
                // Straight edge end_top -> start_top
                let top_start = pts.len() - 1;
                let a0_start = base_ang + 0.5 * PI;
                let arc2_start = pts.len();
                for k in 0..=n_arc {
                    let ang = a0_start + PI * (k as f64) / (n_arc as f64);
                    pts.push([start[0] + r * ang.cos(), start[1] + r * ang.sin()]);
                }
                tags.push(LoopEdgeTag {
                    start_idx: top_start,
                    end_idx: arc2_start,
                    is_arc: false,
                    arc_radius: None,
                    is_smooth_curve: false,
                    group_id,
                });
                group_id += 1;
                for i in arc2_start..(pts.len() - 1) {
                    tags.push(LoopEdgeTag {
                        start_idx: i,
                        end_idx: i + 1,
                        is_arc: true,
                        arc_radius: Some(r),
                        is_smooth_curve: true,
                        group_id,
                    });
                }
                group_id += 1;
                tags.push(LoopEdgeTag {
                    start_idx: pts.len() - 1,
                    end_idx: 0,
                    is_arc: false,
                    arc_radius: None,
                    is_smooth_curve: false,
                    group_id,
                });
                return Ok((pts, tags));
            }
            SketchSegment::NacaAirfoil {
                code,
                chord,
                origin,
                angle_deg,
                points,
                thickness_scale,
            } => {
                let pts = generate_naca_4digit_loop(
                    code,
                    *chord,
                    *origin,
                    *angle_deg,
                    *points,
                    *thickness_scale,
                )?;
                let m = pts.len();
                let tags = (0..m)
                    .map(|i| LoopEdgeTag {
                        start_idx: i,
                        end_idx: (i + 1) % m,
                        is_arc: false,
                        arc_radius: None,
                        is_smooth_curve: true,
                        group_id: 0,
                    })
                    .collect();
                return Ok((pts, tags));
            }
            SketchSegment::Spline { points, closed: true } => {
                if points.len() < 3 {
                    return Err(CadError::InvalidParameter(format!(
                        "{label}: closed Spline needs at least 3 control points"
                    )));
                }
                for pt in points {
                    if pt.iter().any(|x| !x.is_finite()) {
                        return Err(CadError::InvalidParameter(format!(
                            "{label}: Spline points must be finite"
                        )));
                    }
                }
                let n = points.len();
                let mut pts = Vec::new();
                for i in 0..n {
                    let p0 = points[(i + n - 1) % n];
                    let p1 = points[i];
                    let p2 = points[(i + 1) % n];
                    let p3 = points[(i + 2) % n];
                    let seg_len = len2(sub2(p2, p1));
                    let sub = ((seg_len / settings.chord_tolerance.max(1e-4)).sqrt().ceil() as usize)
                        .clamp(4, 24);
                    for s in 0..sub {
                        pts.push(eval_centripetal_catmull_rom(
                            p0,
                            p1,
                            p2,
                            p3,
                            (s as f64) / (sub as f64),
                        ));
                    }
                }
                let m = pts.len();
                let tags = (0..m)
                    .map(|i| LoopEdgeTag {
                        start_idx: i,
                        end_idx: (i + 1) % m,
                        is_arc: false,
                        arc_radius: None,
                        is_smooth_curve: true,
                        group_id: 0,
                    })
                    .collect();
                return Ok((pts, tags));
            }
            _ => {}
        }
    }

    // Sequential multi-segment path builder
    let mut pts: Vec<[f64; 2]> = Vec::new();
    let mut tags: Vec<LoopEdgeTag> = Vec::new();
    let mut cursor: Option<[f64; 2]> = None;
    let mut group_id = 0usize;

    for (seg_idx, seg) in segments.iter().enumerate() {
        match seg {
            SketchSegment::MoveTo { to } => {
                if to.iter().any(|x| !x.is_finite()) {
                    return Err(CadError::InvalidParameter(format!(
                        "{label} MoveTo[{seg_idx}] must be finite"
                    )));
                }
                if pts.is_empty() {
                    pts.push(*to);
                }
                cursor = Some(*to);
            }
            SketchSegment::Line { to } => {
                if to.iter().any(|x| !x.is_finite()) {
                    return Err(CadError::InvalidParameter(format!(
                        "{label} Line[{seg_idx}] must be finite"
                    )));
                }
                let start = cursor.ok_or_else(|| {
                    CadError::InvalidParameter(format!(
                        "{label} Line[{seg_idx}] needs an initial MoveTo start point"
                    ))
                })?;
                if dist_sq2(start, *to) > 1e-22 {
                    let s_idx = pts.len() - 1;
                    pts.push(*to);
                    let e_idx = pts.len() - 1;
                    tags.push(LoopEdgeTag {
                        start_idx: s_idx,
                        end_idx: e_idx,
                        is_arc: false,
                        arc_radius: None,
                        is_smooth_curve: false,
                        group_id,
                    });
                    group_id += 1;
                    cursor = Some(*to);
                }
            }
            SketchSegment::Arc {
                to,
                radius,
                center,
                mid,
                bulge,
                ccw,
                large_arc,
            } => {
                if to.iter().any(|x| !x.is_finite()) {
                    return Err(CadError::InvalidParameter(format!(
                        "{label} Arc[{seg_idx}] 'to' must be finite"
                    )));
                }
                let start = cursor.ok_or_else(|| {
                    CadError::InvalidParameter(format!(
                        "{label} Arc[{seg_idx}] needs an initial MoveTo start point"
                    ))
                })?;
                let (arc_pts, r_used) = sample_arc_points(
                    start,
                    *to,
                    *radius,
                    *center,
                    *mid,
                    *bulge,
                    *ccw,
                    *large_arc,
                    settings,
                )?;
                let mut prev_idx = pts.len() - 1;
                for pt in arc_pts {
                    if dist_sq2(pts[prev_idx], pt) > 1e-22 {
                        pts.push(pt);
                        let next_idx = pts.len() - 1;
                        tags.push(LoopEdgeTag {
                            start_idx: prev_idx,
                            end_idx: next_idx,
                            is_arc: r_used > 1e-12,
                            arc_radius: (r_used > 1e-12).then_some(r_used),
                            is_smooth_curve: r_used > 1e-12,
                            group_id,
                        });
                        prev_idx = next_idx;
                    }
                }
                group_id += 1;
                cursor = Some(*to);
            }
            SketchSegment::CubicBezier { ctrl1, ctrl2, to } => {
                if ctrl1.iter().chain(ctrl2.iter()).chain(to.iter()).any(|x| !x.is_finite()) {
                    return Err(CadError::InvalidParameter(format!(
                        "{label} CubicBezier[{seg_idx}] points must be finite"
                    )));
                }
                let start = cursor.ok_or_else(|| {
                    CadError::InvalidParameter(format!(
                        "{label} CubicBezier[{seg_idx}] needs an initial MoveTo start point"
                    ))
                })?;
                let est_len = len2(sub2(*ctrl1, start)) + len2(sub2(*ctrl2, *ctrl1)) + len2(sub2(*to, *ctrl2));
                let n_sub = ((est_len / settings.chord_tolerance.max(1e-4)).sqrt().ceil() as usize)
                    .clamp(8, 48);
                let mut prev_idx = pts.len() - 1;
                for k in 1..=n_sub {
                    let t = (k as f64) / (n_sub as f64);
                    let pt = eval_cubic_bezier(start, *ctrl1, *ctrl2, *to, t);
                    if dist_sq2(pts[prev_idx], pt) > 1e-22 {
                        pts.push(pt);
                        let next_idx = pts.len() - 1;
                        tags.push(LoopEdgeTag {
                            start_idx: prev_idx,
                            end_idx: next_idx,
                            is_arc: false,
                            arc_radius: None,
                            is_smooth_curve: true,
                            group_id,
                        });
                        prev_idx = next_idx;
                    }
                }
                group_id += 1;
                cursor = Some(*to);
            }
            SketchSegment::Spline { points, closed } => {
                if points.is_empty() || points.iter().any(|p| p.iter().any(|x| !x.is_finite())) {
                    return Err(CadError::InvalidParameter(format!(
                        "{label} Spline[{seg_idx}] requires non-empty finite points"
                    )));
                }
                if *closed {
                    return Err(CadError::InvalidParameter(format!(
                        "{label}: closed Spline must be the sole segment in a loop"
                    )));
                }
                let mut chain: Vec<[f64; 2]> = Vec::with_capacity(points.len() + 1);
                if let Some(c) = cursor {
                    chain.push(c);
                    for &p in points {
                        if dist_sq2(*chain.last().unwrap(), p) > 1e-22 {
                            chain.push(p);
                        }
                    }
                } else {
                    chain.extend_from_slice(points);
                    if let Some(&first) = chain.first() {
                        pts.push(first);
                    }
                }
                if chain.len() < 2 {
                    continue;
                }
                let n_c = chain.len();
                let mut prev_idx = pts.len() - 1;
                for i in 0..(n_c - 1) {
                    let p0 = if i == 0 {
                        sub2(mul2(chain[0], 2.0), chain[1])
                    } else {
                        chain[i - 1]
                    };
                    let p1 = chain[i];
                    let p2 = chain[i + 1];
                    let p3 = if i + 2 >= n_c {
                        sub2(mul2(chain[n_c - 1], 2.0), chain[n_c - 2])
                    } else {
                        chain[i + 2]
                    };
                    let seg_len = len2(sub2(p2, p1));
                    let sub = ((seg_len / settings.chord_tolerance.max(1e-4)).sqrt().ceil() as usize)
                        .clamp(4, 24);
                    for s in 1..=sub {
                        let pt = eval_centripetal_catmull_rom(
                            p0,
                            p1,
                            p2,
                            p3,
                            (s as f64) / (sub as f64),
                        );
                        if dist_sq2(pts[prev_idx], pt) > 1e-22 {
                            pts.push(pt);
                            let next_idx = pts.len() - 1;
                            tags.push(LoopEdgeTag {
                                start_idx: prev_idx,
                                end_idx: next_idx,
                                is_arc: false,
                                arc_radius: None,
                                is_smooth_curve: true,
                                group_id,
                            });
                            prev_idx = next_idx;
                        }
                    }
                }
                group_id += 1;
                cursor = chain.last().copied();
            }
            SketchSegment::Circle { .. }
            | SketchSegment::Slot { .. }
            | SketchSegment::NacaAirfoil { .. } => {
                return Err(CadError::InvalidParameter(format!(
                    "{label}: standalone primitive (Circle/Slot/NacaAirfoil) must be the only segment in a loop"
                )));
            }
        }
    }

    if pts.len() < 3 {
        return Err(CadError::InvalidParameter(format!(
            "{label} segments must produce at least 3 vertices"
        )));
    }

    // Close loop back to pts[0] if end point coincides or add closing straight segment
    if dist_sq2(*pts.last().unwrap(), pts[0]) <= 1e-18 {
        let last_idx = pts.len() - 1;
        pts.pop();
        if let Some(last_tag) = tags.last_mut() {
            if last_tag.end_idx == last_idx {
                last_tag.end_idx = 0;
            }
        }
    } else {
        tags.push(LoopEdgeTag {
            start_idx: pts.len() - 1,
            end_idx: 0,
            is_arc: false,
            arc_radius: None,
            is_smooth_curve: false,
            group_id,
        });
    }

    Ok((pts, tags))
}

/// Applies 2D circular corner fillets (global + optional per-vertex overrides) to a CCW outer polygon,
/// returning the refined polygon and per-edge metadata.
fn fillet_ccw_polygon(
    poly: &[[f64; 2]],
    global_radius: f64,
    vertex_fillets: &[VertexFillet],
    settings: &TessellationSettings,
) -> Result<(Vec<[f64; 2]>, Vec<LoopEdgeTag>), CadError> {
    let n = poly.len();
    let has_any_vertex_fillet = vertex_fillets.iter().any(|vf| vf.radius > 1e-12);
    if global_radius <= 1e-12 && !has_any_vertex_fillet {
        let tags = (0..n)
            .map(|i| LoopEdgeTag {
                start_idx: i,
                end_idx: (i + 1) % n,
                is_arc: false,
                arc_radius: None,
                is_smooth_curve: false,
                group_id: i,
            })
            .collect();
        return Ok((poly.to_vec(), tags));
    }

    let mut per_vertex_r = vec![global_radius; n];
    for vf in vertex_fillets {
        if !vf.radius.is_finite() || vf.radius < 0.0 {
            return Err(CadError::InvalidParameter(format!(
                "vertex_fillet radius at vertex {} must be finite and >= 0, got {}",
                vf.vertex_index, vf.radius
            )));
        }
        if vf.vertex_index >= n {
            return Err(CadError::InvalidParameter(format!(
                "vertex_fillet vertex_index {} out of range (polygon has {n} vertices)",
                vf.vertex_index
            )));
        }
        per_vertex_r[vf.vertex_index] = vf.radius;
    }

    struct CornerArc {
        t1: [f64; 2],
        t2: [f64; 2],
        radius: f64,
        arc_pts: Vec<[f64; 2]>,
    }

    let mut tangent_offsets = vec![0.0_f64; n];
    let mut corners: Vec<Option<CornerArc>> = Vec::with_capacity(n);
    for i in 0..n {
        let radius = per_vertex_r[i];
        if radius <= 1e-12 {
            corners.push(None);
            continue;
        }
        let p_prev = poly[(i + n - 1) % n];
        let p_curr = poly[i];
        let p_next = poly[(i + 1) % n];
        let e1 = sub2(p_prev, p_curr);
        let e2 = sub2(p_next, p_curr);
        let l1 = len2(e1);
        let l2 = len2(e2);
        let u1 = mul2(e1, 1.0 / l1);
        let u2 = mul2(e2, 1.0 / l2);

        let cos_theta = dot2(u1, u2).clamp(-1.0, 1.0);
        let theta = cos_theta.acos();
        if (PI - theta).abs() < 1e-5 {
            corners.push(None);
            continue;
        }
        if theta < 1e-5 {
            return Err(CadError::InvalidParameter(format!(
                "Cannot fillet degenerate zero-degree corner at vertex {i}"
            )));
        }

        let half_theta = 0.5 * theta;
        let t = radius / half_theta.tan();
        tangent_offsets[i] = t;

        let t1 = add2(p_curr, mul2(u1, t));
        let t2 = add2(p_curr, mul2(u2, t));
        let bisector = add2(u1, u2);
        let b_len = len2(bisector);
        if b_len <= 1e-12 {
            corners.push(None);
            continue;
        }
        let d = radius / half_theta.sin();
        let center = add2(p_curr, mul2(bisector, d / b_len));

        let r1 = sub2(t1, center);
        let r2 = sub2(t2, center);
        let a1 = r1[1].atan2(r1[0]);
        let sign = if cross2(r1, r2) >= 0.0 { 1.0 } else { -1.0 };
        let sweep = sign * (PI - theta);
        let n_seg = settings
            .calculate_segments_arc(radius, sweep.abs())
            .clamp(4, 32);

        let mut arc_pts = Vec::with_capacity(n_seg + 1);
        arc_pts.push(t1);
        for k in 1..n_seg {
            let ang = a1 + sweep * (k as f64) / (n_seg as f64);
            arc_pts.push([center[0] + radius * ang.cos(), center[1] + radius * ang.sin()]);
        }
        arc_pts.push(t2);

        corners.push(Some(CornerArc {
            t1,
            t2,
            radius,
            arc_pts,
        }));
    }

    // Verify adjacent fillet tangent offsets do not overlap on any shared edge
    for i in 0..n {
        let next = (i + 1) % n;
        let edge_len = len2(sub2(poly[next], poly[i]));
        if tangent_offsets[i] + tangent_offsets[next] > edge_len - 1e-9 {
            return Err(CadError::InvalidParameter(format!(
                "corner_fillet_radius requires tangent offsets ({:.6} + {:.6} m) exceeding edge {i} length ({edge_len:.6} m)",
                tangent_offsets[i], tangent_offsets[next]
            )));
        }
    }

    let mut out_pts: Vec<[f64; 2]> = Vec::new();
    let mut edge_tags: Vec<LoopEdgeTag> = Vec::new();
    let mut next_group_id = 0usize;

    let mut corner_start_end: Vec<(usize, usize)> = Vec::with_capacity(n);
    for i in 0..n {
        let g = next_group_id;
        next_group_id += 1;
        match &corners[i] {
            Some(c) => {
                let start_idx = out_pts.len();
                for pt in &c.arc_pts {
                    out_pts.push(*pt);
                }
                let end_idx = out_pts.len() - 1;
                for v in start_idx..end_idx {
                    edge_tags.push(LoopEdgeTag {
                        start_idx: v,
                        end_idx: v + 1,
                        is_arc: true,
                        arc_radius: Some(c.radius),
                        is_smooth_curve: true,
                        group_id: g,
                    });
                }
                corner_start_end.push((start_idx, end_idx));
                let _ = (c.t1, c.t2);
            }
            None => {
                let idx = out_pts.len();
                out_pts.push(poly[i]);
                corner_start_end.push((idx, idx));
            }
        }
    }

    for i in 0..n {
        let next = (i + 1) % n;
        let from_idx = corner_start_end[i].1;
        let to_idx = corner_start_end[next].0;
        if dist_sq2(out_pts[from_idx], out_pts[to_idx]) > 1e-22 {
            let g = next_group_id;
            next_group_id += 1;
            edge_tags.push(LoopEdgeTag {
                start_idx: from_idx,
                end_idx: to_idx,
                is_arc: false,
                arc_radius: None,
                is_smooth_curve: false,
                group_id: g,
            });
        }
    }

    let m = out_pts.len();
    let mut ordered_tags: Vec<LoopEdgeTag> = Vec::with_capacity(m);
    for v in 0..m {
        let v_next = (v + 1) % m;
        if let Some(tag) = edge_tags
            .iter()
            .find(|t| t.start_idx == v && t.end_idx == v_next)
            .copied()
        {
            ordered_tags.push(tag);
        } else {
            let g = next_group_id;
            next_group_id += 1;
            ordered_tags.push(LoopEdgeTag {
                start_idx: v,
                end_idx: v_next,
                is_arc: false,
                arc_radius: None,
                is_smooth_curve: false,
                group_id: g,
            });
        }
    }

    Ok((out_pts, ordered_tags))
}

/// Offsets a 2D closed polygon along its outward edge normals by `offset` (positive expands a CCW loop,
/// negative shrinks a CCW loop), preserving 1:1 vertex correspondence for clean quad extrusion stitching.
pub(crate) fn offset_polygon_2d_miter(poly: &[[f64; 2]], offset: f64) -> Result<Vec<[f64; 2]>, CadError> {
    if offset.abs() <= 1e-12 {
        return Ok(poly.to_vec());
    }
    let n = poly.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let p_prev = poly[(i + n - 1) % n];
        let p_curr = poly[i];
        let p_next = poly[(i + 1) % n];

        let e0 = sub2(p_curr, p_prev);
        let e1 = sub2(p_next, p_curr);
        let l0 = len2(e0).max(1e-12);
        let l1 = len2(e1).max(1e-12);
        let n0 = [e0[1] / l0, -e0[0] / l0];
        let n1 = [e1[1] / l1, -e1[0] / l1];

        let sum = add2(n0, n1);
        let denom = 1.0 + dot2(n0, n1);
        let miter = if denom > 0.15 {
            mul2(sum, offset / denom)
        } else {
            // Acute corner miter limit
            let avg = if len2(sum) > 1e-12 {
                mul2(sum, 1.0 / len2(sum))
            } else {
                n0
            };
            mul2(avg, offset * 2.5)
        };
        out.push(add2(p_curr, miter));
    }
    Ok(out)
}

/// Bridges a CW hole polygon into a CCW outer loop using Eberly's mutually-visible vertex algorithm.
fn bridge_hole_into_outer(
    outer_loop: &mut Vec<usize>,
    hole_loop: &[usize],
    pts: &[[f64; 2]],
) -> Result<(), CadError> {
    // 1. Find hole vertex M with maximum u (tie-break: max v)
    let mut m_pos = 0usize;
    for (idx, &v_idx) in hole_loop.iter().enumerate() {
        let p = pts[v_idx];
        let best = pts[hole_loop[m_pos]];
        if p[0] > best[0] + 1e-12 || ((p[0] - best[0]).abs() <= 1e-12 && p[1] > best[1]) {
            m_pos = idx;
        }
    }
    let m_idx = hole_loop[m_pos];
    let m = pts[m_idx];

    // 2. Raycast +u from M to find closest intersection with an outer loop edge (A, B)
    let n_out = outer_loop.len();
    let mut best_u = f64::INFINITY;
    let mut best_edge_i: Option<usize> = None;
    let mut best_s = 0.0_f64;

    for i in 0..n_out {
        let a_idx = outer_loop[i];
        let b_idx = outer_loop[(i + 1) % n_out];
        let a = pts[a_idx];
        let b = pts[b_idx];

        let dy = b[1] - a[1];
        if (a[1] <= m[1] && b[1] > m[1]) || (b[1] <= m[1] && a[1] > m[1]) {
            let s = (m[1] - a[1]) / dy;
            let u_hit = a[0] + s * (b[0] - a[0]);
            if u_hit >= m[0] - 1e-12 && u_hit < best_u {
                best_u = u_hit;
                best_edge_i = Some(i);
                best_s = s;
            }
        } else if dy.abs() <= 1e-13 && (a[1] - m[1]).abs() <= 1e-12 && a[0].max(b[0]) >= m[0] - 1e-12
        {
            let u_hit = a[0].min(b[0]).max(m[0]);
            if u_hit < best_u {
                best_u = u_hit;
                best_edge_i = Some(i);
                best_s = if a[0] <= b[0] { 0.0 } else { 1.0 };
            }
        }
    }

    let edge_i = best_edge_i.ok_or_else(|| {
        CadError::EvaluationError("Failed to find horizontal ray intersection for hole bridging".into())
    })?;
    let a_pos = edge_i;
    let b_pos = (edge_i + 1) % n_out;
    let a_idx = outer_loop[a_pos];
    let b_idx = outer_loop[b_pos];
    let a = pts[a_idx];
    let b = pts[b_idx];
    let hit_pt = [best_u, m[1]];

    // 3. Pick endpoint P of edge (A, B) with larger u (or exact vertex if hit is on endpoint)
    let mut vis_pos = if best_s <= 1e-9 {
        a_pos
    } else if best_s >= 1.0 - 1e-9 {
        b_pos
    } else if a[0] >= b[0] {
        a_pos
    } else {
        b_pos
    };
    let mut vis_idx = outer_loop[vis_pos];
    let mut p = pts[vis_idx];

    // 4. Check if any other vertex R in outer_loop lies inside triangle (M, hit_pt, P)
    let tri_area = orient2(m, hit_pt, p);
    if tri_area.abs() > 1e-15 {
        let mut best_cos = -2.0_f64;
        let mut best_dist_sq = f64::INFINITY;
        for (pos, &r_idx) in outer_loop.iter().enumerate() {
            if r_idx == vis_idx || r_idx == m_idx {
                continue;
            }
            let r = pts[r_idx];
            if dist_sq2(r, p) <= 1e-22 || dist_sq2(r, m) <= 1e-22 {
                continue;
            }
            if point_in_or_on_triangle(r, m, hit_pt, p) {
                let d = sub2(r, m);
                let l2 = dot2(d, d);
                if l2 <= 1e-22 {
                    continue;
                }
                let cos_ang = d[0] / l2.sqrt();
                if cos_ang > best_cos + 1e-12
                    || ((cos_ang - best_cos).abs() <= 1e-12 && l2 < best_dist_sq)
                {
                    best_cos = cos_ang;
                    best_dist_sq = l2;
                    vis_pos = pos;
                    vis_idx = r_idx;
                    p = r;
                }
            }
        }
    }
    let _ = p;

    // 5. Splice hole loop into outer_loop at vis_pos:
    // outer[0..=vis_pos] + hole[m_pos..] + hole[..=m_pos] + outer[vis_pos..]
    let h_len = hole_loop.len();
    let mut merged = Vec::with_capacity(n_out + h_len + 2);
    merged.extend_from_slice(&outer_loop[..=vis_pos]);
    for step in 0..=h_len {
        merged.push(hole_loop[(m_pos + step) % h_len]);
    }
    merged.extend_from_slice(&outer_loop[vis_pos..]);
    *outer_loop = merged;

    Ok(())
}

fn point_in_or_on_triangle(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let area2 = orient2(a, b, c);
    let sign = if area2 >= 0.0 { 1.0 } else { -1.0 };
    let o1 = orient2(a, b, p) * sign;
    let o2 = orient2(b, c, p) * sign;
    let o3 = orient2(c, a, p) * sign;
    let scale = area2.abs().max(1e-12);
    let eps = -1e-11 * scale.sqrt();
    o1 >= eps && o2 >= eps && o3 >= eps
}

fn min_angle_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    let ab = sub2(b, a);
    let bc = sub2(c, b);
    let ca = sub2(a, c);
    let lab = len2(ab);
    let lbc = len2(bc);
    let lca = len2(ca);
    if lab <= 1e-14 || lbc <= 1e-14 || lca <= 1e-14 {
        return 0.0;
    }
    let cos_a = (dot2(ab, mul2(ca, -1.0)) / (lab * lca)).clamp(-1.0, 1.0);
    let cos_b = (dot2(mul2(ab, -1.0), bc) / (lab * lbc)).clamp(-1.0, 1.0);
    let cos_c = (dot2(mul2(bc, -1.0), ca) / (lbc * lca)).clamp(-1.0, 1.0);
    cos_a.acos().min(cos_b.acos()).min(cos_c.acos())
}

/// Triangulates a CCW outer polygon with zero or more CW holes into triangles referencing `pts`.
pub(crate) fn triangulate_polygon_with_holes(
    pts: &[[f64; 2]],
    outer_count: usize,
    hole_ranges: &[(usize, usize)],
) -> Result<Vec<[usize; 3]>, CadError> {
    let mut active_loop: Vec<usize> = (0..outer_count).collect();

    if !hole_ranges.is_empty() {
        let mut sorted_holes: Vec<(f64, Vec<usize>)> = hole_ranges
            .iter()
            .map(|&(start, len)| {
                let indices: Vec<usize> = (start..start + len).collect();
                let max_u = indices
                    .iter()
                    .map(|&idx| pts[idx][0])
                    .fold(f64::NEG_INFINITY, f64::max);
                (max_u, indices)
            })
            .collect();
        sorted_holes.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));

        for (_, hole_indices) in sorted_holes {
            bridge_hole_into_outer(&mut active_loop, &hole_indices, pts)?;
        }
    }

    let mut tris = Vec::with_capacity(active_loop.len().saturating_sub(2));
    let mut guard = active_loop.len() * active_loop.len() + 16;

    while active_loop.len() > 3 && guard > 0 {
        guard -= 1;
        let len = active_loop.len();
        let mut best_ear: Option<(usize, f64)> = None;

        for i in 0..len {
            let p_idx = active_loop[(i + len - 1) % len];
            let c_idx = active_loop[i];
            let n_idx = active_loop[(i + 1) % len];

            if p_idx == c_idx || c_idx == n_idx || p_idx == n_idx {
                continue;
            }

            let p = pts[p_idx];
            let c = pts[c_idx];
            let n = pts[n_idx];

            let area2 = orient2(p, c, n);
            if area2 <= 1e-16 {
                continue;
            }

            let mut blocked = false;
            for (k, &q_idx) in active_loop.iter().enumerate() {
                if q_idx == p_idx || q_idx == c_idx || q_idx == n_idx {
                    continue;
                }
                let q = pts[q_idx];
                if dist_sq2(q, p) <= 1e-22 || dist_sq2(q, c) <= 1e-22 || dist_sq2(q, n) <= 1e-22 {
                    continue;
                }
                if point_in_or_on_triangle(q, p, c, n) {
                    blocked = true;
                    break;
                }
                let _ = k;
            }
            if blocked {
                continue;
            }

            // Ensure diagonal (p, n) does not properly cross any loop edge
            let mut diag_crosses = false;
            for e in 0..len {
                let e0 = active_loop[e];
                let e1 = active_loop[(e + 1) % len];
                if e0 == p_idx || e0 == n_idx || e1 == p_idx || e1 == n_idx {
                    continue;
                }
                if segments_properly_cross(p, n, pts[e0], pts[e1]) {
                    diag_crosses = true;
                    break;
                }
            }
            if diag_crosses {
                continue;
            }

            let quality = min_angle_2d(p, c, n);
            if best_ear.is_none_or(|(_, best_q)| quality > best_q) {
                best_ear = Some((i, quality));
            }
        }

        if let Some((ear_pos, _)) = best_ear {
            let p_idx = active_loop[(ear_pos + len - 1) % len];
            let c_idx = active_loop[ear_pos];
            let n_idx = active_loop[(ear_pos + 1) % len];
            tris.push([p_idx, c_idx, n_idx]);
            active_loop.remove(ear_pos);
        } else {
            // Fallback: strip a zero-area collinear vertex (e.g. from bridge coincidence)
            let mut stripped = false;
            for i in 0..len {
                let p_idx = active_loop[(i + len - 1) % len];
                let c_idx = active_loop[i];
                let n_idx = active_loop[(i + 1) % len];
                if p_idx == n_idx || orient2(pts[p_idx], pts[c_idx], pts[n_idx]).abs() <= 1e-14 {
                    active_loop.remove(i);
                    stripped = true;
                    break;
                }
            }
            if !stripped {
                return Err(CadError::EvaluationError(
                    "2D sketch ear-clipping triangulation failed to find a valid ear".into(),
                ));
            }
        }
    }

    if active_loop.len() == 3 {
        let a = active_loop[0];
        let b = active_loop[1];
        let c = active_loop[2];
        if a != b && b != c && a != c && orient2(pts[a], pts[b], pts[c]) > 1e-16 {
            tris.push([a, b, c]);
        }
    }

    if tris.is_empty() {
        return Err(CadError::EvaluationError(
            "2D sketch triangulation produced no valid triangles".into(),
        ));
    }

    Ok(tris)
}

/// Evaluates either a polygon `profile` or rich `segments` into a validated CCW 2D loop and edge tags.
pub(crate) fn evaluate_ccw_sketch_loop(
    profile: &[[f64; 2]],
    segments: &[SketchSegment],
    corner_fillet_radius: f64,
    vertex_fillets: &[VertexFillet],
    settings: &TessellationSettings,
    label: &str,
) -> Result<(Vec<[f64; 2]>, Vec<LoopEdgeTag>), CadError> {
    if !segments.is_empty() {
        let (mut pts, mut tags) = evaluate_segments_to_loop(segments, settings, label)?;
        if signed_area_2d(&pts) < 0.0 {
            let m = pts.len();
            pts.reverse();
            for tag in &mut tags {
                let s = m - 1 - tag.end_idx;
                let e = m - 1 - tag.start_idx;
                tag.start_idx = s;
                tag.end_idx = e;
            }
            tags.reverse();
        }
        let cleaned = clean_and_validate_polygon(&pts, label)?;
        // If clean_and_validate_polygon removed near-duplicate vertices, rebuild uniform tags if length changed
        if cleaned.len() != pts.len() {
            let m = cleaned.len();
            let simple_tags = (0..m)
                .map(|i| LoopEdgeTag {
                    start_idx: i,
                    end_idx: (i + 1) % m,
                    is_arc: false,
                    arc_radius: None,
                    is_smooth_curve: true,
                    group_id: 0,
                })
                .collect();
            return Ok((cleaned, simple_tags));
        }
        return Ok((pts, tags));
    }

    let mut outer = clean_and_validate_polygon(profile, label)?;
    if signed_area_2d(&outer) < 0.0 {
        outer.reverse();
    }
    let (filleted, tags) =
        fillet_ccw_polygon(&outer, corner_fillet_radius, vertex_fillets, settings)?;
    if corner_fillet_radius > 1e-12 || vertex_fillets.iter().any(|vf| vf.radius > 1e-12) {
        let _ = clean_and_validate_polygon(&filleted, &format!("Filleted {label}"))?;
    }
    Ok((filleted, tags))
}

/// Evaluates either a polygon `hole` or `hole_segments` into a validated CW 2D hole loop.
pub(crate) fn evaluate_cw_hole_loop(
    hole: &[[f64; 2]],
    segments: &[SketchSegment],
    settings: &TessellationSettings,
    label: &str,
) -> Result<(Vec<[f64; 2]>, Vec<LoopEdgeTag>), CadError> {
    let (mut pts, mut tags) = if !segments.is_empty() {
        evaluate_segments_to_loop(segments, settings, label)?
    } else {
        let poly = clean_and_validate_polygon(hole, label)?;
        let m = poly.len();
        let simple_tags = (0..m)
            .map(|i| LoopEdgeTag {
                start_idx: i,
                end_idx: (i + 1) % m,
                is_arc: false,
                arc_radius: None,
                is_smooth_curve: false,
                group_id: i,
            })
            .collect();
        (poly, simple_tags)
    };
    if signed_area_2d(&pts) > 0.0 {
        let m = pts.len();
        pts.reverse();
        for tag in &mut tags {
            let s = m - 1 - tag.end_idx;
            let e = m - 1 - tag.start_idx;
            tag.start_idx = s;
            tag.end_idx = e;
        }
        tags.reverse();
    }
    let cleaned = clean_and_validate_polygon(&pts, label)?;
    if cleaned.len() != pts.len() {
        let m = cleaned.len();
        let simple_tags = (0..m)
            .map(|i| LoopEdgeTag {
                start_idx: i,
                end_idx: (i + 1) % m,
                is_arc: false,
                arc_radius: None,
                is_smooth_curve: !segments.is_empty(),
                group_id: 0,
            })
            .collect();
        return Ok((cleaned, simple_tags));
    }
    Ok((pts, tags))
}

/// Advanced parameters for `create_extrude_sketch_resolved` (`CAD-01`, `CAD-02`, `CAD-03`).
#[derive(Debug, Clone)]
pub struct ExtrudeSketchParams<'a> {
    pub profile: &'a [[f64; 2]],
    pub segments: &'a [SketchSegment],
    pub holes: &'a [Vec<[f64; 2]>],
    pub hole_segments: &'a [Vec<SketchSegment>],
    pub depth: f64,
    pub resolved_plane: ResolvedSketchPlane,
    pub corner_fillet_radius: f64,
    pub vertex_fillets: &'a [VertexFillet],
    pub centered: bool,
    pub draft_angle_deg: f64,
    pub twist_deg: f64,
}

/// Generates a watertight, outward-oriented 3D solid `TriangleMesh` by extruding a 2D closed profile
/// (with optional inner holes and 2D circular corner fillets) using default tessellation settings.
pub fn create_extrude_sketch(
    profile: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
    depth: f64,
    plane: SketchPlane,
    corner_fillet_radius: f64,
    centered: bool,
) -> Result<TriangleMesh, CadError> {
    create_extrude_sketch_with_settings(
        profile,
        holes,
        depth,
        plane,
        corner_fillet_radius,
        centered,
        &TessellationSettings::default(),
    )
}

/// Generates a watertight, outward-oriented 3D solid `TriangleMesh` by extruding a 2D closed profile
/// with adaptive tessellation settings.
pub fn create_extrude_sketch_with_settings(
    profile: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
    depth: f64,
    plane: SketchPlane,
    corner_fillet_radius: f64,
    centered: bool,
    settings: &TessellationSettings,
) -> Result<TriangleMesh, CadError> {
    let resolved_plane = plane.resolve(None, None)?;
    create_extrude_sketch_resolved(
        &ExtrudeSketchParams {
            profile,
            segments: &[],
            holes,
            hole_segments: &[],
            depth,
            resolved_plane,
            corner_fillet_radius,
            vertex_fillets: &[],
            centered,
            draft_angle_deg: 0.0,
            twist_deg: 0.0,
        },
        settings,
    )
}

/// Evaluates an `ExtrudeSketchParams` specification into a watertight 3D `TriangleMesh`
/// supporting rich 2D curve segments, per-vertex fillets, arbitrary 3D resolved planes,
/// draft angle, and axial twist.
pub fn create_extrude_sketch_resolved(
    params: &ExtrudeSketchParams<'_>,
    settings: &TessellationSettings,
) -> Result<TriangleMesh, CadError> {
    let depth = params.depth;
    let corner_fillet_radius = params.corner_fillet_radius;
    let plane = params.resolved_plane;

    if !depth.is_finite() || depth <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "Extrusion depth must be finite and positive (> 0), got: {depth}"
        )));
    }
    if !corner_fillet_radius.is_finite() || corner_fillet_radius < 0.0 {
        return Err(CadError::InvalidParameter(format!(
            "corner_fillet_radius must be finite and >= 0, got: {corner_fillet_radius}"
        )));
    }
    if !params.draft_angle_deg.is_finite() || params.draft_angle_deg.abs() >= 85.0 {
        return Err(CadError::InvalidParameter(format!(
            "draft_angle_deg must be finite and in (-85, 85) deg, got: {}",
            params.draft_angle_deg
        )));
    }
    if !params.twist_deg.is_finite() || params.twist_deg.abs() > 720.0 {
        return Err(CadError::InvalidParameter(format!(
            "twist_deg must be finite and in [-720, 720] deg, got: {}",
            params.twist_deg
        )));
    }

    let (filleted_outer, outer_tags) = evaluate_ccw_sketch_loop(
        params.profile,
        params.segments,
        corner_fillet_radius,
        params.vertex_fillets,
        settings,
        "Outer profile",
    )?;

    let mut clean_holes: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut hole_tag_lists: Vec<Vec<LoopEdgeTag>> = Vec::new();
    for (idx, h) in params.holes.iter().enumerate() {
        let (ch, h_tags) = evaluate_cw_hole_loop(h, &[], settings, &format!("Hole {idx}"))?;
        clean_holes.push(ch);
        hole_tag_lists.push(h_tags);
    }
    for (idx, hs) in params.hole_segments.iter().enumerate() {
        let h_idx = params.holes.len() + idx;
        let (ch, h_tags) = evaluate_cw_hole_loop(&[], hs, settings, &format!("Hole {h_idx}"))?;
        clean_holes.push(ch);
        hole_tag_lists.push(h_tags);
    }

    validate_holes_against_outer(&filleted_outer, &clean_holes)?;

    // Build unified bottom 2D point table (outer first, then each hole)
    let mut bot_pts_2d = Vec::new();
    let outer_count = filleted_outer.len();
    bot_pts_2d.extend_from_slice(&filleted_outer);

    let mut hole_ranges = Vec::with_capacity(clean_holes.len());
    for h in &clean_holes {
        let start = bot_pts_2d.len();
        bot_pts_2d.extend_from_slice(h);
        hole_ranges.push((start, h.len()));
    }

    let bot_cap_tris = triangulate_polygon_with_holes(&bot_pts_2d, outer_count, &hole_ranges)?;

    // Compute draft-offset top profile if draft_angle_deg != 0
    let has_draft = params.draft_angle_deg.abs() > 1e-9;
    let has_twist = params.twist_deg.abs() > 1e-9;

    // Positive draft tapers inward toward cap_top: offset = -depth * tan(draft_angle)
    let draft_offset_total = if has_draft {
        -depth * params.draft_angle_deg.to_radians().tan()
    } else {
        0.0
    };

    let (top_pts_2d_base, top_cap_tris) = if has_draft {
        let top_outer = offset_polygon_2d_miter(&filleted_outer, draft_offset_total)?;
        let _ = clean_and_validate_polygon(&top_outer, "Drafted top outer profile")?;
        let mut top_holes = Vec::with_capacity(clean_holes.len());
        for (idx, h) in clean_holes.iter().enumerate() {
            // For CW hole loop, outward edge normal points INTO the hole;
            // positive offset_polygon_2d_miter shifts into the hole (making hole wider),
            // negative shrinks hole. Wait: positive draft on a boss narrows outer wall AND widens hole!
            // Since h is CW, outward edge normal (dy, -dx) points INTO the solid (away from hole center).
            // So shifting by -draft_offset_total (positive when draft > 0) shifts hole wall outward from hole -> wait:
            // Actually in CW loop, (e[1], -e[0]) points LEFT of e = INTO the hole interior!
            // Let's check: for square (0,0)->(0,1)->(1,1)->(1,0) (CW): e0=(0,1), (e[1],-e[0])=(1,0) points RIGHT (into hole!).
            // So positive offset shrinks the hole, negative offset (draft_offset_total < 0) widens the hole!
            // Wait: a drafted boss/pocket with draft > 0 widens hole toward top => negative offset => +draft_offset_total!
            let th = offset_polygon_2d_miter(h, draft_offset_total)?;
            let _ = clean_and_validate_polygon(&th, &format!("Drafted top hole {idx}"))?;
            top_holes.push(th);
        }
        validate_holes_against_outer(&top_outer, &top_holes)?;
        let mut t_pts = Vec::with_capacity(bot_pts_2d.len());
        t_pts.extend_from_slice(&top_outer);
        for th in &top_holes {
            t_pts.extend_from_slice(th);
        }
        let t_tris = triangulate_polygon_with_holes(&t_pts, outer_count, &hole_ranges)?;
        (t_pts, t_tris)
    } else {
        (bot_pts_2d.clone(), bot_cap_tris.clone())
    };

    // Twist center in (u, v) is area/vertex centroid of outer profile
    let twist_center = {
        let mut su = 0.0;
        let mut sv = 0.0;
        for p in &filleted_outer {
            su += p[0];
            sv += p[1];
        }
        let inv = 1.0 / (filleted_outer.len() as f64);
        [su * inv, sv * inv]
    };
    let twist_rad = params.twist_deg.to_radians();

    let eval_slice_pt = |idx: usize, frac: f64| -> [f64; 2] {
        let p0 = bot_pts_2d[idx];
        let p1 = top_pts_2d_base[idx];
        let p = [p0[0] + (p1[0] - p0[0]) * frac, p0[1] + (p1[1] - p0[1]) * frac];
        if has_twist {
            let ang = twist_rad * frac;
            let (s, c) = ang.sin_cos();
            let d = sub2(p, twist_center);
            add2(twist_center, rot2(d, c, s))
        } else {
            p
        }
    };

    let (w_bot, w_top) = if params.centered {
        (-0.5 * depth, 0.5 * depth)
    } else {
        (0.0, depth)
    };
    let flip_winding = plane.is_left_handed();

    let mut min_edge_len = f64::INFINITY;
    for tag in &outer_tags {
        let l = len2(sub2(bot_pts_2d[tag.end_idx], bot_pts_2d[tag.start_idx]));
        if l > 1e-12 && l < min_edge_len {
            min_edge_len = l;
        }
    }
    for &(start, h_len) in &hole_ranges {
        for k in 0..h_len {
            let l = len2(sub2(
                bot_pts_2d[start + (k + 1) % h_len],
                bot_pts_2d[start + k],
            ));
            if l > 1e-12 && l < min_edge_len {
                min_edge_len = l;
            }
        }
    }
    let mut w_steps = if min_edge_len.is_finite() {
        ((depth / (min_edge_len * 4.0)).ceil() as usize).clamp(1, 16)
    } else {
        1
    };
    if has_twist {
        let twist_steps = ((params.twist_deg.abs() / 5.0).ceil() as usize).clamp(4, 72);
        w_steps = w_steps.max(twist_steps);
    }

    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let mut face_ids = Vec::new();
    let mut faces = Vec::new();

    // 1. Top Cap (fid = 1)
    let top_normal = plane.map_dir(0.0, 0.0, 1.0);
    let top_base = vertices.len() as u32;
    for idx in 0..bot_pts_2d.len() {
        let p = eval_slice_pt(idx, 1.0);
        vertices.push(Vertex::new(plane.map_point(p[0], p[1], w_top), top_normal));
    }
    for &[i0, i1, i2] in &top_cap_tris {
        let tri = if flip_winding {
            [top_base + i0 as u32, top_base + i2 as u32, top_base + i1 as u32]
        } else {
            [top_base + i0 as u32, top_base + i1 as u32, top_base + i2 as u32]
        };
        indices.push(tri);
        face_ids.push(1);
    }
    faces.push(FaceInfo::new_descriptor(
        1,
        "cap_top",
        plane.cap_aliases(true),
        FaceKind::Plane,
        top_normal,
        None,
    ));

    // 2. Bottom Cap (fid = 2)
    let bot_normal = plane.map_dir(0.0, 0.0, -1.0);
    let bot_base = vertices.len() as u32;
    for &p in &bot_pts_2d {
        vertices.push(Vertex::new(plane.map_point(p[0], p[1], w_bot), bot_normal));
    }
    for &[i0, i1, i2] in &bot_cap_tris {
        let tri = if flip_winding {
            [bot_base + i0 as u32, bot_base + i1 as u32, bot_base + i2 as u32]
        } else {
            [bot_base + i0 as u32, bot_base + i2 as u32, bot_base + i1 as u32]
        };
        indices.push(tri);
        face_ids.push(2);
    }
    faces.push(FaceInfo::new_descriptor(
        2,
        "cap_bottom",
        plane.cap_aliases(false),
        FaceKind::Plane,
        bot_normal,
        None,
    ));

    let mut next_fid = 3u32;

    // Precompute smooth vertex normals in 2D for curved groups if applicable
    let compute_smooth_2d_normal = |tags: &[LoopEdgeTag], tag_pos: usize, use_end: bool| -> Option<[f64; 2]> {
        let curr = tags[tag_pos];
        if !curr.is_smooth_curve {
            return None;
        }
        let m = tags.len();
        let adj_pos = if use_end {
            (tag_pos + 1) % m
        } else {
            (tag_pos + m - 1) % m
        };
        let adj = tags[adj_pos];
        if !adj.is_smooth_curve || adj.group_id != curr.group_id {
            return None;
        }
        let edge_n = |t: &LoopEdgeTag| -> [f64; 2] {
            let pa = bot_pts_2d[t.start_idx];
            let pb = bot_pts_2d[t.end_idx];
            let e = sub2(pb, pa);
            let el = len2(e).max(1e-12);
            [e[1] / el, -e[0] / el]
        };
        let n_curr = edge_n(&curr);
        let n_adj = edge_n(&adj);
        if dot2(n_curr, n_adj) < 0.707 {
            return None;
        }
        let sum = add2(n_curr, n_adj);
        let l = len2(sum);
        if l > 1e-12 {
            Some(mul2(sum, 1.0 / l))
        } else {
            None
        }
    };

    // Helper closure to emit a single extruded wall segment from vertex index `a_idx -> b_idx` across `w_steps`
    let mut emit_wall_segment =
        |a_idx: usize, b_idx: usize, smooth_na: Option<[f64; 2]>, smooth_nb: Option<[f64; 2]>, fid: u32| {
            let base = vertices.len() as u32;
            for step in 0..=w_steps {
                let frac = (step as f64) / (w_steps as f64);
                let w = w_bot + (w_top - w_bot) * frac;
                let pa = eval_slice_pt(a_idx, frac);
                let pb = eval_slice_pt(b_idx, frac);
                let p3a = plane.map_point(pa[0], pa[1], w);
                let p3b = plane.map_point(pb[0], pb[1], w);

                let (n3a, n3b) = if !has_draft && !has_twist {
                    let edge = sub2(pb, pa);
                    let elen = len2(edge).max(1e-12);
                    let flat_n = [edge[1] / elen, -edge[0] / elen];
                    let na = smooth_na.unwrap_or(flat_n);
                    let nb = smooth_nb.unwrap_or(flat_n);
                    (
                        plane.map_dir(na[0], na[1], 0.0),
                        plane.map_dir(nb[0], nb[1], 0.0),
                    )
                } else {
                    // Approximate surface normal via finite difference along w and edge
                    let df = 1e-3_f64;
                    let f_next = (frac + df).min(1.0);
                    let f_prev = (frac - df).max(0.0);
                    let dw = (f_next - f_prev) * depth;
                    let pa_n = eval_slice_pt(a_idx, f_next);
                    let pa_p = eval_slice_pt(a_idx, f_prev);
                    let pb_n = eval_slice_pt(b_idx, f_next);
                    let pb_p = eval_slice_pt(b_idx, f_prev);
                    let tan_w_a = plane.map_dir(pa_n[0] - pa_p[0], pa_n[1] - pa_p[1], dw);
                    let tan_w_b = plane.map_dir(pb_n[0] - pb_p[0], pb_n[1] - pb_p[1], dw);
                    let tan_e = sub3(p3b, p3a);
                    let raw_na = if flip_winding {
                        cross3(tan_w_a, tan_e)
                    } else {
                        cross3(tan_e, tan_w_a)
                    };
                    let raw_nb = if flip_winding {
                        cross3(tan_w_b, tan_e)
                    } else {
                        cross3(tan_e, tan_w_b)
                    };
                    let norm_or = |v: [f64; 3]| -> [f64; 3] {
                        let l = len3(v);
                        if l > 1e-12 {
                            mul3(v, 1.0 / l)
                        } else {
                            plane.map_dir(1.0, 0.0, 0.0)
                        }
                    };
                    (norm_or(raw_na), norm_or(raw_nb))
                };

                vertices.push(Vertex::new(p3a, n3a));
                vertices.push(Vertex::new(p3b, n3b));
            }

            for step in 0..w_steps {
                let row0 = base + (step as u32) * 2;
                let row1 = row0 + 2;
                let p0 = row0;
                let p1 = row0 + 1;
                let p2 = row1 + 1;
                let p3 = row1;

                let (t1, t2) = if flip_winding {
                    ([p0, p2, p1], [p0, p3, p2])
                } else {
                    ([p0, p1, p2], [p0, p2, p3])
                };
                indices.push(t1);
                indices.push(t2);
                face_ids.push(fid);
                face_ids.push(fid);
            }
        };

    // 3. Outer Side Walls (`side_0..`)
    let mut side_counter = 0usize;
    let mut group_to_fid: Vec<(usize, u32)> = Vec::new();
    let extrude_axis = plane.map_dir(0.0, 0.0, 1.0);

    for (tag_pos, tag) in outer_tags.iter().enumerate() {
        let a = bot_pts_2d[tag.start_idx];
        let b = bot_pts_2d[tag.end_idx];
        let fid = if let Some(&(_, existing_fid)) =
            group_to_fid.iter().find(|&&(gid, _)| gid == tag.group_id)
        {
            existing_fid
        } else {
            let new_fid = next_fid;
            next_fid += 1;
            group_to_fid.push((tag.group_id, new_fid));

            let role = format!("side_{side_counter}");
            side_counter += 1;
            if tag.is_arc && !has_draft && !has_twist {
                faces.push(FaceInfo::new_descriptor(
                    new_fid,
                    role,
                    vec!["side".into(), "fillet".into()],
                    FaceKind::Cylinder,
                    extrude_axis,
                    tag.arc_radius.or(Some(corner_fillet_radius)),
                ));
            } else if tag.is_smooth_curve || has_twist {
                faces.push(FaceInfo::new_descriptor(
                    new_fid,
                    role,
                    vec!["side".into()],
                    FaceKind::Other,
                    extrude_axis,
                    tag.arc_radius,
                ));
            } else {
                let edge = sub2(b, a);
                let elen = len2(edge).max(1e-12);
                let n3 = plane.map_dir(edge[1] / elen, -edge[0] / elen, 0.0);
                faces.push(FaceInfo::new_descriptor(
                    new_fid,
                    role,
                    vec!["side".into()],
                    FaceKind::Plane,
                    n3,
                    None,
                ));
            }
            new_fid
        };
        let smooth_na = compute_smooth_2d_normal(&outer_tags, tag_pos, false);
        let smooth_nb = compute_smooth_2d_normal(&outer_tags, tag_pos, true);
        emit_wall_segment(tag.start_idx, tag.end_idx, smooth_na, smooth_nb, fid);
    }

    // 4. Inner Hole Walls (`inner_wall_0..`)
    let mut inner_counter = 0usize;
    for (h_idx, &(start, _h_len)) in hole_ranges.iter().enumerate() {
        let h_tags = &hole_tag_lists[h_idx];
        let mut h_group_to_fid: Vec<(usize, u32)> = Vec::new();
        for (k, htag) in h_tags.iter().enumerate() {
            let a_idx = start + htag.start_idx;
            let b_idx = start + htag.end_idx;
            let a = bot_pts_2d[a_idx];
            let b = bot_pts_2d[b_idx];

            let fid = if htag.is_smooth_curve {
                if let Some(&(_, existing_fid)) =
                    h_group_to_fid.iter().find(|&&(gid, _)| gid == htag.group_id)
                {
                    existing_fid
                } else {
                    let new_fid = next_fid;
                    next_fid += 1;
                    h_group_to_fid.push((htag.group_id, new_fid));
                    faces.push(FaceInfo::new_descriptor(
                        new_fid,
                        format!("inner_wall_{inner_counter}"),
                        vec!["inner_wall".into(), format!("hole_{h_idx}")],
                        if htag.is_arc && !has_draft && !has_twist {
                            FaceKind::Cylinder
                        } else {
                            FaceKind::Other
                        },
                        extrude_axis,
                        htag.arc_radius,
                    ));
                    inner_counter += 1;
                    new_fid
                }
            } else {
                let edge = sub2(b, a);
                let elen = len2(edge).max(1e-12);
                let n3 = plane.map_dir(edge[1] / elen, -edge[0] / elen, 0.0);
                let new_fid = next_fid;
                next_fid += 1;
                faces.push(FaceInfo::new_descriptor(
                    new_fid,
                    format!("inner_wall_{inner_counter}"),
                    vec!["inner_wall".into(), format!("hole_{h_idx}")],
                    FaceKind::Plane,
                    n3,
                    None,
                ));
                inner_counter += 1;
                new_fid
            };
            let _ = k;
            emit_wall_segment(a_idx, b_idx, None, None, fid);
        }
    }

    Ok(TriangleMesh::with_faces(vertices, indices, face_ids, faces))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;

    #[test]
    fn test_l_bracket_with_corner_fillet() {
        // L-bracket profile in meters (100x80 mm outer, 20 mm flange thickness)
        let profile = vec![
            [0.0, 0.0],
            [0.10, 0.0],
            [0.10, 0.02],
            [0.02, 0.02],
            [0.02, 0.08],
            [0.0, 0.08],
        ];
        let depth = 0.03; // 30 mm
        let fillet_r = 0.004; // 4 mm
        let mesh = create_extrude_sketch(&profile, &[], depth, SketchPlane::Xy, fillet_r, true)
            .expect("L-bracket extrusion with corner fillet should succeed");

        let report = validate_mesh(&mesh, None);
        assert_eq!(report.status, "PASS", "issues: {:?}", report.issues);
        assert_eq!(report.topology.boundary_edges_count, 0);
        assert_eq!(report.topology.non_manifold_edges_count, 0);
        assert!(report.geometry.is_positive_volume);
        assert!(report.geometry.signed_volume > 0.0);

        // Expected area without fillet: 0.10*0.02 + 0.02*0.06 = 0.0032 m^2 -> vol = 9.6e-5 m^3
        // Fillet slightly changes area by (1 - pi/4)*r^2 on 5 convex and 1 concave corner.
        let expected_vol = 0.0032 * depth;
        assert!(
            (report.geometry.signed_volume - expected_vol).abs() < 5e-6,
            "unexpected volume: {} vs {}",
            report.geometry.signed_volume,
            expected_vol
        );

        assert!(mesh.faces.iter().any(|f| f.name == "cap_top"));
        assert!(mesh.faces.iter().any(|f| f.name == "cap_bottom"));
        assert!(mesh.faces.iter().any(|f| f.name == "side_0"));
        assert!(mesh
            .faces
            .iter()
            .any(|f| f.kind == FaceKind::Cylinder && f.aliases.iter().any(|a| a == "fillet")));
    }

    #[test]
    fn test_plate_with_polygonal_holes() {
        let outer = vec![[-0.05, -0.04], [0.05, -0.04], [0.05, 0.04], [-0.05, 0.04]];
        // Rectangular hole + triangular hole (intentionally mixed CW/CCW to test normalization)
        let hole_rect = vec![[-0.03, -0.015], [-0.03, 0.015], [-0.01, 0.015], [-0.01, -0.015]];
        let hole_tri = vec![[0.01, -0.01], [0.03, -0.01], [0.02, 0.02]];

        let mesh = create_extrude_sketch(
            &outer,
            &[hole_rect, hole_tri],
            0.01,
            SketchPlane::Xy,
            0.0,
            false,
        )
        .expect("Plate with holes should succeed");

        let report = validate_mesh(&mesh, None);
        assert_eq!(report.status, "PASS", "issues: {:?}", report.issues);
        assert_eq!(report.topology.boundary_edges_count, 0);
        assert_eq!(report.topology.genus.round() as i32, 2);

        // Exact volume = (0.10*0.08 - 0.02*0.03 - 0.5*0.02*0.03) * 0.01 = (0.008 - 0.0006 - 0.0003) * 0.01 = 7.1e-5 m^3
        let expected_vol = 7.1e-5;
        assert!(
            (report.geometry.signed_volume - expected_vol).abs() < 1e-8,
            "volume mismatch: {} vs {}",
            report.geometry.signed_volume,
            expected_vol
        );

        let aabb = mesh.bounding_box();
        assert!((aabb.min[2] - 0.0).abs() < 1e-9);
        assert!((aabb.max[2] - 0.01).abs() < 1e-9);
        assert!(mesh.faces.iter().any(|f| f.name == "inner_wall_0"));
    }

    #[test]
    fn test_extrude_all_planes_watertight_positive_volume() {
        let profile = vec![[0.0, 0.0], [0.04, 0.0], [0.04, 0.02], [0.0, 0.02]];
        for plane in [SketchPlane::Xy, SketchPlane::Xz, SketchPlane::Yz] {
            let mesh = create_extrude_sketch(&profile, &[], 0.015, plane.clone(), 0.0, true)
                .expect("Plane extrusion should succeed");
            let report = validate_mesh(&mesh, None);
            assert_eq!(
                report.status, "PASS",
                "plane {:?} failed: {:?}",
                plane, report.issues
            );
            assert_eq!(report.topology.boundary_edges_count, 0);
            assert_eq!(report.geometry.normals_vs_winding_mismatches, 0);
            assert!((report.geometry.signed_volume - 0.04 * 0.02 * 0.015).abs() < 1e-9);
        }
    }

    #[test]
    fn test_rejects_self_intersection_and_excessive_fillet() {
        // Bowtie self-intersecting polygon
        let bowtie = vec![[0.0, 0.0], [0.02, 0.02], [0.02, 0.0], [0.0, 0.02]];
        assert!(create_extrude_sketch(&bowtie, &[], 0.01, SketchPlane::Xy, 0.0, true).is_err());

        // Fillet radius exceeding half edge length
        let rect = vec![[0.0, 0.0], [0.01, 0.0], [0.01, 0.02], [0.0, 0.02]];
        assert!(create_extrude_sketch(&rect, &[], 0.01, SketchPlane::Xy, 0.006, true).is_err());
    }

    #[test]
    fn test_cad01_rich_sketch_naca_arc_bezier_spline_and_vertex_fillets() {
        let settings = TessellationSettings::default();

        // 1. NACA 2412 airfoil blade extrusion with twist and circular hole
        let naca_segs = vec![SketchSegment::NacaAirfoil {
            code: "2412".to_string(),
            chord: 0.080,
            origin: [0.0, 0.0],
            angle_deg: 0.0,
            points: 20,
            thickness_scale: None,
        }];
        let hole_segs = vec![vec![SketchSegment::Circle {
            center: [0.024, 0.0],
            radius: 0.0025,
        }]];
        let blade_mesh = create_extrude_sketch_resolved(
            &ExtrudeSketchParams {
                profile: &[],
                segments: &naca_segs,
                holes: &[],
                hole_segments: &hole_segs,
                depth: 0.040,
                resolved_plane: SketchPlane::Xy.resolve(None, None).unwrap(),
                corner_fillet_radius: 0.0,
                vertex_fillets: &[],
                centered: false,
                draft_angle_deg: 0.0,
                twist_deg: 25.0,
            },
            &settings,
        )
        .expect("NACA 2412 twisted extrusion should succeed");
        let rep = validate_mesh(&blade_mesh, Some(1));
        assert_eq!(rep.status, "PASS", "naca blade issues: {:?}", rep.issues);
        assert_eq!(rep.topology.boundary_edges_count, 0);
        assert_eq!(rep.topology.non_manifold_edges_count, 0);
        assert!(rep.geometry.signed_volume > 0.0);

        // 2. Cam profile built from Line + Arc + CubicBezier + Slot hole
        let cam_segs = vec![
            SketchSegment::MoveTo { to: [0.0, -0.020] },
            SketchSegment::Line { to: [0.030, -0.012] },
            SketchSegment::Arc {
                to: [0.030, 0.012],
                radius: Some(0.012),
                center: None,
                mid: None,
                bulge: None,
                ccw: Some(true),
                large_arc: false,
            },
            SketchSegment::CubicBezier {
                ctrl1: [0.025, 0.020],
                ctrl2: [0.010, 0.020],
                to: [0.0, 0.020],
            },
            SketchSegment::Arc {
                to: [0.0, -0.020],
                radius: None,
                center: Some([0.0, 0.0]),
                mid: None,
                bulge: None,
                ccw: Some(true),
                large_arc: false,
            },
        ];
        let slot_hole = vec![vec![SketchSegment::Slot {
            start: [0.005, 0.0],
            end: [0.022, 0.0],
            width: 0.006,
        }]];
        let cam_mesh = create_extrude_sketch_resolved(
            &ExtrudeSketchParams {
                profile: &[],
                segments: &cam_segs,
                holes: &[],
                hole_segments: &slot_hole,
                depth: 0.015,
                resolved_plane: SketchPlane::Xy.resolve(None, None).unwrap(),
                corner_fillet_radius: 0.0,
                vertex_fillets: &[],
                centered: true,
                draft_angle_deg: 5.0,
                twist_deg: 0.0,
            },
            &settings,
        )
        .expect("Cam profile with Arc/Bezier/Slot/Draft should succeed");
        let cam_rep = validate_mesh(&cam_mesh, Some(1));
        assert_eq!(cam_rep.status, "PASS", "cam issues: {:?}", cam_rep.issues);
        assert_eq!(cam_rep.topology.boundary_edges_count, 0);

        // 3. Per-vertex corner fillets on rectangle
        let rect = vec![[0.0, 0.0], [0.04, 0.0], [0.04, 0.03], [0.0, 0.03]];
        let vf_mesh = create_extrude_sketch_resolved(
            &ExtrudeSketchParams {
                profile: &rect,
                segments: &[],
                holes: &[],
                hole_segments: &[],
                depth: 0.01,
                resolved_plane: SketchPlane::Xy.resolve(None, None).unwrap(),
                corner_fillet_radius: 0.0,
                vertex_fillets: &[
                    VertexFillet { vertex_index: 1, radius: 0.008 },
                    VertexFillet { vertex_index: 2, radius: 0.004 },
                ],
                centered: false,
                draft_angle_deg: 0.0,
                twist_deg: 0.0,
            },
            &settings,
        )
        .expect("Per-vertex fillet should succeed");
        let vf_rep = validate_mesh(&vf_mesh, Some(0));
        assert_eq!(vf_rep.status, "PASS", "vf issues: {:?}", vf_rep.issues);
        let expected_vf_vol =
            (0.04 * 0.03 - (1.0 - 0.25 * PI) * (0.008_f64.powi(2) + 0.004_f64.powi(2))) * 0.01;
        assert!((vf_rep.geometry.signed_volume - expected_vf_vol).abs() < 5e-7);
    }

    #[test]
    fn test_cad02_datum_plane_and_face_ref_resolution() {
        let base = DatumPlane::from_principal(PrincipalPlane::Xy, 0.020);
        let tilted = base
            .angled_around_axis([0.0, 0.0, 0.020], [1.0, 0.0, 0.0], 22.0)
            .expect("Angled datum plane should succeed");
        let mut datums = BTreeMap::new();
        datums.insert("valve_seat".to_string(), tilted);

        let resolved = SketchPlane::DatumRef {
            name: "valve_seat".to_string(),
            offset: 0.005,
        }
        .resolve(Some(&datums), None)
        .expect("DatumRef must resolve");
        let n = resolved.normal();
        // Tilted 22 deg around +X from +Z -> [0, -sin(22), cos(22)]
        assert!((n[1] + 22.0_f64.to_radians().sin()).abs() < 1e-9);
        assert!((n[2] - 22.0_f64.to_radians().cos()).abs() < 1e-9);

        let block = crate::primitives::create_box(0.05, 0.05, 0.02);
        let face_plane = SketchPlane::FaceRef {
            face_selector: "top".to_string(),
            offset: 0.0,
        }
        .resolve(None, Some(&block))
        .expect("FaceRef on box top must resolve");
        assert!((face_plane.origin()[2] - 0.01).abs() < 1e-9);
        assert!((face_plane.normal()[2] - 1.0).abs() < 1e-9);
    }
}
