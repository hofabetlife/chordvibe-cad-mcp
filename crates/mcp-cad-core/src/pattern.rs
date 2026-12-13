//! Pure Rust solid pattern (linear, circular) and mirror helpers.

use nalgebra::{Rotation3, Unit, Vector3};

use crate::csg::csg_union;
use crate::error::CadError;
use crate::topology::{BoundingBox, TriangleMesh};

#[inline]
fn aabbs_strictly_disjoint(a: &BoundingBox, b: &BoundingBox, margin: f64) -> bool {
    a.max[0] + margin < b.min[0]
        || b.max[0] + margin < a.min[0]
        || a.max[1] + margin < b.min[1]
        || b.max[1] + margin < a.min[1]
        || a.max[2] + margin < b.min[2]
        || b.max[2] + margin < a.min[2]
}

fn append_with_unique_face_ids(acc: &mut TriangleMesh, other: &TriangleMesh) {
    let mut shifted = other.clone();
    let max_fid = acc
        .faces
        .iter()
        .map(|f| f.id)
        .chain(acc.face_ids.iter().copied())
        .max()
        .unwrap_or(0);

    if max_fid > 0 {
        for fid in &mut shifted.face_ids {
            if *fid > 0 {
                *fid += max_fid;
            }
        }
        for face in &mut shifted.faces {
            face.id += max_fid;
            if acc.faces.iter().any(|existing| existing.name == face.name) {
                let base = face.name.clone();
                let mut suffix = 1u32;
                loop {
                    let candidate = format!("{base}_pat_{suffix}");
                    if !acc.faces.iter().any(|existing| existing.name == candidate) {
                        face.name = candidate;
                        break;
                    }
                    suffix += 1;
                }
            }
        }
    }

    acc.append(&shifted);
    acc.recompute_face_registry();
}

/// Combines two meshes via exact disjoint append when their AABBs do not overlap,
/// or via `csg_union` when they overlap or touch.
pub fn combine_meshes_disjoint_or_union(a: &TriangleMesh, b: &TriangleMesh) -> TriangleMesh {
    if a.is_empty() {
        return b.clone();
    }
    if b.is_empty() {
        return a.clone();
    }
    let a_box = a.bounding_box();
    let b_box = b.bounding_box();
    if aabbs_strictly_disjoint(&a_box, &b_box, 1e-6) {
        let mut out = a.clone();
        append_with_unique_face_ids(&mut out, b);
        out
    } else {
        csg_union(a, b)
    }
}

/// Validates and normalizes a 3D direction vector.
pub fn normalize_dir3(dir: [f64; 3], label: &str) -> Result<Vector3<f64>, CadError> {
    if dir.iter().any(|v| !v.is_finite()) {
        return Err(CadError::InvalidParameter(format!(
            "{label} contains non-finite coordinates"
        )));
    }
    let v = Vector3::new(dir[0], dir[1], dir[2]);
    let len = v.norm();
    if len <= 1e-12 {
        return Err(CadError::InvalidParameter(format!(
            "{label} must be a non-zero 3D vector"
        )));
    }
    Ok(v / len)
}

/// Applies a 1D or 2D linear pattern of `mesh`, combining all translated copies watertightly.
pub fn apply_linear_pattern_to_mesh(
    mesh: &TriangleMesh,
    dir1: [f64; 3],
    count1: usize,
    spacing1: f64,
    dir2: Option<[f64; 3]>,
    count2: Option<usize>,
    spacing2: Option<f64>,
) -> Result<TriangleMesh, CadError> {
    if mesh.is_empty() {
        return Err(CadError::EvaluationError(
            "Cannot apply linear pattern to an empty solid".into(),
        ));
    }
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

    let mut acc = mesh.clone();
    for j in 0..c2 {
        for i in 0..count1 {
            if i == 0 && j == 0 {
                continue;
            }
            let offset = u1 * ((i as f64) * spacing1) + u2 * ((j as f64) * s2);
            let mut copy = mesh.clone();
            copy.translate([offset.x, offset.y, offset.z]);
            acc = combine_meshes_disjoint_or_union(&acc, &copy);
        }
    }

    Ok(acc)
}

/// Applies a circular pattern of `mesh` around `axis_origin + t * axis_dir`, combining all copies watertightly.
pub fn apply_circular_pattern_to_mesh(
    mesh: &TriangleMesh,
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    count: usize,
    total_angle_deg: f64,
) -> Result<TriangleMesh, CadError> {
    if mesh.is_empty() {
        return Err(CadError::EvaluationError(
            "Cannot apply circular pattern to an empty solid".into(),
        ));
    }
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

    let axis_unit = Unit::new_normalize(normalize_dir3(axis_dir, "Circular pattern axis_direction")?);
    let origin = Vector3::new(axis_origin[0], axis_origin[1], axis_origin[2]);

    let full_circle = (total_angle_deg.abs() - 360.0).abs() <= 1e-6;
    let step_deg = if full_circle {
        total_angle_deg / (count as f64)
    } else {
        total_angle_deg / ((count - 1) as f64)
    };

    let mut acc = mesh.clone();
    for k in 1..count {
        let angle_rad = ((k as f64) * step_deg).to_radians();
        let rot = Rotation3::from_axis_angle(&axis_unit, angle_rad);
        let shift = origin - rot * origin;
        let mut copy = mesh.clone();
        copy.apply_rot_and_shift(&rot, &shift);
        acc = combine_meshes_disjoint_or_union(&acc, &copy);
    }

    Ok(acc)
}

/// Rotates a point and direction vector around `axis_origin + t * axis_dir` by `angle_rad`.
pub fn rotate_point_and_dir_around_axis(
    point: [f64; 3],
    dir: [f64; 3],
    axis_origin: [f64; 3],
    axis_unit: &Unit<Vector3<f64>>,
    angle_rad: f64,
) -> ([f64; 3], [f64; 3]) {
    let origin = Vector3::new(axis_origin[0], axis_origin[1], axis_origin[2]);
    let rot = Rotation3::from_axis_angle(axis_unit, angle_rad);
    let p_rot = origin + rot * (Vector3::new(point[0], point[1], point[2]) - origin);
    let d_rot = rot * Vector3::new(dir[0], dir[1], dir[2]);
    ([p_rot.x, p_rot.y, p_rot.z], [d_rot.x, d_rot.y, d_rot.z])
}

/// Mirrors `mesh` across the plane passing through `plane_origin` with normal `plane_normal`,
/// swapping triangle winding `[i0, i2, i1]` and reflecting vertex/face normals so `signed_volume`
/// remains positive and all faces remain outward-oriented.
pub fn mirror_mesh_across_plane(
    mesh: &TriangleMesh,
    plane_origin: [f64; 3],
    plane_normal: [f64; 3],
) -> Result<TriangleMesh, CadError> {
    if mesh.is_empty() {
        return Err(CadError::EvaluationError(
            "Cannot mirror an empty solid".into(),
        ));
    }
    if plane_origin.iter().any(|v| !v.is_finite()) {
        return Err(CadError::InvalidParameter(
            "Mirror plane_origin contains non-finite coordinates".into(),
        ));
    }
    let n = normalize_dir3(plane_normal, "Mirror plane_normal")?;
    let origin = Vector3::new(plane_origin[0], plane_origin[1], plane_origin[2]);

    let reflect_point = |p: [f64; 3]| -> [f64; 3] {
        let pv = Vector3::new(p[0], p[1], p[2]);
        let d = (pv - origin).dot(&n);
        let r = pv - n * (2.0 * d);
        [r.x, r.y, r.z]
    };

    let reflect_dir = |v: [f64; 3]| -> [f64; 3] {
        let vv = Vector3::new(v[0], v[1], v[2]);
        let r = vv - n * (2.0 * vv.dot(&n));
        let len = r.norm();
        if len > 1e-12 {
            [r.x / len, r.y / len, r.z / len]
        } else {
            v
        }
    };

    let mut out = mesh.clone();
    for v in &mut out.vertices {
        v.position = reflect_point(v.position);
        v.normal = reflect_dir(v.normal);
    }

    // Reflection reverses orientation (det = -1); swap triangle winding to preserve outward CCW normals
    for tri in &mut out.indices {
        tri.swap(1, 2);
    }

    for face in &mut out.faces {
        face.centroid = reflect_point(face.centroid);
        face.sample_point = reflect_point(face.sample_point);
        face.normal_or_axis = reflect_dir(face.normal_or_axis);
    }
    out.recompute_face_registry();

    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::validate_mesh;
    use crate::primitives::{create_box, create_cylinder, cut_hole};

    #[test]
    fn test_linear_pattern_1d_and_2d() {
        let mut bx = create_box(0.02, 0.02, 0.01);
        bx.translate([0.01, 0.01, 0.005]);

        let pat_1d = apply_linear_pattern_to_mesh(&bx, [1.0, 0.0, 0.0], 3, 0.04, None, None, None)
            .expect("1D linear pattern should succeed");
        let rep1 = validate_mesh(&pat_1d, None);
        assert_eq!(rep1.status, "PASS", "issues: {:?}", rep1.issues);
        assert_eq!(rep1.topology.connected_components, 3);
        assert!((pat_1d.volume() - 3.0 * bx.volume()).abs() < 1e-10);

        let pat_2d = apply_linear_pattern_to_mesh(
            &bx,
            [1.0, 0.0, 0.0],
            2,
            0.03,
            Some([0.0, 1.0, 0.0]),
            Some(2),
            Some(0.03),
        )
        .expect("2D linear pattern should succeed");
        let rep2 = validate_mesh(&pat_2d, None);
        assert_eq!(rep2.status, "PASS", "issues: {:?}", rep2.issues);
        assert_eq!(rep2.topology.connected_components, 4);
        assert!((pat_2d.volume() - 4.0 * bx.volume()).abs() < 1e-10);
    }

    #[test]
    fn test_linear_pattern_overlapping_union() {
        let bx = create_box(0.04, 0.02, 0.01);
        // Spacing 0.02 < width 0.04 -> overlapping union
        let pat = apply_linear_pattern_to_mesh(&bx, [1.0, 0.0, 0.0], 2, 0.02, None, None, None)
            .expect("Overlapping linear pattern should succeed");
        let rep = validate_mesh(&pat, None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!((pat.volume() - 0.06 * 0.02 * 0.01).abs() < 1e-9);
    }

    #[test]
    fn test_circular_pattern_full_and_partial() {
        let mut cyl = create_cylinder(0.005, 0.02, 16);
        cyl.translate([0.03, 0.0, 0.0]);

        let full =
            apply_circular_pattern_to_mesh(&cyl, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 6, 360.0)
                .expect("360 circular pattern should succeed");
        let rep_full = validate_mesh(&full, None);
        assert_eq!(rep_full.status, "PASS", "issues: {:?}", rep_full.issues);
        assert_eq!(rep_full.topology.connected_components, 6);
        assert!((full.volume() - 6.0 * cyl.volume()).abs() < 1e-9);

        let arc =
            apply_circular_pattern_to_mesh(&cyl, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 3, 180.0)
                .expect("180 arc pattern should succeed");
        let rep_arc = validate_mesh(&arc, None);
        assert_eq!(rep_arc.status, "PASS", "issues: {:?}", rep_arc.issues);
        assert_eq!(rep_arc.topology.connected_components, 3);
        let aabb = arc.bounding_box();
        // Copies at 0 deg (+0.03, 0), 90 deg (0, +0.03), 180 deg (-0.03, 0)
        assert!(aabb.min[0] < -0.03);
        assert!(aabb.max[0] > 0.03);
        assert!(aabb.max[1] > 0.03);
    }

    #[test]
    fn test_mirror_preserves_positive_volume_and_outward_normals() {
        let mut base = create_box(0.04, 0.02, 0.01);
        base.translate([0.05, 0.0, 0.0]);
        base = cut_hole(&base, [0.05, 0.0, 0.0], [0.0, 0.0, 1.0], 0.004, 0.02, None, None);

        let mirrored = mirror_mesh_across_plane(&base, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
            .expect("Mirror across YZ plane should succeed");
        let rep = validate_mesh(&mirrored, None);
        assert_eq!(rep.status, "PASS", "issues: {:?}", rep.issues);
        assert!(rep.geometry.is_positive_volume);
        assert_eq!(rep.geometry.normals_vs_winding_mismatches, 0);
        assert!((mirrored.volume() - base.volume()).abs() < 1e-9);

        let aabb = mirrored.bounding_box();
        assert!((aabb.min[0] - (-0.07)).abs() < 1e-6);
        assert!((aabb.max[0] - (-0.03)).abs() < 1e-6);
    }
}
