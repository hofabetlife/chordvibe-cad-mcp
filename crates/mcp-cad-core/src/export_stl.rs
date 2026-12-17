//! Standard STL (Stereolithography) format exporter: ASCII and Binary.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use crate::error::CadError;
use crate::part::Part;
use crate::tessellation::TessellationQuality;
use crate::topology::TriangleMesh;

/// Exports a TriangleMesh to an ASCII STL formatted stream with coordinate scaling factor `scale`.
pub fn export_stl_ascii_scaled<W: Write>(
    mesh: &TriangleMesh,
    solid_name: &str,
    scale: f64,
    writer: &mut W,
) -> Result<(), CadError> {
    let name = if solid_name.trim().is_empty() {
        "mcp_cad_solid"
    } else {
        solid_name.trim()
    };

    writeln!(writer, "solid {}", name)?;

    for tri in &mesh.indices {
        let v0 = &mesh.vertices[tri[0] as usize];
        let v1 = &mesh.vertices[tri[1] as usize];
        let v2 = &mesh.vertices[tri[2] as usize];

        // Compute face normal from triangle vertices
        let p0 = v0.pos_vec();
        let p1 = v1.pos_vec();
        let p2 = v2.pos_vec();
        let norm = (p1 - p0).cross(&(p2 - p0));
        let len = norm.norm();
        let [nx, ny, nz] = if len > 1e-12 {
            let u = norm / len;
            [u.x, u.y, u.z]
        } else {
            v0.normal
        };

        writeln!(writer, "  facet normal {:e} {:e} {:e}", nx, ny, nz)?;
        writeln!(writer, "    outer loop")?;
        writeln!(
            writer,
            "      vertex {:e} {:e} {:e}",
            v0.position[0] * scale,
            v0.position[1] * scale,
            v0.position[2] * scale
        )?;
        writeln!(
            writer,
            "      vertex {:e} {:e} {:e}",
            v1.position[0] * scale,
            v1.position[1] * scale,
            v1.position[2] * scale
        )?;
        writeln!(
            writer,
            "      vertex {:e} {:e} {:e}",
            v2.position[0] * scale,
            v2.position[1] * scale,
            v2.position[2] * scale
        )?;
        writeln!(writer, "    endloop")?;
        writeln!(writer, "  endfacet")?;
    }

    writeln!(writer, "endsolid {}", name)?;
    writer.flush()?;
    Ok(())
}

/// Exports a TriangleMesh to an ASCII STL formatted stream.
pub fn export_stl_ascii<W: Write>(
    mesh: &TriangleMesh,
    solid_name: &str,
    writer: &mut W,
) -> Result<(), CadError> {
    export_stl_ascii_scaled(mesh, solid_name, 1.0, writer)
}

/// Exports a TriangleMesh to a compact Binary STL formatted stream with coordinate scaling factor `scale`.
///
/// Packs each 50-byte triangle record in a single stack buffer for high-throughput disk output.
pub fn export_stl_binary_scaled<W: Write>(
    mesh: &TriangleMesh,
    scale: f64,
    writer: &mut W,
) -> Result<(), CadError> {
    // 80-byte header
    let mut header = [0u8; 80];
    let title = b"MCP-CAD Engine Binary STL Model";
    let len = title.len().min(80);
    header[..len].copy_from_slice(&title[..len]);
    writer.write_all(&header)?;

    // 4-byte triangle count
    let tri_count = mesh.indices.len() as u32;
    writer.write_all(&tri_count.to_le_bytes())?;

    let mut rec = [0u8; 50];
    for tri in &mesh.indices {
        let v0 = &mesh.vertices[tri[0] as usize];
        let v1 = &mesh.vertices[tri[1] as usize];
        let v2 = &mesh.vertices[tri[2] as usize];

        let p0 = v0.pos_vec();
        let p1 = v1.pos_vec();
        let p2 = v2.pos_vec();
        let norm = (p1 - p0).cross(&(p2 - p0));
        let norm_len = norm.norm();
        let [nx, ny, nz] = if norm_len > 1e-12 {
            let u = norm / norm_len;
            [u.x as f32, u.y as f32, u.z as f32]
        } else {
            [v0.normal[0] as f32, v0.normal[1] as f32, v0.normal[2] as f32]
        };

        rec[0..4].copy_from_slice(&nx.to_le_bytes());
        rec[4..8].copy_from_slice(&ny.to_le_bytes());
        rec[8..12].copy_from_slice(&nz.to_le_bytes());

        rec[12..16].copy_from_slice(&((v0.position[0] * scale) as f32).to_le_bytes());
        rec[16..20].copy_from_slice(&((v0.position[1] * scale) as f32).to_le_bytes());
        rec[20..24].copy_from_slice(&((v0.position[2] * scale) as f32).to_le_bytes());

        rec[24..28].copy_from_slice(&((v1.position[0] * scale) as f32).to_le_bytes());
        rec[28..32].copy_from_slice(&((v1.position[1] * scale) as f32).to_le_bytes());
        rec[32..36].copy_from_slice(&((v1.position[2] * scale) as f32).to_le_bytes());

        rec[36..40].copy_from_slice(&((v2.position[0] * scale) as f32).to_le_bytes());
        rec[40..44].copy_from_slice(&((v2.position[1] * scale) as f32).to_le_bytes());
        rec[44..48].copy_from_slice(&((v2.position[2] * scale) as f32).to_le_bytes());

        rec[48..50].copy_from_slice(&0u16.to_le_bytes());
        writer.write_all(&rec)?;
    }

    writer.flush()?;
    Ok(())
}

/// Exports a TriangleMesh to a compact Binary STL formatted stream.
pub fn export_stl_binary<W: Write>(
    mesh: &TriangleMesh,
    writer: &mut W,
) -> Result<(), CadError> {
    export_stl_binary_scaled(mesh, 1.0, writer)
}

/// Convenience function to write an ASCII STL file directly to disk with coordinate scaling.
pub fn write_stl_ascii_file_scaled(
    mesh: &TriangleMesh,
    solid_name: &str,
    scale: f64,
    path: impl AsRef<Path>,
) -> Result<(), CadError> {
    let file = File::create(path)?;
    let mut writer = BufWriter::with_capacity(256 * 1024, file);
    export_stl_ascii_scaled(mesh, solid_name, scale, &mut writer)
}

/// Convenience function to write an ASCII STL file directly to disk.
pub fn write_stl_ascii_file(
    mesh: &TriangleMesh,
    solid_name: &str,
    path: impl AsRef<Path>,
) -> Result<(), CadError> {
    write_stl_ascii_file_scaled(mesh, solid_name, 1.0, path)
}

/// Convenience function to write a Binary STL file directly to disk with coordinate scaling.
pub fn write_stl_binary_file_scaled(
    mesh: &TriangleMesh,
    scale: f64,
    path: impl AsRef<Path>,
) -> Result<(), CadError> {
    let file = File::create(path)?;
    let mut writer = BufWriter::with_capacity(256 * 1024, file);
    export_stl_binary_scaled(mesh, scale, &mut writer)
}

/// Convenience function to write a Binary STL file directly to disk.
pub fn write_stl_binary_file(
    mesh: &TriangleMesh,
    path: impl AsRef<Path>,
) -> Result<(), CadError> {
    write_stl_binary_file_scaled(mesh, 1.0, path)
}

/// Exports a Part to an STL stream with the requested tessellation quality.
pub fn export_part_stl_with_quality<W: Write>(
    part: &mut Part,
    quality: TessellationQuality,
    writer: &mut W,
    binary: bool,
) -> Result<(), CadError> {
    let solid_name = part.name.clone();
    let mesh = part.tessellate_quality(quality)?;
    if binary {
        export_stl_binary(mesh, writer)
    } else {
        export_stl_ascii(mesh, &solid_name, writer)
    }
}

/// Convenience function to write a Part to an STL file directly to disk with the requested tessellation quality.
pub fn write_part_stl_with_quality(
    part: &mut Part,
    quality: TessellationQuality,
    path: impl AsRef<Path>,
    binary: bool,
) -> Result<(), CadError> {
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);
    export_part_stl_with_quality(part, quality, &mut writer, binary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::create_box;

    #[test]
    fn test_export_stl_ascii() {
        let b = create_box(1.0, 1.0, 1.0);
        let mut buffer = Vec::new();
        export_stl_ascii(&b, "test_cube", &mut buffer).unwrap();

        let text = String::from_utf8(buffer).unwrap();
        assert!(text.starts_with("solid test_cube"));
        assert!(text.trim_end().ends_with("endsolid test_cube"));
        assert!(text.contains("facet normal"));
        assert!(text.contains("outer loop"));
        assert!(text.contains("vertex"));
        assert!(text.contains("endloop"));
        assert!(text.contains("endfacet"));
    }

    #[test]
    fn test_export_stl_binary() {
        let b = create_box(2.0, 3.0, 4.0);
        let mut buffer = Vec::new();
        export_stl_binary(&b, &mut buffer).unwrap();

        // 80 bytes header + 4 bytes tri count + 12 triangles * 50 bytes = 684 bytes
        let expected_size = 80 + 4 + 12 * 50;
        assert_eq!(buffer.len(), expected_size);

        // Header check
        assert!(&buffer[..31] == b"MCP-CAD Engine Binary STL Model");

        // Triangle count check
        let tri_count = u32::from_le_bytes([buffer[80], buffer[81], buffer[82], buffer[83]]);
        assert_eq!(tri_count, 12);
    }
}
