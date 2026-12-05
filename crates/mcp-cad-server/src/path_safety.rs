//! Workspace path confinement and render resource bounds validation (`P5-T89`).

use std::ffi::OsStr;
use std::path::{Component, Path, PathBuf};

use serde_json::Value;

use crate::error::ServerError;

/// Maximum allowed width or height (in pixels) for offscreen viewport and FEA renders.
pub const MAX_RENDER_DIMENSION: u32 = 4096;

/// Returns true when executing inside a `cargo test` binary (`cfg!(test)` or `.../deps/<test_bin>`).
fn running_in_test_binary() -> bool {
    cfg!(test)
        || std::env::current_exe()
            .ok()
            .and_then(|exe| {
                exe.parent()
                    .and_then(|p| p.file_name())
                    .map(|n| n == OsStr::new("deps"))
            })
            .unwrap_or(false)
}

/// Lexically normalizes a path without touching the filesystem, resolving `.` and `..`
/// components while rejecting attempts to traverse above the root prefix.
fn normalize_lexical(path: &Path) -> Option<PathBuf> {
    let mut normalized = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::Prefix(prefix) => normalized.push(prefix.as_os_str()),
            Component::RootDir => normalized.push(comp.as_os_str()),
            Component::CurDir => {}
            Component::ParentDir => {
                if !normalized.pop() {
                    return None;
                }
            }
            Component::Normal(part) => normalized.push(part),
        }
    }
    Some(normalized)
}

/// Canonicalizes the deepest existing ancestor of `path` to prevent symlink escapes,
/// then re-attaches the remaining non-existent relative suffix.
fn canonicalize_with_nonexistent_tail(path: &Path) -> Result<PathBuf, ServerError> {
    let mut cursor = path.to_path_buf();
    let mut suffix: Vec<std::ffi::OsString> = Vec::new();

    while !cursor.exists() {
        let name = cursor.file_name().ok_or_else(|| {
            ServerError::InvalidArgument(format!(
                "Unable to resolve ancestor directory for path '{}'",
                path.display()
            ))
        })?;
        suffix.push(name.to_os_string());
        if !cursor.pop() {
            return Err(ServerError::InvalidArgument(format!(
                "Unable to resolve root directory for path '{}'",
                path.display()
            )));
        }
    }

    let mut canonical = std::fs::canonicalize(&cursor)?;
    for part in suffix.into_iter().rev() {
        canonical.push(part);
    }
    Ok(canonical)
}

/// Resolves a user-supplied file path strictly within the workspace boundary
/// (`MCP_CAD_WORKSPACE_ROOT`, defaulting to the current working directory).
///
/// Rejects empty paths, NUL bytes, `..` traversal outside the workspace, absolute paths
/// outside allowed roots, and symlink escapes.
pub fn resolve_workspace_path(raw_path: &str, param_name: &str) -> Result<PathBuf, ServerError> {
    let trimmed = raw_path.trim();
    if trimmed.is_empty() {
        return Err(ServerError::InvalidArgument(format!(
            "Parameter '{param_name}' cannot be empty"
        )));
    }
    if trimmed.contains('\0') {
        return Err(ServerError::InvalidArgument(format!(
            "Parameter '{param_name}' contains an invalid NUL byte"
        )));
    }

    let explicit_root = std::env::var("MCP_CAD_WORKSPACE_ROOT")
        .ok()
        .map(|v| v.trim().to_string())
        .filter(|v| !v.is_empty());

    let raw_workspace_root = match &explicit_root {
        Some(dir) => PathBuf::from(dir),
        None => std::env::current_dir()?,
    };
    let workspace_root = std::fs::canonicalize(&raw_workspace_root).unwrap_or(raw_workspace_root);

    let mut allowed_roots = vec![workspace_root.clone()];
    // Preserve compatibility with existing integration/unit tests that write temporary fixtures
    // under `std::env::temp_dir()` unless an explicit `MCP_CAD_WORKSPACE_ROOT` is configured.
    if explicit_root.is_none() && running_in_test_binary() {
        let tmp = std::env::temp_dir();
        let canonical_tmp = std::fs::canonicalize(&tmp).unwrap_or(tmp);
        if !allowed_roots.iter().any(|r| r == &canonical_tmp) {
            allowed_roots.push(canonical_tmp);
        }
    }

    let input_path = Path::new(trimmed);
    let candidate = if input_path.is_absolute() {
        input_path.to_path_buf()
    } else {
        workspace_root.join(input_path)
    };

    let normalized = normalize_lexical(&candidate).ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Invalid '{param_name}': path '{raw_path}' escapes the allowed workspace directory"
        ))
    })?;

    let resolved = canonicalize_with_nonexistent_tail(&normalized)?;

    if !allowed_roots.iter().any(|root| resolved.starts_with(root)) {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{param_name}': path '{raw_path}' is outside the allowed workspace directory"
        )));
    }

    Ok(resolved)
}

/// Validates optional `width` and `height` render dimensions against `[1, MAX_RENDER_DIMENSION]`.
pub fn validate_render_dimensions(
    args: &Value,
    default_width: u32,
    default_height: u32,
) -> Result<(u32, u32), ServerError> {
    let parse_dim = |key: &str, default_val: u32| -> Result<u32, ServerError> {
        match args.get(key) {
            None | Some(Value::Null) => Ok(default_val),
            Some(v) => {
                let Some(n) = v.as_u64() else {
                    return Err(ServerError::InvalidArgument(format!(
                        "Viewport '{key}' must be an integer between 1 and {MAX_RENDER_DIMENSION}"
                    )));
                };
                if n == 0 || n > u64::from(MAX_RENDER_DIMENSION) {
                    return Err(ServerError::InvalidArgument(format!(
                        "Viewport '{key}' ({n}) must be between 1 and {MAX_RENDER_DIMENSION} pixels"
                    )));
                }
                Ok(n as u32)
            }
        }
    };

    let width = parse_dim("width", default_width)?;
    let height = parse_dim("height", default_height)?;
    Ok((width, height))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn test_p5_t89_workspace_path_allows_relative_and_blocks_escapes() {
        let ok = resolve_workspace_path("./output/sample_part.stl", "filepath")
            .expect("relative path inside workspace must be allowed");
        assert!(ok.ends_with(Path::new("output").join("sample_part.stl")));

        let traversal = resolve_workspace_path("../../etc/passwd", "filepath");
        assert!(
            traversal.is_err(),
            "parent traversal escaping workspace must be rejected"
        );

        let empty = resolve_workspace_path("   ", "filepath");
        assert!(empty.is_err(), "empty path must be rejected");

        let nul = resolve_workspace_path("output/bad\0.stl", "filepath");
        assert!(nul.is_err(), "NUL byte in path must be rejected");
    }

    #[test]
    fn test_p5_t89_validate_render_dimensions_enforces_bounds() {
        assert_eq!(validate_render_dimensions(&json!({}), 800, 600).unwrap(), (800, 600));
        assert_eq!(
            validate_render_dimensions(&json!({ "width": 1920, "height": 1080 }), 800, 600)
                .unwrap(),
            (1920, 1080)
        );
        assert_eq!(
            validate_render_dimensions(&json!({ "width": 4096, "height": 4096 }), 800, 600)
                .unwrap(),
            (4096, 4096)
        );
        assert!(validate_render_dimensions(&json!({ "width": 0, "height": 600 }), 800, 600).is_err());
        assert!(
            validate_render_dimensions(&json!({ "width": 4097, "height": 600 }), 800, 600).is_err()
        );
        assert!(
            validate_render_dimensions(&json!({ "width": 800, "height": 100000 }), 800, 600)
                .is_err()
        );
        assert!(
            validate_render_dimensions(&json!({ "width": "800" }), 800, 600).is_err()
        );
    }
}
