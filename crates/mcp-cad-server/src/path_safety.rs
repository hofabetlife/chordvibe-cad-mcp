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

/// Infers the MCP-CAD repository/workspace root by walking up from `current_exe()`
/// (handles MCP hosts that launch `target/{release,debug}/mcp-cad-server.exe` with an unrelated CWD).
pub fn infer_repo_root_from_exe() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let mut cursor = exe.parent();
    for _ in 0..6 {
        let dir = cursor?;
        if dir.join("Cargo.toml").exists()
            && (dir.join("server.ts").exists() || dir.join("crates").join("mcp-cad-server").exists())
        {
            return Some(dir.to_path_buf());
        }
        cursor = dir.parent();
    }
    None
}

fn looks_like_project_dir(dir: &Path) -> bool {
    dir.join("Cargo.toml").exists()
        || dir.join("package.json").exists()
        || dir.join("server.ts").exists()
}

fn is_bare_or_system_dir(dir: &Path) -> bool {
    if dir.parent().is_none() {
        return true;
    }
    let lower = dir.to_string_lossy().to_ascii_lowercase();
    lower.contains("\\windows\\system32")
        || lower.contains("\\program files")
        || lower == "/usr"
        || lower == "/bin"
        || lower == "/etc"
}

/// Strips the Windows verbatim `\\?\` prefix for clean human/agent-facing path reporting.
pub fn format_display_path(path: &Path) -> String {
    let s = path.display().to_string();
    #[cfg(windows)]
    if let Some(stripped) = s.strip_prefix(r"\\?\UNC\") {
        return format!(r"\\{stripped}");
    } else if let Some(stripped) = s.strip_prefix(r"\\?\") {
        return stripped.to_string();
    }
    s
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
/// (`MCP_CAD_WORKSPACE_ROOT`, defaulting to the current working directory) and any
/// explicitly opted-in output directories (`MCP_CAD_ALLOWED_OUTPUT_DIRS`).
///
/// Rejects empty paths, NUL bytes, `..` traversal outside the workspace, absolute paths
/// outside allowed roots, and symlink escapes.
pub fn resolve_workspace_path(raw_path: &str, param_name: &str) -> Result<PathBuf, ServerError> {
    let extra_dirs = std::env::var("MCP_CAD_ALLOWED_OUTPUT_DIRS").ok();
    resolve_workspace_path_with_extra_dirs(raw_path, param_name, extra_dirs.as_deref())
}

fn resolve_workspace_path_with_extra_dirs(
    raw_path: &str,
    param_name: &str,
    extra_allowed_dirs: Option<&str>,
) -> Result<PathBuf, ServerError> {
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

    let (workspace_root, mut allowed_roots) = if let Some(dir) = &explicit_root {
        let raw = PathBuf::from(dir);
        let canon = std::fs::canonicalize(&raw).unwrap_or(raw);
        (canon.clone(), vec![canon])
    } else {
        let cwd = std::env::current_dir()?;
        let repo_root = infer_repo_root_from_exe();
        let raw_base = if looks_like_project_dir(&cwd) || repo_root.is_none() {
            cwd.clone()
        } else {
            repo_root.clone().unwrap_or_else(|| cwd.clone())
        };
        let base = std::fs::canonicalize(&raw_base).unwrap_or(raw_base);
        let mut roots = vec![base.clone()];
        if let Some(repo) = repo_root {
            let canon_repo = std::fs::canonicalize(&repo).unwrap_or(repo);
            if !roots.iter().any(|r| r == &canon_repo) {
                roots.push(canon_repo);
            }
        }
        if !is_bare_or_system_dir(&cwd) {
            let canon_cwd = std::fs::canonicalize(&cwd).unwrap_or(cwd);
            if !roots.iter().any(|r| r == &canon_cwd) {
                roots.push(canon_cwd);
            }
        }
        (base, roots)
    };

    // Opt-in external output directories (e.g. agent artifact directories) via MCP_CAD_ALLOWED_OUTPUT_DIRS.
    if let Some(extra) = extra_allowed_dirs {
        for dir in std::env::split_paths(extra) {
            if dir.as_os_str().is_empty() {
                continue;
            }
            let abs_dir = if dir.is_absolute() {
                dir
            } else {
                workspace_root.join(dir)
            };
            if let Some(norm) = normalize_lexical(&abs_dir) {
                let canon = canonicalize_with_nonexistent_tail(&norm).unwrap_or(norm);
                if !allowed_roots.iter().any(|r| r == &canon) {
                    allowed_roots.push(canon);
                }
            }
        }
    }

    // Preserve compatibility with existing integration/unit tests that write temporary fixtures
    // under `std::env::temp_dir()` unless an explicit `MCP_CAD_WORKSPACE_ROOT` is configured.
    if explicit_root.is_none() && running_in_test_binary() {
        let tmp = std::env::temp_dir();
        let canonical_tmp = std::fs::canonicalize(&tmp).unwrap_or(tmp);
        if !allowed_roots.iter().any(|r| r == &canonical_tmp) {
            allowed_roots.push(canonical_tmp);
        }
    }

    let format_allowed = |roots: &[PathBuf]| -> String {
        roots
            .iter()
            .map(|r| format_display_path(r))
            .collect::<Vec<_>>()
            .join(", ")
    };

    let input_path = Path::new(trimmed);
    let is_abs = input_path.is_absolute();
    let candidate = if is_abs {
        input_path.to_path_buf()
    } else {
        workspace_root.join(input_path)
    };

    let normalized = normalize_lexical(&candidate).ok_or_else(|| {
        ServerError::InvalidArgument(format!(
            "Invalid '{param_name}': path '{raw_path}' escapes the allowed workspace directory (workspace root: '{}')",
            format_display_path(&workspace_root)
        ))
    })?;

    let resolved = canonicalize_with_nonexistent_tail(&normalized)?;

    let allowed = if is_abs {
        allowed_roots.iter().any(|root| resolved.starts_with(root))
    } else {
        // Relative paths must never escape `workspace_root` via `..` traversal.
        resolved.starts_with(&workspace_root)
    };
    if !allowed {
        return Err(ServerError::InvalidArgument(format!(
            "Invalid '{param_name}': path '{raw_path}' is outside the allowed workspace directory (allowed roots: [{}])",
            format_allowed(&allowed_roots)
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

        if let Some(repo) = infer_repo_root_from_exe() {
            let abs = repo.join("output").join("blank.stl");
            let abs_str = abs.to_string_lossy().to_string();
            let resolved = resolve_workspace_path(&abs_str, "filepath")
                .expect("absolute path inside inferred repo root must be allowed");
            assert!(resolved.ends_with(Path::new("output").join("blank.stl")));
            #[cfg(windows)]
            {
                let lower_drive = abs_str.replacen("C:\\", "c:\\", 1);
                let resolved_lower = resolve_workspace_path(&lower_drive, "filepath")
                    .expect("lowercase Windows drive letter inside repo root must be allowed");
                assert_eq!(resolved_lower, resolved);
            }
        }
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

    #[test]
    fn test_allowed_output_dirs_opt_in_and_error_includes_workspace_root() {
        let custom_dir = std::env::temp_dir().join(format!(
            "mcp_cad_optin_dir_{}",
            uuid::Uuid::new_v4().simple()
        ));
        std::fs::create_dir_all(&custom_dir).unwrap();
        let target_png = custom_dir.join("render.png");
        let extra = custom_dir.to_string_lossy().to_string();

        // Explicit opt-in directory must allow absolute output paths inside it
        let resolved = resolve_workspace_path_with_extra_dirs(
            &target_png.to_string_lossy(),
            "output_path",
            Some(&extra),
        )
        .expect("path inside MCP_CAD_ALLOWED_OUTPUT_DIRS must be allowed");
        assert!(resolved.ends_with("render.png"));

        // Relative traversal outside workspace must still be rejected even with opt-in dirs set
        let rel_escape = resolve_workspace_path_with_extra_dirs(
            "../../outside_rel.png",
            "output_path",
            Some(&extra),
        )
        .expect_err("relative traversal must never escape workspace_root");
        assert!(
            rel_escape.to_string().contains("outside the allowed workspace directory"),
            "Expected workspace sandbox rejection, got: {rel_escape}"
        );

        let root_escape = resolve_workspace_path_with_extra_dirs(
            "../../../../../../../../../../../../outside_root.png",
            "output_path",
            Some(&extra),
        )
        .expect_err("root-popping relative traversal must be rejected");
        assert!(
            root_escape.to_string().contains("outside the allowed workspace directory")
                || root_escape.to_string().contains("workspace root:"),
            "Expected sandbox error, got: {root_escape}"
        );

        // Unlisted external path error must report allowed roots
        let unlisted = infer_repo_root_from_exe()
            .and_then(|r| r.parent().map(|p| p.join("unlisted_external_dir").join("render.png")))
            .unwrap_or_else(|| PathBuf::from(if cfg!(windows) { r"C:\unlisted_external_dir\render.png" } else { "/tmp/unlisted_external_dir/render.png" }));
        let err = resolve_workspace_path_with_extra_dirs(
            &unlisted.to_string_lossy(),
            "output_path",
            None,
        )
        .expect_err("unlisted external path must be rejected");
        assert!(
            err.to_string().contains("allowed roots:"),
            "Expected allowed roots hint in error message, got: {err}"
        );

        let _ = std::fs::remove_dir_all(&custom_dir);
    }
}
