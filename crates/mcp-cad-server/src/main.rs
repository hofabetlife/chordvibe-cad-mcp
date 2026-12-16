//! MCP-CAD Server CLI and entry point.

use clap::Parser;
use mcp_cad_server::sse::run_sse;
use mcp_cad_server::state::{EngineState, ToolProfile};
use mcp_cad_server::stdio::run_stdio;
use mcp_cad_server::tools::render_api_reference_markdown;

/// Command-line arguments for the MCP-CAD server.
#[derive(Parser, Debug)]
#[command(
    name = "mcp-cad-server",
    version = "0.1.0",
    about = "MCP-CAD Engine: Autonomous 3D CAD/CAE Model Context Protocol Server"
)]
struct Args {
    /// Port for HTTP/SSE server mode. If set, runs SSE server instead of stdio.
    #[arg(short, long)]
    port: Option<u16>,

    /// Run in headless mode (no GUI window, offscreen rendering only).
    #[arg(long, default_value_t = true)]
    headless: bool,

    /// Open native Windows 3D viewer GUI window.
    #[arg(long, default_value_t = false)]
    gui: bool,

    /// Run in standalone GUI mode with local SSE server and interactive 3D viewport.
    #[arg(long, default_value_t = false)]
    standalone: bool,

    /// Transport mode: "stdio" or "sse".
    #[arg(short, long, default_value = "stdio")]
    mode: String,

    /// Path to an STL file to open and display upon launch.
    #[arg(long)]
    stl: Option<std::path::PathBuf>,

    /// Optional path to a JSON FEA surface heatmap sidecar (`positions`, `normals`, `indices`, `scalars`).
    #[arg(long)]
    fea: Option<std::path::PathBuf>,

    /// Positional path to an STL file to open and display upon launch.
    #[arg(value_name = "STL_FILE")]
    file: Option<std::path::PathBuf>,

    /// Tool profile exposed via MCP tools/list: full, engineering, or cad_basic.
    #[arg(long, default_value = "full")]
    tool_profile: String,

    /// Print Markdown API reference generated from live tool schemas to stdout and exit.
    #[arg(long, default_value_t = false)]
    dump_api_docs: bool,
}

fn maybe_restore_saved_session(
    engine: &mcp_cad_server::state::SharedState,
) -> Option<Vec<(mcp_cad_core::topology::TriangleMesh, [f32; 4])>> {
    if std::env::var("MCP_CAD_DISABLE_AUTO_RESUME").as_deref() == Ok("1") {
        return None;
    }
    let mut guard = engine.write();
    match mcp_cad_server::tools::project::restore_session_from_live_dirs(&mut guard) {
        Ok(true) => {
            let parts_count = guard.parts.len();
            let joints_count = guard.physics_world.joints().len();
            let fea_count = guard.fea.reports.len();
            let coupled_count = guard.coupled_sim.read().list_cached_simulation_ids().len();
            tracing::info!(
                "Resumed saved CAD session: {parts_count} parts, {joints_count} joints, {fea_count} FEA reports, {coupled_count} coupled sims"
            );
            mcp_cad_server::live_sync::publish_live_snapshot(
                &mut guard,
                "restore_session",
                &serde_json::json!({}),
                false,
                0.0,
                "auto_resume",
            );
            let mut keys: Vec<&String> = guard.parts.keys().collect();
            keys.sort();
            let colored: Vec<(mcp_cad_core::topology::TriangleMesh, [f32; 4])> = keys
                .into_iter()
                .filter_map(|k| guard.parts.get(k))
                .filter(|p| !p.mesh.vertices.is_empty() && !p.mesh.indices.is_empty())
                .map(|p| {
                    let rgba = p
                        .color
                        .as_deref()
                        .and_then(mcp_cad_core::part::color_hex_to_rgba)
                        .unwrap_or([0.72, 0.77, 0.84, 1.0]);
                    (p.mesh.clone(), rgba)
                })
                .collect();
            if colored.is_empty() {
                None
            } else {
                Some(colored)
            }
        }
        Ok(false) => None,
        Err(e) => {
            tracing::warn!("Failed to restore saved CAD session (starting fresh): {e}");
            None
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    // CRITICAL MCP stdio rule:
    // All logging must route strictly to stderr! stdout is reserved exclusively for JSON-RPC messages.
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();

    let args = Args::parse();

    if args.dump_api_docs {
        println!("{}", render_api_reference_markdown());
        return Ok(());
    }

    let tool_profile = ToolProfile::parse(&args.tool_profile)?;

    tracing::info!("Initializing MCP-CAD Engine...");

    let is_standalone = args.standalone;
    let is_gui = args.gui || args.standalone || args.stl.is_some() || args.file.is_some();

    if is_gui {
        tracing::info!("Starting MCP-CAD in GUI mode with native 3D viewport...");
        let event_loop = mcp_cad_viewer::create_gui_event_loop()?;
        let proxy = event_loop.create_proxy();

        let engine = EngineState::new()?
            .with_tool_profile(tool_profile)
            .with_gui_proxy(proxy.clone())
            .into_shared();

        let restored_gui_mesh = if args.stl.is_none() && args.file.is_none() && args.fea.is_none() {
            maybe_restore_saved_session(&engine)
        } else {
            None
        };

        let proxy_clone = proxy.clone();
        let sse_port = args.port.unwrap_or(8080);
        let mode_lower = args.mode.to_lowercase();
        let is_sse_mode = mode_lower == "sse" || args.port.is_some() || is_standalone;
        let run_stdio_transport = !is_sse_mode;

        let engine_for_bg = engine.clone();
        std::thread::spawn(move || {
            let rt = match tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()
            {
                Ok(r) => r,
                Err(e) => {
                    tracing::error!("Failed to create Tokio runtime: {e}");
                    let _ = proxy_clone.send_event(mcp_cad_viewer::GuiEvent::Close);
                    return;
                }
            };

            rt.block_on(async move {
                // In standalone / GUI mode, always run the background SSE server
                // so agents or tools can connect to http://127.0.0.1:{sse_port}
                let engine_sse = engine_for_bg.clone();
                let sse_task = tokio::spawn(async move {
                    if let Err(e) = run_sse(engine_sse, sse_port).await {
                        tracing::error!("MCP-CAD SSE server terminated with error: {e}");
                    }
                });

                // If stdio transport is requested concurrently:
                if run_stdio_transport {
                    let engine_stdio = engine_for_bg.clone();
                    if let Err(e) = run_stdio(engine_stdio).await {
                        tracing::debug!("MCP stdio transport error: {e}");
                    } else {
                        tracing::debug!("MCP stdio stream reached EOF");
                    }
                    // In standalone, SSE, or manual GUI mode, DO NOT close on stdin EOF!
                }

                // Keep SSE server running in background for the lifetime of GUI window
                let _ = sse_task.await;
            });
        });

        let mut app = mcp_cad_viewer::CadWindowApp {
            exit_on_close: true,
            ..Default::default()
        };
        if let Some(colored) = restored_gui_mesh {
            app.scene.colored_meshes = Some(colored);
        }

        let mut loaded_fea = false;
        if let Some(ref fea_path) = args.fea {
            if let Ok(raw) = std::fs::read_to_string(fea_path) {
                if let Ok(val) = serde_json::from_str::<serde_json::Value>(&raw) {
                    if let (Some(pos_arr), Some(norm_arr), Some(idx_arr), Some(scal_arr)) = (
                        val.get("positions").and_then(|v| v.as_array()),
                        val.get("normals").and_then(|v| v.as_array()),
                        val.get("indices").and_then(|v| v.as_array()),
                        val.get("scalars").and_then(|v| v.as_array()),
                    ) {
                        let vertices: Vec<mcp_cad_core::topology::Vertex> = pos_arr
                            .iter()
                            .zip(norm_arr.iter())
                            .filter_map(|(p, n)| {
                                let pa = p.as_array()?;
                                let na = n.as_array()?;
                                Some(mcp_cad_core::topology::Vertex::new(
                                    [pa.first()?.as_f64()?, pa.get(1)?.as_f64()?, pa.get(2)?.as_f64()?],
                                    [na.first()?.as_f64()?, na.get(1)?.as_f64()?, na.get(2)?.as_f64()?],
                                ))
                            })
                            .collect();
                        let indices: Vec<[u32; 3]> = idx_arr
                            .iter()
                            .filter_map(|t| {
                                let ta = t.as_array()?;
                                Some([
                                    ta.first()?.as_u64()? as u32,
                                    ta.get(1)?.as_u64()? as u32,
                                    ta.get(2)?.as_u64()? as u32,
                                ])
                            })
                            .collect();
                        let scalars: Vec<f32> = scal_arr
                            .iter()
                            .filter_map(|s| s.as_f64().map(|v| v as f32))
                            .collect();
                        if !vertices.is_empty() && !indices.is_empty() && scalars.len() == vertices.len() {
                            app.scene.mesh = Some(mcp_cad_core::topology::TriangleMesh::new(vertices, indices));
                            app.scene.stress_scalars = Some(scalars);
                            app.scene.current_mode = mcp_cad_viewer::RenderMode::Fea;
                            loaded_fea = true;
                            tracing::info!("Loaded startup FEA heatmap sidecar: {:?}", fea_path);
                        }
                    }
                }
            }
        }

        let stl_to_load = args.stl.as_ref().or(args.file.as_ref());
        if let Some(stl_path) = stl_to_load {
            if let Some(fname) = stl_path.file_name() {
                app.title = format!("MCP-CAD Preview - {}", fname.to_string_lossy());
            }
            if !loaded_fea {
                match mcp_cad_core::import_stl_file(stl_path) {
                    Ok(mesh) => {
                        let colors_sidecar = stl_path.with_extension("colors.json");
                        let colored_opt = std::fs::read_to_string(&colors_sidecar)
                            .ok()
                            .and_then(|raw| serde_json::from_str::<serde_json::Value>(&raw).ok())
                            .and_then(|val| val.get("parts").and_then(|v| v.as_array()).cloned())
                            .and_then(|slices| {
                                let mut out = Vec::with_capacity(slices.len());
                                let mut tri_cursor = 0usize;
                                for s in slices {
                                    let tris_count = s.get("tris").and_then(|v| v.as_u64())? as usize;
                                    let rgba_arr = s.get("rgba").and_then(|v| v.as_array())?;
                                    if rgba_arr.len() != 4 {
                                        return None;
                                    }
                                    let rgba = [
                                        rgba_arr[0].as_f64()? as f32,
                                        rgba_arr[1].as_f64()? as f32,
                                        rgba_arr[2].as_f64()? as f32,
                                        rgba_arr[3].as_f64()? as f32,
                                    ];
                                    let end = tri_cursor.saturating_add(tris_count);
                                    if end > mesh.indices.len() {
                                        return None;
                                    }
                                    let mut sub_verts = Vec::new();
                                    let mut sub_indices = Vec::with_capacity(tris_count);
                                    for tri in &mesh.indices[tri_cursor..end] {
                                        let base = sub_verts.len() as u32;
                                        sub_verts.push(mesh.vertices[tri[0] as usize]);
                                        sub_verts.push(mesh.vertices[tri[1] as usize]);
                                        sub_verts.push(mesh.vertices[tri[2] as usize]);
                                        sub_indices.push([base, base + 1, base + 2]);
                                    }
                                    if !sub_verts.is_empty() {
                                        out.push((
                                            mcp_cad_core::topology::TriangleMesh::new(sub_verts, sub_indices),
                                            rgba,
                                        ));
                                    }
                                    tri_cursor = end;
                                }
                                if out.is_empty() { None } else { Some(out) }
                            });

                        let anim_sidecar = stl_path.with_extension("anim.json");
                        if let Some((anim_frames, fps)) =
                            load_preview_animation_frames(&mesh, &anim_sidecar)
                        {
                            app.scene.mesh = Some(anim_frames[0].clone());
                            app.playback.set_animation(anim_frames, fps);
                            tracing::info!(
                                "Loaded startup preview animation sidecar: {:?}",
                                anim_sidecar
                            );
                        } else if let Some(colored) = colored_opt {
                            app.scene.colored_meshes = Some(colored);
                        } else {
                            app.scene.mesh = Some(mesh);
                        }
                        tracing::info!("Loaded startup STL file: {:?}", stl_path);
                    }
                    Err(e) => {
                        tracing::error!("Failed to load startup STL {:?}: {e}", stl_path);
                    }
                }
            }
        }

        let _ = mcp_cad_viewer::run_gui_app(event_loop, app);
        std::process::exit(0);
    } else {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()?;

        rt.block_on(async {
            let engine = EngineState::new()?
                .with_tool_profile(tool_profile)
                .into_shared();
            let _ = maybe_restore_saved_session(&engine);
            if let Some(port) = args.port {
                run_sse(engine, port).await?;
            } else if args.mode.to_lowercase() == "sse" {
                run_sse(engine, 8080).await?;
            } else {
                run_stdio(engine).await?;
            }
            Ok::<(), Box<dyn std::error::Error + Send + Sync>>(())
        })?;
    }

    Ok(())
}

fn transform_pos_quat(pos: [f64; 3], offset: [f64; 3], quat: [f64; 4]) -> [f64; 3] {
    let (qx, qy, qz, qw) = (quat[0], quat[1], quat[2], quat[3]);
    let rx = qy * pos[2] - qz * pos[1] + qw * pos[0];
    let ry = qz * pos[0] - qx * pos[2] + qw * pos[1];
    let rz = qx * pos[1] - qy * pos[0] + qw * pos[2];

    let cx = qy * rz - qz * ry;
    let cy = qz * rx - qx * rz;
    let cz = qx * ry - qy * rx;

    [
        pos[0] + 2.0 * cx + offset[0],
        pos[1] + 2.0 * cy + offset[1],
        pos[2] + 2.0 * cz + offset[2],
    ]
}

fn rotate_norm_quat(norm: [f64; 3], quat: [f64; 4]) -> [f64; 3] {
    let (qx, qy, qz, qw) = (quat[0], quat[1], quat[2], quat[3]);
    let rx = qy * norm[2] - qz * norm[1] + qw * norm[0];
    let ry = qz * norm[0] - qx * norm[2] + qw * norm[1];
    let rz = qx * norm[1] - qy * norm[0] + qw * norm[2];

    let cx = qy * rz - qz * ry;
    let cy = qz * rx - qx * rz;
    let cz = qx * ry - qy * rx;

    [norm[0] + 2.0 * cx, norm[1] + 2.0 * cy, norm[2] + 2.0 * cz]
}

fn load_preview_animation_frames(
    base_mesh: &mcp_cad_core::topology::TriangleMesh,
    anim_sidecar: &std::path::Path,
) -> Option<(Vec<mcp_cad_core::topology::TriangleMesh>, f32)> {
    let raw = std::fs::read_to_string(anim_sidecar).ok()?;
    let val: serde_json::Value = serde_json::from_str(&raw).ok()?;
    let fps = val.get("fps").and_then(|v| v.as_f64()).unwrap_or(30.0) as f32;
    let parts_arr = val.get("parts")?.as_array()?;
    let frames_arr = val.get("frames")?.as_array()?;
    if parts_arr.is_empty() || frames_arr.len() < 2 {
        return None;
    }

    let mut sub_meshes: Vec<mcp_cad_core::topology::TriangleMesh> =
        Vec::with_capacity(parts_arr.len());
    let mut tri_cursor = 0usize;
    for p in parts_arr {
        let tris_count = p.get("tris")?.as_u64()? as usize;
        let end = tri_cursor.saturating_add(tris_count);
        if end > base_mesh.indices.len() {
            return None;
        }
        let mut sub_verts = Vec::with_capacity(tris_count * 3);
        let mut sub_indices = Vec::with_capacity(tris_count);
        for tri in &base_mesh.indices[tri_cursor..end] {
            let base = sub_verts.len() as u32;
            sub_verts.push(base_mesh.vertices[tri[0] as usize]);
            sub_verts.push(base_mesh.vertices[tri[1] as usize]);
            sub_verts.push(base_mesh.vertices[tri[2] as usize]);
            sub_indices.push([base, base + 1, base + 2]);
        }
        sub_meshes.push(mcp_cad_core::topology::TriangleMesh::new(
            sub_verts,
            sub_indices,
        ));
        tri_cursor = end;
    }

    let mut out_frames = Vec::with_capacity(frames_arr.len());
    for frame_val in frames_arr {
        let poses = frame_val.as_array()?;
        if poses.len() != sub_meshes.len() {
            return None;
        }
        let mut combined_verts = Vec::new();
        let mut combined_indices = Vec::new();
        for (sub_mesh, pose_val) in sub_meshes.iter().zip(poses.iter()) {
            let arr = pose_val.as_array()?;
            if arr.len() != 7 {
                return None;
            }
            let pos = [arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?];
            let quat = [
                arr[3].as_f64()?,
                arr[4].as_f64()?,
                arr[5].as_f64()?,
                arr[6].as_f64()?,
            ];
            let offset = combined_verts.len() as u32;
            for v in &sub_mesh.vertices {
                combined_verts.push(mcp_cad_core::topology::Vertex {
                    position: transform_pos_quat(v.position, pos, quat),
                    normal: rotate_norm_quat(v.normal, quat),
                });
            }
            for tri in &sub_mesh.indices {
                combined_indices.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
            }
        }
        if !combined_verts.is_empty() {
            out_frames.push(mcp_cad_core::topology::TriangleMesh::new(
                combined_verts,
                combined_indices,
            ));
        }
    }

    if out_frames.len() < 2 {
        None
    } else {
        Some((out_frames, fps.max(1.0)))
    }
}
