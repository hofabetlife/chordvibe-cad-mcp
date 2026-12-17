//! Headless offscreen renderer using WGPU for CAD mesh visualization and FEA colormaps.

use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};
use base64::Engine;
use wgpu::util::DeviceExt;
use mcp_cad_core::part::Part;
use mcp_cad_core::tessellation::{TessellationQuality, TessellationSettings};
use mcp_cad_core::topology::TriangleMesh;

use crate::camera::{CameraPreset, OrbitCamera};
use crate::error::ViewerError;
use crate::shader::{
    CadVertex, FeaVertex, MaterialUniform, WireframeUniform, CAD_SHADER_WGSL,
    FEA_HEATMAP_SHADER_WGSL, WIREFRAME_SHADER_WGSL,
};
use crate::clip_cap::build_clip_cap_geometry;
use crate::software::{
    render_cad_mesh_png_cpu, render_cad_mesh_with_cap_png_cpu, render_fea_heatmap_with_cap_png_cpu,
};
use crate::window::extract_wireframe_indices;

/// Default width in pixels for offscreen rendering.
pub const DEFAULT_RENDER_WIDTH: u32 = 800;
/// Default height in pixels for offscreen rendering.
pub const DEFAULT_RENDER_HEIGHT: u32 = 600;

/// Axis-aligned mid-plane presets for cross-section clipping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClipPlanePreset {
    /// Cut at the X bounding-box midpoint with normal `[1, 0, 0]` (keeps `x <= mid_x`).
    MidX,
    /// Cut at the Y bounding-box midpoint with normal `[0, 1, 0]` (keeps `y <= mid_y`).
    MidY,
    /// Cut at the Z bounding-box midpoint with normal `[0, 0, 1]` (keeps `z <= mid_z`).
    MidZ,
}

/// Geometric cross-section clipping plane keeping the half-space `(p - origin) · normal <= 0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClipPlane {
    /// Point on the clipping plane in world coordinates (SI meters).
    pub origin: [f64; 3],
    /// Unit normal vector pointing toward the discarded half-space.
    pub normal: [f64; 3],
}

impl ClipPlane {
    /// Constructs a normalized clipping plane, rejecting zero or non-finite normals.
    pub fn new(origin: [f64; 3], normal: [f64; 3]) -> Result<Self, ViewerError> {
        if !origin.iter().all(|v| v.is_finite()) || !normal.iter().all(|v| v.is_finite()) {
            return Err(ViewerError::Internal(
                "Clip plane origin and normal must be finite numbers".to_string(),
            ));
        }
        let len_sq = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
        if len_sq <= 1e-24 {
            return Err(ViewerError::Internal(
                "Clip plane normal must be non-zero".to_string(),
            ));
        }
        let inv = len_sq.sqrt().recip();
        Ok(Self {
            origin,
            normal: [normal[0] * inv, normal[1] * inv, normal[2] * inv],
        })
    }

    /// Resolves a mid-plane preset from a mesh bounding box `[min, max]`.
    pub fn from_preset_bbox(preset: ClipPlanePreset, min: [f64; 3], max: [f64; 3]) -> Self {
        let origin = [
            (min[0] + max[0]) * 0.5,
            (min[1] + max[1]) * 0.5,
            (min[2] + max[2]) * 0.5,
        ];
        let normal = match preset {
            ClipPlanePreset::MidX => [1.0, 0.0, 0.0],
            ClipPlanePreset::MidY => [0.0, 1.0, 0.0],
            ClipPlanePreset::MidZ => [0.0, 0.0, 1.0],
        };
        Self { origin, normal }
    }

    #[inline]
    pub(crate) fn signed_distance(&self, p: [f64; 3]) -> f64 {
        (p[0] - self.origin[0]) * self.normal[0]
            + (p[1] - self.origin[1]) * self.normal[1]
            + (p[2] - self.origin[2]) * self.normal[2]
    }
}

/// Input specification for an optional cross-section clipping plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClipPlaneInput {
    Preset(ClipPlanePreset),
    Plane(ClipPlane),
}

impl ClipPlaneInput {
    /// Resolves this input against a bounding box `[min, max]` in SI meters.
    pub fn resolve(&self, min: [f64; 3], max: [f64; 3]) -> ClipPlane {
        match *self {
            Self::Preset(preset) => ClipPlane::from_preset_bbox(preset, min, max),
            Self::Plane(plane) => plane,
        }
    }
}

/// Camera specification for offscreen viewport rendering.
#[derive(Debug, Clone, PartialEq)]
pub enum ViewportCameraSpec {
    /// Standard CAD viewpoint preset auto-fitted to the mesh bounding box.
    Preset(CameraPreset),
    /// Spherical orbit angles (degrees) + zoom multiplier (`1.0` = default fit) auto-fitted to the mesh.
    Orbit {
        azimuth_deg: f32,
        elevation_deg: f32,
        zoom: f32,
    },
    /// Explicit eye position and optional target (defaults to mesh bounding-box center) in SI meters.
    EyeTarget {
        eye: [f32; 3],
        target: Option<[f32; 3]>,
    },
    /// Arbitrary pre-configured [`OrbitCamera`] used directly.
    Custom(OrbitCamera),
}

impl Default for ViewportCameraSpec {
    fn default() -> Self {
        Self::Preset(CameraPreset::Isometric)
    }
}

/// Output layout mode for viewport rendering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ViewportLayoutMode {
    /// Single full-resolution viewport.
    #[default]
    Single,
    /// 2x2 CAD engineering sheet `[Isometric, Front; Top, Right]` with grid dividers, labels, and scale bar.
    Multiview2x2,
}

/// 3D engineering annotation overlaid onto rendered viewport images when `show_annotations` is true.
#[derive(Debug, Clone, PartialEq)]
pub enum ViewportAnnotation {
    /// Constrained / fixed support marker (drawn as a vivid green support triangle & crosshair).
    FixedConstraint {
        position: [f64; 3],
        normal: [f64; 3],
    },
    /// Applied force/load vector arrow (drawn in vivid orange-red with optional label).
    ForceVector {
        origin: [f64; 3],
        direction: [f64; 3],
        label: Option<String>,
    },
    /// Kinematic joint axis & anchor marker (drawn as a dashed cyan axis line & diamond marker).
    JointAxis {
        origin: [f64; 3],
        axis: [f64; 3],
        kind: String,
    },
}

/// Optional von Mises stress colorbar legend drawn onto FEA heatmap PNG renders.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeaColorbarLegend {
    /// Minimum stress value at the bottom (blue) end of the scale in MPa.
    pub min_mpa: f64,
    /// Maximum stress value at the top (red) end of the scale in MPa.
    pub max_mpa: f64,
    /// Optional material yield strength in MPa (displayed when space permits).
    pub yield_strength_mpa: Option<f64>,
    /// Optional factor of safety (`yield_strength / max_stress`).
    pub safety_factor: Option<f64>,
}

/// A triangular CAD mesh paired with an RGBA display color for multi-part rendering.
#[derive(Debug, Clone, Copy)]
pub struct ColoredMeshPart<'a> {
    pub mesh: &'a TriangleMesh,
    pub color: [f32; 4],
}

/// Unified rendering options for `capture_viewport` and `get_fea_heatmap_image`.
#[derive(Debug, Clone, Default)]
pub struct ViewportRenderOptions {
    pub camera: ViewportCameraSpec,
    pub debug_mode: DebugRenderMode,
    pub layout: ViewportLayoutMode,
    pub clip_plane: Option<ClipPlaneInput>,
    pub annotations: Vec<ViewportAnnotation>,
    pub show_annotations: bool,
    pub fea_legend: Option<FeaColorbarLegend>,
}

/// Debug rendering modes for geometry inspection and defect audit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DebugRenderMode {
    #[default]
    None,
    /// Triangle wireframe lines over solid fill
    Wireframe,
    /// Surface normals mapped to RGB color
    Normals,
    /// Inverted backfaces highlighted in vivid magenta
    Backfaces,
    /// Open boundary edges and non-manifold edges highlighted in vivid amber-yellow
    BoundaryEdges,
    /// Pure per-facet flat shading without normal smoothing
    FlatShading,
}

impl DebugRenderMode {
    pub fn parse(s: Option<&str>) -> Self {
        match s.map(|v| v.to_lowercase()).as_deref() {
            Some("wireframe") | Some("shaded_wireframe") => Self::Wireframe,
            Some("normals") => Self::Normals,
            Some("backfaces") => Self::Backfaces,
            Some("boundary_edges") | Some("boundary") => Self::BoundaryEdges,
            Some("flat_shading") | Some("flat") => Self::FlatShading,
            _ => Self::None,
        }
    }
}

/// Extracts edge indices that do not belong to exactly 2 triangles after spatial vertex welding
/// (true open boundary edges and non-manifold edges, excluding split-normal CAD creases).
pub fn extract_boundary_indices(mesh: &TriangleMesh) -> Vec<u32> {
    use std::collections::HashMap;
    if mesh.vertices.is_empty() || mesh.indices.is_empty() {
        return Vec::new();
    }

    let aabb = mesh.bounding_box();
    let dims = aabb.dimensions();
    let diag = (dims[0] * dims[0] + dims[1] * dims[1] + dims[2] * dims[2]).sqrt();
    let weld_eps = (diag * 1e-7).max(1e-12);
    let weld_scale = 1.0 / weld_eps;
    let weld_eps_sq = weld_eps * weld_eps;

    let mut cell_to_welded: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let mut vertex_to_welded: Vec<u32> = Vec::with_capacity(mesh.vertices.len());
    let mut welded_positions: Vec<[f64; 3]> = Vec::new();

    for v in &mesh.vertices {
        let p = v.position;
        let base_cell = [
            (p[0] * weld_scale).round() as i64,
            (p[1] * weld_scale).round() as i64,
            (p[2] * weld_scale).round() as i64,
        ];
        let mut found_idx = None;
        'search: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let cell = [base_cell[0] + dx, base_cell[1] + dy, base_cell[2] + dz];
                    if let Some(cands) = cell_to_welded.get(&cell) {
                        for &cand in cands {
                            let cp = welded_positions[cand as usize];
                            let d2 = (cp[0] - p[0]).powi(2)
                                + (cp[1] - p[1]).powi(2)
                                + (cp[2] - p[2]).powi(2);
                            if d2 <= weld_eps_sq {
                                found_idx = Some(cand);
                                break 'search;
                            }
                        }
                    }
                }
            }
        }
        let w_idx = match found_idx {
            Some(idx) => idx,
            None => {
                let idx = welded_positions.len() as u32;
                cell_to_welded.entry(base_cell).or_default().push(idx);
                welded_positions.push(p);
                idx
            }
        };
        vertex_to_welded.push(w_idx);
    }

    let mut edge_counts: HashMap<(u32, u32), (usize, (u32, u32))> = HashMap::new();
    for tri in &mesh.indices {
        for &(orig_u, orig_v) in &[(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
            let wu = vertex_to_welded[orig_u as usize];
            let wv = vertex_to_welded[orig_v as usize];
            if wu == wv {
                continue;
            }
            let key = if wu < wv { (wu, wv) } else { (wv, wu) };
            let entry = edge_counts.entry(key).or_insert((0, (orig_u, orig_v)));
            entry.0 += 1;
        }
    }

    let mut line_indices = Vec::new();
    for (_welded_edge, (count, (orig_u, orig_v))) in edge_counts {
        if count != 2 {
            line_indices.push(orig_u);
            line_indices.push(orig_v);
        }
    }
    line_indices
}

/// Serializes WGPU instance/adapter/device initialization across threads to prevent
/// Windows DX12/Vulkan driver contention deadlocks during parallel test runs.
static WGPU_INIT_LOCK: Mutex<()> = Mutex::new(());
/// Process-wide shared offscreen renderer reused by [`OffscreenRenderer::shared`].
static SHARED_RENDERER: Mutex<Option<Arc<OffscreenRenderer>>> = Mutex::new(None);

/// Internal GPU state when WGPU initialization succeeds.
struct WgpuOffscreenState {
    /// WGPU Logical Device.
    device: wgpu::Device,
    /// WGPU Command Queue.
    queue: wgpu::Queue,
    /// Serializes GPU render/readback passes on a shared device.
    render_lock: Mutex<()>,
    /// Render pipeline for standard CAD solid shading.
    cad_pipeline: wgpu::RenderPipeline,
    /// Bind group layout for CAD uniforms.
    cad_bind_group_layout: wgpu::BindGroupLayout,
    /// Render pipeline for FEA stress heatmap rendering.
    fea_pipeline: wgpu::RenderPipeline,
    /// Bind group layout for FEA uniforms.
    fea_bind_group_layout: wgpu::BindGroupLayout,
    /// Render pipeline for wireframe and boundary line overlay.
    wireframe_pipeline: wgpu::RenderPipeline,
    /// Bind group layout for wireframe uniforms.
    wireframe_bind_group_layout: wgpu::BindGroupLayout,
}

/// Active rendering backend selected by [`OffscreenRenderer`].
enum OffscreenBackend {
    /// Hardware or software WGPU backend (DirectX 12, Vulkan/Lavapipe, Metal, WARP).
    Wgpu(Box<WgpuOffscreenState>),
    /// Pure-Rust CPU software rasterizer fallback when no WGPU adapter/device is available (`ADR-003`).
    SoftwareCpu,
}

/// Headless offscreen renderer for capturing PNG snapshots and Base64 images.
///
/// Uses WGPU when a hardware or software GPU adapter (DirectX 12, Vulkan/Lavapipe, Metal, WARP)
/// is available, and automatically falls back to a Pure-Rust CPU software rasterizer (`ADR-003`)
/// in minimal headless containers without GPU or Vulkan ICDs.
pub struct OffscreenRenderer {
    backend: OffscreenBackend,
}

impl OffscreenRenderer {
    /// Creates an [`OffscreenRenderer`] explicitly using the Pure-Rust software CPU rasterizer.
    ///
    /// Useful for deterministic headless testing and environments where GPU probing should be bypassed.
    pub fn new_software_cpu() -> Self {
        Self {
            backend: OffscreenBackend::SoftwareCpu,
        }
    }

    /// Returns `true` if this renderer is using the Pure-Rust software CPU fallback backend.
    pub fn is_software_cpu(&self) -> bool {
        matches!(self.backend, OffscreenBackend::SoftwareCpu)
    }

    /// Returns a human-readable identifier of the active rendering backend (`"wgpu"` or `"software_cpu"`).
    pub fn backend_name(&self) -> &'static str {
        match self.backend {
            OffscreenBackend::Wgpu(_) => "wgpu",
            OffscreenBackend::SoftwareCpu => "software_cpu",
        }
    }

    /// Returns a reference to the underlying WGPU logical device, if the WGPU backend is active.
    pub fn device(&self) -> Option<&wgpu::Device> {
        match &self.backend {
            OffscreenBackend::Wgpu(state) => Some(&state.device),
            OffscreenBackend::SoftwareCpu => None,
        }
    }

    /// Returns a reference to the underlying WGPU command queue, if the WGPU backend is active.
    pub fn queue(&self) -> Option<&wgpu::Queue> {
        match &self.backend {
            OffscreenBackend::Wgpu(state) => Some(&state.queue),
            OffscreenBackend::SoftwareCpu => None,
        }
    }

    /// Initializes a new headless OffscreenRenderer instance.
    ///
    /// Discovers an available GPU adapter (DirectX 12, Vulkan/Lavapipe, Metal, or software WARP)
    /// without requiring an OS display window. If no WGPU adapter or device is available (or if
    /// `MCP_CAD_FORCE_CPU_RENDERER=1` is set), automatically falls back to the built-in Pure-Rust
    /// software CPU rasterizer (`ADR-003`).
    pub fn new() -> Result<Self, ViewerError> {
        let force_cpu = std::env::var("MCP_CAD_FORCE_CPU_RENDERER")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        if force_cpu {
            return Ok(Self::new_software_cpu());
        }

        let _init_guard = WGPU_INIT_LOCK.lock().unwrap_or_else(|e| e.into_inner());

        match Self::try_init_wgpu() {
            Some(wgpu_state) => Ok(Self {
                backend: OffscreenBackend::Wgpu(Box::new(wgpu_state)),
            }),
            None => Ok(Self {
                backend: OffscreenBackend::SoftwareCpu,
            }),
        }
    }

    /// Attempts to initialize the WGPU backend; returns `None` when no adapter or device is available.
    fn try_init_wgpu() -> Option<WgpuOffscreenState> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::all(),
            ..Default::default()
        });

        let adapter = pollster::block_on(async {
            // First attempt: High performance discrete GPU
            if let Some(adapter) = instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::HighPerformance,
                    force_fallback_adapter: false,
                    compatible_surface: None,
                })
                .await
            {
                return Some(adapter);
            }

            // Second attempt: Default adapter
            if let Some(adapter) = instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::None,
                    force_fallback_adapter: false,
                    compatible_surface: None,
                })
                .await
            {
                return Some(adapter);
            }

            // Third attempt: Fallback software rasterizer (e.g. WARP on Windows, Lavapipe on Linux)
            instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::None,
                    force_fallback_adapter: true,
                    compatible_surface: None,
                })
                .await
        })?;

        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: Some("MCP-CAD Headless Device"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::default(),
                memory_hints: wgpu::MemoryHints::Performance,
            },
            None,
        ))
        .ok()?;

        // 1. Build CAD Pipeline
        let cad_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("CAD Shader Module"),
            source: wgpu::ShaderSource::Wgsl(CAD_SHADER_WGSL.into()),
        });

        let cad_bind_group_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("CAD Bind Group Layout"),
                entries: &[
                    // Camera uniform
                    wgpu::BindGroupLayoutEntry {
                        binding: 0,
                        visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                    // Material uniform
                    wgpu::BindGroupLayoutEntry {
                        binding: 1,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                ],
            });

        let cad_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("CAD Pipeline Layout"),
            bind_group_layouts: &[&cad_bind_group_layout],
            push_constant_ranges: &[],
        });

        let cad_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("CAD Render Pipeline"),
            layout: Some(&cad_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &cad_shader,
                entry_point: "vs_main",
                buffers: &[CadVertex::LAYOUT],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &cad_shader,
                entry_point: "fs_main",
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba8Unorm,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None, // Two-sided rendering for robust CAD viewing
                polygon_mode: wgpu::PolygonMode::Fill,
                unclipped_depth: false,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth24Plus,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        // 2. Build FEA Heatmap Pipeline
        let fea_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("FEA Heatmap Shader Module"),
            source: wgpu::ShaderSource::Wgsl(FEA_HEATMAP_SHADER_WGSL.into()),
        });

        let fea_bind_group_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("FEA Bind Group Layout"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                }],
            });

        let fea_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("FEA Pipeline Layout"),
            bind_group_layouts: &[&fea_bind_group_layout],
            push_constant_ranges: &[],
        });

        let fea_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("FEA Render Pipeline"),
            layout: Some(&fea_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &fea_shader,
                entry_point: "vs_main",
                buffers: &[FeaVertex::LAYOUT],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &fea_shader,
                entry_point: "fs_main",
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba8Unorm,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                polygon_mode: wgpu::PolygonMode::Fill,
                unclipped_depth: false,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth24Plus,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        // 3. Build Wireframe / Line Overlay Pipeline
        let wireframe_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("Wireframe Shader Module"),
            source: wgpu::ShaderSource::Wgsl(WIREFRAME_SHADER_WGSL.into()),
        });

        let wireframe_bind_group_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("Wireframe Bind Group Layout"),
                entries: &[
                    wgpu::BindGroupLayoutEntry {
                        binding: 0,
                        visibility: wgpu::ShaderStages::VERTEX,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                    wgpu::BindGroupLayoutEntry {
                        binding: 1,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                ],
            });

        let wireframe_pipeline_layout =
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("Wireframe Pipeline Layout"),
                bind_group_layouts: &[&wireframe_bind_group_layout],
                push_constant_ranges: &[],
            });

        let wireframe_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("Wireframe Render Pipeline"),
            layout: Some(&wireframe_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &wireframe_shader,
                entry_point: "vs_main",
                buffers: &[CadVertex::LAYOUT],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &wireframe_shader,
                entry_point: "fs_main",
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba8Unorm,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                polygon_mode: wgpu::PolygonMode::Fill,
                unclipped_depth: false,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth24Plus,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState {
                    constant: -2,
                    slope_scale: -2.0,
                    clamp: 0.0,
                },
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Some(WgpuOffscreenState {
            device,
            queue,
            render_lock: Mutex::new(()),
            cad_pipeline,
            cad_bind_group_layout,
            fea_pipeline,
            fea_bind_group_layout,
            wireframe_pipeline,
            wireframe_bind_group_layout,
        })
    }

    /// Returns a process-wide shared [`OffscreenRenderer`] instance, initializing it once on
    /// first use.
    ///
    /// Sharing a single GPU device across server states and parallel test threads avoids
    /// concurrent DX12/Vulkan device creation and destruction deadlocks on Windows while
    /// keeping render calls serialized via `render_lock`.
    pub fn shared() -> Result<Arc<Self>, ViewerError> {
        let mut slot = SHARED_RENDERER.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(existing) = slot.as_ref() {
            return Ok(Arc::clone(existing));
        }
        let created = Arc::new(Self::new()?);
        *slot = Some(Arc::clone(&created));
        Ok(created)
    }

    /// Renders a triangular solid CAD mesh into PNG encoded bytes.
    pub fn render_mesh_png(
        &self,
        mesh: &TriangleMesh,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        self.render_mesh_png_with_material(mesh, camera_preset, MaterialUniform::default(), width, height)
    }

    /// Renders a triangular solid CAD mesh with a custom material uniform into PNG encoded bytes.
    pub fn render_mesh_png_with_material(
        &self,
        mesh: &TriangleMesh,
        camera_preset: CameraPreset,
        material: MaterialUniform,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }

        let camera = Self::resolve_camera_for_mesh(
            &ViewportCameraSpec::Preset(camera_preset),
            mesh,
            width,
            height,
        );
        self.render_mesh_png_with_camera(mesh, &camera, material, None, width, height)
    }

    /// Renders a triangular solid CAD mesh from an arbitrary [`OrbitCamera`] into PNG bytes.
    pub fn render_mesh_png_with_camera(
        &self,
        mesh: &TriangleMesh,
        camera: &OrbitCamera,
        material: MaterialUniform,
        line_overlay: Option<(&[u32], [f32; 4])>,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }

        let cad_vertices: Vec<CadVertex> = mesh
            .vertices
            .iter()
            .map(|v| {
                CadVertex::new(
                    [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                    [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                )
            })
            .collect();

        self.render_cad_buffers_png(
            &cad_vertices,
            &mesh.indices,
            None,
            camera,
            material,
            line_overlay,
            width,
            height,
        )
    }

    /// Internal CAD render helper operating on prebuilt `CadVertex` and triangle slices.
    #[allow(clippy::too_many_arguments)]
    fn render_cad_buffers_png(
        &self,
        cad_vertices: &[CadVertex],
        indices: &[[u32; 3]],
        cap: Option<(&[CadVertex], &[[u32; 3]], MaterialUniform)>,
        camera: &OrbitCamera,
        material: MaterialUniform,
        line_overlay: Option<(&[u32], [f32; 4])>,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let camera_uniform = camera.build_uniform();

        match &self.backend {
            OffscreenBackend::SoftwareCpu => render_cad_mesh_with_cap_png_cpu(
                cad_vertices,
                indices,
                cap,
                &camera_uniform,
                material,
                line_overlay.filter(|(l, _)| !l.is_empty()),
                width,
                height,
            ),
            OffscreenBackend::Wgpu(gpu) => {
                let flat_indices: Vec<u32> =
                    indices.iter().flat_map(|tri| tri.iter().copied()).collect();

                let vertex_buffer = if cad_vertices.is_empty() {
                    let dummy = [CadVertex::new([0.0; 3], [0.0, 1.0, 0.0])];
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("CAD Empty Vertex Buffer"),
                            contents: bytemuck::cast_slice(&dummy),
                            usage: wgpu::BufferUsages::VERTEX,
                        })
                } else {
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("CAD Vertex Buffer"),
                            contents: bytemuck::cast_slice(cad_vertices),
                            usage: wgpu::BufferUsages::VERTEX,
                        })
                };

                let index_buffer = if flat_indices.is_empty() {
                    let dummy = [0u32; 3];
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("CAD Empty Index Buffer"),
                            contents: bytemuck::cast_slice(&dummy),
                            usage: wgpu::BufferUsages::INDEX,
                        })
                } else {
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("CAD Index Buffer"),
                            contents: bytemuck::cast_slice(&flat_indices),
                            usage: wgpu::BufferUsages::INDEX,
                        })
                };

                let camera_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("CAD Camera Uniform Buffer"),
                        contents: bytemuck::bytes_of(&camera_uniform),
                        usage: wgpu::BufferUsages::UNIFORM,
                    });

                let material_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("CAD Material Uniform Buffer"),
                        contents: bytemuck::bytes_of(&material),
                        usage: wgpu::BufferUsages::UNIFORM,
                    });

                let cad_bind_group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("CAD Draw Bind Group"),
                    layout: &gpu.cad_bind_group_layout,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: camera_buffer.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: material_buffer.as_entire_binding(),
                        },
                    ],
                });

                let line_overlay_data = if let Some((lines, line_color)) = line_overlay {
                    if !lines.is_empty() && !cad_vertices.is_empty() {
                        let line_ib = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("CAD Line Index Buffer"),
                                contents: bytemuck::cast_slice(lines),
                                usage: wgpu::BufferUsages::INDEX,
                            });
                        let wire_uniform = WireframeUniform { color: line_color };
                        let wire_buffer = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("CAD Wireframe Uniform Buffer"),
                                contents: bytemuck::bytes_of(&wire_uniform),
                                usage: wgpu::BufferUsages::UNIFORM,
                            });
                        let line_bg = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("CAD Line Bind Group"),
                            layout: &gpu.wireframe_bind_group_layout,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: camera_buffer.as_entire_binding(),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: wire_buffer.as_entire_binding(),
                                },
                            ],
                        });
                        Some((line_bg, line_ib, lines.len() as u32))
                    } else {
                        None
                    }
                } else {
                    None
                };

                let cap_gpu_data = if let Some((cap_verts, cap_tris, cap_mat)) = cap {
                    if !cap_verts.is_empty() && !cap_tris.is_empty() {
                        let cap_flat: Vec<u32> =
                            cap_tris.iter().flat_map(|tri| tri.iter().copied()).collect();
                        let cap_vb =
                            gpu.device
                                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                    label: Some("CAD Cap Vertex Buffer"),
                                    contents: bytemuck::cast_slice(cap_verts),
                                    usage: wgpu::BufferUsages::VERTEX,
                                });
                        let cap_ib =
                            gpu.device
                                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                    label: Some("CAD Cap Index Buffer"),
                                    contents: bytemuck::cast_slice(&cap_flat),
                                    usage: wgpu::BufferUsages::INDEX,
                                });
                        let cap_mat_buf =
                            gpu.device
                                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                    label: Some("CAD Cap Material Uniform Buffer"),
                                    contents: bytemuck::bytes_of(&cap_mat),
                                    usage: wgpu::BufferUsages::UNIFORM,
                                });
                        let cap_bg = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("CAD Cap Draw Bind Group"),
                            layout: &gpu.cad_bind_group_layout,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: camera_buffer.as_entire_binding(),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: cap_mat_buf.as_entire_binding(),
                                },
                            ],
                        });
                        Some((cap_vb, cap_ib, cap_flat.len() as u32, cap_bg))
                    } else {
                        None
                    }
                } else {
                    None
                };

                let cap_param = cap_gpu_data
                    .as_ref()
                    .map(|(vb, ib, count, bg)| (&gpu.cad_pipeline, bg, vb, ib, *count));

                let line_param = line_overlay_data
                    .as_ref()
                    .map(|(bg, ib, count)| (&gpu.wireframe_pipeline, bg, None, ib, *count));

                Self::execute_render_pass(
                    gpu,
                    &gpu.cad_pipeline,
                    &cad_bind_group,
                    &vertex_buffer,
                    &index_buffer,
                    flat_indices.len() as u32,
                    cap_param,
                    line_param,
                    width,
                    height,
                )
            }
        }
    }

    /// Resolves a [`ViewportCameraSpec`] against a mesh's bounding box and viewport dimensions.
    pub fn resolve_camera_for_mesh(
        spec: &ViewportCameraSpec,
        mesh: &TriangleMesh,
        width: u32,
        height: u32,
    ) -> OrbitCamera {
        let bbox = mesh.bounding_box();
        let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
        let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];
        Self::resolve_camera_for_bbox(spec, min_f32, max_f32, width, height)
    }

    fn resolve_camera_for_bbox(
        spec: &ViewportCameraSpec,
        min_f32: [f32; 3],
        max_f32: [f32; 3],
        width: u32,
        height: u32,
    ) -> OrbitCamera {
        let aspect = (width as f32) / (height.max(1) as f32);
        match spec {
            ViewportCameraSpec::Preset(preset) => {
                let mut camera = OrbitCamera::from_preset(*preset, [0.0, 0.0, 0.0], 5.0, aspect);
                camera.fit_bounding_box(min_f32, max_f32);
                camera
            }
            ViewportCameraSpec::Orbit {
                azimuth_deg,
                elevation_deg,
                zoom,
            } => {
                let mut camera = OrbitCamera::from_azimuth_elevation(
                    [0.0, 0.0, 0.0],
                    5.0,
                    aspect,
                    *azimuth_deg,
                    *elevation_deg,
                );
                camera.fit_bounding_box(min_f32, max_f32);
                let z = zoom.max(1e-4);
                if (z - 1.0).abs() > 1e-6 {
                    camera.zoom_by(1.0 / z);
                }
                camera
            }
            ViewportCameraSpec::EyeTarget { eye, target } => {
                let center = [
                    (min_f32[0] + max_f32[0]) * 0.5,
                    (min_f32[1] + max_f32[1]) * 0.5,
                    (min_f32[2] + max_f32[2]) * 0.5,
                ];
                OrbitCamera::from_eye_target(*eye, target.unwrap_or(center), aspect)
            }
            ViewportCameraSpec::Custom(cam) => {
                let mut c = cam.clone();
                c.aspect = aspect.max(0.001);
                c
            }
        }
    }

    /// Renders a triangular solid CAD mesh in a specified debug visualization mode.
    pub fn render_mesh_png_debug(
        &self,
        mesh: &TriangleMesh,
        camera_preset: CameraPreset,
        mode: DebugRenderMode,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }

        let bbox = mesh.bounding_box();
        let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
        let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];
        let mut camera = OrbitCamera::from_preset(
            camera_preset,
            [0.0, 0.0, 0.0],
            5.0,
            width as f32 / height as f32,
        );
        camera.fit_bounding_box(min_f32, max_f32);
        let camera_uniform = camera.build_uniform();

        let cad_vertices: Vec<CadVertex> = mesh
            .vertices
            .iter()
            .map(|v| {
                CadVertex::new(
                    [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                    [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                )
            })
            .collect();

        let (material, line_indices_opt, line_color) = match mode {
            DebugRenderMode::None => (
                MaterialUniform {
                    color: [0.72, 0.77, 0.84, 1.0],
                    debug_mode: 0,
                    _pad0: 0,
                    _pad1: 0,
                    _pad2: 0,
                },
                None,
                [0.0; 4],
            ),
            DebugRenderMode::Normals => (
                MaterialUniform {
                    color: [1.0, 1.0, 1.0, 1.0],
                    debug_mode: 2,
                    _pad0: 0,
                    _pad1: 0,
                    _pad2: 0,
                },
                None,
                [0.0; 4],
            ),
            DebugRenderMode::Backfaces => (
                MaterialUniform {
                    color: [0.72, 0.77, 0.84, 1.0],
                    debug_mode: 3,
                    _pad0: 0,
                    _pad1: 0,
                    _pad2: 0,
                },
                None,
                [0.0; 4],
            ),
            DebugRenderMode::FlatShading => (
                MaterialUniform {
                    color: [0.72, 0.77, 0.84, 1.0],
                    debug_mode: 4,
                    _pad0: 0,
                    _pad1: 0,
                    _pad2: 0,
                },
                None,
                [0.0; 4],
            ),
            DebugRenderMode::Wireframe => (
                MaterialUniform {
                    color: [0.65, 0.70, 0.78, 1.0],
                    debug_mode: 0,
                    _pad0: 0,
                    _pad1: 0,
                    _pad2: 0,
                },
                Some(extract_wireframe_indices(&mesh.indices)),
                [0.05, 0.08, 0.12, 1.0],
            ),
            DebugRenderMode::BoundaryEdges => (
                MaterialUniform {
                    color: [0.25, 0.28, 0.32, 1.0],
                    debug_mode: 0,
                    _pad0: 0,
                    _pad1: 0,
                    _pad2: 0,
                },
                Some(extract_boundary_indices(mesh)),
                [1.0, 0.85, 0.0, 1.0],
            ),
        };

        match &self.backend {
            OffscreenBackend::SoftwareCpu => {
                let line_overlay = line_indices_opt
                    .as_deref()
                    .filter(|l| !l.is_empty())
                    .map(|l| (l, line_color));
                render_cad_mesh_png_cpu(
                    &cad_vertices,
                    &mesh.indices,
                    &camera_uniform,
                    material,
                    line_overlay,
                    width,
                    height,
                )
            }
            OffscreenBackend::Wgpu(gpu) => {
                let flat_indices: Vec<u32> = mesh
                    .indices
                    .iter()
                    .flat_map(|tri| tri.iter().copied())
                    .collect();

                let vertex_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("CAD Debug Vertex Buffer"),
                        contents: bytemuck::cast_slice(&cad_vertices),
                        usage: wgpu::BufferUsages::VERTEX,
                    });

                let index_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("CAD Debug Index Buffer"),
                        contents: bytemuck::cast_slice(&flat_indices),
                        usage: wgpu::BufferUsages::INDEX,
                    });

                let camera_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("CAD Debug Camera Uniform Buffer"),
                        contents: bytemuck::bytes_of(&camera_uniform),
                        usage: wgpu::BufferUsages::UNIFORM,
                    });

                let material_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("CAD Debug Material Uniform Buffer"),
                        contents: bytemuck::bytes_of(&material),
                        usage: wgpu::BufferUsages::UNIFORM,
                    });

                let cad_bind_group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("CAD Debug Draw Bind Group"),
                    layout: &gpu.cad_bind_group_layout,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: camera_buffer.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: material_buffer.as_entire_binding(),
                        },
                    ],
                });

                let line_overlay_data = if let Some(ref lines) = line_indices_opt {
                    if !lines.is_empty() {
                        let line_ib = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("CAD Debug Line Index Buffer"),
                                contents: bytemuck::cast_slice(lines),
                                usage: wgpu::BufferUsages::INDEX,
                            });
                        let wire_uniform = WireframeUniform { color: line_color };
                        let wire_buffer = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("CAD Debug Wireframe Uniform Buffer"),
                                contents: bytemuck::bytes_of(&wire_uniform),
                                usage: wgpu::BufferUsages::UNIFORM,
                            });
                        let line_bg = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("CAD Debug Line Bind Group"),
                            layout: &gpu.wireframe_bind_group_layout,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: camera_buffer.as_entire_binding(),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: wire_buffer.as_entire_binding(),
                                },
                            ],
                        });
                        Some((line_bg, line_ib, lines.len() as u32))
                    } else {
                        None
                    }
                } else {
                    None
                };

                let line_param = line_overlay_data
                    .as_ref()
                    .map(|(bg, ib, count)| (&gpu.wireframe_pipeline, bg, None, ib, *count));

                Self::execute_render_pass(
                    gpu,
                    &gpu.cad_pipeline,
                    &cad_bind_group,
                    &vertex_buffer,
                    &index_buffer,
                    flat_indices.len() as u32,
                    None,
                    line_param,
                    width,
                    height,
                )
            }
        }
    }

    /// Helper to render CAD mesh in debug mode directly to a Base64 encoded PNG string.
    pub fn render_mesh_base64_debug(
        &self,
        mesh: &TriangleMesh,
        camera_preset: CameraPreset,
        mode: DebugRenderMode,
        width: u32,
        height: u32,
    ) -> Result<String, ViewerError> {
        let png = self.render_mesh_png_debug(mesh, camera_preset, mode, width, height)?;
        self.render_to_base64(&png)
    }

    /// Renders a CAD `Part` with the specified tessellation quality into PNG encoded bytes.
    pub fn render_part_png(
        &self,
        part: &mut Part,
        quality: TessellationQuality,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let mesh = part.tessellate_quality(quality)?;
        self.render_mesh_png(mesh, camera_preset, width, height)
    }

    /// Renders a CAD `Part` with explicit adaptive tessellation settings into PNG encoded bytes.
    pub fn render_part_png_with_settings(
        &self,
        part: &mut Part,
        settings: &TessellationSettings,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let mesh = part.tessellate(settings)?;
        self.render_mesh_png(mesh, camera_preset, width, height)
    }

    /// Renders a CAD `Part` with the specified tessellation quality into a Base64 encoded PNG string.
    pub fn render_part_base64(
        &self,
        part: &mut Part,
        quality: TessellationQuality,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<String, ViewerError> {
        let png = self.render_part_png(part, quality, camera_preset, width, height)?;
        self.render_to_base64(&png)
    }

    /// Renders a fast preview snapshot (TessellationQuality::Coarse) of a CAD `Part`.
    pub fn render_part_preview_coarse(
        &self,
        part: &mut Part,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        self.render_part_png(part, TessellationQuality::Coarse, camera_preset, width, height)
    }

    /// Renders a high-detail snapshot (TessellationQuality::Fine) of a CAD `Part`.
    pub fn render_part_snapshot_fine(
        &self,
        part: &mut Part,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        self.render_part_png(part, TessellationQuality::Fine, camera_preset, width, height)
    }

    /// Renders a CAD `Part` with tessellation quality without modifying the part's internal cache.
    pub fn render_part_immutable_png(
        &self,
        part: &Part,
        quality: TessellationQuality,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let settings = TessellationSettings::from(quality);
        let mesh = if !part.dag.nodes.is_empty() {
            part.dag.evaluate_with_settings(&settings)?
        } else {
            part.mesh().clone()
        };
        self.render_mesh_png(&mesh, camera_preset, width, height)
    }

    /// Renders a CAD `Part` evaluated at `quality` colored by FEA normalized stress scalars into PNG bytes.
    pub fn render_part_fea_heatmap_png(
        &self,
        part: &mut Part,
        quality: TessellationQuality,
        stress_scalars: &[f32],
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let mesh = part.tessellate_quality(quality)?;
        self.render_fea_heatmap_png(mesh, stress_scalars, camera_preset, width, height)
    }

    /// Renders a triangular mesh colored by normalized FEA stress scalars [0.0, 1.0] into PNG bytes.
    pub fn render_fea_heatmap_png(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: &[f32],
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }
        if stress_scalars.len() != mesh.vertices.len() {
            return Err(ViewerError::StressScalarMismatch {
                expected: mesh.vertices.len(),
                actual: stress_scalars.len(),
            });
        }

        let camera = Self::resolve_camera_for_mesh(
            &ViewportCameraSpec::Preset(camera_preset),
            mesh,
            width,
            height,
        );
        self.render_fea_heatmap_png_with_camera(mesh, stress_scalars, &camera, width, height)
    }

    /// Renders a triangular FEA heatmap mesh from an arbitrary [`OrbitCamera`] into PNG bytes.
    pub fn render_fea_heatmap_png_with_camera(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: &[f32],
        camera: &OrbitCamera,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }
        if stress_scalars.len() != mesh.vertices.len() {
            return Err(ViewerError::StressScalarMismatch {
                expected: mesh.vertices.len(),
                actual: stress_scalars.len(),
            });
        }

        let fea_vertices: Vec<FeaVertex> = mesh
            .vertices
            .iter()
            .zip(stress_scalars.iter())
            .map(|(v, &s)| FeaVertex {
                position: [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                normal: [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                scalar: s.clamp(0.0, 1.0),
            })
            .collect();

        self.render_fea_buffers_png(&fea_vertices, &mesh.indices, None, camera, None, width, height)
    }

    /// Internal FEA heatmap render helper with optional section cap and cut-plane silhouette lines.
    #[allow(clippy::too_many_arguments)]
    fn render_fea_buffers_png(
        &self,
        fea_vertices: &[FeaVertex],
        indices: &[[u32; 3]],
        cap: Option<(&[CadVertex], &[[u32; 3]], MaterialUniform)>,
        camera: &OrbitCamera,
        cut_lines: Option<(&[CadVertex], &[u32], [f32; 4])>,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let camera_uniform = camera.build_uniform();

        match &self.backend {
            OffscreenBackend::SoftwareCpu => {
                let png = render_fea_heatmap_with_cap_png_cpu(
                    fea_vertices,
                    indices,
                    cap,
                    &camera_uniform,
                    width,
                    height,
                )?;
                if let Some((line_verts, line_idx, line_color)) = cut_lines {
                    if !line_idx.is_empty() {
                        let mut img = image::load_from_memory(&png)?.to_rgba8();
                        let vp = camera.view_proj_matrix();
                        draw_cut_lines_onto_rgba(&mut img, line_verts, line_idx, &vp, line_color);
                        return encode_rgba_png(&img);
                    }
                }
                Ok(png)
            }
            OffscreenBackend::Wgpu(gpu) => {
                let flat_indices: Vec<u32> =
                    indices.iter().flat_map(|tri| tri.iter().copied()).collect();

                let vertex_buffer = if fea_vertices.is_empty() {
                    let dummy = [FeaVertex {
                        position: [0.0; 3],
                        normal: [0.0, 1.0, 0.0],
                        scalar: 0.0,
                    }];
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("FEA Empty Vertex Buffer"),
                            contents: bytemuck::cast_slice(&dummy),
                            usage: wgpu::BufferUsages::VERTEX,
                        })
                } else {
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("FEA Vertex Buffer"),
                            contents: bytemuck::cast_slice(fea_vertices),
                            usage: wgpu::BufferUsages::VERTEX,
                        })
                };

                let index_buffer = if flat_indices.is_empty() {
                    let dummy = [0u32; 3];
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("FEA Empty Index Buffer"),
                            contents: bytemuck::cast_slice(&dummy),
                            usage: wgpu::BufferUsages::INDEX,
                        })
                } else {
                    gpu.device
                        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                            label: Some("FEA Index Buffer"),
                            contents: bytemuck::cast_slice(&flat_indices),
                            usage: wgpu::BufferUsages::INDEX,
                        })
                };

                let camera_buffer = gpu
                    .device
                    .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("FEA Camera Uniform Buffer"),
                        contents: bytemuck::bytes_of(&camera_uniform),
                        usage: wgpu::BufferUsages::UNIFORM,
                    });

                let bind_group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("FEA Draw Bind Group"),
                    layout: &gpu.fea_bind_group_layout,
                    entries: &[wgpu::BindGroupEntry {
                        binding: 0,
                        resource: camera_buffer.as_entire_binding(),
                    }],
                });

                let line_overlay_data = if let Some((line_verts, lines, line_color)) = cut_lines {
                    if !lines.is_empty() && !line_verts.is_empty() {
                        let line_vb = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("FEA Cut Line Vertex Buffer"),
                                contents: bytemuck::cast_slice(line_verts),
                                usage: wgpu::BufferUsages::VERTEX,
                            });
                        let line_ib = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("FEA Cut Line Index Buffer"),
                                contents: bytemuck::cast_slice(lines),
                                usage: wgpu::BufferUsages::INDEX,
                            });
                        let wire_uniform = WireframeUniform { color: line_color };
                        let wire_buffer = gpu
                            .device
                            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                label: Some("FEA Cut Wireframe Uniform Buffer"),
                                contents: bytemuck::bytes_of(&wire_uniform),
                                usage: wgpu::BufferUsages::UNIFORM,
                            });
                        let line_bg = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("FEA Cut Line Bind Group"),
                            layout: &gpu.wireframe_bind_group_layout,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: camera_buffer.as_entire_binding(),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: wire_buffer.as_entire_binding(),
                                },
                            ],
                        });
                        Some((line_vb, line_bg, line_ib, lines.len() as u32))
                    } else {
                        None
                    }
                } else {
                    None
                };

                let cap_gpu_data = if let Some((cap_verts, cap_tris, cap_mat)) = cap {
                    if !cap_verts.is_empty() && !cap_tris.is_empty() {
                        let cap_flat: Vec<u32> =
                            cap_tris.iter().flat_map(|tri| tri.iter().copied()).collect();
                        let cap_vb =
                            gpu.device
                                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                    label: Some("FEA Cap Vertex Buffer"),
                                    contents: bytemuck::cast_slice(cap_verts),
                                    usage: wgpu::BufferUsages::VERTEX,
                                });
                        let cap_ib =
                            gpu.device
                                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                    label: Some("FEA Cap Index Buffer"),
                                    contents: bytemuck::cast_slice(&cap_flat),
                                    usage: wgpu::BufferUsages::INDEX,
                                });
                        let cap_mat_buf =
                            gpu.device
                                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                                    label: Some("FEA Cap Material Uniform Buffer"),
                                    contents: bytemuck::bytes_of(&cap_mat),
                                    usage: wgpu::BufferUsages::UNIFORM,
                                });
                        let cap_bg = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("FEA Cap Draw Bind Group"),
                            layout: &gpu.cad_bind_group_layout,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: camera_buffer.as_entire_binding(),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: cap_mat_buf.as_entire_binding(),
                                },
                            ],
                        });
                        Some((cap_vb, cap_ib, cap_flat.len() as u32, cap_bg))
                    } else {
                        None
                    }
                } else {
                    None
                };

                let cap_param = cap_gpu_data
                    .as_ref()
                    .map(|(vb, ib, count, bg)| (&gpu.cad_pipeline, bg, vb, ib, *count));

                let line_param = line_overlay_data
                    .as_ref()
                    .map(|(vb, bg, ib, count)| (&gpu.wireframe_pipeline, bg, Some(vb), ib, *count));

                Self::execute_render_pass(
                    gpu,
                    &gpu.fea_pipeline,
                    &bind_group,
                    &vertex_buffer,
                    &index_buffer,
                    flat_indices.len() as u32,
                    cap_param,
                    line_param,
                    width,
                    height,
                )
            }
        }
    }

    /// Renders a CAD solid mesh with full [`ViewportRenderOptions`] (arbitrary camera, clip plane,
    /// annotations, and `single` or `multiview_2x2` layout) into PNG bytes.
    pub fn render_mesh_png_with_options(
        &self,
        mesh: &TriangleMesh,
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }
        if options.layout == ViewportLayoutMode::Multiview2x2 {
            return self.render_multiview_2x2_png(mesh, None, options, width, height);
        }

        let camera = Self::resolve_camera_for_mesh(&options.camera, mesh, width, height);
        self.render_single_cad_with_camera(mesh, options, &camera, width, height)
    }

    /// Renders multiple CAD parts with individual per-part RGBA colors and full [`ViewportRenderOptions`].
    pub fn render_colored_meshes_png_with_options(
        &self,
        parts: &[ColoredMeshPart<'_>],
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        let non_empty: Vec<ColoredMeshPart<'_>> = parts
            .iter()
            .copied()
            .filter(|p| !p.mesh.vertices.is_empty() && !p.mesh.indices.is_empty())
            .collect();
        if non_empty.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }
        if options.layout == ViewportLayoutMode::Multiview2x2 {
            return self.render_colored_multiview_2x2_png(&non_empty, options, width, height);
        }

        let (min_f64, max_f64) = combined_bbox_for_colored_parts(&non_empty);
        let camera = Self::resolve_camera_for_bbox(
            &options.camera,
            [min_f64[0] as f32, min_f64[1] as f32, min_f64[2] as f32],
            [max_f64[0] as f32, max_f64[1] as f32, max_f64[2] as f32],
            width,
            height,
        );
        self.render_colored_single_with_camera(&non_empty, options, &camera, width, height)
    }

    fn render_colored_multiview_2x2_png(
        &self,
        parts: &[ColoredMeshPart<'_>],
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width < 2 || height < 2 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }

        let left_w = width / 2;
        let right_w = width - left_w;
        let top_h = height / 2;
        let bottom_h = height - top_h;

        let quadrants: [(CameraPreset, &str, u32, u32, u32, u32); 4] = [
            (CameraPreset::Isometric, "ISO", 0, 0, left_w, top_h),
            (CameraPreset::Front, "FRONT", left_w, 0, right_w, top_h),
            (CameraPreset::Top, "TOP", 0, top_h, left_w, bottom_h),
            (CameraPreset::Right, "RIGHT", left_w, top_h, right_w, bottom_h),
        ];

        let (min_f64, max_f64) = combined_bbox_for_colored_parts(parts);
        let min_f32 = [min_f64[0] as f32, min_f64[1] as f32, min_f64[2] as f32];
        let max_f32 = [max_f64[0] as f32, max_f64[1] as f32, max_f64[2] as f32];

        let mut canvas = image::RgbaImage::from_pixel(width, height, image::Rgba([38, 43, 51, 255]));
        let mut right_cam_opt: Option<OrbitCamera> = None;

        for (preset, label, ox, oy, qw, qh) in quadrants {
            let cam = Self::resolve_camera_for_bbox(
                &ViewportCameraSpec::Preset(preset),
                min_f32,
                max_f32,
                qw,
                qh,
            );
            if preset == CameraPreset::Right {
                right_cam_opt = Some(cam.clone());
            }
            let q_png = self.render_colored_single_with_camera(parts, options, &cam, qw, qh)?;
            let q_img = image::load_from_memory(&q_png)?.to_rgba8();
            image::imageops::replace(&mut canvas, &q_img, i64::from(ox), i64::from(oy));
            draw_text_pill(
                &mut canvas,
                ox as i32 + 6,
                oy as i32 + 6,
                label,
                [235, 242, 252, 255],
                Some([16, 20, 28, 200]),
            );
        }

        let divider = image::Rgba([95, 110, 132, 255]);
        for y in 0..height {
            canvas.put_pixel(left_w.min(width - 1), y, divider);
        }
        for x in 0..width {
            canvas.put_pixel(x, top_h.min(height - 1), divider);
        }

        if let Some(ref right_cam) = right_cam_opt {
            draw_scale_bar(
                &mut canvas,
                left_w,
                top_h,
                right_w,
                bottom_h,
                right_cam,
            );
        }

        encode_rgba_png(&canvas)
    }

    fn render_colored_single_with_camera(
        &self,
        parts: &[ColoredMeshPart<'_>],
        options: &ViewportRenderOptions,
        camera: &OrbitCamera,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let (mut material_base, wants_wire, wants_boundary) = cad_debug_params(options.debug_mode);
        let use_part_colors = !matches!(
            options.debug_mode,
            DebugRenderMode::Normals | DebugRenderMode::BoundaryEdges
        );
        if use_part_colors {
            material_base.color = [1.0, 1.0, 1.0, 1.0];
        }

        let (bbox_min, bbox_max) = combined_bbox_for_colored_parts(parts);
        let scene_diag = bbox_diagonal(bbox_min, bbox_max);

        let png = if let Some(ref clip_in) = options.clip_plane {
            let plane = clip_in.resolve(bbox_min, bbox_max);
            let mut combined_verts: Vec<CadVertex> = Vec::new();
            let mut combined_tris: Vec<[u32; 3]> = Vec::new();
            let mut combined_cut_lines: Vec<u32> = Vec::new();
            let mut combined_cap_verts: Vec<CadVertex> = Vec::new();
            let mut combined_cap_tris: Vec<[u32; 3]> = Vec::new();

            for part in parts {
                let v_color = if use_part_colors {
                    part.color
                } else {
                    [1.0, 1.0, 1.0, 1.0]
                };
                let (p_verts, p_tris, p_cut_lines) =
                    clip_cad_mesh_with_color(part.mesh, &plane, v_color);
                let v_off = combined_verts.len() as u32;
                combined_verts.extend(p_verts);
                combined_tris.extend(
                    p_tris
                        .into_iter()
                        .map(|t| [t[0] + v_off, t[1] + v_off, t[2] + v_off]),
                );
                combined_cut_lines.extend(p_cut_lines.into_iter().map(|i| i + v_off));

                let (mut c_verts, c_tris) = build_clip_cap_geometry(part.mesh, &plane);
                if !c_verts.is_empty() && !c_tris.is_empty() {
                    if use_part_colors {
                        for v in &mut c_verts {
                            v.color = part.color;
                        }
                    }
                    let c_off = combined_cap_verts.len() as u32;
                    combined_cap_verts.extend(c_verts);
                    combined_cap_tris.extend(
                        c_tris
                            .into_iter()
                            .map(|t| [t[0] + c_off, t[1] + c_off, t[2] + c_off]),
                    );
                }
            }

            let cap_debug_mode = match options.debug_mode {
                DebugRenderMode::Normals => 2,
                DebugRenderMode::Backfaces => 3,
                _ => 5,
            };
            let cap_material = MaterialUniform {
                color: if use_part_colors {
                    [1.0, 1.0, 1.0, 1.0]
                } else {
                    [0.96, 0.48, 0.16, 1.0]
                },
                debug_mode: cap_debug_mode,
                _pad0: 0,
                _pad1: 0,
                _pad2: 0,
            };
            let cap_opt = if combined_cap_verts.is_empty() || combined_cap_tris.is_empty() {
                None
            } else {
                Some((
                    combined_cap_verts.as_slice(),
                    combined_cap_tris.as_slice(),
                    cap_material,
                ))
            };

            let mut overlay_indices: Vec<u32> = Vec::new();
            let mut overlay_color = [0.2, 0.95, 1.0, 1.0];
            if wants_wire {
                overlay_indices = extract_wireframe_indices(&combined_tris);
                overlay_color = [0.05, 0.08, 0.12, 1.0];
            } else if wants_boundary {
                let tmp_mesh = cad_buffers_to_mesh(&combined_verts, &combined_tris);
                overlay_indices = extract_boundary_indices(&tmp_mesh);
                overlay_color = [1.0, 0.85, 0.0, 1.0];
            } else if !combined_cut_lines.is_empty() {
                overlay_indices = combined_cut_lines;
            }
            let overlay_opt = if overlay_indices.is_empty() {
                None
            } else {
                Some((overlay_indices.as_slice(), overlay_color))
            };

            self.render_cad_buffers_png(
                &combined_verts,
                &combined_tris,
                cap_opt,
                camera,
                material_base,
                overlay_opt,
                width,
                height,
            )?
        } else {
            let mut combined_verts: Vec<CadVertex> = Vec::new();
            let mut combined_tris: Vec<[u32; 3]> = Vec::new();
            let mut boundary_indices: Vec<u32> = Vec::new();

            for part in parts {
                let v_color = if use_part_colors {
                    part.color
                } else {
                    [1.0, 1.0, 1.0, 1.0]
                };
                let v_off = combined_verts.len() as u32;
                combined_verts.extend(part.mesh.vertices.iter().map(|v| {
                    CadVertex::with_color(
                        [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                        [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                        v_color,
                    )
                }));
                combined_tris.extend(
                    part.mesh
                        .indices
                        .iter()
                        .map(|t| [t[0] + v_off, t[1] + v_off, t[2] + v_off]),
                );
                if wants_boundary {
                    boundary_indices.extend(
                        extract_boundary_indices(part.mesh)
                            .into_iter()
                            .map(|idx| idx + v_off),
                    );
                }
            }

            let overlay_opt = if wants_wire {
                Some((extract_wireframe_indices(&combined_tris), [0.05, 0.08, 0.12, 1.0]))
            } else if wants_boundary {
                Some((boundary_indices, [1.0, 0.85, 0.0, 1.0]))
            } else {
                None
            };
            let line_ref = overlay_opt
                .as_ref()
                .map(|(idx, col)| (idx.as_slice(), *col));

            self.render_cad_buffers_png(
                &combined_verts,
                &combined_tris,
                None,
                camera,
                material_base,
                line_ref,
                width,
                height,
            )?
        };

        if options.show_annotations && !options.annotations.is_empty() {
            let mut img = image::load_from_memory(&png)?.to_rgba8();
            draw_annotations_onto_rgba(&mut img, &options.annotations, camera, scene_diag);
            return encode_rgba_png(&img);
        }
        Ok(png)
    }

    /// Renders a CAD solid mesh with full [`ViewportRenderOptions`] into Base64 PNG.
    pub fn render_mesh_base64_with_options(
        &self,
        mesh: &TriangleMesh,
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<String, ViewerError> {
        let png = self.render_mesh_png_with_options(mesh, options, width, height)?;
        self.render_to_base64(&png)
    }

    /// Renders an FEA heatmap mesh with full [`ViewportRenderOptions`] into PNG bytes.
    pub fn render_fea_heatmap_png_with_options(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: &[f32],
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width == 0 || height == 0 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }
        if stress_scalars.len() != mesh.vertices.len() {
            return Err(ViewerError::StressScalarMismatch {
                expected: mesh.vertices.len(),
                actual: stress_scalars.len(),
            });
        }
        if options.layout == ViewportLayoutMode::Multiview2x2 {
            return self.render_multiview_2x2_png(mesh, Some(stress_scalars), options, width, height);
        }

        let camera = Self::resolve_camera_for_mesh(&options.camera, mesh, width, height);
        self.render_single_fea_with_camera(
            mesh,
            stress_scalars,
            options,
            &camera,
            width,
            height,
            true,
        )
    }

    /// Renders an FEA heatmap mesh with full [`ViewportRenderOptions`] into Base64 PNG.
    pub fn render_fea_heatmap_base64_with_options(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: &[f32],
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<String, ViewerError> {
        let png = self.render_fea_heatmap_png_with_options(
            mesh,
            stress_scalars,
            options,
            width,
            height,
        )?;
        self.render_to_base64(&png)
    }

    /// Composes a `width x height` 2x2 CAD engineering sheet `[Isometric, Front; Top, Right]`
    /// with 1px grid dividers, quadrant labels (`ISO`, `FRONT`, `TOP`, `RIGHT`), and a real-world
    /// `mm` scale bar. Works for both standard CAD meshes (`stress_scalars = None`) and FEA heatmaps.
    pub fn render_multiview_2x2_png(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: Option<&[f32]>,
        options: &ViewportRenderOptions,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        if width < 2 || height < 2 {
            return Err(ViewerError::InvalidDimensions { width, height });
        }
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return Err(ViewerError::EmptyMesh);
        }
        if let Some(scalars) = stress_scalars {
            if scalars.len() != mesh.vertices.len() {
                return Err(ViewerError::StressScalarMismatch {
                    expected: mesh.vertices.len(),
                    actual: scalars.len(),
                });
            }
        }

        let left_w = width / 2;
        let right_w = width - left_w;
        let top_h = height / 2;
        let bottom_h = height - top_h;

        let quadrants: [(CameraPreset, &str, u32, u32, u32, u32); 4] = [
            (CameraPreset::Isometric, "ISO", 0, 0, left_w, top_h),
            (CameraPreset::Front, "FRONT", left_w, 0, right_w, top_h),
            (CameraPreset::Top, "TOP", 0, top_h, left_w, bottom_h),
            (CameraPreset::Right, "RIGHT", left_w, top_h, right_w, bottom_h),
        ];

        let mut canvas = image::RgbaImage::from_pixel(width, height, image::Rgba([38, 43, 51, 255]));
        let mut right_cam_opt: Option<OrbitCamera> = None;

        for (preset, label, ox, oy, qw, qh) in quadrants {
            let cam = Self::resolve_camera_for_mesh(&ViewportCameraSpec::Preset(preset), mesh, qw, qh);
            if preset == CameraPreset::Right {
                right_cam_opt = Some(cam.clone());
            }
            let q_png = match stress_scalars {
                Some(scalars) => self.render_single_fea_with_camera(
                    mesh,
                    scalars,
                    options,
                    &cam,
                    qw,
                    qh,
                    false,
                )?,
                None => self.render_single_cad_with_camera(mesh, options, &cam, qw, qh)?,
            };
            let q_img = image::load_from_memory(&q_png)?.to_rgba8();
            image::imageops::replace(&mut canvas, &q_img, i64::from(ox), i64::from(oy));
            draw_text_pill(
                &mut canvas,
                ox as i32 + 6,
                oy as i32 + 6,
                label,
                [235, 242, 252, 255],
                Some([16, 20, 28, 200]),
            );
        }

        // Crisp 1px grid dividers between quadrants
        let divider = image::Rgba([95, 110, 132, 255]);
        for y in 0..height {
            canvas.put_pixel(left_w.min(width - 1), y, divider);
        }
        for x in 0..width {
            canvas.put_pixel(x, top_h.min(height - 1), divider);
        }

        // Scale bar in bottom-right (RIGHT quadrant) showing real dimension in mm
        if let Some(ref right_cam) = right_cam_opt {
            draw_scale_bar(
                &mut canvas,
                left_w,
                top_h,
                right_w,
                bottom_h,
                right_cam,
            );
        }

        if stress_scalars.is_some() {
            if let Some(ref legend) = options.fea_legend {
                draw_fea_colorbar_legend(&mut canvas, legend);
            }
        }

        encode_rgba_png(&canvas)
    }

    fn render_single_cad_with_camera(
        &self,
        mesh: &TriangleMesh,
        options: &ViewportRenderOptions,
        camera: &OrbitCamera,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let (material_base, wants_wire, wants_boundary) = cad_debug_params(options.debug_mode);
        let bbox = mesh.bounding_box();
        let scene_diag = bbox_diagonal(bbox.min, bbox.max);

        let png = if let Some(ref clip_in) = options.clip_plane {
            let plane = clip_in.resolve(bbox.min, bbox.max);
            let (cad_verts, clipped_tris, cut_lines) = clip_cad_mesh(mesh, &plane);
            let (cap_verts, cap_tris) = build_clip_cap_geometry(mesh, &plane);
            let cap_debug_mode = match options.debug_mode {
                DebugRenderMode::Normals => 2,
                DebugRenderMode::Backfaces => 3,
                _ => 5,
            };
            let cap_material = MaterialUniform {
                color: [0.96, 0.48, 0.16, 1.0],
                debug_mode: cap_debug_mode,
                _pad0: 0,
                _pad1: 0,
                _pad2: 0,
            };
            let cap_opt = if cap_verts.is_empty() || cap_tris.is_empty() {
                None
            } else {
                Some((cap_verts.as_slice(), cap_tris.as_slice(), cap_material))
            };
            let mut overlay_indices: Vec<u32> = Vec::new();
            let mut overlay_color = [0.2, 0.95, 1.0, 1.0];

            if wants_wire {
                overlay_indices = extract_wireframe_indices(&clipped_tris);
                overlay_color = [0.05, 0.08, 0.12, 1.0];
            } else if wants_boundary {
                let tmp_mesh = cad_buffers_to_mesh(&cad_verts, &clipped_tris);
                overlay_indices = extract_boundary_indices(&tmp_mesh);
                overlay_color = [1.0, 0.85, 0.0, 1.0];
            } else if !cut_lines.is_empty() {
                overlay_indices = cut_lines;
            }

            let overlay_opt = if overlay_indices.is_empty() {
                None
            } else {
                Some((overlay_indices.as_slice(), overlay_color))
            };
            self.render_cad_buffers_png(
                &cad_verts,
                &clipped_tris,
                cap_opt,
                camera,
                material_base,
                overlay_opt,
                width,
                height,
            )?
        } else {
            let overlay_opt = if wants_wire {
                Some((extract_wireframe_indices(&mesh.indices), [0.05, 0.08, 0.12, 1.0]))
            } else if wants_boundary {
                Some((extract_boundary_indices(mesh), [1.0, 0.85, 0.0, 1.0]))
            } else {
                None
            };
            let line_ref = overlay_opt
                .as_ref()
                .map(|(idx, col)| (idx.as_slice(), *col));
            self.render_mesh_png_with_camera(mesh, camera, material_base, line_ref, width, height)?
        };

        if options.show_annotations && !options.annotations.is_empty() {
            let mut img = image::load_from_memory(&png)?.to_rgba8();
            draw_annotations_onto_rgba(&mut img, &options.annotations, camera, scene_diag);
            return encode_rgba_png(&img);
        }
        Ok(png)
    }

    fn render_single_fea_with_camera(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: &[f32],
        options: &ViewportRenderOptions,
        camera: &OrbitCamera,
        width: u32,
        height: u32,
        draw_legend: bool,
    ) -> Result<Vec<u8>, ViewerError> {
        let bbox = mesh.bounding_box();
        let scene_diag = bbox_diagonal(bbox.min, bbox.max);

        let png = if let Some(ref clip_in) = options.clip_plane {
            let plane = clip_in.resolve(bbox.min, bbox.max);
            let (fea_verts, clipped_tris, cut_verts, cut_lines) =
                clip_fea_mesh(mesh, stress_scalars, &plane);
            let (cap_verts, cap_tris) = build_clip_cap_geometry(mesh, &plane);
            let cap_material = MaterialUniform {
                color: [0.78, 0.56, 0.44, 1.0],
                debug_mode: 5,
                _pad0: 0,
                _pad1: 0,
                _pad2: 0,
            };
            let cap_opt = if cap_verts.is_empty() || cap_tris.is_empty() {
                None
            } else {
                Some((cap_verts.as_slice(), cap_tris.as_slice(), cap_material))
            };
            let cut_param = if cut_lines.is_empty() {
                None
            } else {
                Some((cut_verts.as_slice(), cut_lines.as_slice(), [0.98, 0.98, 0.98, 1.0]))
            };
            self.render_fea_buffers_png(
                &fea_verts,
                &clipped_tris,
                cap_opt,
                camera,
                cut_param,
                width,
                height,
            )?
        } else {
            self.render_fea_heatmap_png_with_camera(mesh, stress_scalars, camera, width, height)?
        };

        let needs_annotations = options.show_annotations && !options.annotations.is_empty();
        let needs_legend = draw_legend && options.fea_legend.is_some();
        if needs_annotations || needs_legend {
            let mut img = image::load_from_memory(&png)?.to_rgba8();
            if needs_annotations {
                draw_annotations_onto_rgba(&mut img, &options.annotations, camera, scene_diag);
            }
            if needs_legend {
                if let Some(ref legend) = options.fea_legend {
                    draw_fea_colorbar_legend(&mut img, legend);
                }
            }
            return encode_rgba_png(&img);
        }
        Ok(png)
    }

    /// Internal execution of the render pass and GPU-to-CPU texture readback.
    #[allow(clippy::too_many_arguments)]
    fn execute_render_pass(
        gpu: &WgpuOffscreenState,
        pipeline: &wgpu::RenderPipeline,
        bind_group: &wgpu::BindGroup,
        vertex_buffer: &wgpu::Buffer,
        index_buffer: &wgpu::Buffer,
        index_count: u32,
        cap_pass: Option<(
            &wgpu::RenderPipeline,
            &wgpu::BindGroup,
            &wgpu::Buffer,
            &wgpu::Buffer,
            u32,
        )>,
        lines_overlay: Option<(
            &wgpu::RenderPipeline,
            &wgpu::BindGroup,
            Option<&wgpu::Buffer>,
            &wgpu::Buffer,
            u32,
        )>,
        width: u32,
        height: u32,
    ) -> Result<Vec<u8>, ViewerError> {
        let _render_guard = gpu.render_lock.lock().unwrap_or_else(|e| e.into_inner());

        let texture_desc = wgpu::TextureDescriptor {
            label: Some("Offscreen Color Texture"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        };
        let color_texture = gpu.device.create_texture(&texture_desc);
        let color_view = color_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let depth_desc = wgpu::TextureDescriptor {
            label: Some("Offscreen Depth Texture"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth24Plus,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        };
        let depth_texture = gpu.device.create_texture(&depth_desc);
        let depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let unpadded_bytes_per_row = width * 4;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT; // 256 bytes
        let padded_bytes_per_row = unpadded_bytes_per_row.div_ceil(align) * align;
        let buffer_size = (padded_bytes_per_row * height) as u64;

        let output_buffer = gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("Offscreen Readback Buffer"),
            size: buffer_size,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        let mut encoder = gpu
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("Offscreen Render Encoder"),
            });

        {
            let mut render_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("Offscreen Pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &color_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        // Sleek dark CAD studio background: [0.15, 0.17, 0.20]
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.15,
                            g: 0.17,
                            b: 0.20,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });

            if index_count > 0 {
                render_pass.set_pipeline(pipeline);
                render_pass.set_bind_group(0, bind_group, &[]);
                render_pass.set_vertex_buffer(0, vertex_buffer.slice(..));
                render_pass.set_index_buffer(index_buffer.slice(..), wgpu::IndexFormat::Uint32);
                render_pass.draw_indexed(0..index_count, 0, 0..1);
            }

            if let Some((cap_pipe, cap_bg, cap_vb, cap_ib, cap_count)) = cap_pass {
                if cap_count > 0 {
                    render_pass.set_pipeline(cap_pipe);
                    render_pass.set_bind_group(0, cap_bg, &[]);
                    render_pass.set_vertex_buffer(0, cap_vb.slice(..));
                    render_pass.set_index_buffer(cap_ib.slice(..), wgpu::IndexFormat::Uint32);
                    render_pass.draw_indexed(0..cap_count, 0, 0..1);
                }
            }

            if let Some((line_pipe, line_bg, line_vb_opt, line_ib, line_count)) = lines_overlay {
                if line_count > 0 {
                    render_pass.set_pipeline(line_pipe);
                    render_pass.set_bind_group(0, line_bg, &[]);
                    render_pass.set_vertex_buffer(
                        0,
                        line_vb_opt.unwrap_or(vertex_buffer).slice(..),
                    );
                    render_pass.set_index_buffer(line_ib.slice(..), wgpu::IndexFormat::Uint32);
                    render_pass.draw_indexed(0..line_count, 0, 0..1);
                }
            }
        }

        encoder.copy_texture_to_buffer(
            wgpu::ImageCopyTexture {
                texture: &color_texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::ImageCopyBuffer {
                buffer: &output_buffer,
                layout: wgpu::ImageDataLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_bytes_per_row),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );

        gpu.queue.submit(std::iter::once(encoder.finish()));

        // Map buffer to CPU memory
        let buffer_slice = output_buffer.slice(..);
        let (sender, receiver) = channel();
        buffer_slice.map_async(wgpu::MapMode::Read, move |result| {
            let _ = sender.send(result);
        });

        gpu.device.poll(wgpu::Maintain::Wait);

        receiver
            .recv()
            .map_err(|_| ViewerError::Internal("Receiver channel disconnected".to_string()))?
            .map_err(ViewerError::BufferAsyncError)?;

        let padded_data = buffer_slice.get_mapped_range();
        let mut unpadded = Vec::with_capacity((width * height * 4) as usize);

        for row in 0..height {
            let start = (row * padded_bytes_per_row) as usize;
            let end = start + (width * 4) as usize;
            unpadded.extend_from_slice(&padded_data[start..end]);
        }

        drop(padded_data);
        output_buffer.unmap();

        // Encode to PNG bytes
        let img = image::RgbaImage::from_raw(width, height, unpadded).ok_or_else(|| {
            ViewerError::Internal("Failed to construct RgbaImage from raw frame bytes".to_string())
        })?;

        let mut png_bytes = Vec::new();
        let mut cursor = std::io::Cursor::new(&mut png_bytes);
        img.write_to(&mut cursor, image::ImageFormat::Png)?;

        Ok(png_bytes)
    }

    /// Converts raw PNG bytes to Base64 string for direct delivery over MCP protocol.
    pub fn render_to_base64(&self, png_bytes: &[u8]) -> Result<String, ViewerError> {
        Ok(base64::prelude::BASE64_STANDARD.encode(png_bytes))
    }

    /// Helper to render CAD mesh directly to Base64 string.
    pub fn render_mesh_base64(
        &self,
        mesh: &TriangleMesh,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<String, ViewerError> {
        let png = self.render_mesh_png(mesh, camera_preset, width, height)?;
        self.render_to_base64(&png)
    }

    /// Helper to render FEA heatmap directly to Base64 string.
    pub fn render_fea_heatmap_base64(
        &self,
        mesh: &TriangleMesh,
        stress_scalars: &[f32],
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
    ) -> Result<String, ViewerError> {
        let png = self.render_fea_heatmap_png(mesh, stress_scalars, camera_preset, width, height)?;
        self.render_to_base64(&png)
    }
}

/// Encodes an `RgbaImage` buffer into PNG bytes.
fn encode_rgba_png(img: &image::RgbaImage) -> Result<Vec<u8>, ViewerError> {
    let mut png_bytes = Vec::new();
    let mut cursor = std::io::Cursor::new(&mut png_bytes);
    img.write_to(&mut cursor, image::ImageFormat::Png)?;
    Ok(png_bytes)
}

/// Decodes PNG bytes into `(width, height, rgba8_pixels)`.
pub fn decode_png_rgba(png_bytes: &[u8]) -> Result<(u32, u32, Vec<u8>), ViewerError> {
    let img = image::load_from_memory(png_bytes)?.to_rgba8();
    let (w, h) = img.dimensions();
    Ok((w, h, img.into_raw()))
}

/// Computes the Euclidean diagonal length of an axis-aligned bounding box.
fn bbox_diagonal(min: [f64; 3], max: [f64; 3]) -> f32 {
    let dx = max[0] - min[0];
    let dy = max[1] - min[1];
    let dz = max[2] - min[2];
    (dx * dx + dy * dy + dz * dz).sqrt() as f32
}

/// Returns `(MaterialUniform, wants_wireframe, wants_boundary_edges)` for a debug render mode.
fn cad_debug_params(mode: DebugRenderMode) -> (MaterialUniform, bool, bool) {
    let make_mat = |color: [f32; 4], debug_mode: u32| MaterialUniform {
        color,
        debug_mode,
        _pad0: 0,
        _pad1: 0,
        _pad2: 0,
    };
    match mode {
        DebugRenderMode::None => (make_mat([0.72, 0.77, 0.84, 1.0], 0), false, false),
        DebugRenderMode::Normals => (make_mat([1.0, 1.0, 1.0, 1.0], 2), false, false),
        DebugRenderMode::Backfaces => (make_mat([0.72, 0.77, 0.84, 1.0], 3), false, false),
        DebugRenderMode::FlatShading => (make_mat([0.72, 0.77, 0.84, 1.0], 4), false, false),
        DebugRenderMode::Wireframe => (make_mat([0.65, 0.70, 0.78, 1.0], 0), true, false),
        DebugRenderMode::BoundaryEdges => (make_mat([0.25, 0.28, 0.32, 1.0], 0), false, true),
    }
}

/// Converts prebuilt `CadVertex` and triangle index buffers back into a `TriangleMesh`.
fn cad_buffers_to_mesh(cad_verts: &[CadVertex], tris: &[[u32; 3]]) -> TriangleMesh {
    let vertices = cad_verts
        .iter()
        .map(|v| {
            mcp_cad_core::topology::Vertex::new(
                [v.position[0] as f64, v.position[1] as f64, v.position[2] as f64],
                [v.normal[0] as f64, v.normal[1] as f64, v.normal[2] as f64],
            )
        })
        .collect();
    TriangleMesh::new(vertices, tris.to_vec())
}

#[derive(Clone, Copy)]
struct ClipPolyVert {
    pos: [f64; 3],
    normal: [f64; 3],
    scalar: f32,
    on_plane: bool,
}

fn normalize_f64_3(v: [f64; 3]) -> [f64; 3] {
    let len_sq = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if len_sq > 1e-24 && len_sq.is_finite() {
        let inv = len_sq.sqrt().recip();
        [v[0] * inv, v[1] * inv, v[2] * inv]
    } else {
        [0.0, 1.0, 0.0]
    }
}

fn lerp_clip_poly_vert(a: ClipPolyVert, b: ClipPolyVert, t: f64) -> ClipPolyVert {
    let pos = [
        a.pos[0] + (b.pos[0] - a.pos[0]) * t,
        a.pos[1] + (b.pos[1] - a.pos[1]) * t,
        a.pos[2] + (b.pos[2] - a.pos[2]) * t,
    ];
    let normal = normalize_f64_3([
        a.normal[0] + (b.normal[0] - a.normal[0]) * t,
        a.normal[1] + (b.normal[1] - a.normal[1]) * t,
        a.normal[2] + (b.normal[2] - a.normal[2]) * t,
    ]);
    let scalar = (a.scalar + (b.scalar - a.scalar) * (t as f32)).clamp(0.0, 1.0);
    ClipPolyVert {
        pos,
        normal,
        scalar,
        on_plane: true,
    }
}

/// Clips triangles against `plane` (`signed_distance <= 0`), invoking `push_vert` to emit
/// surface vertices, triangles, and cut-plane silhouette segments.
fn clip_mesh_against_plane<V>(
    mesh: &TriangleMesh,
    scalars: Option<&[f32]>,
    plane: &ClipPlane,
    make_vert: impl Fn(&ClipPolyVert) -> V,
    make_cut_vert: impl Fn(&ClipPolyVert) -> CadVertex,
) -> (Vec<V>, Vec<[u32; 3]>, Vec<CadVertex>, Vec<u32>) {
    const ON_PLANE_EPS: f64 = 1e-9;

    let mut out_verts: Vec<V> = Vec::with_capacity(mesh.vertices.len());
    let mut out_tris: Vec<[u32; 3]> = Vec::with_capacity(mesh.indices.len());
    let mut cut_verts: Vec<CadVertex> = Vec::new();
    let mut cut_lines: Vec<u32> = Vec::new();

    // Map original vertices placed unclipped so shared vertices stay indexed when kept whole.
    let mut orig_map: Vec<Option<u32>> = vec![None; mesh.vertices.len()];
    let mut get_orig = |idx: usize, verts: &mut Vec<V>| -> u32 {
        if let Some(mapped) = orig_map[idx] {
            return mapped;
        }
        let mv = &mesh.vertices[idx];
        let s = scalars.and_then(|arr| arr.get(idx).copied()).unwrap_or(0.0);
        let cp = ClipPolyVert {
            pos: mv.position,
            normal: mv.normal,
            scalar: s.clamp(0.0, 1.0),
            on_plane: false,
        };
        let new_idx = verts.len() as u32;
        verts.push(make_vert(&cp));
        orig_map[idx] = Some(new_idx);
        new_idx
    };

    let mut poly: [ClipPolyVert; 4] = [ClipPolyVert {
        pos: [0.0; 3],
        normal: [0.0, 1.0, 0.0],
        scalar: 0.0,
        on_plane: false,
    }; 4];

    for tri in &mesh.indices {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        let (Some(mv0), Some(mv1), Some(mv2)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };

        let d0 = plane.signed_distance(mv0.position);
        let d1 = plane.signed_distance(mv1.position);
        let d2 = plane.signed_distance(mv2.position);

        let min_d = d0.min(d1).min(d2);
        let max_d = d0.max(d1).max(d2);

        if max_d <= ON_PLANE_EPS {
            let a = get_orig(i0, &mut out_verts);
            let b = get_orig(i1, &mut out_verts);
            let c = get_orig(i2, &mut out_verts);
            out_tris.push([a, b, c]);
            continue;
        }
        if min_d >= -ON_PLANE_EPS {
            continue;
        }

        let s_of = |idx: usize| scalars.and_then(|arr| arr.get(idx).copied()).unwrap_or(0.0).clamp(0.0, 1.0);
        let tri_verts = [
            (
                ClipPolyVert {
                    pos: mv0.position,
                    normal: mv0.normal,
                    scalar: s_of(i0),
                    on_plane: d0.abs() <= ON_PLANE_EPS,
                },
                d0,
            ),
            (
                ClipPolyVert {
                    pos: mv1.position,
                    normal: mv1.normal,
                    scalar: s_of(i1),
                    on_plane: d1.abs() <= ON_PLANE_EPS,
                },
                d1,
            ),
            (
                ClipPolyVert {
                    pos: mv2.position,
                    normal: mv2.normal,
                    scalar: s_of(i2),
                    on_plane: d2.abs() <= ON_PLANE_EPS,
                },
                d2,
            ),
        ];

        let mut poly_len = 0usize;
        for edge_idx in 0..3 {
            let (a, da) = tri_verts[edge_idx];
            let (b, db) = tri_verts[(edge_idx + 1) % 3];
            let a_in = da <= ON_PLANE_EPS;
            let b_in = db <= ON_PLANE_EPS;

            if a_in && b_in {
                if poly_len < 4 {
                    poly[poly_len] = b;
                    poly_len += 1;
                }
            } else if a_in && !b_in {
                if da < -ON_PLANE_EPS && poly_len < 4 {
                    let t = (da / (da - db)).clamp(0.0, 1.0);
                    poly[poly_len] = lerp_clip_poly_vert(a, b, t);
                    poly_len += 1;
                }
            } else if !a_in && b_in {
                if db < -ON_PLANE_EPS && poly_len < 4 {
                    let t = (da / (da - db)).clamp(0.0, 1.0);
                    poly[poly_len] = lerp_clip_poly_vert(a, b, t);
                    poly_len += 1;
                }
                if poly_len < 4 {
                    poly[poly_len] = b;
                    poly_len += 1;
                }
            }
        }

        if poly_len >= 3 {
            let base = out_verts.len() as u32;
            let mut cut_pair: [Option<usize>; 2] = [None, None];
            let mut cut_count = 0usize;
            for (k, v) in poly.iter().take(poly_len).enumerate() {
                out_verts.push(make_vert(v));
                if v.on_plane && cut_count < 2 {
                    cut_pair[cut_count] = Some(k);
                    cut_count += 1;
                }
            }
            out_tris.push([base, base + 1, base + 2]);
            if poly_len == 4 {
                out_tris.push([base, base + 2, base + 3]);
            }
            if let (Some(ca), Some(cb)) = (cut_pair[0], cut_pair[1]) {
                let pa = poly[ca].pos;
                let pb = poly[cb].pos;
                let seg_len_sq = (pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2) + (pa[2] - pb[2]).powi(2);
                if seg_len_sq > 1e-18 {
                    let c_idx = cut_verts.len() as u32;
                    cut_verts.push(make_cut_vert(&poly[ca]));
                    cut_verts.push(make_cut_vert(&poly[cb]));
                    cut_lines.push(c_idx);
                    cut_lines.push(c_idx + 1);
                }
            }
        }
    }

    (out_verts, out_tris, cut_verts, cut_lines)
}

fn combined_bbox_for_colored_parts(parts: &[ColoredMeshPart<'_>]) -> ([f64; 3], [f64; 3]) {
    let mut min_pt = [f64::INFINITY; 3];
    let mut max_pt = [f64::NEG_INFINITY; 3];
    for p in parts {
        let bb = p.mesh.bounding_box();
        for axis in 0..3 {
            min_pt[axis] = min_pt[axis].min(bb.min[axis]);
            max_pt[axis] = max_pt[axis].max(bb.max[axis]);
        }
    }
    if !min_pt[0].is_finite() {
        return ([0.0; 3], [0.0; 3]);
    }
    (min_pt, max_pt)
}

/// Clips a CAD mesh against `plane` and returns `(cad_verts, clipped_tris, cut_line_indices)`.
fn clip_cad_mesh(
    mesh: &TriangleMesh,
    plane: &ClipPlane,
) -> (Vec<CadVertex>, Vec<[u32; 3]>, Vec<u32>) {
    clip_cad_mesh_with_color(mesh, plane, [1.0, 1.0, 1.0, 1.0])
}

/// Clips a CAD mesh with a uniform per-part RGBA vertex color against `plane`.
fn clip_cad_mesh_with_color(
    mesh: &TriangleMesh,
    plane: &ClipPlane,
    color: [f32; 4],
) -> (Vec<CadVertex>, Vec<[u32; 3]>, Vec<u32>) {
    let to_cad = |v: &ClipPolyVert| {
        CadVertex::with_color(
            [v.pos[0] as f32, v.pos[1] as f32, v.pos[2] as f32],
            [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
            color,
        )
    };
    let (mut verts, tris, cut_verts, cut_lines_rel) =
        clip_mesh_against_plane(mesh, None, plane, to_cad, to_cad);

    let cut_offset = verts.len() as u32;
    verts.extend_from_slice(&cut_verts);
    let cut_lines: Vec<u32> = cut_lines_rel.into_iter().map(|idx| idx + cut_offset).collect();
    (verts, tris, cut_lines)
}

/// Clips an FEA heatmap mesh against `plane` and returns
/// `(fea_verts, clipped_tris, cut_line_cad_verts, cut_line_indices)`.
fn clip_fea_mesh(
    mesh: &TriangleMesh,
    stress_scalars: &[f32],
    plane: &ClipPlane,
) -> (Vec<FeaVertex>, Vec<[u32; 3]>, Vec<CadVertex>, Vec<u32>) {
    clip_mesh_against_plane(
        mesh,
        Some(stress_scalars),
        plane,
        |v| FeaVertex {
            position: [v.pos[0] as f32, v.pos[1] as f32, v.pos[2] as f32],
            normal: [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
            scalar: v.scalar,
        },
        |v| {
            CadVertex::new(
                [v.pos[0] as f32, v.pos[1] as f32, v.pos[2] as f32],
                [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
            )
        },
    )
}

#[inline]
fn blend_pixel(img: &mut image::RgbaImage, x: i32, y: i32, rgba: [u8; 4]) {
    if x < 0 || y < 0 {
        return;
    }
    let (ux, uy) = (x as u32, y as u32);
    if ux >= img.width() || uy >= img.height() {
        return;
    }
    let a = rgba[3] as u32;
    if a == 0 {
        return;
    }
    if a == 255 {
        img.put_pixel(ux, uy, image::Rgba(rgba));
        return;
    }
    let dst = img.get_pixel(ux, uy).0;
    let inv = 255 - a;
    let out = [
        ((rgba[0] as u32 * a + dst[0] as u32 * inv + 127) / 255) as u8,
        ((rgba[1] as u32 * a + dst[1] as u32 * inv + 127) / 255) as u8,
        ((rgba[2] as u32 * a + dst[2] as u32 * inv + 127) / 255) as u8,
        255,
    ];
    img.put_pixel(ux, uy, image::Rgba(out));
}

fn fill_rect_alpha(img: &mut image::RgbaImage, x0: i32, y0: i32, w: i32, h: i32, rgba: [u8; 4]) {
    if w <= 0 || h <= 0 {
        return;
    }
    let x1 = (x0 + w).min(img.width() as i32);
    let y1 = (y0 + h).min(img.height() as i32);
    let sx = x0.max(0);
    let sy = y0.max(0);
    for y in sy..y1 {
        for x in sx..x1 {
            blend_pixel(img, x, y, rgba);
        }
    }
}

fn draw_line_2d(img: &mut image::RgbaImage, x0: f32, y0: f32, x1: f32, y1: f32, rgba: [u8; 4]) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let steps = dx.abs().max(dy.abs()).ceil() as i32;
    if steps <= 0 {
        blend_pixel(img, x0.round() as i32, y0.round() as i32, rgba);
        return;
    }
    let steps = steps.min(8192);
    let inv = 1.0 / (steps as f32);
    for i in 0..=steps {
        let t = (i as f32) * inv;
        let px = (x0 + dx * t).round() as i32;
        let py = (y0 + dy * t).round() as i32;
        blend_pixel(img, px, py, rgba);
    }
}

fn draw_thick_line_2d(
    img: &mut image::RgbaImage,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    rgba: [u8; 4],
) {
    draw_line_2d(img, x0, y0, x1, y1, rgba);
    let dx = (x1 - x0).abs();
    let dy = (y1 - y0).abs();
    if dx >= dy {
        draw_line_2d(img, x0, y0 + 1.0, x1, y1 + 1.0, rgba);
    } else {
        draw_line_2d(img, x0 + 1.0, y0, x1 + 1.0, y1, rgba);
    }
}

fn project_point(
    vp: &nalgebra::Matrix4<f32>,
    p: [f32; 3],
    width: u32,
    height: u32,
) -> Option<[f32; 2]> {
    let c = vp * nalgebra::Vector4::new(p[0], p[1], p[2], 1.0);
    if !c.w.is_finite() || c.w <= 1e-5 {
        return None;
    }
    let inv_w = c.w.recip();
    let ndc_x = c.x * inv_w;
    let ndc_y = c.y * inv_w;
    let sx = (ndc_x * 0.5 + 0.5) * (width as f32);
    let sy = (0.5 - ndc_y * 0.5) * (height as f32);
    if sx.is_finite() && sy.is_finite() {
        Some([sx, sy])
    } else {
        None
    }
}

/// Draws projected 3D line-list segments onto an `RgbaImage` (used for CPU cut-plane overlays).
fn draw_cut_lines_onto_rgba(
    img: &mut image::RgbaImage,
    verts: &[CadVertex],
    line_indices: &[u32],
    vp: &nalgebra::Matrix4<f32>,
    color: [f32; 4],
) {
    let rgba = [
        (color[0].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[1].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[2].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[3].clamp(0.0, 1.0) * 255.0).round() as u8,
    ];
    let (w, h) = img.dimensions();
    for pair in line_indices.chunks_exact(2) {
        let (Some(va), Some(vb)) = (verts.get(pair[0] as usize), verts.get(pair[1] as usize)) else {
            continue;
        };
        if let (Some(sa), Some(sb)) = (
            project_point(vp, va.position, w, h),
            project_point(vp, vb.position, w, h),
        ) {
            draw_thick_line_2d(img, sa[0], sa[1], sb[0], sb[1], rgba);
        }
    }
}

/// Compact built-in 5x7 bitmap font (each byte encodes 5 columns in bits `0x10..=0x01`).
fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'A' | 'a' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' | 'b' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' | 'c' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' | 'd' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' | 'e' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' | 'f' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' | 'g' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' | 'h' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' | 'i' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' | 'j' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' | 'k' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' | 'l' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'm' => [0x00, 0x00, 0x1A, 0x15, 0x15, 0x11, 0x11],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' | 'n' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' | 'o' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' | 'p' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' | 'q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' | 'r' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' | 's' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' | 't' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' | 'u' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' | 'v' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' | 'w' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' | 'x' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' | 'y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' | 'z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E],
        '6' => [0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '/' => [0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        ' ' => [0x00; 7],
        _ => [0x1F, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1F],
    }
}

/// Draws a compact 5x7 text label with an optional background pill onto `img`.
fn draw_text_pill(
    img: &mut image::RgbaImage,
    x: i32,
    y: i32,
    text: &str,
    fg: [u8; 4],
    bg: Option<[u8; 4]>,
) {
    let chars: Vec<char> = text.chars().collect();
    if chars.is_empty() {
        return;
    }
    let text_w = (chars.len() as i32) * 6 - 1;
    let text_h = 7;
    let pad_x = 3;
    let pad_y = 2;

    if let Some(bg_col) = bg {
        fill_rect_alpha(
            img,
            x - pad_x,
            y - pad_y,
            text_w + pad_x * 2,
            text_h + pad_y * 2,
            bg_col,
        );
    }

    for (idx, ch) in chars.iter().enumerate() {
        let rows = glyph_5x7(*ch);
        let gx = x + (idx as i32) * 6;
        for (row_idx, &bits) in rows.iter().enumerate() {
            for col in 0..5 {
                if (bits & (0x10 >> col)) != 0 {
                    blend_pixel(img, gx + col, y + row_idx as i32, fg);
                }
            }
        }
    }
}

/// Draws an engineering `mm` scale bar in the bottom-right corner of the given quadrant.
fn draw_scale_bar(
    img: &mut image::RgbaImage,
    qx: u32,
    qy: u32,
    qw: u32,
    qh: u32,
    camera: &OrbitCamera,
) {
    if qw < 48 || qh < 32 {
        return;
    }
    let view = camera.view_matrix();
    let right = [view[(0, 0)], view[(0, 1)], view[(0, 2)]];
    let p0 = camera.target;
    let p1 = [p0[0] + right[0], p0[1] + right[1], p0[2] + right[2]];
    let vp = camera.view_proj_matrix();
    let (Some(s0), Some(s1)) = (project_point(&vp, p0, qw, qh), project_point(&vp, p1, qw, qh)) else {
        return;
    };
    let px_per_meter = ((s1[0] - s0[0]).powi(2) + (s1[1] - s0[1]).powi(2)).sqrt();
    if !px_per_meter.is_finite() || px_per_meter <= 1e-4 {
        return;
    }
    let px_per_mm = px_per_meter / 1000.0;
    let max_bar_px = (qw as f32 - 24.0).clamp(16.0, 96.0);
    let target_px = (qw as f32 * 0.25).clamp(20.0, max_bar_px);
    let raw_mm = target_px / px_per_mm;

    let exp = raw_mm.max(1e-4).log10().floor();
    let base = 10.0f32.powf(exp);
    let mut nice_mm = base;
    for mult in [5.0f32, 2.0, 1.0] {
        let candidate = mult * base;
        if candidate * px_per_mm <= max_bar_px {
            nice_mm = candidate;
            break;
        }
    }
    let bar_px = (nice_mm * px_per_mm).round().clamp(12.0, max_bar_px) as i32;
    let label = if nice_mm >= 1.0 {
        format!("{} mm", nice_mm.round() as u64)
    } else {
        format!("{nice_mm:.2} mm")
    };

    let x_end = (qx + qw) as i32 - 10;
    let x_start = (x_end - bar_px).max(qx as i32 + 6);
    let y_bar = (qy + qh) as i32 - 10;
    let bar_col = [235, 242, 252, 240];

    fill_rect_alpha(
        img,
        x_start - 4,
        y_bar - 16,
        (x_end - x_start) + 8,
        20,
        [16, 20, 28, 190],
    );
    draw_thick_line_2d(img, x_start as f32, y_bar as f32, x_end as f32, y_bar as f32, bar_col);
    draw_line_2d(img, x_start as f32, (y_bar - 4) as f32, x_start as f32, (y_bar + 2) as f32, bar_col);
    draw_line_2d(img, x_end as f32, (y_bar - 4) as f32, x_end as f32, (y_bar + 2) as f32, bar_col);

    let text_w = (label.chars().count() as i32) * 6 - 1;
    let text_x = ((x_start + x_end - text_w) / 2).max(qx as i32 + 4);
    draw_text_pill(img, text_x, y_bar - 13, &label, bar_col, None);
}

/// Evaluates the 5-stop Jet colormap matching `FEA_HEATMAP_SHADER_WGSL::colormap_jet`.
fn eval_jet_rgb_u8(t: f32) -> [u8; 4] {
    let val = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 };
    let [r, g, b] = if val <= 0.25 {
        let f = val / 0.25;
        [0.0, f, 1.0]
    } else if val <= 0.50 {
        let f = (val - 0.25) / 0.25;
        [0.0, 1.0, 1.0 - f]
    } else if val <= 0.75 {
        let f = (val - 0.50) / 0.25;
        [f, 1.0, 0.0]
    } else {
        let f = (val - 0.75) / 0.25;
        [1.0, 1.0 - f, 0.0]
    };
    [
        (r * 255.0).round() as u8,
        (g * 255.0).round() as u8,
        (b * 255.0).round() as u8,
        255,
    ]
}

fn format_stress_tick_mpa(val: f64) -> String {
    let v = if val.is_finite() { val.max(0.0) } else { 0.0 };
    if v >= 1000.0 {
        format!("{v:.0}")
    } else if v >= 10.0 || v == 0.0 {
        format!("{v:.1}")
    } else {
        format!("{v:.2}")
    }
}

/// Draws a vertical Jet colorbar legend with numeric MPa tick labels and FoS summary
/// in the top-right corner of an FEA heatmap image.
fn draw_fea_colorbar_legend(img: &mut image::RgbaImage, legend: &FeaColorbarLegend) {
    let (w, h) = img.dimensions();
    if w < 180 || h < 140 {
        return;
    }

    let min_mpa = if legend.min_mpa.is_finite() {
        legend.min_mpa
    } else {
        0.0
    };
    let max_mpa = if legend.max_mpa.is_finite() {
        legend.max_mpa.max(min_mpa)
    } else {
        min_mpa
    };

    let ticks = [1.0_f64, 0.75, 0.50, 0.25, 0.0];
    let tick_labels: Vec<String> = ticks
        .iter()
        .map(|&t| format_stress_tick_mpa(min_mpa + (max_mpa - min_mpa) * t))
        .collect();
    let max_label_chars = tick_labels
        .iter()
        .map(|s| s.chars().count())
        .max()
        .unwrap_or(4);

    let fos_line = legend
        .safety_factor
        .filter(|v| v.is_finite())
        .map(|fos| {
            let clamped = fos.min(99.9);
            format!("FoS:{clamped:.2}")
        });
    let footer_chars = fos_line.as_ref().map_or(0, |s| s.chars().count());

    let bar_w: i32 = 14;
    let bar_h: i32 = ((h as f32) * 0.38).round().clamp(96.0, 210.0) as i32;
    let label_w = (max_label_chars as i32) * 6 + 6;
    let content_w = (bar_w + 8 + label_w).max((footer_chars as i32) * 6);
    let pad_x: i32 = 8;
    let pad_y: i32 = 8;
    let header_h: i32 = 14;
    let footer_h: i32 = if fos_line.is_some() { 15 } else { 4 };

    let panel_w = content_w + pad_x * 2;
    let panel_h = pad_y * 2 + header_h + bar_h + footer_h;
    if panel_w + 20 >= w as i32 || panel_h + 20 >= h as i32 {
        return;
    }

    let panel_x = w as i32 - panel_w - 10;
    let panel_y = 10;

    // Translucent dark card + crisp 1px border
    fill_rect_alpha(img, panel_x, panel_y, panel_w, panel_h, [16, 20, 28, 214]);
    let border_col = [95, 110, 132, 220];
    draw_line_2d(
        img,
        panel_x as f32,
        panel_y as f32,
        (panel_x + panel_w - 1) as f32,
        panel_y as f32,
        border_col,
    );
    draw_line_2d(
        img,
        panel_x as f32,
        (panel_y + panel_h - 1) as f32,
        (panel_x + panel_w - 1) as f32,
        (panel_y + panel_h - 1) as f32,
        border_col,
    );
    draw_line_2d(
        img,
        panel_x as f32,
        panel_y as f32,
        panel_x as f32,
        (panel_y + panel_h - 1) as f32,
        border_col,
    );
    draw_line_2d(
        img,
        (panel_x + panel_w - 1) as f32,
        panel_y as f32,
        (panel_x + panel_w - 1) as f32,
        (panel_y + panel_h - 1) as f32,
        border_col,
    );

    // Header: "MPa"
    draw_text_pill(
        img,
        panel_x + pad_x,
        panel_y + pad_y,
        "MPa",
        [240, 205, 110, 255],
        None,
    );

    let bar_x = panel_x + pad_x;
    let bar_y = panel_y + pad_y + header_h;

    // Gradient fill (top = 1.0 red, bottom = 0.0 blue)
    for dy in 0..bar_h {
        let t = 1.0 - (dy as f32) / ((bar_h - 1).max(1) as f32);
        let col = eval_jet_rgb_u8(t);
        for dx in 0..bar_w {
            blend_pixel(img, bar_x + dx, bar_y + dy, col);
        }
    }

    // Crisp outline around bar
    let bar_border = [210, 220, 232, 200];
    draw_line_2d(
        img,
        bar_x as f32,
        bar_y as f32,
        (bar_x + bar_w - 1) as f32,
        bar_y as f32,
        bar_border,
    );
    draw_line_2d(
        img,
        bar_x as f32,
        (bar_y + bar_h - 1) as f32,
        (bar_x + bar_w - 1) as f32,
        (bar_y + bar_h - 1) as f32,
        bar_border,
    );
    draw_line_2d(
        img,
        bar_x as f32,
        bar_y as f32,
        bar_x as f32,
        (bar_y + bar_h - 1) as f32,
        bar_border,
    );
    draw_line_2d(
        img,
        (bar_x + bar_w - 1) as f32,
        bar_y as f32,
        (bar_x + bar_w - 1) as f32,
        (bar_y + bar_h - 1) as f32,
        bar_border,
    );

    // 5 tick marks and numeric MPa labels
    for (idx, (&t, lbl)) in ticks.iter().zip(tick_labels.iter()).enumerate() {
        let ty = bar_y + (((1.0 - t) * ((bar_h - 1) as f64)).round() as i32);
        draw_line_2d(
            img,
            (bar_x + bar_w) as f32,
            ty as f32,
            (bar_x + bar_w + 4) as f32,
            ty as f32,
            [225, 232, 242, 240],
        );
        let text_y = (ty - 3).clamp(bar_y - 2, bar_y + bar_h - 6);
        let fg = if idx == 0 {
            [255, 130, 120, 255]
        } else {
            [228, 236, 246, 255]
        };
        draw_text_pill(img, bar_x + bar_w + 7, text_y, lbl, fg, None);
    }

    if let Some(ref fos_str) = fos_line {
        let fos_val = legend.safety_factor.unwrap_or(1.0);
        let fos_col = if fos_val >= 1.5 {
            [74, 222, 128, 255]
        } else if fos_val >= 1.0 {
            [250, 204, 21, 255]
        } else {
            [248, 113, 113, 255]
        };
        draw_text_pill(
            img,
            panel_x + pad_x,
            bar_y + bar_h + 7,
            fos_str,
            fos_col,
            None,
        );
    }
}

/// Projects 3D engineering annotations (fixed supports, force vectors, joint axes) onto an `RgbaImage`.
fn draw_annotations_onto_rgba(
    img: &mut image::RgbaImage,
    annotations: &[ViewportAnnotation],
    camera: &OrbitCamera,
    scene_diag: f32,
) {
    let (w, h) = img.dimensions();
    let vp = camera.view_proj_matrix();
    let ref_len = (if scene_diag.is_finite() && scene_diag > 1e-5 {
        scene_diag
    } else {
        1.0
    }) * 0.18;

    for ann in annotations {
        match ann {
            ViewportAnnotation::FixedConstraint { position, normal } => {
                let p = [position[0] as f32, position[1] as f32, position[2] as f32];
                let Some([sx, sy]) = project_point(&vp, p, w, h) else {
                    continue;
                };
                let green = [45, 235, 115, 255];
                // Support triangle + base bar
                draw_thick_line_2d(img, sx, sy, sx - 6.0, sy + 9.0, green);
                draw_thick_line_2d(img, sx, sy, sx + 6.0, sy + 9.0, green);
                draw_thick_line_2d(img, sx - 7.0, sy + 9.0, sx + 7.0, sy + 9.0, green);
                // Normal indicator tick
                let n = [normal[0] as f32, normal[1] as f32, normal[2] as f32];
                let n_len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                if n_len > 1e-5 {
                    let s = (ref_len * 0.45) / n_len;
                    let p_tip = [p[0] + n[0] * s, p[1] + n[1] * s, p[2] + n[2] * s];
                    if let Some([tx, ty]) = project_point(&vp, p_tip, w, h) {
                        draw_line_2d(img, sx, sy, tx, ty, green);
                    }
                }
            }
            ViewportAnnotation::ForceVector {
                origin,
                direction,
                label,
            } => {
                let p0 = [origin[0] as f32, origin[1] as f32, origin[2] as f32];
                let Some([x0, y0]) = project_point(&vp, p0, w, h) else {
                    continue;
                };
                let orange = [255, 92, 36, 255];
                let d = [direction[0] as f32, direction[1] as f32, direction[2] as f32];
                let d_len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                if d_len > 1e-6 {
                    let s = ref_len / d_len;
                    let p1 = [p0[0] + d[0] * s, p0[1] + d[1] * s, p0[2] + d[2] * s];
                    if let Some([x1, y1]) = project_point(&vp, p1, w, h) {
                        draw_thick_line_2d(img, x0, y0, x1, y1, orange);
                        let vx = x1 - x0;
                        let vy = y1 - y0;
                        let v_len = (vx * vx + vy * vy).sqrt();
                        if v_len > 3.0 {
                            let ux = vx / v_len;
                            let uy = vy / v_len;
                            let px = -uy;
                            let py = ux;
                            let head = 8.0;
                            let wing = 4.0;
                            draw_thick_line_2d(
                                img,
                                x1,
                                y1,
                                x1 - ux * head + px * wing,
                                y1 - uy * head + py * wing,
                                orange,
                            );
                            draw_thick_line_2d(
                                img,
                                x1,
                                y1,
                                x1 - ux * head - px * wing,
                                y1 - uy * head - py * wing,
                                orange,
                            );
                        }
                        if let Some(txt) = label {
                            draw_text_pill(
                                img,
                                x1.round() as i32 + 4,
                                y1.round() as i32 - 4,
                                txt,
                                [255, 225, 200, 255],
                                Some([24, 16, 14, 200]),
                            );
                        }
                        continue;
                    }
                }
                fill_rect_alpha(img, x0.round() as i32 - 3, y0.round() as i32 - 3, 6, 6, orange);
            }
            ViewportAnnotation::JointAxis { origin, axis, kind } => {
                let p0 = [origin[0] as f32, origin[1] as f32, origin[2] as f32];
                let Some([cx, cy]) = project_point(&vp, p0, w, h) else {
                    continue;
                };
                let cyan = [45, 225, 255, 255];
                // Diamond anchor marker
                draw_thick_line_2d(img, cx, cy - 5.0, cx + 5.0, cy, cyan);
                draw_thick_line_2d(img, cx + 5.0, cy, cx, cy + 5.0, cyan);
                draw_thick_line_2d(img, cx, cy + 5.0, cx - 5.0, cy, cyan);
                draw_thick_line_2d(img, cx - 5.0, cy, cx, cy - 5.0, cyan);

                let a = [axis[0] as f32, axis[1] as f32, axis[2] as f32];
                let a_len = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
                if a_len > 1e-6 {
                    let s = (ref_len * 0.85) / a_len;
                    let pa = [p0[0] - a[0] * s, p0[1] - a[1] * s, p0[2] - a[2] * s];
                    let pb = [p0[0] + a[0] * s, p0[1] + a[1] * s, p0[2] + a[2] * s];
                    if let (Some([ax, ay]), Some([bx, by])) =
                        (project_point(&vp, pa, w, h), project_point(&vp, pb, w, h))
                    {
                        // Dashed axis line (4 sub-segments)
                        for seg in 0..4 {
                            let t0 = (seg as f32) * 0.25;
                            let t1 = t0 + 0.16;
                            draw_thick_line_2d(
                                img,
                                ax + (bx - ax) * t0,
                                ay + (by - ay) * t0,
                                ax + (bx - ax) * t1,
                                ay + (by - ay) * t1,
                                cyan,
                            );
                        }
                    }
                }
                if !kind.is_empty() {
                    draw_text_pill(
                        img,
                        cx.round() as i32 + 7,
                        cy.round() as i32 - 6,
                        kind,
                        [210, 248, 255, 255],
                        Some([14, 24, 30, 200]),
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mcp_cad_core::primitives::create_box;

    const PNG_MAGIC: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];

    #[test]
    fn test_p5_t9_software_cpu_fallback_renders_valid_non_uniform_pngs_and_heatmap() {
        let renderer = OffscreenRenderer::new_software_cpu();
        assert!(renderer.is_software_cpu());
        assert_eq!(renderer.backend_name(), "software_cpu");
        assert!(renderer.device().is_none());
        assert!(renderer.queue().is_none());

        let mut cube = create_box(1.0, 1.0, 1.0);
        // 1. Standard CAD shaded render produces valid PNG with geometry distinct from background
        let shaded_png = renderer
            .render_mesh_png(&cube, CameraPreset::Isometric, 320, 240)
            .expect("CPU fallback shaded render must succeed");
        assert!(shaded_png.len() > 200);
        assert_eq!(&shaded_png[0..8], &PNG_MAGIC);

        let shaded_img = image::load_from_memory(&shaded_png)
            .expect("Shaded PNG must decode cleanly")
            .to_rgba8();
        assert_eq!(shaded_img.dimensions(), (320, 240));
        let bg = [38u8, 43, 51, 255];
        let fg_pixels = shaded_img.pixels().filter(|p| p.0 != bg).count();
        assert!(
            fg_pixels > 5_000,
            "Expected substantial rasterized geometry pixels, got {fg_pixels}"
        );

        // 2. All debug modes render valid distinct PNGs (including wireframe & boundary edges)
        cube.indices.remove(0); // introduce open boundary edges & exposed interior backface
        let wireframe_png = renderer
            .render_mesh_png_debug(&cube, CameraPreset::Isometric, DebugRenderMode::Wireframe, 240, 180)
            .expect("CPU fallback wireframe render must succeed");
        let normals_png = renderer
            .render_mesh_png_debug(&cube, CameraPreset::Isometric, DebugRenderMode::Normals, 240, 180)
            .expect("CPU fallback normals render must succeed");
        let backfaces_png = renderer
            .render_mesh_png_debug(&cube, CameraPreset::Isometric, DebugRenderMode::Backfaces, 240, 180)
            .expect("CPU fallback backfaces render must succeed");
        let boundary_png = renderer
            .render_mesh_png_debug(&cube, CameraPreset::Isometric, DebugRenderMode::BoundaryEdges, 240, 180)
            .expect("CPU fallback boundary edges render must succeed");
        let flat_png = renderer
            .render_mesh_png_debug(&cube, CameraPreset::Isometric, DebugRenderMode::FlatShading, 240, 180)
            .expect("CPU fallback flat shading render must succeed");

        for bytes in [&wireframe_png, &normals_png, &backfaces_png, &boundary_png, &flat_png] {
            assert_eq!(&bytes[0..8], &PNG_MAGIC);
            assert!(bytes.len() > 150);
        }
        assert_ne!(wireframe_png, normals_png);
        assert_ne!(boundary_png, flat_png);

        // BoundaryEdges mode must actually draw bright amber boundary pixels (R > 200, G > 170, B < 60)
        let boundary_img = image::load_from_memory(&boundary_png).unwrap().to_rgba8();
        let amber_pixels = boundary_img
            .pixels()
            .filter(|p| p.0[0] > 200 && p.0[1] > 170 && p.0[2] < 60)
            .count();
        assert!(
            amber_pixels > 20,
            "BoundaryEdges overlay should highlight open edges in amber, got {amber_pixels} px"
        );

        // 3. FEA heatmap renders gradient from blue (low stress) to red (high stress)
        let beam = create_box(2.0, 0.4, 0.4);
        let scalars: Vec<f32> = beam
            .vertices
            .iter()
            .map(|v| ((v.position[0] + 1.0) * 0.5) as f32)
            .collect();
        let fea_png = renderer
            .render_fea_heatmap_png(&beam, &scalars, CameraPreset::Front, 320, 240)
            .expect("CPU fallback FEA heatmap render must succeed");
        assert_eq!(&fea_png[0..8], &PNG_MAGIC);
        let fea_img = image::load_from_memory(&fea_png).unwrap().to_rgba8();
        let blue_px = fea_img
            .pixels()
            .filter(|p| p.0 != bg && p.0[2] > 150 && p.0[0] < 60)
            .count();
        let red_px = fea_img
            .pixels()
            .filter(|p| p.0 != bg && p.0[0] > 150 && p.0[2] < 60)
            .count();
        assert!(
            blue_px > 200 && red_px > 200,
            "FEA heatmap should contain both blue ({blue_px}) and red ({red_px}) gradient zones"
        );

        // 4. Error handling parity (invalid dimensions, empty mesh, scalar mismatch)
        assert!(matches!(
            renderer.render_mesh_png(&beam, CameraPreset::Isometric, 0, 200),
            Err(ViewerError::InvalidDimensions { width: 0, height: 200 })
        ));
        assert!(matches!(
            renderer.render_fea_heatmap_png(&beam, &[0.5], CameraPreset::Front, 160, 120),
            Err(ViewerError::StressScalarMismatch { .. })
        ));
    }

    #[test]
    fn test_opt10_six_ortho_presets_and_isometric_render_distinct_images() {
        let renderer = OffscreenRenderer::new_software_cpu();
        // Asymmetric L-like mesh (two boxes offset) so all 7 views are clearly distinct
        let mut mesh = create_box(2.0, 0.8, 0.5);
        let top_block = create_box(0.5, 0.6, 0.4);
        let offset = mesh.vertices.len() as u32;
        for mut v in top_block.vertices {
            v.position[0] += 0.6;
            v.position[1] += 0.5;
            v.position[2] += 0.15;
            mesh.vertices.push(v);
        }
        for tri in top_block.indices {
            mesh.indices.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
        }

        let presets = [
            CameraPreset::Isometric,
            CameraPreset::Front,
            CameraPreset::Back,
            CameraPreset::Left,
            CameraPreset::Right,
            CameraPreset::Top,
            CameraPreset::Bottom,
        ];

        let mut images = Vec::with_capacity(presets.len());
        for preset in presets {
            let opts = ViewportRenderOptions {
                camera: ViewportCameraSpec::Preset(preset),
                ..Default::default()
            };
            let png = renderer
                .render_mesh_png_with_options(&mesh, &opts, 200, 150)
                .expect("Preset render must succeed");
            assert_eq!(&png[0..8], &PNG_MAGIC);
            images.push(png);
        }

        for i in 0..images.len() {
            for j in (i + 1)..images.len() {
                assert_ne!(
                    images[i], images[j],
                    "Presets {i} and {j} must produce distinct viewport images"
                );
            }
        }
    }

    #[test]
    fn test_opt10_multiview_2x2_dimensions_grid_and_labels() {
        let renderer = OffscreenRenderer::new_software_cpu();
        let mesh = create_box(1.5, 0.8, 0.4);
        let opts = ViewportRenderOptions {
            layout: ViewportLayoutMode::Multiview2x2,
            ..Default::default()
        };

        let png = renderer
            .render_mesh_png_with_options(&mesh, &opts, 400, 300)
            .expect("Multiview 2x2 CAD render must succeed");
        assert_eq!(&png[0..8], &PNG_MAGIC);
        let img = image::load_from_memory(&png).unwrap().to_rgba8();
        assert_eq!(img.dimensions(), (400, 300));

        // 1px grid divider at x = 200 and y = 150
        let divider = image::Rgba([95, 110, 132, 255]);
        assert_eq!(*img.get_pixel(200, 10), divider);
        assert_eq!(*img.get_pixel(10, 150), divider);

        // Label text pills rendered in quadrant top-left corners (bright white-ish text pixels)
        let img_ref = &img;
        let bright_label_px = (6..60)
            .flat_map(|x| (6..22).map(move |y| img_ref.get_pixel(x, y).0))
            .filter(|px| px[0] > 200 && px[1] > 200 && px[2] > 200)
            .count();
        assert!(bright_label_px >= 10, "Expected ISO label pixels in top-left quadrant");

        // FEA multiview 2x2 also succeeds
        let scalars = vec![0.5f32; mesh.vertices.len()];
        let fea_png = renderer
            .render_fea_heatmap_png_with_options(&mesh, &scalars, &opts, 320, 240)
            .expect("Multiview 2x2 FEA render must succeed");
        let fea_img = image::load_from_memory(&fea_png).unwrap().to_rgba8();
        assert_eq!(fea_img.dimensions(), (320, 240));
    }

    #[test]
    fn test_z_up_top_vs_front_and_multiview_2x2_xy_disk() {
        use mcp_cad_core::primitives::create_cylinder;

        let renderer = OffscreenRenderer::new_software_cpu();
        // Thin flat disk in XY plane: radius = 0.0525 m, thickness along Z = 0.003 m
        let disk = create_cylinder(0.0525, 0.003, 48);
        let bg = [38u8, 43, 51, 255];

        let fg_aspect = |img: &image::RgbaImage, x0: u32, y0: u32, w: u32, h: u32| -> (u32, u32) {
            let mut min_x = u32::MAX;
            let mut max_x = 0u32;
            let mut min_y = u32::MAX;
            let mut max_y = 0u32;
            for y in y0..(y0 + h) {
                for x in x0..(x0 + w) {
                    let px = img.get_pixel(x, y).0;
                    // Ignore label pill area in top-left of quadrant and scale bar in bottom-right
                    if x < x0 + 60 && y < y0 + 24 {
                        continue;
                    }
                    if px != bg {
                        min_x = min_x.min(x);
                        max_x = max_x.max(x);
                        min_y = min_y.min(y);
                        max_y = max_y.max(y);
                    }
                }
            }
            (max_x.saturating_sub(min_x) + 1, max_y.saturating_sub(min_y) + 1)
        };

        // Top (+Z looking down onto XY plane): circular -> ~1:1 aspect ratio
        let top_png = renderer
            .render_mesh_png(&disk, CameraPreset::Top, 240, 240)
            .unwrap();
        let top_img = image::load_from_memory(&top_png).unwrap().to_rgba8();
        let (tw, th) = fg_aspect(&top_img, 0, 0, 240, 240);
        assert!(
            th > tw * 7 / 10,
            "Z-up TOP view of XY disk must be circular (tw={tw}, th={th})"
        );

        // Front (-Y looking towards +Y): edge-on thin strip -> height << width
        let front_png = renderer
            .render_mesh_png(&disk, CameraPreset::Front, 240, 240)
            .unwrap();
        let front_img = image::load_from_memory(&front_png).unwrap().to_rgba8();
        let (fw, fh) = fg_aspect(&front_img, 0, 0, 240, 240);
        assert!(
            fh * 4 < fw,
            "Z-up FRONT view of XY disk must be edge-on thin strip (fw={fw}, fh={fh})"
        );

        // multiview_2x2: FRONT in top-right (edge-on), TOP in bottom-left (circular), RIGHT in bottom-right (edge-on)
        let mv_png = renderer
            .render_mesh_png_with_options(
                &disk,
                &ViewportRenderOptions {
                    layout: ViewportLayoutMode::Multiview2x2,
                    ..Default::default()
                },
                400,
                400,
            )
            .unwrap();
        let mv_img = image::load_from_memory(&mv_png).unwrap().to_rgba8();
        let (mv_fw, mv_fh) = fg_aspect(&mv_img, 201, 0, 199, 199);
        let (mv_tw, mv_th) = fg_aspect(&mv_img, 0, 201, 199, 199);
        assert!(
            mv_fh * 4 < mv_fw,
            "multiview_2x2 FRONT panel must show XY disk edge-on (w={mv_fw}, h={mv_fh})"
        );
        assert!(
            mv_th > mv_tw * 7 / 10,
            "multiview_2x2 TOP panel must show XY disk circular plan view (w={mv_tw}, h={mv_th})"
        );
    }

    #[test]
    fn test_opt10_clip_plane_slicing_and_annotations() {
        let renderer = OffscreenRenderer::new_software_cpu();
        let mesh = create_box(2.0, 1.0, 1.0);

        let full_png = renderer
            .render_mesh_png_with_options(&mesh, &ViewportRenderOptions::default(), 240, 180)
            .unwrap();

        let clipped_opts = ViewportRenderOptions {
            clip_plane: Some(ClipPlaneInput::Preset(ClipPlanePreset::MidX)),
            ..Default::default()
        };
        let clipped_png = renderer
            .render_mesh_png_with_options(&mesh, &clipped_opts, 240, 180)
            .unwrap();
        assert_ne!(full_png, clipped_png, "Clip plane mid_x must alter rendered geometry");

        // Verify cut-line pixels (cyan [0.2, 0.95, 1.0]) appear along x=0 slice
        let clipped_img = image::load_from_memory(&clipped_png).unwrap().to_rgba8();
        let cyan_px = clipped_img
            .pixels()
            .filter(|p| p.0[2] > 210 && p.0[1] > 200 && p.0[0] < 100)
            .count();
        assert!(cyan_px > 10, "Clipped CAD mesh should render cyan cut-plane silhouette, got {cyan_px}");

        // Verify show_annotations draws green support & orange force pixels
        let annotated_opts = ViewportRenderOptions {
            show_annotations: true,
            annotations: vec![
                ViewportAnnotation::FixedConstraint {
                    position: [-0.8, 0.0, 0.0],
                    normal: [-1.0, 0.0, 0.0],
                },
                ViewportAnnotation::ForceVector {
                    origin: [0.8, 0.4, 0.0],
                    direction: [0.0, -1.0, 0.0],
                    label: Some("500N".to_string()),
                },
                ViewportAnnotation::JointAxis {
                    origin: [0.0, 0.0, 0.4],
                    axis: [0.0, 0.0, 1.0],
                    kind: "REV".to_string(),
                },
            ],
            ..Default::default()
        };
        let ann_png = renderer
            .render_mesh_png_with_options(&mesh, &annotated_opts, 240, 180)
            .unwrap();
        assert_ne!(full_png, ann_png, "Annotations must modify rendered output");
        let ann_img = image::load_from_memory(&ann_png).unwrap().to_rgba8();
        let green_px = ann_img
            .pixels()
            .filter(|p| p.0[1] > 180 && p.0[0] < 100 && p.0[2] < 150)
            .count();
        let orange_px = ann_img
            .pixels()
            .filter(|p| p.0[0] > 200 && p.0[1] > 50 && p.0[1] < 140 && p.0[2] < 80)
            .count();
        assert!(green_px > 5, "Expected green fixed constraint pixels, got {green_px}");
        assert!(orange_px > 5, "Expected orange force vector pixels, got {orange_px}");
    }

    #[test]
    fn test_opt10_clip_plane_validation_and_fea_clipping() {
        assert!(ClipPlane::new([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]).is_err());
        assert!(ClipPlane::new([f64::NAN, 0.0, 0.0], [1.0, 0.0, 0.0]).is_err());
        let p = ClipPlane::new([0.0, 0.0, 0.0], [3.0, 4.0, 0.0]).unwrap();
        assert!((p.normal[0] - 0.6).abs() < 1e-12);
        assert!((p.normal[1] - 0.8).abs() < 1e-12);

        let renderer = OffscreenRenderer::new_software_cpu();
        let mesh = create_box(2.0, 0.6, 0.6);
        let scalars: Vec<f32> = mesh
            .vertices
            .iter()
            .map(|v| ((v.position[0] + 1.0) * 0.5) as f32)
            .collect();
        let opts = ViewportRenderOptions {
            clip_plane: Some(ClipPlaneInput::Preset(ClipPlanePreset::MidX)),
            show_annotations: true,
            annotations: vec![ViewportAnnotation::ForceVector {
                origin: [0.0, 0.2, 0.0],
                direction: [0.0, -1.0, 0.0],
                label: Some("100N".to_string()),
            }],
            ..Default::default()
        };
        let png = renderer
            .render_fea_heatmap_png_with_options(&mesh, &scalars, &opts, 240, 180)
            .expect("Clipped FEA heatmap render must succeed");
        assert_eq!(&png[0..8], &PNG_MAGIC);
    }

    #[test]
    fn test_fea_colorbar_legend_rendered_in_single_and_multiview_png() {
        let renderer = OffscreenRenderer::new_software_cpu();
        let mesh = create_box(0.10, 0.04, 0.02);
        let scalars: Vec<f32> = mesh
            .vertices
            .iter()
            .map(|v| ((v.position[0] + 0.05) / 0.10) as f32)
            .collect();

        let opts_no_legend = ViewportRenderOptions {
            camera: ViewportCameraSpec::Preset(CameraPreset::Isometric),
            layout: ViewportLayoutMode::Single,
            fea_legend: None,
            ..Default::default()
        };
        let opts_with_legend = ViewportRenderOptions {
            camera: ViewportCameraSpec::Preset(CameraPreset::Isometric),
            layout: ViewportLayoutMode::Single,
            fea_legend: Some(FeaColorbarLegend {
                min_mpa: 0.0,
                max_mpa: 113.56,
                yield_strength_mpa: Some(250.0),
                safety_factor: Some(2.20),
            }),
            ..Default::default()
        };

        let png_no_leg = renderer
            .render_fea_heatmap_png_with_options(&mesh, &scalars, &opts_no_legend, 400, 300)
            .unwrap();
        let png_with_leg = renderer
            .render_fea_heatmap_png_with_options(&mesh, &scalars, &opts_with_legend, 400, 300)
            .unwrap();
        assert_ne!(png_no_leg, png_with_leg, "Colorbar legend must be drawn onto the PNG");

        let img = image::load_from_memory(&png_with_leg).unwrap().to_rgba8();
        // Top-right corner region should contain pure red (top of colorbar) and pure blue (bottom of colorbar)
        let mut red_bar_px = 0usize;
        let mut blue_bar_px = 0usize;
        for y in 0..220 {
            for x in 280..400 {
                let p = img.get_pixel(x, y).0;
                if p[0] > 230 && p[1] < 40 && p[2] < 40 {
                    red_bar_px += 1;
                }
                if p[2] > 230 && p[0] < 40 && p[1] < 40 {
                    blue_bar_px += 1;
                }
            }
        }
        assert!(red_bar_px >= 10, "Expected red peak bar pixels in top-right legend, got {red_bar_px}");
        assert!(blue_bar_px >= 10, "Expected blue min bar pixels in top-right legend, got {blue_bar_px}");

        // Multiview 2x2 should also render the colorbar legend cleanly without panic
        let mv_opts = ViewportRenderOptions {
            layout: ViewportLayoutMode::Multiview2x2,
            fea_legend: opts_with_legend.fea_legend,
            ..Default::default()
        };
        let mv_png = renderer
            .render_fea_heatmap_png_with_options(&mesh, &scalars, &mv_opts, 640, 480)
            .unwrap();
        assert_eq!(&mv_png[0..8], &PNG_MAGIC);
    }

    #[test]
    fn test_colored_meshes_render_distinct_part_colors_cpu_and_clipped_multiview() {
        let renderer = OffscreenRenderer::new_software_cpu();
        let mut left_box = create_box(0.05, 0.05, 0.05);
        for v in &mut left_box.vertices {
            v.position[0] -= 0.05;
        }
        let mut right_box = create_box(0.05, 0.05, 0.05);
        for v in &mut right_box.vertices {
            v.position[0] += 0.05;
        }

        let parts = [
            ColoredMeshPart {
                mesh: &left_box,
                color: [1.0, 0.1, 0.1, 1.0],
            },
            ColoredMeshPart {
                mesh: &right_box,
                color: [0.1, 0.2, 1.0, 1.0],
            },
        ];

        let opts = ViewportRenderOptions {
            camera: ViewportCameraSpec::Preset(CameraPreset::Front),
            ..Default::default()
        };
        let png = renderer
            .render_colored_meshes_png_with_options(&parts, &opts, 320, 240)
            .expect("Colored meshes render must succeed");
        assert_eq!(&png[0..8], &PNG_MAGIC);

        let img = image::load_from_memory(&png).unwrap().to_rgba8();
        let red_px = img
            .pixels()
            .filter(|p| p.0[0] > 140 && p.0[2] < 90)
            .count();
        let blue_px = img
            .pixels()
            .filter(|p| p.0[2] > 140 && p.0[0] < 90)
            .count();
        assert!(red_px > 500, "Expected red part pixels, got {red_px}");
        assert!(blue_px > 500, "Expected blue part pixels, got {blue_px}");

        let top_clip_opts = ViewportRenderOptions {
            camera: ViewportCameraSpec::Preset(CameraPreset::Top),
            clip_plane: Some(ClipPlaneInput::Preset(ClipPlanePreset::MidZ)),
            ..Default::default()
        };
        let top_clip_png = renderer
            .render_colored_meshes_png_with_options(&parts, &top_clip_opts, 320, 240)
            .expect("Clipped top colored meshes render must succeed");
        let top_clip_img = image::load_from_memory(&top_clip_png).unwrap().to_rgba8();
        let cap_red_px = top_clip_img
            .pixels()
            .filter(|p| p.0[0] > 140 && p.0[1] < 60 && p.0[2] < 60)
            .count();
        let cap_blue_px = top_clip_img
            .pixels()
            .filter(|p| p.0[2] > 140 && p.0[0] < 60 && p.0[1] < 80)
            .count();
        let cap_orange_px = top_clip_img
            .pixels()
            .filter(|p| p.0[0] > 170 && p.0[1] > 65 && p.0[1] < 155 && p.0[2] < 75)
            .count();
        assert!(cap_red_px > 400, "Expected red cap fill pixels for red part, got {cap_red_px}");
        assert!(cap_blue_px > 400, "Expected blue cap fill pixels for blue part, got {cap_blue_px}");
        assert_eq!(cap_orange_px, 0, "Expected no hardcoded orange cap pixels when parts have colors");

        let mv_clip_opts = ViewportRenderOptions {
            layout: ViewportLayoutMode::Multiview2x2,
            clip_plane: Some(ClipPlaneInput::Preset(ClipPlanePreset::MidZ)),
            ..Default::default()
        };
        let mv_png = renderer
            .render_colored_meshes_png_with_options(&parts, &mv_clip_opts, 400, 300)
            .expect("Clipped multiview colored meshes render must succeed");
        assert_eq!(&mv_png[0..8], &PNG_MAGIC);
    }
}
