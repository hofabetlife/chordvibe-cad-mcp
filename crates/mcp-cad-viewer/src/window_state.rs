//! Cohesive state subsystems backing the interactive WGPU [`CadWindowApp`].
//!
//! Splits the former 53-field `CadWindowApp` god struct into focused domain
//! components:
//! - [`ViewerSceneState`]: active CAD mesh/part, tessellation quality, FEA stress data, render mode.
//! - [`MultiViewCameras`]: 4-viewport Cinema 4D camera rig, layout mode, hit-testing & synchronized pan/zoom.
//! - [`PointerInputState`]: mouse button flags and cursor tracking.
//! - [`AnimationPlaybackState`]: multi-frame simulation playback clock and frame cursor.
//! - [`GpuContext`]: WGPU window/surface, pipelines, and GPU buffers initialized atomically together.

use std::sync::Arc;
use wgpu::util::DeviceExt;
use winit::window::Window;

use mcp_cad_core::part::Part;
use mcp_cad_core::tessellation::TessellationQuality;
use mcp_cad_core::topology::TriangleMesh;

use crate::camera::{CameraPreset, OrbitCamera, ProjectionMode};
use crate::shader::{
    CadVertex, FeaVertex, MaterialUniform, UiVertex, WireframeUniform, CAD_SHADER_WGSL,
    FEA_HEATMAP_SHADER_WGSL, UI_SHADER_WGSL, WIREFRAME_SHADER_WGSL,
};
use crate::window::{extract_wireframe_indices, RenderMode, ViewportId, ViewportLayout};

/// Loaded CAD/FEA scene payload and active shading mode.
#[derive(Debug, Clone)]
pub struct ViewerSceneState {
    pub mesh: Option<TriangleMesh>,
    pub colored_meshes: Option<Vec<(TriangleMesh, [f32; 4])>>,
    pub part: Option<Part>,
    pub tessellation_quality: TessellationQuality,
    pub stress_scalars: Option<Vec<f32>>,
    pub current_mode: RenderMode,
}

impl Default for ViewerSceneState {
    fn default() -> Self {
        Self {
            mesh: None,
            colored_meshes: None,
            part: None,
            tessellation_quality: TessellationQuality::Medium,
            stress_scalars: None,
            current_mode: RenderMode::Cad,
        }
    }
}

/// Four-viewport camera rig (Perspective 3D + Top/Right/Front orthographic views)
/// together with viewport layout and focus state.
#[derive(Debug, Clone)]
pub struct MultiViewCameras {
    /// Top-Left: General 3D Perspective camera.
    pub perspective: OrbitCamera,
    /// Top-Right: Top Orthographic camera.
    pub top: OrbitCamera,
    /// Bottom-Left: Right Orthographic camera.
    pub right: OrbitCamera,
    /// Bottom-Right: Front Orthographic camera.
    pub front: OrbitCamera,
    pub layout: ViewportLayout,
    pub active_viewport: ViewportId,
    pub hovered_viewport: Option<ViewportId>,
}

impl Default for MultiViewCameras {
    fn default() -> Self {
        let mut top = OrbitCamera::default();
        top.apply_preset(CameraPreset::Top);
        top.projection = ProjectionMode::Orthographic;

        let mut right = OrbitCamera::default();
        right.apply_preset(CameraPreset::Right);
        right.projection = ProjectionMode::Orthographic;

        let mut front = OrbitCamera::default();
        front.apply_preset(CameraPreset::Front);
        front.projection = ProjectionMode::Orthographic;

        Self {
            perspective: OrbitCamera::default(),
            top,
            right,
            front,
            layout: ViewportLayout::FourView,
            active_viewport: ViewportId::Perspective,
            hovered_viewport: None,
        }
    }
}

impl MultiViewCameras {
    /// Returns a reference to the camera associated with a viewport quadrant.
    pub fn camera(&self, id: ViewportId) -> &OrbitCamera {
        match id {
            ViewportId::Perspective => &self.perspective,
            ViewportId::Top => &self.top,
            ViewportId::Right => &self.right,
            ViewportId::Front => &self.front,
        }
    }

    /// Returns a mutable reference to the camera associated with a viewport quadrant.
    pub fn camera_mut(&mut self, id: ViewportId) -> &mut OrbitCamera {
        match id {
            ViewportId::Perspective => &mut self.perspective,
            ViewportId::Top => &mut self.top,
            ViewportId::Right => &mut self.right,
            ViewportId::Front => &mut self.front,
        }
    }

    /// Determines which viewport quadrant contains the given pixel coordinate.
    pub fn calculate_viewport_at(
        &self,
        mx: f32,
        my: f32,
        screen_w: f32,
        screen_h: f32,
    ) -> Option<ViewportId> {
        let top_bar_h = 32.0;
        let bot_bar_h = 24.0;
        if my < top_bar_h || my > (screen_h - bot_bar_h) {
            return None;
        }
        match self.layout {
            ViewportLayout::Single(v) => Some(v),
            ViewportLayout::FourView => {
                let content_h = screen_h - top_bar_h - bot_bar_h;
                let w_half = (screen_w * 0.5).floor();
                let h_half = top_bar_h + (content_h * 0.5).floor();
                if mx < w_half && my < h_half {
                    Some(ViewportId::Perspective)
                } else if mx >= w_half && my < h_half {
                    Some(ViewportId::Top)
                } else if mx < w_half && my >= h_half {
                    Some(ViewportId::Right)
                } else {
                    Some(ViewportId::Front)
                }
            }
        }
    }

    /// Updates camera aspect ratios according to current window dimensions and layout mode.
    pub fn update_aspects(&mut self, width: u32, height: u32) {
        let screen_w = width as f32;
        let screen_h = height as f32;
        let top_y = 32.0f32;
        let bot_h = 24.0f32;
        let content_h = (screen_h - top_y - bot_h).max(10.0);
        let w_half = (screen_w * 0.5).floor();
        let h_half = (content_h * 0.5).floor();

        match self.layout {
            ViewportLayout::Single(_) => {
                let aspect = (screen_w / content_h).max(0.01);
                self.perspective.aspect = aspect;
                self.top.aspect = aspect;
                self.right.aspect = aspect;
                self.front.aspect = aspect;
            }
            ViewportLayout::FourView => {
                self.perspective.aspect = (w_half / h_half).max(0.01);
                self.top.aspect = ((screen_w - w_half) / h_half).max(0.01);
                self.right.aspect = (w_half / (content_h - h_half)).max(0.01);
                self.front.aspect = ((screen_w - w_half) / (content_h - h_half)).max(0.01);
            }
        }
    }

    /// Fits all four cameras to the given bounding box and restores orthographic orientations.
    pub fn fit_bounding_box(&mut self, min_f32: [f32; 3], max_f32: [f32; 3], reset_projections: bool) {
        self.perspective.fit_bounding_box(min_f32, max_f32);
        if reset_projections {
            self.perspective.projection = ProjectionMode::Perspective;
        }

        self.top.fit_bounding_box(min_f32, max_f32);
        self.top.apply_preset(CameraPreset::Top);
        if reset_projections {
            self.top.projection = ProjectionMode::Orthographic;
        }

        self.right.fit_bounding_box(min_f32, max_f32);
        self.right.apply_preset(CameraPreset::Right);
        if reset_projections {
            self.right.projection = ProjectionMode::Orthographic;
        }

        self.front.fit_bounding_box(min_f32, max_f32);
        self.front.apply_preset(CameraPreset::Front);
        if reset_projections {
            self.front.projection = ProjectionMode::Orthographic;
        }
    }

    /// Returns the viewport currently targeted by drag operations.
    pub fn drag_target(&self) -> ViewportId {
        match self.layout {
            ViewportLayout::Single(v) => v,
            ViewportLayout::FourView => self.active_viewport,
        }
    }

    /// Synchronizes the orbit/pan target across all four cameras.
    pub fn sync_target(&mut self, target: [f32; 3]) {
        self.perspective.target = target;
        self.top.target = target;
        self.right.target = target;
        self.front.target = target;
    }

    /// Handles left-mouse drag: orbits Perspective or pans Orthographic views in sync.
    pub fn handle_left_drag(&mut self, dx: f32, dy: f32) {
        match self.drag_target() {
            ViewportId::Perspective => {
                let yaw_sign = if self.perspective.pitch.cos() < 0.0 {
                    -1.0
                } else {
                    1.0
                };
                self.perspective.yaw += yaw_sign * dx * 0.01;
                self.perspective.pitch -= dy * 0.01;
            }
            id => {
                self.camera_mut(id).pan(dx, dy);
                let shared_target = self.camera(id).target;
                self.sync_target(shared_target);
            }
        }
    }

    /// Handles right-mouse drag: pans the target across the active view plane and syncs all cameras.
    pub fn handle_right_drag(&mut self, dx: f32, dy: f32) {
        let target_view = self.drag_target();
        self.camera_mut(target_view).pan(dx, dy);
        let shared_target = self.camera(target_view).target;
        self.sync_target(shared_target);
    }

    /// Handles scroll-wheel zoom in either single-view or synchronized 4-view orthographic mode.
    pub fn handle_zoom(&mut self, hovered: Option<ViewportId>, zoom_factor: f32) {
        match self.layout {
            ViewportLayout::Single(v) => self.camera_mut(v).zoom_by(zoom_factor),
            ViewportLayout::FourView => {
                let target_view = hovered.unwrap_or(self.active_viewport);
                match target_view {
                    ViewportId::Perspective => self.perspective.zoom_by(zoom_factor),
                    ViewportId::Top | ViewportId::Right | ViewportId::Front => {
                        // Keep ortho views at synchronized engineering drawing scale
                        self.top.zoom_by(zoom_factor);
                        self.right.zoom_by(zoom_factor);
                        self.front.zoom_by(zoom_factor);
                    }
                }
            }
        }
    }

    /// Toggles between 4-view split and maximized single viewport (Cinema 4D style).
    pub fn toggle_layout(&mut self, target_view: ViewportId) {
        match self.layout {
            ViewportLayout::FourView => {
                self.layout = ViewportLayout::Single(target_view);
                self.active_viewport = target_view;
            }
            ViewportLayout::Single(_) => {
                self.layout = ViewportLayout::FourView;
            }
        }
    }

    /// Maximizes a specific viewport quadrant.
    pub fn focus_single(&mut self, id: ViewportId) {
        self.layout = ViewportLayout::Single(id);
        self.active_viewport = id;
    }
}

/// Mouse button and pointer tracking state.
#[derive(Debug, Default, Clone, Copy)]
pub struct PointerInputState {
    pub is_lmb_down: bool,
    pub is_rmb_down: bool,
    pub last_mouse_pos: Option<(f64, f64)>,
}

/// Multi-frame physics/simulation animation playback clock.
#[derive(Debug, Clone)]
pub struct AnimationPlaybackState {
    pub frames: Vec<TriangleMesh>,
    pub current_frame_idx: usize,
    pub playing: bool,
    pub last_frame_time: std::time::Instant,
    pub frame_duration: std::time::Duration,
}

impl Default for AnimationPlaybackState {
    fn default() -> Self {
        Self {
            frames: Vec::new(),
            current_frame_idx: 0,
            playing: false,
            last_frame_time: std::time::Instant::now(),
            frame_duration: std::time::Duration::from_millis(33),
        }
    }
}

impl AnimationPlaybackState {
    /// Loads a sequence of animation frames and begins playback at `fps`.
    pub fn set_animation(&mut self, frames: Vec<TriangleMesh>, fps: f32) {
        self.frames = frames;
        self.current_frame_idx = 0;
        self.playing = !self.frames.is_empty();
        self.frame_duration = std::time::Duration::from_secs_f32(1.0 / fps.max(1.0));
        self.last_frame_time = std::time::Instant::now();
    }

    /// Toggles playback pause/resume when animation frames are loaded.
    pub fn toggle_play(&mut self) {
        if !self.frames.is_empty() {
            self.playing = !self.playing;
        }
    }

    /// Advances to the next frame if playback is active and `frame_duration` has elapsed.
    pub fn advance_if_due(&mut self, now: std::time::Instant) -> Option<TriangleMesh> {
        if self.frames.is_empty() || !self.playing {
            return None;
        }
        if now.duration_since(self.last_frame_time) >= self.frame_duration {
            self.last_frame_time = now;
            self.current_frame_idx = (self.current_frame_idx + 1) % self.frames.len();
            return Some(self.frames[self.current_frame_idx].clone());
        }
        None
    }
}

/// Active WGPU window surface, logical device, queue, and depth buffer.
pub struct GpuSurface {
    pub surface: wgpu::Surface<'static>,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub config: wgpu::SurfaceConfiguration,
    pub depth_view: wgpu::TextureView,
}

impl GpuSurface {
    /// Reconfigures the swapchain surface and recreates the depth texture on resize.
    pub fn resize(&mut self, width: u32, height: u32) {
        self.config.width = width;
        self.config.height = height;
        self.surface.configure(&self.device, &self.config);
        self.depth_view = create_depth_texture(&self.device, width, height);
    }

    /// Returns current surface dimensions as `(width, height)` floats.
    pub fn dimensions_f32(&self) -> (f32, f32) {
        (self.config.width as f32, self.config.height as f32)
    }
}

/// Wireframe bind groups for each of the four viewport cameras.
pub struct QuadWireframeBindGroups {
    pub perspective: wgpu::BindGroup,
    pub top: wgpu::BindGroup,
    pub right: wgpu::BindGroup,
    pub front: wgpu::BindGroup,
}

impl QuadWireframeBindGroups {
    pub fn for_viewport(&self, id: ViewportId) -> &wgpu::BindGroup {
        match id {
            ViewportId::Perspective => &self.perspective,
            ViewportId::Top => &self.top,
            ViewportId::Right => &self.right,
            ViewportId::Front => &self.front,
        }
    }
}

/// Compiled WGPU render pipelines and bind groups for CAD, FEA, wireframe, and 2D HUD passes.
pub struct RenderPipelines {
    pub cad_pipeline: wgpu::RenderPipeline,
    pub cad_bind_group_layout: wgpu::BindGroupLayout,
    pub cad_bind_group: wgpu::BindGroup,

    pub fea_pipeline: wgpu::RenderPipeline,
    pub fea_bind_group_layout: wgpu::BindGroupLayout,
    pub fea_bind_group: wgpu::BindGroup,

    pub wireframe_pipeline: wgpu::RenderPipeline,
    pub wireframe_bind_group_layout: wgpu::BindGroupLayout,
    pub wireframe_bind_groups: QuadWireframeBindGroups,

    pub ui_quad_pipeline: wgpu::RenderPipeline,
    pub ui_line_pipeline: wgpu::RenderPipeline,
}

/// Uniform buffers for the four viewport cameras.
pub struct QuadCameraBuffers {
    pub perspective: wgpu::Buffer,
    pub top: wgpu::Buffer,
    pub right: wgpu::Buffer,
    pub front: wgpu::Buffer,
}

impl QuadCameraBuffers {
    pub fn create(device: &wgpu::Device, viewports: &MultiViewCameras) -> Self {
        let make = |label: &str, cam: &OrbitCamera| {
            let uniform = cam.build_uniform();
            device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: bytemuck::bytes_of(&uniform),
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            })
        };

        Self {
            perspective: make("Window Camera Buffer Persp", &viewports.perspective),
            top: make("Window Camera Buffer Top", &viewports.top),
            right: make("Window Camera Buffer Right", &viewports.right),
            front: make("Window Camera Buffer Front", &viewports.front),
        }
    }

    pub fn write_all(&self, queue: &wgpu::Queue, viewports: &MultiViewCameras) {
        queue.write_buffer(
            &self.perspective,
            0,
            bytemuck::bytes_of(&viewports.perspective.build_uniform()),
        );
        queue.write_buffer(
            &self.top,
            0,
            bytemuck::bytes_of(&viewports.top.build_uniform()),
        );
        queue.write_buffer(
            &self.right,
            0,
            bytemuck::bytes_of(&viewports.right.build_uniform()),
        );
        queue.write_buffer(
            &self.front,
            0,
            bytemuck::bytes_of(&viewports.front.build_uniform()),
        );
    }
}

/// Uploaded GPU vertex and index buffers for the active mesh.
pub struct GpuMeshBuffers {
    pub vertex_buffer: wgpu::Buffer,
    pub index_buffer: wgpu::Buffer,
    pub wireframe_index_buffer: wgpu::Buffer,
    pub index_count: u32,
    pub wireframe_index_count: u32,
}

impl GpuMeshBuffers {
    /// Uploads standard CAD solid vertices, triangle indices, and wireframe edges.
    pub fn from_cad_mesh(
        device: &wgpu::Device,
        mesh: &TriangleMesh,
        label_prefix: &str,
    ) -> Option<Self> {
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return None;
        }

        let cad_verts: Vec<CadVertex> = mesh
            .vertices
            .iter()
            .map(|v| {
                CadVertex::new(
                    [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                    [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                )
            })
            .collect();

        let flat_indices: Vec<u32> = mesh
            .indices
            .iter()
            .flat_map(|tri| tri.iter().copied())
            .collect();
        let line_indices = extract_wireframe_indices(&mesh.indices);

        let vb_label = format!("{label_prefix} VB");
        let ib_label = format!("{label_prefix} IB");
        let wib_label = format!("{label_prefix} Wireframe IB");

        Some(Self {
            vertex_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&vb_label),
                contents: bytemuck::cast_slice(&cad_verts),
                usage: wgpu::BufferUsages::VERTEX,
            }),
            index_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&ib_label),
                contents: bytemuck::cast_slice(&flat_indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            wireframe_index_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&wib_label),
                contents: bytemuck::cast_slice(&line_indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            index_count: flat_indices.len() as u32,
            wireframe_index_count: line_indices.len() as u32,
        })
    }

    /// Uploads multiple CAD part meshes with individual per-part RGBA vertex colors into GPU buffers.
    pub fn from_colored_meshes(
        device: &wgpu::Device,
        parts: &[(TriangleMesh, [f32; 4])],
        label_prefix: &str,
    ) -> Option<Self> {
        let mut cad_verts: Vec<CadVertex> = Vec::new();
        let mut flat_indices: Vec<u32> = Vec::new();
        let mut line_indices: Vec<u32> = Vec::new();

        for (mesh, color) in parts {
            if mesh.vertices.is_empty() || mesh.indices.is_empty() {
                continue;
            }
            let offset = cad_verts.len() as u32;
            cad_verts.extend(mesh.vertices.iter().map(|v| {
                CadVertex::with_color(
                    [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                    [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                    *color,
                )
            }));
            for tri in &mesh.indices {
                flat_indices.push(tri[0] + offset);
                flat_indices.push(tri[1] + offset);
                flat_indices.push(tri[2] + offset);
            }
            let part_wire = extract_wireframe_indices(&mesh.indices);
            line_indices.extend(part_wire.into_iter().map(|i| i + offset));
        }

        if cad_verts.is_empty() || flat_indices.is_empty() {
            return None;
        }

        let vb_label = format!("{label_prefix} Colored VB");
        let ib_label = format!("{label_prefix} Colored IB");
        let wib_label = format!("{label_prefix} Colored Wireframe IB");

        Some(Self {
            vertex_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&vb_label),
                contents: bytemuck::cast_slice(&cad_verts),
                usage: wgpu::BufferUsages::VERTEX,
            }),
            index_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&ib_label),
                contents: bytemuck::cast_slice(&flat_indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            wireframe_index_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&wib_label),
                contents: bytemuck::cast_slice(&line_indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            index_count: flat_indices.len() as u32,
            wireframe_index_count: line_indices.len() as u32,
        })
    }

    /// Uploads FEA heatmap vertices with normalized scalar stresses, triangle indices, and wireframe edges.
    pub fn from_fea_mesh(
        device: &wgpu::Device,
        mesh: &TriangleMesh,
        stresses: &[f32],
    ) -> Option<Self> {
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return None;
        }

        let fea_verts: Vec<FeaVertex> = mesh
            .vertices
            .iter()
            .zip(stresses.iter().chain(std::iter::repeat(&0.0)))
            .map(|(v, &s)| FeaVertex {
                position: [v.position[0] as f32, v.position[1] as f32, v.position[2] as f32],
                normal: [v.normal[0] as f32, v.normal[1] as f32, v.normal[2] as f32],
                scalar: s.clamp(0.0, 1.0),
            })
            .collect();

        let flat_indices: Vec<u32> = mesh
            .indices
            .iter()
            .flat_map(|tri| tri.iter().copied())
            .collect();
        let line_indices = extract_wireframe_indices(&mesh.indices);

        Some(Self {
            vertex_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("Window FEA VB"),
                contents: bytemuck::cast_slice(&fea_verts),
                usage: wgpu::BufferUsages::VERTEX,
            }),
            index_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("Window FEA IB"),
                contents: bytemuck::cast_slice(&flat_indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            wireframe_index_buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("Window Wireframe IB"),
                contents: bytemuck::cast_slice(&line_indices),
                usage: wgpu::BufferUsages::INDEX,
            }),
            index_count: flat_indices.len() as u32,
            wireframe_index_count: line_indices.len() as u32,
        })
    }
}

/// GPU scene uniform buffers and uploaded mesh geometry buffers.
pub struct GpuSceneBuffers {
    pub mesh: Option<GpuMeshBuffers>,
    pub cameras: QuadCameraBuffers,
    pub material_buffer: wgpu::Buffer,
    pub wireframe_uniform_buffer: wgpu::Buffer,
}

/// Complete WGPU runtime context initialized together when the native window opens.
///
/// Replacing 31 separate `Option<wgpu::...>` fields with `Option<GpuContext>` makes
/// partial initialization impossible and reduces teardown to `self.gpu = None`.
pub struct GpuContext {
    pub window: Arc<Window>,
    pub surface: GpuSurface,
    pub pipelines: RenderPipelines,
    pub buffers: GpuSceneBuffers,
}

impl GpuContext {
    /// Initializes the WGPU surface, device, pipelines, and uniform buffers for `window`.
    pub fn initialize(window: Arc<Window>, viewports: &mut MultiViewCameras) -> Option<Self> {
        let size = window.inner_size();
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::all(),
            ..Default::default()
        });

        let surface = match instance.create_surface(window.clone()) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("Failed to create WGPU surface: {e}");
                return None;
            }
        };

        let adapter = pollster::block_on(async {
            if let Some(a) = instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::HighPerformance,
                    force_fallback_adapter: false,
                    compatible_surface: Some(&surface),
                })
                .await
            {
                return Some(a);
            }
            if let Some(a) = instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::None,
                    force_fallback_adapter: false,
                    compatible_surface: Some(&surface),
                })
                .await
            {
                return Some(a);
            }
            instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::None,
                    force_fallback_adapter: true,
                    compatible_surface: Some(&surface),
                })
                .await
        })
        .or_else(|| {
            eprintln!("Failed to acquire graphics adapter");
            None
        })?;

        let (device, queue) = match pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: Some("CAD Window Device"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::default(),
                memory_hints: wgpu::MemoryHints::Performance,
            },
            None,
        )) {
            Ok(pair) => pair,
            Err(e) => {
                eprintln!("Failed to create logical device: {e}");
                return None;
            }
        };

        let surface_caps = surface.get_capabilities(&adapter);
        let surface_format = surface_caps
            .formats
            .iter()
            .find(|f| f.is_srgb())
            .copied()
            .unwrap_or(surface_caps.formats[0]);

        let width = size.width.max(1);
        let height = size.height.max(1);

        let config = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format: surface_format,
            width,
            height,
            present_mode: wgpu::PresentMode::AutoVsync,
            alpha_mode: surface_caps.alpha_modes[0],
            view_formats: vec![],
            desired_maximum_frame_latency: 2,
        };
        surface.configure(&device, &config);

        viewports.update_aspects(width, height);
        let depth_view = create_depth_texture(&device, width, height);

        let cameras = QuadCameraBuffers::create(&device, viewports);
        let material_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("Window Material Buffer"),
            contents: bytemuck::bytes_of(&MaterialUniform::default()),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let wireframe_uniform_buffer =
            device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("Window Wireframe Uniform Buffer"),
                contents: bytemuck::bytes_of(&WireframeUniform::default()),
                usage: wgpu::BufferUsages::UNIFORM,
            });

        let pipelines = build_render_pipelines(
            &device,
            surface_format,
            &cameras,
            &material_buffer,
            &wireframe_uniform_buffer,
        );

        Some(Self {
            window,
            surface: GpuSurface {
                surface,
                device,
                queue,
                config,
                depth_view,
            },
            pipelines,
            buffers: GpuSceneBuffers {
                mesh: None,
                cameras,
                material_buffer,
                wireframe_uniform_buffer,
            },
        })
    }
}

fn build_render_pipelines(
    device: &wgpu::Device,
    surface_format: wgpu::TextureFormat,
    cameras: &QuadCameraBuffers,
    material_buffer: &wgpu::Buffer,
    wireframe_uniform_buffer: &wgpu::Buffer,
) -> RenderPipelines {
    // 1. CAD Solid Pipeline
    let cad_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("Window CAD Shader"),
        source: wgpu::ShaderSource::Wgsl(CAD_SHADER_WGSL.into()),
    });
    let cad_bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("Window CAD Bind Group Layout"),
        entries: &[
            uniform_layout_entry(0, wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT),
            uniform_layout_entry(1, wgpu::ShaderStages::FRAGMENT),
        ],
    });
    let cad_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("Window CAD Pipeline Layout"),
        bind_group_layouts: &[&cad_bind_group_layout],
        push_constant_ranges: &[],
    });
    let cad_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("Window CAD Render Pipeline"),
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
                format: surface_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: triangle_primitive_state(),
        depth_stencil: Some(depth_stencil_state(true, wgpu::CompareFunction::Less)),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });
    let cad_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("Window CAD Bind Group"),
        layout: &cad_bind_group_layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: cameras.perspective.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: material_buffer.as_entire_binding(),
            },
        ],
    });

    // 2. FEA Heatmap Pipeline
    let fea_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("Window FEA Shader"),
        source: wgpu::ShaderSource::Wgsl(FEA_HEATMAP_SHADER_WGSL.into()),
    });
    let fea_bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("Window FEA Bind Group Layout"),
        entries: &[uniform_layout_entry(
            0,
            wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
        )],
    });
    let fea_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("Window FEA Pipeline Layout"),
        bind_group_layouts: &[&fea_bind_group_layout],
        push_constant_ranges: &[],
    });
    let fea_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("Window FEA Render Pipeline"),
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
                format: surface_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: triangle_primitive_state(),
        depth_stencil: Some(depth_stencil_state(true, wgpu::CompareFunction::Less)),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });
    let fea_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("Window FEA Bind Group"),
        layout: &fea_bind_group_layout,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: cameras.perspective.as_entire_binding(),
        }],
    });

    // 3. Wireframe Pipeline
    let wireframe_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("Window Wireframe Shader"),
        source: wgpu::ShaderSource::Wgsl(WIREFRAME_SHADER_WGSL.into()),
    });
    let wireframe_bind_group_layout =
        device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("Window Wireframe Bind Group Layout"),
            entries: &[
                uniform_layout_entry(0, wgpu::ShaderStages::VERTEX),
                uniform_layout_entry(1, wgpu::ShaderStages::FRAGMENT),
            ],
        });
    let wireframe_pipeline_layout =
        device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("Window Wireframe Pipeline Layout"),
            bind_group_layouts: &[&wireframe_bind_group_layout],
            push_constant_ranges: &[],
        });
    let wireframe_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("Window Wireframe Render Pipeline"),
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
                format: surface_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: line_primitive_state(),
        depth_stencil: Some(depth_stencil_state(false, wgpu::CompareFunction::Always)),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });

    let make_wf_bg = |label: &str, cam_buf: &wgpu::Buffer| {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some(label),
            layout: &wireframe_bind_group_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: cam_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wireframe_uniform_buffer.as_entire_binding(),
                },
            ],
        })
    };
    let wireframe_bind_groups = QuadWireframeBindGroups {
        perspective: make_wf_bg("Window Wireframe BG Persp", &cameras.perspective),
        top: make_wf_bg("Window Wireframe BG Top", &cameras.top),
        right: make_wf_bg("Window Wireframe BG Right", &cameras.right),
        front: make_wf_bg("Window Wireframe BG Front", &cameras.front),
    };

    // 4. 2D UI Pipelines
    let ui_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("Window UI Shader"),
        source: wgpu::ShaderSource::Wgsl(UI_SHADER_WGSL.into()),
    });
    let ui_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("Window UI Pipeline Layout"),
        bind_group_layouts: &[],
        push_constant_ranges: &[],
    });
    let make_ui_pipeline = |label: &str, primitive: wgpu::PrimitiveState| {
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(label),
            layout: Some(&ui_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &ui_shader,
                entry_point: "vs_main",
                buffers: &[UiVertex::LAYOUT],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &ui_shader,
                entry_point: "fs_main",
                targets: &[Some(wgpu::ColorTargetState {
                    format: surface_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive,
            depth_stencil: Some(depth_stencil_state(false, wgpu::CompareFunction::Always)),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        })
    };

    RenderPipelines {
        cad_pipeline,
        cad_bind_group_layout,
        cad_bind_group,
        fea_pipeline,
        fea_bind_group_layout,
        fea_bind_group,
        wireframe_pipeline,
        wireframe_bind_group_layout,
        wireframe_bind_groups,
        ui_quad_pipeline: make_ui_pipeline("Window UI Quad Pipeline", triangle_primitive_state()),
        ui_line_pipeline: make_ui_pipeline("Window UI Line Pipeline", line_primitive_state()),
    }
}

fn uniform_layout_entry(binding: u32, visibility: wgpu::ShaderStages) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

fn triangle_primitive_state() -> wgpu::PrimitiveState {
    wgpu::PrimitiveState {
        topology: wgpu::PrimitiveTopology::TriangleList,
        strip_index_format: None,
        front_face: wgpu::FrontFace::Ccw,
        cull_mode: None,
        polygon_mode: wgpu::PolygonMode::Fill,
        unclipped_depth: false,
        conservative: false,
    }
}

fn line_primitive_state() -> wgpu::PrimitiveState {
    wgpu::PrimitiveState {
        topology: wgpu::PrimitiveTopology::LineList,
        strip_index_format: None,
        front_face: wgpu::FrontFace::Ccw,
        cull_mode: None,
        polygon_mode: wgpu::PolygonMode::Fill,
        unclipped_depth: false,
        conservative: false,
    }
}

fn depth_stencil_state(
    depth_write_enabled: bool,
    depth_compare: wgpu::CompareFunction,
) -> wgpu::DepthStencilState {
    wgpu::DepthStencilState {
        format: wgpu::TextureFormat::Depth24Plus,
        depth_write_enabled,
        depth_compare,
        stencil: wgpu::StencilState::default(),
        bias: wgpu::DepthBiasState::default(),
    }
}

pub(crate) fn create_depth_texture(
    device: &wgpu::Device,
    width: u32,
    height: u32,
) -> wgpu::TextureView {
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("Window Depth Texture"),
        size: wgpu::Extent3d {
            width: width.max(1),
            height: height.max(1),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth24Plus,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    texture.create_view(&wgpu::TextureViewDescriptor::default())
}
