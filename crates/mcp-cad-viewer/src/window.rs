//! Interactive native Windows GUI viewport using WGPU and Winit 0.30.

use std::sync::Arc;
use wgpu::util::DeviceExt;
use winit::application::ApplicationHandler;
use winit::event::{ElementState, KeyEvent, MouseButton, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{KeyCode, PhysicalKey};
use winit::window::{Window, WindowAttributes, WindowId};

use mcp_cad_core::part::Part;
use mcp_cad_core::tessellation::{TessellationQuality, TessellationSettings};
use mcp_cad_core::topology::TriangleMesh;
use mcp_cad_core::CadError;

use crate::camera::{CameraPreset, OrbitCamera};
use crate::error::ViewerError;
use crate::shader::{get_char_strokes, UiVertex};
use crate::window_state::{
    AnimationPlaybackState, GpuContext, GpuMeshBuffers, MultiViewCameras, PointerInputState,
    ViewerSceneState,
};

/// User event enum for GUI communication from background threads or MCP server.
#[derive(Debug, Clone)]
pub enum GuiEvent {
    Show,
    UpdateMesh(TriangleMesh),
    UpdateColoredMeshes(Vec<(TriangleMesh, [f32; 4])>),
    UpdatePart {
        part: Box<Part>,
        quality: TessellationQuality,
    },
    SetTessellationQuality(TessellationQuality),
    UpdateFea {
        mesh: TriangleMesh,
        stresses: Vec<f32>,
    },
    SetAnimation {
        frames: Vec<TriangleMesh>,
        fps: f32,
    },
    UpdateSimulationFrame(TriangleMesh),
    Close,
}

/// Event loop proxy type for sending GUI events to the main thread.
pub type GuiProxy = winit::event_loop::EventLoopProxy<GuiEvent>;

/// Active viewport render mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RenderMode {
    Cad,
    Fea,
}

/// Identifies one of the four viewport quadrants.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ViewportId {
    /// Top-Left: General view (Perspective / Isometric 3D shaded).
    Perspective,
    /// Top-Right: Top view (Orthographic X-Y plane looking down -Z).
    Top,
    /// Bottom-Left: Right side view (Orthographic Y-Z plane looking towards -X).
    Right,
    /// Bottom-Right: Front elevation view (Orthographic X-Z plane looking towards +Y).
    Front,
}

/// Viewport layout modes: single maximized viewport or 4-view split (Cinema 4D style).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewportLayout {
    /// One single maximized viewport covering the entire window.
    Single(ViewportId),
    /// Four-view split layout (2x2 grid).
    FourView,
}

/// Extracts unique line segment indices from triangle mesh topology for wireframe rendering.
pub fn extract_wireframe_indices(indices: &[[u32; 3]]) -> Vec<u32> {
    use std::collections::HashSet;
    let mut edge_set = HashSet::with_capacity(indices.len() * 3);
    let mut line_indices = Vec::with_capacity(indices.len() * 3);

    for tri in indices {
        let e1 = if tri[0] < tri[1] { (tri[0], tri[1]) } else { (tri[1], tri[0]) };
        let e2 = if tri[1] < tri[2] { (tri[1], tri[2]) } else { (tri[2], tri[1]) };
        let e3 = if tri[2] < tri[0] { (tri[2], tri[0]) } else { (tri[0], tri[2]) };

        for e in [e1, e2, e3] {
            if edge_set.insert(e) {
                line_indices.push(e.0);
                line_indices.push(e.1);
            }
        }
    }

    line_indices
}

/// Generates a default CAD demo model (mounting bracket with center bore and bolt holes)
/// displayed when the viewer is launched manually without an initial mesh.
pub fn create_default_demo_mesh() -> TriangleMesh {
    let base = mcp_cad_core::create_box(100.0, 40.0, 60.0);
    let center_bore = mcp_cad_core::cut_hole(
        &base,
        [0.0, 20.0, 0.0],
        [0.0, 1.0, 0.0],
        14.0,
        40.0,
        Some(5.0),
        Some(3.0),
    );
    let left_hole = mcp_cad_core::cut_hole(
        &center_bore,
        [-35.0, 20.0, 0.0],
        [0.0, 1.0, 0.0],
        5.0,
        40.0,
        None,
        None,
    );
    mcp_cad_core::cut_hole(
        &left_hole,
        [35.0, 20.0, 0.0],
        [0.0, 1.0, 0.0],
        5.0,
        40.0,
        None,
        None,
    )
}

/// Interactive 3D CAD window state and renderer builder.
pub struct CadWindowViewer {
    title: String,
    scene: ViewerSceneState,
    camera: OrbitCamera,
    layout: ViewportLayout,
}

impl CadWindowViewer {
    /// Creates a new CadWindowViewer instance.
    pub fn new(title: impl Into<String>) -> Self {
        Self {
            title: title.into(),
            scene: ViewerSceneState::default(),
            camera: OrbitCamera::default(),
            layout: ViewportLayout::FourView,
        }
    }

    /// Sets the solid CAD mesh to display.
    pub fn with_mesh(mut self, mesh: TriangleMesh) -> Self {
        let bbox = mesh.bounding_box();
        let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
        let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];
        self.camera.fit_bounding_box(min_f32, max_f32);
        self.scene.mesh = Some(mesh);
        self
    }

    /// Sets the CAD part to display, evaluating it with the requested tessellation quality preset.
    pub fn with_part(
        mut self,
        mut part: Part,
        quality: TessellationQuality,
    ) -> Result<Self, CadError> {
        let mesh = part.tessellate_quality(quality)?.clone();
        self.scene.part = Some(part);
        self.scene.tessellation_quality = quality;
        Ok(self.with_mesh(mesh))
    }

    /// Sets the CAD part to display, evaluating it with explicit adaptive tessellation settings.
    pub fn with_part_settings(
        mut self,
        mut part: Part,
        settings: &TessellationSettings,
    ) -> Result<Self, CadError> {
        let mesh = part.tessellate(settings)?.clone();
        self.scene.part = Some(part);
        self.scene.tessellation_quality = settings.quality;
        Ok(self.with_mesh(mesh))
    }

    /// Sets preferred initial tessellation quality preset.
    pub fn with_tessellation_quality(mut self, quality: TessellationQuality) -> Self {
        self.scene.tessellation_quality = quality;
        self
    }

    /// Sets FEA stress scalars for heatmap display.
    pub fn with_fea_stresses(mut self, stresses: Vec<f32>) -> Self {
        self.scene.stress_scalars = Some(stresses);
        self
    }

    /// Sets camera preset viewpoint.
    pub fn with_camera_preset(mut self, preset: CameraPreset) -> Self {
        self.camera.apply_preset(preset);
        self
    }

    /// Sets initial viewport layout mode.
    pub fn with_layout(mut self, layout: ViewportLayout) -> Self {
        self.layout = layout;
        self
    }

    /// Returns a reference to the configured mesh, if any.
    pub fn mesh(&self) -> Option<&TriangleMesh> {
        self.scene.mesh.as_ref()
    }

    /// Returns a reference to the loaded part, if any.
    pub fn part(&self) -> Option<&Part> {
        self.scene.part.as_ref()
    }

    /// Returns the configured tessellation quality preset.
    pub fn tessellation_quality(&self) -> TessellationQuality {
        self.scene.tessellation_quality
    }

    /// Returns a reference to the configured stress scalars, if any.
    pub fn stress_scalars(&self) -> Option<&[f32]> {
        self.scene.stress_scalars.as_deref()
    }

    /// Runs the interactive window event loop blocking the calling thread.
    pub fn run(self) -> Result<(), ViewerError> {
        let event_loop = create_gui_event_loop()?;
        let mut app = CadWindowApp::new(self.title);
        app.scene = self.scene;
        if app.scene.stress_scalars.is_some() {
            app.scene.current_mode = RenderMode::Fea;
        }
        app.viewports.perspective = self.camera;
        app.viewports.layout = self.layout;
        app.exit_on_close = true;

        run_gui_app(event_loop, app)
    }
}

/// Creates a new Winit 0.30 event loop configured with user event `GuiEvent`.
pub fn create_gui_event_loop() -> Result<EventLoop<GuiEvent>, ViewerError> {
    EventLoop::<GuiEvent>::with_user_event()
        .build()
        .map_err(ViewerError::EventLoopError)
}

/// Runs the GUI application handler on the provided event loop.
pub fn run_gui_app(
    event_loop: EventLoop<GuiEvent>,
    mut app: CadWindowApp,
) -> Result<(), ViewerError> {
    event_loop.set_control_flow(ControlFlow::Wait);
    event_loop.run_app(&mut app).map_err(ViewerError::EventLoopError)
}

/// Helper structure for accumulating 2D UI batch geometry (quads & lines).
struct UiBatch {
    quads: Vec<UiVertex>,
    lines: Vec<UiVertex>,
    screen_w: f32,
    screen_h: f32,
}

impl UiBatch {
    fn new(screen_w: f32, screen_h: f32) -> Self {
        Self {
            quads: Vec::with_capacity(512),
            lines: Vec::with_capacity(1024),
            screen_w: screen_w.max(1.0),
            screen_h: screen_h.max(1.0),
        }
    }

    fn px_to_ndc(&self, px: f32, py: f32) -> [f32; 2] {
        [
            (px / self.screen_w) * 2.0 - 1.0,
            1.0 - (py / self.screen_h) * 2.0,
        ]
    }

    fn fill_rect(&mut self, x: f32, y: f32, w: f32, h: f32, color: [f32; 4]) {
        let p0 = self.px_to_ndc(x, y);
        let p1 = self.px_to_ndc(x + w, y);
        let p2 = self.px_to_ndc(x, y + h);
        let p3 = self.px_to_ndc(x + w, y + h);

        self.quads.push(UiVertex { position: p0, color });
        self.quads.push(UiVertex { position: p2, color });
        self.quads.push(UiVertex { position: p1, color });

        self.quads.push(UiVertex { position: p1, color });
        self.quads.push(UiVertex { position: p2, color });
        self.quads.push(UiVertex { position: p3, color });
    }

    fn stroke_rect(&mut self, x: f32, y: f32, w: f32, h: f32, color: [f32; 4]) {
        let p0 = self.px_to_ndc(x, y);
        let p1 = self.px_to_ndc(x + w, y);
        let p2 = self.px_to_ndc(x + w, y + h);
        let p3 = self.px_to_ndc(x, y + h);

        self.lines.push(UiVertex { position: p0, color });
        self.lines.push(UiVertex { position: p1, color });
        self.lines.push(UiVertex { position: p1, color });
        self.lines.push(UiVertex { position: p2, color });
        self.lines.push(UiVertex { position: p2, color });
        self.lines.push(UiVertex { position: p3, color });
        self.lines.push(UiVertex { position: p3, color });
        self.lines.push(UiVertex { position: p0, color });
    }

    fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, color: [f32; 4]) {
        let p0 = self.px_to_ndc(x0, y0);
        let p1 = self.px_to_ndc(x1, y1);
        self.lines.push(UiVertex { position: p0, color });
        self.lines.push(UiVertex { position: p1, color });
    }

    fn text(&mut self, text: &str, x: f32, y: f32, size: f32, color: [f32; 4]) {
        let char_w = size * 0.65;
        let char_h = size;
        let spacing = size * 0.22;
        let mut cur_x = x;
        for ch in text.chars() {
            let strokes = get_char_strokes(ch);
            for &(sx0, sy0, sx1, sy1) in strokes {
                let px0 = cur_x + sx0 * char_w;
                let py0 = y + (1.0 - sy0) * char_h;
                let px1 = cur_x + sx1 * char_w;
                let py1 = y + (1.0 - sy1) * char_h;
                let p0 = self.px_to_ndc(px0, py0);
                let p1 = self.px_to_ndc(px1, py1);
                self.lines.push(UiVertex { position: p0, color });
                self.lines.push(UiVertex { position: p1, color });
            }
            cur_x += char_w + spacing;
        }
    }
}

/// Application handler implementing Winit 0.30 [`ApplicationHandler`] for [`GuiEvent`].
///
/// Composed of cohesive subsystems rather than a flat bag of 50+ fields:
/// scene payload, multi-view camera rig, atomic GPU context, pointer input, and animation playback.
pub struct CadWindowApp {
    pub title: String,
    pub exit_on_close: bool,
    pub scene: ViewerSceneState,
    pub viewports: MultiViewCameras,
    pub gpu: Option<GpuContext>,
    pub input: PointerInputState,
    pub playback: AnimationPlaybackState,
}

impl Default for CadWindowApp {
    fn default() -> Self {
        Self::new("MCP-CAD Preview")
    }
}

impl CadWindowApp {
    /// Creates a new `CadWindowApp` with default settings.
    pub fn new(title: impl Into<String>) -> Self {
        Self {
            title: title.into(),
            exit_on_close: false,
            scene: ViewerSceneState::default(),
            viewports: MultiViewCameras::default(),
            gpu: None,
            input: PointerInputState::default(),
            playback: AnimationPlaybackState::default(),
        }
    }

    /// Sets whether the application should exit when the window is closed.
    pub fn with_exit_on_close(mut self, exit_on_close: bool) -> Self {
        self.exit_on_close = exit_on_close;
        self
    }

    /// Determines which viewport quadrant contains the given pixel coordinate.
    pub fn calculate_viewport_at(
        &self,
        mx: f32,
        my: f32,
        screen_w: f32,
        screen_h: f32,
    ) -> Option<ViewportId> {
        self.viewports
            .calculate_viewport_at(mx, my, screen_w, screen_h)
    }

    /// Updates camera aspect ratios according to current window dimensions and layout mode.
    pub fn update_camera_aspects(&mut self, width: u32, height: u32) {
        self.viewports.update_aspects(width, height);
    }

    fn current_dimensions(&self) -> (f32, f32) {
        self.gpu
            .as_ref()
            .map(|g| g.surface.dimensions_f32())
            .unwrap_or((1024.0, 768.0))
    }

    fn request_redraw(&self) {
        if let Some(gpu) = &self.gpu {
            gpu.window.request_redraw();
        }
    }

    fn focus_and_redraw(&self) {
        if let Some(gpu) = &self.gpu {
            gpu.window.focus_window();
            gpu.window.request_redraw();
        }
    }

    fn sync_layout_and_redraw(&mut self) {
        if let Some(gpu) = &self.gpu {
            let (w, h) = (gpu.surface.config.width, gpu.surface.config.height);
            self.viewports.update_aspects(w, h);
        }
        self.update_camera_buffer();
        self.request_redraw();
    }

    /// Ensures that the native OS window and WGPU graphics pipelines are created and initialized.
    pub fn ensure_window(&mut self, event_loop: &ActiveEventLoop) {
        if self.gpu.is_some() {
            return;
        }

        let window_title = if self.title.is_empty() {
            "MCP-CAD Preview".to_string()
        } else {
            self.title.clone()
        };

        let attrs = WindowAttributes::default()
            .with_title(&window_title)
            .with_inner_size(winit::dpi::LogicalSize::new(1152, 864));

        let window = match event_loop.create_window(attrs) {
            Ok(w) => Arc::new(w),
            Err(e) => {
                eprintln!("Failed to create window: {e}");
                return;
            }
        };

        bring_window_to_front(&window);

        let Some(gpu) = GpuContext::initialize(window, &mut self.viewports) else {
            return;
        };
        self.gpu = Some(gpu);

        // Upload initial mesh if already staged, or generate default CAD demo model if none
        if self.scene.current_mode == RenderMode::Fea {
            if let (Some(mesh), Some(stresses)) =
                (self.scene.mesh.clone(), self.scene.stress_scalars.clone())
            {
                self.upload_fea_mesh(&mesh, &stresses);
            } else if let Some(mesh) = self.scene.mesh.clone() {
                self.upload_cad_mesh(&mesh);
            }
        } else if let Some(colored) = self.scene.colored_meshes.clone() {
            self.upload_colored_meshes(colored);
        } else if let Some(mesh) = self.scene.mesh.clone() {
            self.upload_cad_mesh(&mesh);
        } else {
            let demo_mesh = create_default_demo_mesh();
            self.upload_cad_mesh(&demo_mesh);
        }
    }

    /// Uploads standard CAD mesh geometry into GPU buffers and fits all 4 cameras.
    pub fn upload_cad_mesh(&mut self, mesh: &TriangleMesh) {
        self.scene.mesh = Some(mesh.clone());
        self.scene.colored_meshes = None;
        self.scene.stress_scalars = None;
        self.scene.current_mode = RenderMode::Cad;

        let bbox = mesh.bounding_box();
        let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
        let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];
        self.viewports.fit_bounding_box(min_f32, max_f32, true);

        if let Some(gpu) = &self.gpu {
            self.viewports
                .update_aspects(gpu.surface.config.width, gpu.surface.config.height);
        }
        self.update_camera_buffer();

        if let Some(gpu) = &mut self.gpu {
            let default_mat = crate::shader::MaterialUniform::default();
            gpu.surface.queue.write_buffer(
                &gpu.buffers.material_buffer,
                0,
                bytemuck::bytes_of(&default_mat),
            );
            gpu.buffers.mesh = GpuMeshBuffers::from_cad_mesh(&gpu.surface.device, mesh, "Window CAD");
        }
    }

    /// Uploads multiple colored CAD meshes into GPU buffers and fits all 4 cameras.
    pub fn upload_colored_meshes(&mut self, parts: Vec<(TriangleMesh, [f32; 4])>) {
        let mut combined_verts = Vec::new();
        let mut combined_indices = Vec::new();
        for (m, _) in &parts {
            if !m.vertices.is_empty() && !m.indices.is_empty() {
                let offset = combined_verts.len() as u32;
                combined_verts.extend_from_slice(&m.vertices);
                for tri in &m.indices {
                    combined_indices.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
                }
            }
        }
        let combined = TriangleMesh::new(combined_verts, combined_indices);
        let bbox = combined.bounding_box();
        let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
        let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];

        self.scene.mesh = Some(combined);
        self.scene.colored_meshes = Some(parts.clone());
        self.scene.stress_scalars = None;
        self.scene.current_mode = RenderMode::Cad;
        self.viewports.fit_bounding_box(min_f32, max_f32, true);

        if let Some(gpu) = &self.gpu {
            self.viewports
                .update_aspects(gpu.surface.config.width, gpu.surface.config.height);
        }
        self.update_camera_buffer();

        if let Some(gpu) = &mut self.gpu {
            let vertex_color_mat = crate::shader::MaterialUniform {
                color: [1.0, 1.0, 1.0, 1.0],
                debug_mode: 0,
                _pad0: 0,
                _pad1: 0,
                _pad2: 0,
            };
            gpu.surface.queue.write_buffer(
                &gpu.buffers.material_buffer,
                0,
                bytemuck::bytes_of(&vertex_color_mat),
            );
            gpu.buffers.mesh =
                GpuMeshBuffers::from_colored_meshes(&gpu.surface.device, &parts, "Window CAD");
        }
    }

    /// Uploads a single animation frame into GPU buffers without resetting camera parameters.
    pub fn upload_simulation_frame(&mut self, mesh: &TriangleMesh) {
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            return;
        }

        self.scene.mesh = Some(mesh.clone());
        self.scene.colored_meshes = None;
        self.scene.current_mode = RenderMode::Cad;

        if let Some(gpu) = &mut self.gpu {
            let default_mat = crate::shader::MaterialUniform::default();
            gpu.surface.queue.write_buffer(
                &gpu.buffers.material_buffer,
                0,
                bytemuck::bytes_of(&default_mat),
            );
            gpu.buffers.mesh =
                GpuMeshBuffers::from_cad_mesh(&gpu.surface.device, mesh, "Window Sim Frame");
        }
    }

    /// Uploads FEA surface mesh geometry and scalar stress values into GPU buffers and fits all cameras.
    pub fn upload_fea_mesh(&mut self, mesh: &TriangleMesh, stresses: &[f32]) {
        self.scene.mesh = Some(mesh.clone());
        self.scene.stress_scalars = Some(stresses.to_vec());
        self.scene.current_mode = RenderMode::Fea;

        let bbox = mesh.bounding_box();
        let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
        let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];
        self.viewports.fit_bounding_box(min_f32, max_f32, true);

        if let Some(gpu) = &self.gpu {
            self.viewports
                .update_aspects(gpu.surface.config.width, gpu.surface.config.height);
        }
        self.update_camera_buffer();

        if let Some(gpu) = &mut self.gpu {
            gpu.buffers.mesh = GpuMeshBuffers::from_fea_mesh(&gpu.surface.device, mesh, stresses);
        }
    }

    /// Uploads CAD Part geometry into GPU buffers, evaluating with the specified tessellation quality.
    pub fn upload_cad_part(
        &mut self,
        part: &mut Part,
        quality: TessellationQuality,
    ) -> Result<(), CadError> {
        let mesh = part.tessellate_quality(quality)?.clone();
        self.upload_cad_mesh(&mesh);
        self.scene.part = Some(part.clone());
        self.scene.tessellation_quality = quality;
        Ok(())
    }

    /// Uploads CAD Part geometry into GPU buffers, evaluating with explicit tessellation settings.
    pub fn upload_cad_part_with_settings(
        &mut self,
        part: &mut Part,
        settings: &TessellationSettings,
    ) -> Result<(), CadError> {
        let mesh = part.tessellate(settings)?.clone();
        self.upload_cad_mesh(&mesh);
        self.scene.part = Some(part.clone());
        self.scene.tessellation_quality = settings.quality;
        Ok(())
    }

    /// Updates the tessellation quality of the loaded part and re-uploads GPU vertex buffers.
    pub fn set_tessellation_quality(
        &mut self,
        quality: TessellationQuality,
    ) -> Result<(), CadError> {
        if let Some(mut part) = self.scene.part.take() {
            let res = self.upload_cad_part(&mut part, quality);
            self.scene.part = Some(part);
            res
        } else {
            self.scene.tessellation_quality = quality;
            Ok(())
        }
    }

    /// Captures a snapshot of the current viewport scene using an offscreen headless renderer.
    pub fn capture_snapshot(
        &mut self,
        camera_preset: CameraPreset,
        width: u32,
        height: u32,
        quality: Option<TessellationQuality>,
    ) -> Result<Vec<u8>, ViewerError> {
        let renderer = crate::offscreen::OffscreenRenderer::new()?;
        if let Some(q) = quality {
            if let Some(ref mut part) = self.scene.part {
                return renderer.render_part_png(part, q, camera_preset, width, height);
            }
        }
        if let Some(mesh) = &self.scene.mesh {
            renderer.render_mesh_png(mesh, camera_preset, width, height)
        } else {
            Err(ViewerError::EmptyMesh)
        }
    }

    /// Writes the current camera uniform buffers to the GPU for all active viewports.
    pub fn update_camera_buffer(&self) {
        if let Some(gpu) = &self.gpu {
            gpu.buffers.cameras.write_all(&gpu.surface.queue, &self.viewports);
        }
    }

    /// Fits bounding box framing for all cameras.
    pub fn fit_all_cameras(&mut self) {
        if let Some(mesh) = &self.scene.mesh {
            let bbox = mesh.bounding_box();
            let min_f32 = [bbox.min[0] as f32, bbox.min[1] as f32, bbox.min[2] as f32];
            let max_f32 = [bbox.max[0] as f32, bbox.max[1] as f32, bbox.max[2] as f32];
            self.viewports.fit_bounding_box(min_f32, max_f32, false);

            if let Some(gpu) = &self.gpu {
                self.viewports
                    .update_aspects(gpu.surface.config.width, gpu.surface.config.height);
            }
            self.update_camera_buffer();
        }
    }

    /// Builds 2D HUD background and foreground vertex batches for the current layout.
    fn build_hud_batches(&self, screen_w: f32, screen_h: f32) -> (UiBatch, UiBatch) {
        let top_y = 32.0f32;
        let bot_h = 24.0f32;
        let content_h = (screen_h - top_y - bot_h).max(10.0);
        let w_half = (screen_w * 0.5).floor();
        let h_half = (content_h * 0.5).floor();
        let mid_y = top_y + h_half;

        let mut ui = UiBatch::new(screen_w, screen_h);
        let mut bg_ui = UiBatch::new(screen_w, screen_h);

        // 1. Technical paper background for orthographic viewports
        let ortho_bg_color = [0.82, 0.84, 0.87, 1.0];
        match self.viewports.layout {
            ViewportLayout::FourView => {
                bg_ui.fill_rect(w_half, top_y, screen_w - w_half, h_half, ortho_bg_color);
                bg_ui.fill_rect(0.0, mid_y, w_half, content_h - h_half, ortho_bg_color);
                bg_ui.fill_rect(w_half, mid_y, screen_w - w_half, content_h - h_half, ortho_bg_color);
            }
            ViewportLayout::Single(id) if id != ViewportId::Perspective => {
                bg_ui.fill_rect(0.0, top_y, screen_w, content_h, ortho_bg_color);
            }
            ViewportLayout::Single(_) => {}
        }

        // 2. Top Bar & Navigation Buttons
        ui.fill_rect(0.0, 0.0, screen_w, top_y, [0.10, 0.12, 0.15, 0.95]);
        ui.line(0.0, top_y, screen_w, top_y, [0.22, 0.25, 0.30, 1.0]);
        ui.text("MCP-CAD", 12.0, 9.0, 14.0, [0.35, 0.85, 1.0, 1.0]);

        let layout = self.viewports.layout;
        let buttons = [
            ("4-VIEW", 95.0, 72.0, layout == ViewportLayout::FourView),
            ("PERSP", 173.0, 65.0, layout == ViewportLayout::Single(ViewportId::Perspective)),
            ("TOP", 244.0, 55.0, layout == ViewportLayout::Single(ViewportId::Top)),
            ("RIGHT", 305.0, 65.0, layout == ViewportLayout::Single(ViewportId::Right)),
            ("FRONT", 376.0, 65.0, layout == ViewportLayout::Single(ViewportId::Front)),
            ("FIT", 447.0, 50.0, false),
        ];

        let (mouse_x, mouse_y) = self.input.last_mouse_pos.unwrap_or((-1.0, -1.0));
        let (mx, my) = (mouse_x as f32, mouse_y as f32);

        for &(label, bx, bw, is_active) in &buttons {
            let by = 5.0f32;
            let bh = 22.0f32;
            let is_hovered = mx >= bx && mx <= (bx + bw) && my >= by && my <= (by + bh);
            let pad = (bw - (label.len() as f32 * 11.0 * 0.87)) * 0.5;

            let (fill, stroke, text_col) = if is_active {
                ([0.18, 0.45, 0.75, 1.0], [0.45, 0.75, 1.0, 1.0], [1.0, 1.0, 1.0, 1.0])
            } else if is_hovered {
                ([0.22, 0.26, 0.33, 1.0], [0.35, 0.65, 0.95, 1.0], [0.35, 0.85, 1.0, 1.0])
            } else {
                ([0.14, 0.16, 0.20, 1.0], [0.25, 0.28, 0.33, 1.0], [0.72, 0.76, 0.80, 1.0])
            };
            ui.fill_rect(bx, by, bw, bh, fill);
            ui.stroke_rect(bx, by, bw, bh, stroke);
            ui.text(label, bx + pad.max(4.0), by + 5.0, 11.0, text_col);
        }

        if let Some(m) = &self.scene.mesh {
            let info = format!("V:{} T:{}", m.vertices.len(), m.indices.len());
            ui.text(&info, screen_w - 150.0, 10.0, 11.0, [0.55, 0.60, 0.66, 1.0]);
        }

        // 3. Bottom Status Bar
        ui.fill_rect(0.0, screen_h - bot_h, screen_w, bot_h, [0.10, 0.12, 0.15, 0.95]);
        ui.line(0.0, screen_h - bot_h, screen_w, screen_h - bot_h, [0.22, 0.25, 0.30, 1.0]);
        ui.text(
            "[MMB] TOGGLE 4-VIEW   |   [WHEEL] ZOOM   |   [LMB] ORBIT/PAN   |   [RMB] PAN   |   [1-4] SWITCH",
            16.0,
            screen_h - 17.0,
            10.0,
            [0.65, 0.70, 0.76, 1.0],
        );

        // 4. Viewport Overlays, Dividers, Badges & Coordinate Axes
        if layout == ViewportLayout::FourView {
            ui.fill_rect(w_half - 1.0, top_y, 2.0, content_h, [0.20, 0.22, 0.26, 1.0]);
            ui.fill_rect(0.0, mid_y - 1.0, screen_w, 2.0, [0.20, 0.22, 0.26, 1.0]);

            let active_id = self
                .viewports
                .hovered_viewport
                .unwrap_or(self.viewports.active_viewport);
            let (bx, by, bw, bh) = match active_id {
                ViewportId::Perspective => (0.0, top_y, w_half, h_half),
                ViewportId::Top => (w_half, top_y, screen_w - w_half, h_half),
                ViewportId::Right => (0.0, mid_y, w_half, content_h - h_half),
                ViewportId::Front => (w_half, mid_y, screen_w - w_half, content_h - h_half),
            };
            ui.stroke_rect(bx + 1.0, by + 1.0, bw - 2.0, bh - 2.0, [0.30, 0.70, 1.0, 0.85]);

            ui.fill_rect(8.0, top_y + 8.0, 130.0, 20.0, [0.10, 0.12, 0.16, 0.85]);
            ui.stroke_rect(8.0, top_y + 8.0, 130.0, 20.0, [0.25, 0.45, 0.75, 0.8]);
            ui.text("PERSPECTIVE 3D", 14.0, top_y + 12.0, 10.0, [0.4, 0.85, 1.0, 1.0]);

            ui.fill_rect(w_half + 8.0, top_y + 8.0, 105.0, 20.0, [0.10, 0.12, 0.16, 0.85]);
            ui.stroke_rect(w_half + 8.0, top_y + 8.0, 105.0, 20.0, [0.30, 0.35, 0.40, 0.8]);
            ui.text("TOP [ORTHO]", w_half + 14.0, top_y + 12.0, 10.0, [0.95, 0.95, 0.95, 1.0]);

            ui.fill_rect(8.0, mid_y + 8.0, 115.0, 20.0, [0.10, 0.12, 0.16, 0.85]);
            ui.stroke_rect(8.0, mid_y + 8.0, 115.0, 20.0, [0.30, 0.35, 0.40, 0.8]);
            ui.text("RIGHT [ORTHO]", 14.0, mid_y + 12.0, 10.0, [0.95, 0.95, 0.95, 1.0]);

            ui.fill_rect(w_half + 8.0, mid_y + 8.0, 115.0, 20.0, [0.10, 0.12, 0.16, 0.85]);
            ui.stroke_rect(w_half + 8.0, mid_y + 8.0, 115.0, 20.0, [0.30, 0.35, 0.40, 0.8]);
            ui.text("FRONT [ORTHO]", w_half + 14.0, mid_y + 12.0, 10.0, [0.95, 0.95, 0.95, 1.0]);

            let view_m = self.viewports.perspective.view_matrix();
            let (ax_ox, ax_oy, len) = (35.0f32, mid_y - 35.0f32, 20.0f32);
            let (rx, ry) = (view_m[(0, 0)] * len, -view_m[(1, 0)] * len);
            let (gx, gy) = (view_m[(0, 1)] * len, -view_m[(1, 1)] * len);
            let (bx_axis, by_axis) = (view_m[(0, 2)] * len, -view_m[(1, 2)] * len);
            ui.line(ax_ox, ax_oy, ax_ox + rx, ax_oy + ry, [0.95, 0.25, 0.25, 1.0]);
            ui.text("X", ax_ox + rx + 3.0, ax_oy + ry - 4.0, 9.0, [0.95, 0.25, 0.25, 1.0]);
            ui.line(ax_ox, ax_oy, ax_ox + gx, ax_oy + gy, [0.25, 0.85, 0.35, 1.0]);
            ui.text("Y", ax_ox + gx + 3.0, ax_oy + gy - 4.0, 9.0, [0.25, 0.85, 0.35, 1.0]);
            ui.line(ax_ox, ax_oy, ax_ox + bx_axis, ax_oy + by_axis, [0.30, 0.55, 0.95, 1.0]);
            ui.text("Z", ax_ox + bx_axis + 3.0, ax_oy + by_axis - 4.0, 9.0, [0.30, 0.55, 0.95, 1.0]);

            // Top (Z-up: +X right, +Y up)
            let (tox, toy) = (w_half + 35.0, mid_y - 35.0);
            ui.line(tox, toy, tox + len, toy, [0.95, 0.25, 0.25, 1.0]);
            ui.text("X", tox + len + 3.0, toy - 4.0, 9.0, [0.95, 0.25, 0.25, 1.0]);
            ui.line(tox, toy, tox, toy - len, [0.25, 0.85, 0.35, 1.0]);
            ui.text("Y", tox - 4.0, toy - len - 10.0, 9.0, [0.25, 0.85, 0.35, 1.0]);

            // Right (Z-up: +Y right, +Z up)
            let (rox, roy) = (35.0, screen_h - bot_h - 35.0);
            ui.line(rox, roy, rox + len, roy, [0.25, 0.85, 0.35, 1.0]);
            ui.text("Y", rox + len + 3.0, roy - 4.0, 9.0, [0.25, 0.85, 0.35, 1.0]);
            ui.line(rox, roy, rox, roy - len, [0.30, 0.55, 0.95, 1.0]);
            ui.text("Z", rox - 4.0, roy - len - 10.0, 9.0, [0.30, 0.55, 0.95, 1.0]);

            // Front (Z-up: +X right, +Z up)
            let (fox, foy) = (w_half + 35.0, screen_h - bot_h - 35.0);
            ui.line(fox, foy, fox + len, foy, [0.95, 0.25, 0.25, 1.0]);
            ui.text("X", fox + len + 3.0, foy - 4.0, 9.0, [0.95, 0.25, 0.25, 1.0]);
            ui.line(fox, foy, fox, foy - len, [0.30, 0.55, 0.95, 1.0]);
            ui.text("Z", fox - 4.0, foy - len - 10.0, 9.0, [0.30, 0.55, 0.95, 1.0]);
        } else if let ViewportLayout::Single(id) = layout {
            let (name, is_ortho) = match id {
                ViewportId::Perspective => ("PERSPECTIVE 3D", false),
                ViewportId::Top => ("TOP [ORTHO]", true),
                ViewportId::Right => ("RIGHT [ORTHO]", true),
                ViewportId::Front => ("FRONT [ORTHO]", true),
            };
            ui.fill_rect(8.0, top_y + 8.0, 130.0, 20.0, [0.10, 0.12, 0.16, 0.85]);
            ui.stroke_rect(
                8.0,
                top_y + 8.0,
                130.0,
                20.0,
                if is_ortho { [0.35, 0.40, 0.45, 0.8] } else { [0.25, 0.45, 0.75, 0.8] },
            );
            ui.text(
                name,
                14.0,
                top_y + 12.0,
                10.0,
                if is_ortho { [0.95, 0.95, 0.95, 1.0] } else { [0.4, 0.85, 1.0, 1.0] },
            );
        }

        (bg_ui, ui)
    }

    /// Renders the current frame to the window surface.
    pub fn render_frame(&mut self) {
        let Some(gpu) = &self.gpu else { return };

        let output = match gpu.surface.surface.get_current_texture() {
            Ok(output) => output,
            Err(wgpu::SurfaceError::Lost | wgpu::SurfaceError::Outdated) => {
                gpu.surface
                    .surface
                    .configure(&gpu.surface.device, &gpu.surface.config);
                return;
            }
            Err(wgpu::SurfaceError::OutOfMemory) => {
                eprintln!("WGPU Out of memory during surface acquisition");
                return;
            }
            Err(e) => {
                eprintln!("Surface texture error: {e}");
                return;
            }
        };

        let view = output
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let (screen_w, screen_h) = gpu.surface.dimensions_f32();
        let top_y = 32.0f32;
        let bot_h = 24.0f32;
        let content_h = (screen_h - top_y - bot_h).max(10.0);
        let w_half = (screen_w * 0.5).floor();
        let h_half = (content_h * 0.5).floor();
        let mid_y = top_y + h_half;

        let (bg_ui, ui) = self.build_hud_batches(screen_w, screen_h);
        let device = &gpu.surface.device;

        let upload_ui = |label: &str, verts: &[UiVertex]| {
            if verts.is_empty() {
                None
            } else {
                Some(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(label),
                    contents: bytemuck::cast_slice(verts),
                    usage: wgpu::BufferUsages::VERTEX,
                }))
            }
        };

        let bg_quad_vb = upload_ui("Window BG Quad VB", &bg_ui.quads);
        let ui_quad_vb = upload_ui("Window UI Quad VB", &ui.quads);
        let ui_line_vb = upload_ui("Window UI Line VB", &ui.lines);

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("Window Redraw Encoder"),
        });

        {
            let mut render_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("Window Render Pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    ops: wgpu::Operations {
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
                    view: &gpu.surface.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });

            // 1. Ortho Backgrounds
            if let Some(vb) = &bg_quad_vb {
                render_pass.set_viewport(0.0, 0.0, screen_w, screen_h, 0.0, 1.0);
                render_pass.set_scissor_rect(0, 0, screen_w as u32, screen_h as u32);
                render_pass.set_pipeline(&gpu.pipelines.ui_quad_pipeline);
                render_pass.set_vertex_buffer(0, vb.slice(..));
                render_pass.draw(0..bg_ui.quads.len() as u32, 0..1);
            }

            // 2. 3D Solid & 2D Ortho Wireframe Geometry
            let (solid_pipeline, solid_bind_group) = match self.scene.current_mode {
                RenderMode::Cad => (&gpu.pipelines.cad_pipeline, &gpu.pipelines.cad_bind_group),
                RenderMode::Fea => (&gpu.pipelines.fea_pipeline, &gpu.pipelines.fea_bind_group),
            };

            if let Some(mesh_bufs) = &gpu.buffers.mesh {
                match self.viewports.layout {
                    ViewportLayout::Single(id) => {
                        render_pass.set_viewport(0.0, top_y, screen_w, content_h, 0.0, 1.0);
                        render_pass.set_scissor_rect(
                            0,
                            top_y as u32,
                            screen_w as u32,
                            content_h as u32,
                        );
                        if id == ViewportId::Perspective {
                            render_pass.set_pipeline(solid_pipeline);
                            render_pass.set_bind_group(0, solid_bind_group, &[]);
                            render_pass.set_vertex_buffer(0, mesh_bufs.vertex_buffer.slice(..));
                            render_pass.set_index_buffer(
                                mesh_bufs.index_buffer.slice(..),
                                wgpu::IndexFormat::Uint32,
                            );
                            render_pass.draw_indexed(0..mesh_bufs.index_count, 0, 0..1);
                        } else {
                            render_pass.set_pipeline(&gpu.pipelines.wireframe_pipeline);
                            render_pass.set_bind_group(
                                0,
                                gpu.pipelines.wireframe_bind_groups.for_viewport(id),
                                &[],
                            );
                            render_pass.set_vertex_buffer(0, mesh_bufs.vertex_buffer.slice(..));
                            render_pass.set_index_buffer(
                                mesh_bufs.wireframe_index_buffer.slice(..),
                                wgpu::IndexFormat::Uint32,
                            );
                            render_pass.draw_indexed(0..mesh_bufs.wireframe_index_count, 0, 0..1);
                        }
                    }
                    ViewportLayout::FourView => {
                        // Quadrant 0: Perspective 3D
                        render_pass.set_viewport(0.0, top_y, w_half, h_half, 0.0, 1.0);
                        render_pass.set_scissor_rect(0, top_y as u32, w_half as u32, h_half as u32);
                        render_pass.set_pipeline(solid_pipeline);
                        render_pass.set_bind_group(0, solid_bind_group, &[]);
                        render_pass.set_vertex_buffer(0, mesh_bufs.vertex_buffer.slice(..));
                        render_pass.set_index_buffer(
                            mesh_bufs.index_buffer.slice(..),
                            wgpu::IndexFormat::Uint32,
                        );
                        render_pass.draw_indexed(0..mesh_bufs.index_count, 0, 0..1);

                        // Quadrants 1-3: Top, Right, Front (Ortho Wireframe)
                        render_pass.set_pipeline(&gpu.pipelines.wireframe_pipeline);
                        render_pass.set_vertex_buffer(0, mesh_bufs.vertex_buffer.slice(..));
                        render_pass.set_index_buffer(
                            mesh_bufs.wireframe_index_buffer.slice(..),
                            wgpu::IndexFormat::Uint32,
                        );

                        let ortho_quads = [
                            (ViewportId::Top, w_half, top_y, screen_w - w_half, h_half),
                            (ViewportId::Right, 0.0, mid_y, w_half, content_h - h_half),
                            (ViewportId::Front, w_half, mid_y, screen_w - w_half, content_h - h_half),
                        ];
                        for (vid, vx, vy, vw, vh) in ortho_quads {
                            render_pass.set_viewport(vx, vy, vw, vh, 0.0, 1.0);
                            render_pass.set_scissor_rect(vx as u32, vy as u32, vw as u32, vh as u32);
                            render_pass.set_bind_group(
                                0,
                                gpu.pipelines.wireframe_bind_groups.for_viewport(vid),
                                &[],
                            );
                            render_pass.draw_indexed(0..mesh_bufs.wireframe_index_count, 0, 0..1);
                        }
                    }
                }
            }

            // 3. 2D UI Overlay
            render_pass.set_viewport(0.0, 0.0, screen_w, screen_h, 0.0, 1.0);
            render_pass.set_scissor_rect(0, 0, screen_w as u32, screen_h as u32);

            if let Some(vb) = &ui_quad_vb {
                render_pass.set_pipeline(&gpu.pipelines.ui_quad_pipeline);
                render_pass.set_vertex_buffer(0, vb.slice(..));
                render_pass.draw(0..ui.quads.len() as u32, 0..1);
            }

            if let Some(vb) = &ui_line_vb {
                render_pass.set_pipeline(&gpu.pipelines.ui_line_pipeline);
                render_pass.set_vertex_buffer(0, vb.slice(..));
                render_pass.draw(0..ui.lines.len() as u32, 0..1);
            }
        }

        gpu.surface.queue.submit(std::iter::once(encoder.finish()));
        output.present();
    }

    /// Drops the atomic GPU context when the window is closed.
    fn reset_window_resources(&mut self) {
        self.gpu = None;
    }
}

impl ApplicationHandler<GuiEvent> for CadWindowApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        self.ensure_window(event_loop);
        self.request_redraw();
    }

    fn user_event(&mut self, event_loop: &ActiveEventLoop, event: GuiEvent) {
        match event {
            GuiEvent::Show => {
                self.ensure_window(event_loop);
                if let Some(gpu) = &self.gpu {
                    bring_window_to_front(&gpu.window);
                    gpu.window.focus_window();
                    gpu.window.request_redraw();
                }
            }
            GuiEvent::UpdateMesh(mesh) => {
                self.ensure_window(event_loop);
                self.upload_cad_mesh(&mesh);
                self.focus_and_redraw();
            }
            GuiEvent::UpdateColoredMeshes(parts) => {
                self.ensure_window(event_loop);
                self.upload_colored_meshes(parts);
                self.focus_and_redraw();
            }
            GuiEvent::UpdatePart { mut part, quality } => {
                self.ensure_window(event_loop);
                let _ = self.upload_cad_part(&mut part, quality);
                self.focus_and_redraw();
            }
            GuiEvent::SetTessellationQuality(quality) => {
                let _ = self.set_tessellation_quality(quality);
                self.request_redraw();
            }
            GuiEvent::UpdateFea { mesh, stresses } => {
                self.ensure_window(event_loop);
                self.upload_fea_mesh(&mesh, &stresses);
                self.focus_and_redraw();
            }
            GuiEvent::SetAnimation { frames, fps } => {
                self.ensure_window(event_loop);
                if !frames.is_empty() {
                    self.upload_cad_mesh(&frames[0]);
                    self.playback.set_animation(frames, fps);
                    self.focus_and_redraw();
                }
            }
            GuiEvent::UpdateSimulationFrame(mesh) => {
                self.ensure_window(event_loop);
                self.upload_simulation_frame(&mesh);
                self.request_redraw();
            }
            GuiEvent::Close => {
                event_loop.exit();
            }
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        if let Some(frame_mesh) = self.playback.advance_if_due(std::time::Instant::now()) {
            self.upload_simulation_frame(&frame_mesh);
            self.request_redraw();
        }
        if !self.playback.frames.is_empty() && self.playback.playing {
            event_loop.set_control_flow(ControlFlow::wait_duration(self.playback.frame_duration));
        }
    }

    fn window_event(
        &mut self,
        event_loop: &ActiveEventLoop,
        _window_id: WindowId,
        event: WindowEvent,
    ) {
        match event {
            WindowEvent::CloseRequested => {
                if self.exit_on_close {
                    event_loop.exit();
                } else {
                    self.reset_window_resources();
                }
            }
            WindowEvent::DroppedFile(path) => {
                if path
                    .extension()
                    .and_then(|ext| ext.to_str())
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("stl"))
                {
                    match mcp_cad_core::import_stl_file(&path) {
                        Ok(mesh) => {
                            let v_len = mesh.vertices.len();
                            let t_len = mesh.indices.len();
                            self.upload_cad_mesh(&mesh);
                            self.fit_all_cameras();
                            if let Some(gpu) = &self.gpu {
                                gpu.window.set_title(&format!(
                                    "MCP-CAD Preview - {}",
                                    path.file_name().unwrap_or_default().to_string_lossy()
                                ));
                                gpu.window.request_redraw();
                            }
                            eprintln!(
                                "INFO: Successfully loaded STL: {} ({} vertices, {} triangles)",
                                path.display(),
                                v_len,
                                t_len
                            );
                        }
                        Err(e) => {
                            eprintln!("ERROR: Failed to load dropped STL: {e}");
                        }
                    }
                }
            }
            WindowEvent::Resized(new_size) => {
                if new_size.width > 0 && new_size.height > 0 {
                    if let Some(gpu) = &mut self.gpu {
                        gpu.surface.resize(new_size.width, new_size.height);
                    }
                    self.viewports
                        .update_aspects(new_size.width, new_size.height);
                    self.update_camera_buffer();
                }
            }
            WindowEvent::MouseInput { state, button, .. } => {
                let pressed = state == ElementState::Pressed;
                match button {
                    MouseButton::Left => {
                        self.input.is_lmb_down = pressed;
                        if pressed {
                            let (screen_w, screen_h) = self.current_dimensions();
                            if let Some((mx_f64, my_f64)) = self.input.last_mouse_pos {
                                let (mx, my) = (mx_f64 as f32, my_f64 as f32);
                                if my <= 32.0 {
                                    if (95.0..=167.0).contains(&mx) {
                                        self.viewports.layout = ViewportLayout::FourView;
                                    } else if (173.0..=238.0).contains(&mx) {
                                        self.viewports.layout =
                                            ViewportLayout::Single(ViewportId::Perspective);
                                    } else if (244.0..=299.0).contains(&mx) {
                                        self.viewports.layout =
                                            ViewportLayout::Single(ViewportId::Top);
                                    } else if (305..=370).contains(&(mx as i32)) {
                                        self.viewports.layout =
                                            ViewportLayout::Single(ViewportId::Right);
                                    } else if (376..=441).contains(&(mx as i32)) {
                                        self.viewports.layout =
                                            ViewportLayout::Single(ViewportId::Front);
                                    } else if (447..=497).contains(&(mx as i32)) {
                                        self.fit_all_cameras();
                                    }
                                    self.sync_layout_and_redraw();
                                } else if let Some(v) =
                                    self.viewports.calculate_viewport_at(mx, my, screen_w, screen_h)
                                {
                                    self.viewports.active_viewport = v;
                                    self.request_redraw();
                                }
                            }
                        }
                    }
                    MouseButton::Right => {
                        self.input.is_rmb_down = pressed;
                    }
                    MouseButton::Middle if pressed => {
                        let (screen_w, screen_h) = self.current_dimensions();
                        let (mx, my) = self
                            .input
                            .last_mouse_pos
                            .map(|(x, y)| (x as f32, y as f32))
                            .unwrap_or((screen_w * 0.5, screen_h * 0.5));
                        let target_view = self
                            .viewports
                            .calculate_viewport_at(mx, my, screen_w, screen_h)
                            .unwrap_or(self.viewports.active_viewport);
                        self.viewports.toggle_layout(target_view);
                        self.sync_layout_and_redraw();
                    }
                    _ => {}
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                let (screen_w, screen_h) = self.current_dimensions();
                let (cur_x, cur_y) = (position.x as f32, position.y as f32);
                let prev_hover = self.viewports.hovered_viewport;
                self.viewports.hovered_viewport = self
                    .viewports
                    .calculate_viewport_at(cur_x, cur_y, screen_w, screen_h);

                if let Some((last_x_f64, last_y_f64)) = self.input.last_mouse_pos {
                    let dx = cur_x - last_x_f64 as f32;
                    let dy = cur_y - last_y_f64 as f32;

                    if self.input.is_lmb_down {
                        self.viewports.handle_left_drag(dx, dy);
                        self.update_camera_buffer();
                        self.request_redraw();
                    } else if self.input.is_rmb_down {
                        self.viewports.handle_right_drag(dx, dy);
                        self.update_camera_buffer();
                        self.request_redraw();
                    }
                }

                if prev_hover != self.viewports.hovered_viewport {
                    self.request_redraw();
                }
                self.input.last_mouse_pos = Some((position.x, position.y));
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let scroll_amount = match delta {
                    winit::event::MouseScrollDelta::LineDelta(_, y) => y,
                    winit::event::MouseScrollDelta::PixelDelta(p) => (p.y as f32) * 0.05,
                };
                let zoom_factor = (-scroll_amount * 0.15).exp();
                let (screen_w, screen_h) = self.current_dimensions();
                let hovered = self.input.last_mouse_pos.and_then(|(mx, my)| {
                    self.viewports
                        .calculate_viewport_at(mx as f32, my as f32, screen_w, screen_h)
                });
                self.viewports.handle_zoom(hovered, zoom_factor);
                self.update_camera_buffer();
                self.request_redraw();
            }
            WindowEvent::KeyboardInput {
                event:
                    KeyEvent {
                        physical_key: PhysicalKey::Code(key_code),
                        state: ElementState::Pressed,
                        ..
                    },
                ..
            } => match key_code {
                KeyCode::Escape => {
                    if self.exit_on_close {
                        event_loop.exit();
                    } else {
                        self.reset_window_resources();
                    }
                }
                KeyCode::Space | KeyCode::F4 => {
                    let active = self.viewports.active_viewport;
                    self.viewports.toggle_layout(active);
                    self.sync_layout_and_redraw();
                }
                KeyCode::Digit1 => {
                    self.viewports.focus_single(ViewportId::Perspective);
                    self.sync_layout_and_redraw();
                }
                KeyCode::Digit2 => {
                    self.viewports.focus_single(ViewportId::Top);
                    self.sync_layout_and_redraw();
                }
                KeyCode::Digit3 => {
                    self.viewports.focus_single(ViewportId::Right);
                    self.sync_layout_and_redraw();
                }
                KeyCode::Digit4 => {
                    self.viewports.focus_single(ViewportId::Front);
                    self.sync_layout_and_redraw();
                }
                KeyCode::KeyI => {
                    self.viewports.perspective.apply_preset(CameraPreset::Isometric);
                    self.update_camera_buffer();
                    self.request_redraw();
                }
                KeyCode::KeyF => {
                    self.fit_all_cameras();
                    self.request_redraw();
                }
                KeyCode::KeyT => {
                    self.viewports.perspective.apply_preset(CameraPreset::Top);
                    self.update_camera_buffer();
                    self.request_redraw();
                }
                KeyCode::KeyR => {
                    self.viewports.perspective.apply_preset(CameraPreset::Right);
                    self.update_camera_buffer();
                    self.request_redraw();
                }
                KeyCode::KeyP => {
                    self.playback.toggle_play();
                }
                KeyCode::KeyQ => {
                    let next_q = match self.scene.tessellation_quality {
                        TessellationQuality::Coarse => TessellationQuality::Medium,
                        TessellationQuality::Medium => TessellationQuality::Fine,
                        TessellationQuality::Fine | TessellationQuality::Custom { .. } => {
                            TessellationQuality::Coarse
                        }
                    };
                    let _ = self.set_tessellation_quality(next_q);
                    self.request_redraw();
                }
                _ => {}
            },
            WindowEvent::RedrawRequested => {
                self.render_frame();
            }
            _ => {}
        }
    }
}

#[cfg(target_os = "windows")]
fn bring_window_to_front(window: &Window) {
    use winit::raw_window_handle::{HasWindowHandle, RawWindowHandle};
    if let Ok(handle) = window.window_handle() {
        if let RawWindowHandle::Win32(win32) = handle.as_raw() {
            extern "system" {
                fn ShowWindow(hwnd: isize, nCmdShow: i32) -> i32;
                fn BringWindowToTop(hwnd: isize) -> i32;
                fn SetForegroundWindow(hwnd: isize) -> i32;
            }
            unsafe {
                const SW_SHOWNORMAL: i32 = 1;
                let hwnd = win32.hwnd.get();
                ShowWindow(hwnd, SW_SHOWNORMAL);
                BringWindowToTop(hwnd);
                SetForegroundWindow(hwnd);
            }
        }
    }
}

#[cfg(not(target_os = "windows"))]
fn bring_window_to_front(_window: &Window) {}
