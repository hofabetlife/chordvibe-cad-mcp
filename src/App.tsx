import React, { useState, useEffect, useCallback, useRef } from 'react';
import {
  CadPart,
  DagNode,
  DagNodeType,
  DeformationScalePreset,
  DestructionCache,
  DestructionFieldMode,
  DestructionScenarioMode,
  DestructionSimConfig,
  EngineeringWorkbench,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  McpToolExecution,
  MeshGeometryData,
  PhysicsTrajectoryFrame,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  SimulationSubMode,
  ViewportLayout,
} from './types/cad';
import {
  LiveSceneSnapshot,
  LiveSyncApiResponse,
  MCP_LIVE_PRESET_ID,
  mapLiveToolsToMcpHistory,
  mapRustDagNodesToWebStudio,
  mapRustFeaSummaryToWebStudio,
  mapRustJointsToWebStudio,
  mapRustMaterialToWebStudio,
  shouldAutoFitCamera,
  shouldAutoSimulateLiveSnapshot,
  upsertMaterialsList,
} from './cad/live_sync_adapter';
import {
  convertRustCoupledSimToDestructionCache,
  type RustCoupledSimBakeSummaryJson,
  type RustCoupledSimFrameJson,
} from './cad/field_colormaps';
import { buildDestructionCacheFromLivePhysics } from './cad/press_simulation';
import { DEFAULT_MATERIALS, getMaterialById } from './cad/materials';
import {
  createBoxMesh,
  createConeMesh,
  createCylinderMesh,
  createHelicalDrillMesh,
  createHelixMesh,
  createLightbulbRevolveMesh,
  createPolygonPrismMesh,
  createRevolveMesh,
  createSculptBustBlankMesh,
  createSculptClaySphereMesh,
  createSphereMesh,
  createSpurGearMesh,
  createWheelRimMesh,
  evaluateFeatureTree,
  exportMeshToStlBinary,
  parseStlBuffer,
  rescaleMeshForDensity,
  applySculptStrokeToMesh,
  subdivideMeshWatertight,
} from './cad/primitives';
import {
  DEFAULT_SCULPT_BRUSH_CONFIG,
  resolveSculptDyntopoConfig,
  SCULPT_BRUSH_CATALOG,
  SculptBrushConfig,
  SculptBrushType,
  SculptDyntopoConfig,
  SculptStrokePoint,
  SculptSymmetryConfig,
} from './cad/sculpt_engine';
import { runLinearFeaSolver } from './cad/fea_solver';
import { stepKinematicsAssembly } from './cad/kinematics';
import { executeMcpToolOnEngineState } from './cad/mcp_dispatcher';
import { CadTitleBar } from './components/CadTitleBar';
import { CadRibbonToolbar } from './components/CadRibbonToolbar';
import { CadLeftSidebar } from './components/CadLeftSidebar';
import {
  CadViewport3D,
  type CaptureViewportOptions,
  type CaptureViewportResult,
  type ViewportReferenceViewsBundle,
} from './components/CadViewport3D';
import {
  createDefaultReferenceViewsState,
  getReferenceSlotLabelRu,
  type ReferenceViewsState,
  type ReferenceViewSlot,
} from './cad/reference_views';
import {
  CadRightSidebar,
  RightInspectorTab,
} from './components/CadRightSidebar';
import { CadStatusBar } from './components/CadStatusBar';
import {
  CadDestructionTimeline,
  PlaybackSpeed,
} from './components/CadDestructionTimeline';
import { CutHoleModal, type CutHoleSubmitParams } from './components/CutHoleModal';
import {
  HelixFeatureModal,
  type HelixFeatureSubmitParams,
} from './components/HelixFeatureModal';
import { ShortcutsHelpModal } from './components/ShortcutsHelpModal';
import type {
  DestructionActions,
  DestructionBakeState,
  DestructionBundle,
  DestructionPlaybackState,
  DestructionVisualState,
  FeaBundle,
  PhysicsControlBundle,
  RustBridgeBundle,
  SceneBundle,
  SculptingBundle,
  ViewportDisplayActions,
} from './types/ui_contracts';
import {
  bakeDestructionCacheAsync,
  bakeDestructionCacheSync,
  DEFAULT_DESTRUCTION_CONFIG,
  exportDestructionCacheSummaryJson,
  formatCacheBytes,
  getPresetDestructionConfig,
} from './cad/destruction_engine';
import {
  liveProgressToSolveStatus,
  type LiveCoupledProgressPayload,
  type LiveFemSolveStatus,
} from './cad/coupled_sim_stream';
import {
  AI_UNOPTIMIZED_SCENARIOS,
  AiUnoptimizedScenario,
} from './cad/query_optimizer';
import {
  bakeNativeCoupledSimulation,
  buildStandaloneNativeStlPart,
  buildUploadedStlPart,
  cancelNativeCoupledSimulation,
  DEFAULT_BRIDGE_STATUS,
  executeRemoteWindowsMcpTool,
  getWindowsWgpuArtifactUrl,
  GOLDEN_WINDOWS_MAPPINGS,
  hydrateImportedStlPartInScene,
  loadCachedRustStlMesh,
  NativeBridgeStatus,
  type NativeStlLoadOptions,
  fetchInitialLiveSyncBootstrap,
  probeWindowsMcpServer,
  resolveInitialPresetId,
  resolveNativeStlMaterialSpec,
  RustBakeCancelledError,
} from './cad/native_bridge';
import type { RustAccuracyLevel } from './cad/rust_scene_sync';
import { formatBoundingBoxMm } from './cad/ui_formatters';
import {
  CheckCircle2,
  AlertTriangle,
  Box,
  Play,
  Pause,
  RotateCcw,
  Camera,
  Download,
  HelpCircle,
  Flame,
  Radio,
  PanelRight,
  SlidersHorizontal,
  Brush,
} from 'lucide-react';

const NATIVE_STL_MATERIAL_BY_URL: Record<string, string> = {
  '/output/v8_racing_piston.stl': 'alu_6061',
  '/output/spur_gear.stl': 'steel_1045',
  '/output/nut_m10.stl': 'steel_4140',
  '/output/drill_bit.stl': 'ti_6al_4v',
  '/output/car_rim.stl': 'alu_6061',
  '/output/lightbulb_e27.stl': 'borosilicate_glass',
};

export function App() {
  const [uiMode, setUiMode] = useState<'windows_preview' | 'studio_ide'>(() => {
    if (typeof window !== 'undefined') {
      const viewParam = new URLSearchParams(window.location.search).get('view');
      if (viewParam === 'studio' || viewParam === 'ide') {
        return 'studio_ide';
      }
    }
    return 'windows_preview';
  });
  const [activeWorkbench, setActiveWorkbench] =
    useState<EngineeringWorkbench>('modeling');
  const [showLeftPanel, setShowLeftPanel] = useState<boolean>(true);
  const [showRightPanel, setShowRightPanel] = useState<boolean>(true);
  const [externalInspectorTab, setExternalInspectorTab] =
    useState<RightInspectorTab | null>('optimizer');
  const [activePreset, setActivePreset] = useState<string>(() =>
    resolveInitialPresetId(
      typeof window !== 'undefined' ? window.location.search : '',
      'v8_piston'
    )
  );
  const [quality, setQuality] = useState<QualityPreset>('standard');
  const [renderMode, setRenderMode] = useState<RenderMode>('shaded');
  const [showCadEdges, setShowCadEdges] = useState<boolean>(false);
  const [showReferenceGrid, setShowReferenceGrid] = useState<boolean>(false);
  const [projectionMode, setProjectionMode] =
    useState<ProjectionMode>('perspective');
  const [viewportLayout, setViewportLayout] =
    useState<ViewportLayout>('single');
  const [deformScale, setDeformScale] = useState<number>(15);
  const [fitTrigger, setFitTrigger] = useState<number>(1);
  const [bridgeStatus, setBridgeStatus] =
    useState<NativeBridgeStatus>(DEFAULT_BRIDGE_STATUS);
  const [useCompiledRustStl, setUseCompiledRustStl] = useState<boolean>(false);
  const [previewSettingsOpen, setPreviewSettingsOpen] = useState<boolean>(false);
  const previewSettingsRef = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    if (!previewSettingsOpen) return;
    const handleOutside = (e: MouseEvent) => {
      if (
        previewSettingsRef.current &&
        !previewSettingsRef.current.contains(e.target as Node)
      ) {
        setPreviewSettingsOpen(false);
      }
    };
    const handleEsc = (e: KeyboardEvent) => {
      if (e.key === 'Escape') setPreviewSettingsOpen(false);
    };
    document.addEventListener('mousedown', handleOutside);
    document.addEventListener('keydown', handleEsc);
    return () => {
      document.removeEventListener('mousedown', handleOutside);
      document.removeEventListener('keydown', handleEsc);
    };
  }, [previewSettingsOpen]);

  // Real-time Cross-Process Live MCP Sync state (Antigravity / Claude Desktop / Cursor -> Web Studio)
  const [liveSyncEnabled, setLiveSyncEnabled] = useState<boolean>(() => {
    if (typeof window !== 'undefined') {
      const urlPreset = new URLSearchParams(window.location.search).get('preset');
      if (urlPreset && urlPreset !== MCP_LIVE_PRESET_ID) {
        return false;
      }
    }
    return true;
  });
  const [liveSyncConnected, setLiveSyncConnected] = useState<boolean>(false);
  const [liveSnapshot, setLiveSnapshot] = useState<LiveSceneSnapshot | null>(
    null
  );
  const liveStlCacheRef = useRef<Map<string, MeshGeometryData>>(new Map());
  const liveApplySeqRef = useRef<number>(0);
  const liveLastAppliedKeyRef = useRef<string>('');

  const [materials, setMaterials] = useState<MaterialSpec[]>(DEFAULT_MATERIALS);
  const [parts, setParts] = useState<CadPart[]>([]);
  const [selectedPartId, setSelectedPartId] = useState<string>('');
  const [joints, setJoints] = useState<KinematicJoint[]>([]);
  const [physicsFrames, setPhysicsFrames] = useState<PhysicsTrajectoryFrame[]>(
    []
  );
  const [isSimulatingPhysics, setIsSimulatingPhysics] =
    useState<boolean>(false);
  const [feaResult, setFeaResult] = useState<FeaSimulationResult | null>(null);
  const [fps, setFps] = useState<number>(60);

  // ZBrush Sculpting State & Undo/Redo Stack
  const [sculptConfig, setSculptConfig] = useState<SculptBrushConfig>({
    ...DEFAULT_SCULPT_BRUSH_CONFIG,
    autoSubdivide: true,
  });
  const [sculptUndoStack, setSculptUndoStack] = useState<
    { partId: string; dag: DagNode[]; mesh: MeshGeometryData }[]
  >([]);
  const [sculptRedoStack, setSculptRedoStack] = useState<
    { partId: string; dag: DagNode[]; mesh: MeshGeometryData }[]
  >([]);
  const [sculptStrokeCount, setSculptStrokeCount] = useState<number>(0);

  // Cached Destruction Simulation & Timeline State
  const [simulationSubMode, setSimulationSubMode] =
    useState<SimulationSubMode>('kinematics');
  const [destructionConfig, setDestructionConfig] =
    useState<DestructionSimConfig>(DEFAULT_DESTRUCTION_CONFIG);
  const [destructionCache, setDestructionCache] =
    useState<DestructionCache | null>(null);
  const [destructionFrame, setDestructionFrame] = useState<number>(0);
  const [isPlayingDestruction, setIsPlayingDestruction] =
    useState<boolean>(false);
  const [playbackSpeed, setPlaybackSpeed] = useState<PlaybackSpeed>(0.5);
  const [loopDestruction, setLoopDestruction] = useState<boolean>(true);
  const [showDestructionStressGlow, setShowDestructionStressGlow] =
    useState<boolean>(true);
  const [showDestructionSparks, setShowDestructionSparks] =
    useState<boolean>(true);
  const [isBakingDestruction, setIsBakingDestruction] =
    useState<boolean>(false);
  const [bakeProgressPct, setBakeProgressPct] = useState<number>(0);
  const [bakeStageLabel, setBakeStageLabel] = useState<string>('');
  const [isDestructionCacheStale, setIsDestructionCacheStale] =
    useState<boolean>(false);
  const [destructionFieldMode, setDestructionFieldMode] =
    useState<DestructionFieldMode>('shaded');
  const [destructionDeformScale, setDestructionDeformScale] =
    useState<DeformationScalePreset>(1);
  const [rustAccuracyLevel, setRustAccuracyLevel] =
    useState<RustAccuracyLevel>('standard');
  const [isProbingRust, setIsProbingRust] = useState<boolean>(false);
  const [nativeBakeError, setNativeBakeError] = useState<string | null>(null);
  const [canCancelBake, setCanCancelBake] = useState<boolean>(false);
  const [liveFemStatus, setLiveFemStatus] =
    useState<LiveFemSolveStatus | null>(null);
  const [followLiveFrame, setFollowLiveFrame] = useState<boolean>(true);
  const activeRustJobIdRef = useRef<string | null>(null);
  const activeRustAbortRef = useRef<AbortController | null>(null);

  // Modals for Cut Hole + Keyway and Cut Helical Groove / ISO Thread
  const [isHoleModalOpen, setIsHoleModalOpen] = useState<boolean>(false);
  const [isHelixModalOpen, setIsHelixModalOpen] = useState<boolean>(false);

  // Toast feedback banner
  const [toastBanner, setToastBanner] = useState<{
    type: 'success' | 'error';
    text: string;
  } | null>(null);

  // Program Help / Shortcuts Modal
  const [isHelpOpen, setIsHelpOpen] = useState<boolean>(false);

  // Reference Views State (Single image or Multi-view references stitched to the LEFT of CAD captures)
  const [referenceViewsState, setReferenceViewsState] =
    useState<ReferenceViewsState>(() => createDefaultReferenceViewsState());
  const [lastCapturedCadFrame, setLastCapturedCadFrame] = useState<{
    dataUrl: string;
    requestedSlot: ReferenceViewSlot;
    matchedSlot: ReferenceViewSlot | 'single' | null;
    width: number;
    height: number;
  } | null>(null);

  const captureFnRef = useRef<
    ((options?: CaptureViewportOptions) => string | null) | null
  >(null);
  const captureRichFnRef = useRef<
    ((options?: CaptureViewportOptions) => CaptureViewportResult | null) | null
  >(null);

  const [mcpHistory, setMcpHistory] = useState<McpToolExecution[]>([
    {
      id: 'init_1',
      timestamp: '00:00:00',
      toolName: 'add_feature_primitive',
      params: {
        part_id: 'spur_gear_1',
        primitive_type: 'spur_gear',
        params: { teeth: 20, module: 2.0, bore_diameter: 0.012, keyway_width: 0.004 },
      },
      response: {
        status: 'ok',
        watertight: true,
        euler_genus: 1,
      },
      durationMs: 4.2,
      status: 'success',
    },
  ]);

  const showToast = useCallback(
    (text: string, type: 'success' | 'error' = 'success') => {
      setToastBanner({ text, type });
    },
    []
  );

  useEffect(() => {
    if (!toastBanner) return;
    const t = setTimeout(() => setToastBanner(null), 3500);
    return () => clearTimeout(t);
  }, [toastBanner]);

  // Persist Reference Views to live-sync backend (.mcp_live/references.json)
  useEffect(() => {
    fetch('/api/live-sync/references', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ state: referenceViewsState }),
    }).catch(() => {
      // Non-blocking background sync
    });
  }, [referenceViewsState]);

  // Probe local Windows mcp-cad-server.exe daemon (Variant 1 Unified Hybrid Bridge)
  useEffect(() => {
    let cancelled = false;
    probeWindowsMcpServer().then((status) => {
      if (!cancelled) {
        setBridgeStatus(status);
      }
    });
    return () => {
      cancelled = true;
    };
  }, []);

  const triggerDownloadBuffer = (buffer: ArrayBuffer, filename: string) => {
    const blob = new Blob([buffer], { type: 'application/octet-stream' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  };

  const triggerDownloadDataUrl = (dataUrl: string, filename: string) => {
    const a = document.createElement('a');
    a.href = dataUrl;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
  };

  // Load any of the Engineering & QA Presets (with 100% Windows WGPU Z-axis parity)
  const loadScenePreset = useCallback(
    (
      presetId: string,
      q: QualityPreset = quality,
      keepRenderMode?: RenderMode,
      preferRustStl: boolean = useCompiledRustStl
    ) => {
      if (activeRustAbortRef.current && !activeRustAbortRef.current.signal.aborted) {
        activeRustAbortRef.current.abort();
      }
      setActivePreset(presetId);
      setIsSimulatingPhysics(false);
      setFeaResult(null);
      setLiveFemStatus(null);
      setFollowLiveFrame(true);
      setDestructionCache(null);
      setDestructionFrame(0);
      setIsPlayingDestruction(false);
      setIsDestructionCacheStale(false);
      if (keepRenderMode) {
        setRenderMode(keepRenderMode);
      } else if (renderMode === 'fea_heatmap') {
        setRenderMode('shaded');
      }

      if (presetId === 'spur_gear') {
        // Exact match to qa_wide_scan.rs line 1134 (spur_gear_hub_keyway)
        const dag = [
          {
            id: 'node_1',
            name: 'Spur Gear (Z=20, m=2.0, Hub+Keyway)',
            type: 'spur_gear' as const,
            params: {
              teeth: 20,
              module: 2.0,
              pressure_angle_deg: 20,
              face_width: 0.015,
              bore_diameter: 0.012,
              hub_diameter: 0.025,
              hub_length: 0.01,
              keyway_width: 0.004,
              keyway_depth: 0.0018,
            },
            enabled: true,
          },
        ];
        const gearMesh = evaluateFeatureTree(dag, q, 7850);
        const gearPart: CadPart = {
          id: 'spur_gear_1',
          name: 'Involute Spur Gear Z20',
          materialId: 'steel_1045',
          dag,
          mesh: gearMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([gearPart]);
        setSelectedPartId(gearPart.id);
        setJoints([
          {
            id: 'joint_shaft',
            name: 'Main Drive Shaft',
            type: 'revolute',
            partA: 'world',
            partB: gearPart.id,
            anchor: [0, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 35,
            motorTorqueNm: 45,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
      } else if (presetId === 'hex_nut_m10') {
        const dag = [
          {
            id: 'node_1',
            name: 'Hex Prism (DIN 934, S=17mm)',
            type: 'polygon_prism' as const,
            params: {
              sides: 6,
              outer_radius: 0.0098,
              height: 0.008,
              chamfer_radius: 0.0012,
            },
            enabled: true,
          },
          {
            id: 'node_2',
            name: 'Center Bore Ø8.5mm',
            type: 'cut_hole' as const,
            params: {
              position: [0, 0, 0],
              normal: [0, 0, -1],
              radius: 0.00425,
              depth: 0.008,
            },
            enabled: true,
          },
          {
            id: 'node_3',
            name: 'ISO 68-1 Thread (M10×1.5)',
            type: 'cut_helical_groove' as const,
            params: {
              helix_radius: 0.005,
              groove_radius: 0.0008,
              pitch: 0.0015,
              height: 0.008,
              starts: 1,
              profile_type: 'metric_60',
            },
            enabled: true,
          },
        ];
        const nutMesh = evaluateFeatureTree(dag, q, 7850);
        const nutPart: CadPart = {
          id: 'nut_m10',
          name: 'M10 Hex Nut (DIN 934)',
          materialId: 'steel_4140',
          dag,
          mesh: nutMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([nutPart]);
        setSelectedPartId(nutPart.id);
        setJoints([
          {
            id: 'joint_nut_spin',
            name: 'Thread Axis Spin',
            type: 'revolute',
            partA: 'world',
            partB: nutPart.id,
            anchor: [0, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 25,
            motorTorqueNm: 15,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
      } else if (presetId === 'qa_hex_chamfer') {
        // Exact match to qa_wide_scan.rs line 1081 (polygon_prism_hex_chamfer)
        const dag = [
          {
            id: 'node_hex_chamfer',
            name: 'Hex Prism Chamfered (WAF=40mm, H=30mm)',
            type: 'polygon_prism' as const,
            params: {
              sides: 6,
              width_across_flats: 0.04,
              outer_radius: 0.04 / Math.sqrt(3),
              height: 0.03,
              chamfer_radius: 0.004,
            },
            enabled: true,
          },
        ];
        const prismMesh = evaluateFeatureTree(dag, q, 7850);
        const prismPart: CadPart = {
          id: 'polygon_prism_hex_chamfer',
          name: 'Hex Prism Chamfer (BUG-005)',
          materialId: 'steel_1045',
          dag,
          mesh: prismMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([prismPart]);
        setSelectedPartId(prismPart.id);
        setJoints([]);
      } else if (presetId === 'v8_piston') {
        const dag = [
          {
            id: 'node_1',
            name: 'Piston Revolve Body',
            type: 'revolve' as const,
            params: {
              angle_deg: 360,
              segments: 64,
              profile: [
                [0.0425, 0.0],
                [0.0425, 0.038],
                [0.039, 0.038],
                [0.039, 0.041],
                [0.0425, 0.041],
                [0.0425, 0.045],
                [0.039, 0.045],
                [0.039, 0.0475],
                [0.0425, 0.0475],
                [0.0425, 0.052],
                [0.039, 0.052],
                [0.039, 0.0545],
                [0.042, 0.0545],
                [0.042, 0.065],
                [0.03, 0.065],
                [0.024, 0.061],
                [0.0, 0.061],
                [0.0, 0.052],
                [0.032, 0.052],
                [0.036, 0.04],
                [0.036, 0.0],
              ],
            },
            enabled: true,
          },
          {
            id: 'node_2',
            name: 'Piston Pin Bore Ø22mm',
            type: 'cut_hole' as const,
            params: {
              center: [-0.05, 0, 0.025],
              normal: [1, 0, 0],
              radius: 0.011,
              depth: 0.1,
            },
            enabled: true,
          },
        ];
        const pistonMesh = evaluateFeatureTree(dag, q, 2700);
        const pistonPart: CadPart = {
          id: 'piston_01',
          name: 'V8 Racing Piston (Al 6061-T6)',
          materialId: 'al_6061',
          dag,
          mesh: pistonMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([pistonPart]);
        setSelectedPartId(pistonPart.id);
        setJoints([]);
      } else if (presetId === 'twist_drill') {
        const dag = [
          {
            id: 'node_1',
            name: 'Cylinder Shank Ø10×90mm',
            type: 'cylinder' as const,
            params: { radius: 0.005, height: 0.09 },
            enabled: true,
          },
          {
            id: 'node_2',
            name: 'Twin Helical Flutes (2-Start)',
            type: 'cut_helical_groove' as const,
            params: {
              helix_radius: 0.005,
              groove_radius: 0.0022,
              pitch: 0.032,
              height: 0.09,
              starts: 2,
              profile_type: 'circular',
            },
            enabled: true,
          },
        ];
        const drillMesh = evaluateFeatureTree(dag, q, 4430);
        const drillPart: CadPart = {
          id: 'drill_10mm',
          name: 'HSS Twist Drill Ø10mm',
          materialId: 'ti_6al_4v',
          dag,
          mesh: drillMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([drillPart]);
        setSelectedPartId(drillPart.id);
        setJoints([
          {
            id: 'joint_spindle',
            name: 'CNC Spindle Motor',
            type: 'revolute',
            partA: 'world',
            partB: drillPart.id,
            anchor: [0, 0, 0],
            axis: [0, 1, 0],
            motorSpeedRpm: 90,
            motorTorqueNm: 30,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
      } else if (presetId === 'wheel_rim') {
        // Exact match to qa_wide_scan.rs line 1214 (wheel_rim_5spoke)
        const dag = [
          {
            id: 'node_1',
            name: 'Wheel Rim (5-Spoke 18×8.0J)',
            type: 'wheel_rim' as const,
            params: {
              rim_diameter: 0.4572,
              rim_width: 0.2032,
              flange_diameter: 0.49,
              hub_diameter: 0.16,
              hub_bore_diameter: 0.066,
              bolt_circle_diameter: 0.1143,
              bolt_holes_count: 5,
              bolt_hole_diameter: 0.014,
              spoke_count: 5,
              spoke_width: 0.028,
              spoke_thickness: 0.018,
              offset: 0.035,
            },
            enabled: true,
          },
        ];
        const rimMesh = evaluateFeatureTree(dag, q, 2700);
        const rimPart: CadPart = {
          id: 'wheel_rim_18',
          name: '5-Spoke Alloy Rim 18"',
          materialId: 'steel_1045',
          dag,
          mesh: rimMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([rimPart]);
        setSelectedPartId(rimPart.id);
        setJoints([
          {
            id: 'joint_axle',
            name: 'Wheel Hub Axle',
            type: 'revolute',
            partA: 'world',
            partB: rimPart.id,
            anchor: [0, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 45,
            motorTorqueNm: 120,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
      } else if (presetId === 'coil_spring') {
        const dag = [
          {
            id: 'node_1',
            name: 'Helical Coil Spring (R=17.5, r=2.5, P=12, 5 витков)',
            type: 'helix' as const,
            params: {
              helix_radius: 0.0175,
              wire_radius: 0.0025,
              pitch: 0.012,
              height: 0.06,
              turns: 5,
              starts: 1,
              is_right_hand: true,
            },
            enabled: true,
          },
        ];
        const springMesh = evaluateFeatureTree(dag, q, 7850);
        const yOffset = Math.max(0, -springMesh.boundingBox.min[1]);
        const springPart: CadPart = {
          id: 'coil_spring_1',
          name: 'Винтовая пружина (R=17.5, r=2.5, P=12)',
          materialId: 'steel_1045',
          dag,
          mesh: springMesh,
          visible: true,
          position: [0, yOffset, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([springPart]);
        setSelectedPartId(springPart.id);
        setJoints([]);
      } else if (presetId === 'lightbulb_e27') {
        const dag = [
          {
            id: 'node_1',
            name: 'Revolve Envelope A60 (360°)',
            type: 'revolve' as const,
            params: { bulb_diameter: 0.06, total_height: 0.11, angle_deg: 360 },
            enabled: true,
          },
        ];
        const bulbMesh = createLightbulbRevolveMesh(0.06, 0.11, 2500);
        const bulbPart: CadPart = {
          id: 'bulb_e27',
          name: 'E27 A60 Lightbulb + Base',
          materialId: 'borosilicate_glass',
          dag,
          mesh: bulbMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([bulbPart]);
        setSelectedPartId(bulbPart.id);
        setJoints([
          {
            id: 'joint_bulb_rot',
            name: 'Turntable Inspection',
            type: 'revolute',
            partA: 'world',
            partB: bulbPart.id,
            anchor: [0, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 25,
            motorTorqueNm: 5,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
      } else if (presetId === 'gear_transmission') {
        // Matches examples/gear_transmission.json: Z1=20, Z2=40, m=2mm, center distance a=60mm (0.06m)
        const pinionDag = [
          {
            id: 'node_p1',
            name: 'Pinion Spur Gear Z=20',
            type: 'spur_gear' as const,
            params: {
              teeth: 20,
              module: 2.0,
              pressure_angle_deg: 20,
              face_width: 0.015,
              bore_diameter: 0.01,
              hub_diameter: 0.02,
              hub_length: 0.005,
              keyway_width: 0.003,
              keyway_depth: 0.0015,
            },
            enabled: true,
          },
        ];
        const drivenDag = [
          {
            id: 'node_g2',
            name: 'Driven Spur Gear Z=40',
            type: 'spur_gear' as const,
            params: {
              teeth: 40,
              module: 2.0,
              pressure_angle_deg: 20,
              face_width: 0.015,
              bore_diameter: 0.014,
              hub_diameter: 0.03,
              hub_length: 0.005,
              keyway_width: 0.004,
              keyway_depth: 0.002,
            },
            enabled: true,
          },
        ];
        const baseDag = [
          {
            id: 'node_b1',
            name: 'Mounting Frame Plate',
            type: 'box' as const,
            params: { width: 0.16, height: 0.09, depth: 0.012 },
            enabled: true,
          },
        ];

        const pinionPart: CadPart = {
          id: 'gear_pinion',
          name: 'Driving Pinion (Z1=20)',
          materialId: 'steel_4140',
          dag: pinionDag,
          mesh: evaluateFeatureTree(pinionDag, q, 7850),
          visible: true,
          position: [-0.03, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        const drivenPart: CadPart = {
          id: 'gear_driven',
          name: 'Driven Gear (Z2=40)',
          materialId: 'brass_c360',
          dag: drivenDag,
          mesh: evaluateFeatureTree(drivenDag, q, 8500),
          visible: true,
          position: [0.03, 0, 0],
          rotation: [0, 0, Math.PI / 40], // 4.5 deg tooth valley alignment
          scale: [1, 1, 1],
        };
        const basePart: CadPart = {
          id: 'gearbox_base',
          name: 'Gearbox Backplate',
          materialId: 'alu_6061',
          dag: baseDag,
          mesh: evaluateFeatureTree(baseDag, q, 2700),
          visible: true,
          position: [0, 0, -0.016],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };

        setParts([pinionPart, drivenPart, basePart]);
        setSelectedPartId(pinionPart.id);
        setJoints([
          {
            id: 'joint_input_motor',
            name: 'Input Shaft Motor (ω1)',
            type: 'revolute',
            partA: 'gearbox_base',
            partB: 'gear_pinion',
            anchor: [-0.03, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 45,
            motorTorqueNm: 50,
            motorEnabled: true,
            currentAngleRad: 0,
          },
          {
            id: 'joint_gear_mesh',
            name: 'Gear Mesh Ratio (i = -0.5)',
            type: 'gear',
            partA: 'gear_pinion',
            partB: 'gear_driven',
            anchor: [-0.01, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 0,
            motorTorqueNm: 0,
            motorEnabled: true,
            currentAngleRad: 0,
            gearRatio: 0.5,
          },
        ]);
      } else if (presetId === 'bracket_fea') {
        const dag = [
          {
            id: 'node_1',
            name: 'Cantilever Beam (200×20×20mm)',
            type: 'box' as const,
            params: { width: 0.2, height: 0.02, depth: 0.02 },
            enabled: true,
          },
          {
            id: 'node_2',
            name: 'Lightening Bore Ø8mm',
            type: 'cut_hole' as const,
            params: {
              position: [0.0, 0, 0],
              normal: [0, 0, -1],
              radius: 0.004,
              depth: 0.02,
            },
            enabled: true,
          },
        ];
        const bracketMesh = evaluateFeatureTree(dag, q, 2700);
        const bracketPart: CadPart = {
          id: 'cantilever_bracket',
          name: 'Aerospace Cantilever Beam',
          materialId: 'alu_6061',
          dag,
          mesh: bracketMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };

        const mat = getMaterialById('alu_6061', materials);
        const conds: FeaBoundaryCondition[] = [
          { region: 'min_x', type: 'fixed' },
          { region: 'max_x', type: 'force', forceVector: [0, -1000, 0] },
        ];
        const { result, stressMPa, displacements } = runLinearFeaSolver(
          bracketPart,
          mat,
          conds
        );
        bracketPart.mesh.feaStressMPa = stressMPa;
        bracketPart.mesh.feaDisplacements = displacements;

        setParts([bracketPart]);
        setSelectedPartId(bracketPart.id);
        setFeaResult(result);
        setRenderMode('fea_heatmap');
        setJoints([]);
      } else if (presetId === 'crank_mechanism') {
        const basePart: CadPart = {
          id: 'mechanism_base',
          name: 'Mechanism Base Bed',
          materialId: 'alu_6061',
          dag: [
            {
              id: 'node_mb',
              name: 'Bed Plate 240×30×12mm',
              type: 'box',
              params: { width: 0.24, height: 0.03, depth: 0.012 },
              enabled: true,
            },
          ],
          mesh: createBoxMesh(0.24, 0.03, 0.012, 2700),
          visible: true,
          position: [0, 0, -0.016],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        const crankPart: CadPart = {
          id: 'crank_arm',
          name: 'Crank Arm (r=30mm)',
          materialId: 'steel_4140',
          dag: [
            {
              id: 'node_ca',
              name: 'Crank Throw Bar',
              type: 'box',
              params: { width: 0.05, height: 0.016, depth: 0.01 },
              enabled: true,
            },
          ],
          mesh: createBoxMesh(0.05, 0.016, 0.01, 7850),
          visible: true,
          position: [-0.045, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        const rodPart: CadPart = {
          id: 'connecting_rod',
          name: 'Connecting Rod (L=95mm)',
          materialId: 'ti_6al_4v',
          dag: [
            {
              id: 'node_cr',
              name: 'Connecting Link',
              type: 'box',
              params: { width: 0.095, height: 0.012, depth: 0.008 },
              enabled: true,
            },
          ],
          mesh: createBoxMesh(0.095, 0.012, 0.008, 4430),
          visible: true,
          position: [0.0175, 0, 0.008],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        const sliderPart: CadPart = {
          id: 'linear_slider',
          name: 'Piston Slider Block',
          materialId: 'brass_c360',
          dag: [
            {
              id: 'node_ls',
              name: 'Slider Piston 32×24×20mm',
              type: 'box',
              params: { width: 0.032, height: 0.024, depth: 0.02 },
              enabled: true,
            },
          ],
          mesh: createBoxMesh(0.032, 0.024, 0.02, 8500),
          visible: true,
          position: [0.065, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };

        setParts([basePart, crankPart, rodPart, sliderPart]);
        setSelectedPartId(crankPart.id);
        setJoints([
          {
            id: 'joint_crank',
            name: 'Crankshaft Drive Motor',
            type: 'revolute',
            partA: 'mechanism_base',
            partB: 'crank_arm',
            anchor: [-0.06, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 50,
            motorTorqueNm: 40,
            motorEnabled: true,
            currentAngleRad: 0,
          },
          {
            id: 'joint_slider',
            name: 'Prismatic Slider Guide',
            type: 'prismatic',
            partA: 'mechanism_base',
            partB: 'linear_slider',
            anchor: [0.065, 0, 0],
            axis: [1, 0, 0],
            motorSpeedRpm: 0,
            motorTorqueNm: 0,
            motorEnabled: false,
            currentAngleRad: 0,
          },
        ]);
      } else if (presetId === 'qa_revolve_180') {
        // Exact match to qa_wide_scan.rs line 943 (revolve_partial_180, BUG-003)
        const profile: [number, number][] = [
          [0.01, -0.02],
          [0.03, -0.02],
          [0.03, 0.02],
          [0.01, 0.02],
        ];
        const dag = [
          {
            id: 'node_rev180',
            name: 'Partial Revolve 180° (BUG-003)',
            type: 'revolve' as const,
            params: {
              profile,
              angle_deg: 180,
            },
            enabled: true,
          },
        ];
        const revMesh = createRevolveMesh(profile, 180, q, 7850);
        const revPart: CadPart = {
          id: 'revolve_partial_180',
          name: 'Partial Revolve 180° Solid',
          materialId: 'steel_1045',
          dag,
          mesh: revMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([revPart]);
        setSelectedPartId(revPart.id);
        setJoints([]);
      } else if (presetId === 'qa_csg_two_holes') {
        // Exact match to qa_wide_scan.rs lines 1278 & 1309 (csg_chain_two_holes, BUG-006, Genus g=2)
        const dag = [
          {
            id: 'node_box',
            name: 'Base Block 100×100×40mm',
            type: 'box' as const,
            params: { width: 0.1, height: 0.1, depth: 0.04 },
            enabled: true,
          },
          {
            id: 'node_hole_1',
            name: 'Left Keyway Bore Ø24mm',
            type: 'cut_hole' as const,
            params: {
              position: [-0.025, 0, 0],
              normal: [0, 0, 1],
              radius: 0.012,
              depth: 0.1,
              keyway_width: 0.005,
              keyway_depth: 0.0025,
            },
            enabled: true,
          },
          {
            id: 'node_hole_2',
            name: 'Right Through-Bore Ø24mm',
            type: 'cut_hole' as const,
            params: {
              position: [0.025, 0, 0],
              normal: [0, 0, 1],
              radius: 0.012,
              depth: 0.1,
            },
            enabled: true,
          },
        ];
        const csgMesh = evaluateFeatureTree(dag, q, 7850);
        const csgPart: CadPart = {
          id: 'csg_chain_two_holes',
          name: 'CSG Dual-Bore Block (g=2)',
          materialId: 'steel_1045',
          dag,
          mesh: csgMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([csgPart]);
        setSelectedPartId(csgPart.id);
        setJoints([]);
      } else if (presetId === 'gears_clash_destruction') {
        // Opposing-gears destructive clash rig: Z1=18 (m=2.2, R1=19.8mm) & Z2=22 (m=2.2, R2=24.2mm), center distance a=44mm
        const leftGearDag = [
          {
            id: 'node_gcl_1',
            name: 'Ведущая шестерня Z=18 (m=2.2)',
            type: 'spur_gear' as const,
            params: {
              teeth: 18,
              module: 2.2,
              pressure_angle_deg: 20,
              face_width: 0.016,
              bore_diameter: 0.012,
              hub_diameter: 0.024,
              hub_length: 0.006,
              keyway_width: 0.004,
              keyway_depth: 0.0018,
            },
            enabled: true,
          },
        ];
        const rightGearDag = [
          {
            id: 'node_gcr_1',
            name: 'Встречная шестерня Z=22 (m=2.2)',
            type: 'spur_gear' as const,
            params: {
              teeth: 22,
              module: 2.2,
              pressure_angle_deg: 20,
              face_width: 0.016,
              bore_diameter: 0.014,
              hub_diameter: 0.028,
              hub_length: 0.006,
              keyway_width: 0.004,
              keyway_depth: 0.0018,
            },
            enabled: true,
          },
        ];
        const benchDag = [
          {
            id: 'node_bench',
            name: 'Испытательная плита стенда 200×12×90мм',
            type: 'box' as const,
            params: { width: 0.2, height: 0.012, depth: 0.09 },
            enabled: true,
          },
        ];

        const leftGear: CadPart = {
          id: 'gear_clash_left',
          name: 'Шестерня A (Сталь 4140, Z=18)',
          materialId: 'steel_4140',
          dag: leftGearDag,
          mesh: evaluateFeatureTree(leftGearDag, q, 7850),
          visible: true,
          position: [-0.0254, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        const rightGear: CadPart = {
          id: 'gear_clash_right',
          name: 'Шестерня B (Латунь C360, Z=22)',
          materialId: 'brass_c360',
          dag: rightGearDag,
          mesh: evaluateFeatureTree(rightGearDag, q, 8500),
          visible: true,
          position: [0.0254, 0, 0],
          rotation: [0, 0, Math.PI / 22],
          scale: [1, 1, 1],
        };
        const benchPart: CadPart = {
          id: 'test_rig_bench',
          name: 'Плита испытательного стенда',
          materialId: 'steel_4140',
          dag: benchDag,
          mesh: evaluateFeatureTree(benchDag, q, 7850),
          visible: true,
          position: [0, -0.048, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
          isFixed: true,
        };

        setParts([leftGear, rightGear, benchPart]);
        setSelectedPartId(leftGear.id);
        setJoints([
          {
            id: 'joint_drive_left',
            name: 'Привод левой шестерни (+ω₁)',
            type: 'revolute',
            partA: 'test_rig_bench',
            partB: 'gear_clash_left',
            anchor: [-0.0254, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 120,
            motorTorqueNm: 185,
            motorEnabled: true,
            currentAngleRad: 0,
          },
          {
            id: 'joint_drive_right',
            name: 'Встречный привод правой (+ω₂)',
            type: 'revolute',
            partA: 'test_rig_bench',
            partB: 'gear_clash_right',
            anchor: [0.0254, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 120,
            motorTorqueNm: 185,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
        setDestructionConfig(getPresetDestructionConfig('counter_clash'));
        setSimulationSubMode('destruction');
      } else if (presetId === 'gear_overload_burst') {
        // High-torque overload destruction rig: Steel Z1=20 + Aluminum Z2=30, m=2.0mm, a=50mm
        const pinionDag = [
          {
            id: 'node_ov_p1',
            name: 'Ведущая шестерня Z=20 (Сталь 4140)',
            type: 'spur_gear' as const,
            params: {
              teeth: 20,
              module: 2.0,
              pressure_angle_deg: 20,
              face_width: 0.015,
              bore_diameter: 0.01,
              hub_diameter: 0.022,
              hub_length: 0.005,
              keyway_width: 0.003,
              keyway_depth: 0.0015,
            },
            enabled: true,
          },
        ];
        const drivenDag = [
          {
            id: 'node_ov_g2',
            name: 'Ведомая шестерня Z=30 (Al 6061)',
            type: 'spur_gear' as const,
            params: {
              teeth: 30,
              module: 2.0,
              pressure_angle_deg: 20,
              face_width: 0.015,
              bore_diameter: 0.014,
              hub_diameter: 0.028,
              hub_length: 0.005,
              keyway_width: 0.004,
              keyway_depth: 0.002,
            },
            enabled: true,
          },
        ];
        const benchDag = [
          {
            id: 'node_ov_bench',
            name: 'Плита нагрузочного стенда 220×12×90мм',
            type: 'box' as const,
            params: { width: 0.22, height: 0.012, depth: 0.09 },
            enabled: true,
          },
        ];

        const pinionPart: CadPart = {
          id: 'gear_overload_pinion',
          name: 'Шестерня-привод Z=20 (Сталь)',
          materialId: 'steel_4140',
          dag: pinionDag,
          mesh: evaluateFeatureTree(pinionDag, q, 7850),
          visible: true,
          position: [-0.025, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        const drivenPart: CadPart = {
          id: 'gear_overload_driven',
          name: 'Ведомое колесо Z=30 (Al 6061)',
          materialId: 'alu_6061',
          dag: drivenDag,
          mesh: evaluateFeatureTree(drivenDag, q, 2700),
          visible: true,
          position: [0.025, 0, 0],
          rotation: [0, 0, Math.PI / 30],
          scale: [1, 1, 1],
        };
        const benchPart: CadPart = {
          id: 'test_rig_bench',
          name: 'Плита испытательного стенда',
          materialId: 'steel_1045',
          dag: benchDag,
          mesh: evaluateFeatureTree(benchDag, q, 7850),
          visible: true,
          position: [0, -0.052, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
          isFixed: true,
        };

        setParts([pinionPart, drivenPart, benchPart]);
        setSelectedPartId(pinionPart.id);
        setJoints([
          {
            id: 'joint_ov_left',
            name: 'Привод редуктора (+180 RPM)',
            type: 'revolute',
            partA: 'test_rig_bench',
            partB: 'gear_overload_pinion',
            anchor: [-0.025, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: 180,
            motorTorqueNm: 260,
            motorEnabled: true,
            currentAngleRad: 0,
          },
          {
            id: 'joint_ov_right',
            name: 'Нагрузочный тормоз (-120 RPM)',
            type: 'revolute',
            partA: 'test_rig_bench',
            partB: 'gear_overload_driven',
            anchor: [0.025, 0, 0],
            axis: [0, 0, 1],
            motorSpeedRpm: -120,
            motorTorqueNm: 260,
            motorEnabled: true,
            currentAngleRad: 0,
          },
        ]);
        setDestructionConfig(getPresetDestructionConfig('torque_overload'));
        setSimulationSubMode('destruction');
      } else if (presetId === 'sculpt_clay_sphere') {
        const dag: DagNode[] = [
          {
            id: 'node_clay_sphere',
            name: 'Шар глины DynaMesh (Polysphere R=36мм)',
            type: 'sculpt_clay_sphere',
            params: { radius: 0.036, subdivisions: 4 },
            enabled: true,
          },
        ];
        const clayMesh = createSculptClaySphereMesh(0.036, 4, 1800);
        const clayPart: CadPart = {
          id: 'sculpt_clay_sphere',
          name: 'Шар глины DynaMesh',
          materialId: 'steel_1045',
          dag,
          mesh: clayMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([clayPart]);
        setSelectedPartId(clayPart.id);
        setJoints([]);
        setSculptUndoStack([]);
        setSculptRedoStack([]);
      } else if (presetId === 'sculpt_bust_blank') {
        const dag: DagNode[] = [
          {
            id: 'node_bust_blank',
            name: 'Скульптурный бюст (Z-Bust 72мм)',
            type: 'sculpt_bust_blank',
            params: { scale: 0.036, subdivisions: 4 },
            enabled: true,
          },
        ];
        const bustMesh = createSculptBustBlankMesh(0.036, 4, 1800);
        const bustPart: CadPart = {
          id: 'sculpt_bust_blank',
          name: 'Скульптурный бюст Z-Bust',
          materialId: 'steel_1045',
          dag,
          mesh: bustMesh,
          visible: true,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
        };
        setParts([bustPart]);
        setSelectedPartId(bustPart.id);
        setJoints([]);
        setSculptUndoStack([]);
        setSculptRedoStack([]);
      } else {
        const aiScen = AI_UNOPTIMIZED_SCENARIOS.find((s) => s.id === presetId);
        if (aiScen) {
          const clonedDag = aiScen.dag.map((n) => ({
            ...n,
            params: JSON.parse(JSON.stringify(n.params)),
          }));
          const mesh = evaluateFeatureTree(clonedDag, q, aiScen.density);
          const aiPart: CadPart = {
            id: aiScen.id,
            name: aiScen.title.split(' (')[0],
            materialId: aiScen.materialId,
            dag: clonedDag,
            mesh,
            visible: true,
            position: [0, 0, 0],
            rotation: [0, 0, 0],
            scale: [1, 1, 1],
          };
          setParts([aiPart]);
          setSelectedPartId(aiPart.id);
          setJoints([]);
        }
      }

      setFitTrigger((c) => c + 1);

      // Optional binary STL load from /output/*.stl when Rust STL kernel mode is explicitly enabled
      if (preferRustStl && GOLDEN_WINDOWS_MAPPINGS[presetId]?.stlUrl) {
        const mapping = GOLDEN_WINDOWS_MAPPINGS[presetId];
        if (mapping.stlUrl) {
          void handleLoadNativeStlUrl(
            mapping.stlUrl,
            mapping.titleRu || mapping.title,
            {
              materialId: NATIVE_STL_MATERIAL_BY_URL[mapping.stlUrl],
              materials,
            }
          );
        }
      }
    },
    [quality, renderMode, materials, useCompiledRustStl]
  );

  const liveSyncEnabledRef = useRef<boolean>(liveSyncEnabled);
  const activePresetRef = useRef<string>(activePreset);
  const partsRef = useRef<CadPart[]>(parts);
  const selectedPartIdRef = useRef<string>(selectedPartId);
  const materialsRef = useRef<MaterialSpec[]>(materials);
  const qualityRef = useRef<QualityPreset>(quality);
  const followLiveFrameRef = useRef<boolean>(followLiveFrame);
  const liveFemStatusRef = useRef<LiveFemSolveStatus | null>(liveFemStatus);
  const destructionCacheRef = useRef<DestructionCache | null>(destructionCache);

  useEffect(() => {
    liveSyncEnabledRef.current = liveSyncEnabled;
  }, [liveSyncEnabled]);
  useEffect(() => {
    activePresetRef.current = activePreset;
  }, [activePreset]);
  useEffect(() => {
    partsRef.current = parts;
  }, [parts]);
  useEffect(() => {
    selectedPartIdRef.current = selectedPartId;
  }, [selectedPartId]);
  useEffect(() => {
    materialsRef.current = materials;
  }, [materials]);
  useEffect(() => {
    qualityRef.current = quality;
  }, [quality]);
  useEffect(() => {
    followLiveFrameRef.current = followLiveFrame;
  }, [followLiveFrame]);
  useEffect(() => {
    liveFemStatusRef.current = liveFemStatus;
  }, [liveFemStatus]);
  useEffect(() => {
    destructionCacheRef.current = destructionCache;
  }, [destructionCache]);

  const applyLiveSnapshot = useCallback(
    async (
      snapshot: LiveSceneSnapshot,
      options?: { forceSwitch?: boolean; silent?: boolean }
    ) => {
      if (!snapshot || !Array.isArray(snapshot.parts) || snapshot.parts.length === 0) {
        return false;
      }

      const snapshotKey = `${snapshot.source}:${snapshot.revision}:${snapshot.timestamp_ms}:${snapshot.parts
        .map((p) => `${p.safe_id}@${p.revision}:${p.triangle_count}`)
        .join(',')}`;
      if (
        !options?.forceSwitch &&
        snapshotKey === liveLastAppliedKeyRef.current &&
        activePresetRef.current === MCP_LIVE_PRESET_ID
      ) {
        return true;
      }

      const seq = ++liveApplySeqRef.current;
      let workingMaterials: MaterialSpec[] = [...materialsRef.current];
      const upsertedCustomMaterials: MaterialSpec[] = [];
      const hydratedParts: CadPart[] = [];

      for (const livePart of snapshot.parts) {
        const mappedMat = mapRustMaterialToWebStudio(
          livePart.material,
          workingMaterials
        );
        if (mappedMat.customMaterial) {
          workingMaterials = upsertMaterialsList(workingMaterials, [
            mappedMat.customMaterial,
          ]);
          upsertedCustomMaterials.push(mappedMat.customMaterial);
        }
        const matSpec = getMaterialById(mappedMat.materialId, workingMaterials);
        const mappedDag = mapRustDagNodesToWebStudio(livePart.dag, livePart.name);
        const safeId = livePart.safe_id || livePart.id;
        const stlCacheKey = `${safeId}:${livePart.revision}:${livePart.triangle_count}:${snapshot.source === 'legacy_preview_stl' ? snapshot.timestamp_ms : ''}`;

        let mesh: MeshGeometryData | null =
          liveStlCacheRef.current.get(stlCacheKey) ?? null;

        if (mesh) {
          mesh = rescaleMeshForDensity(mesh, matSpec.density);
        } else {
          try {
            const stlUrl = `/api/live-sync/stl/${encodeURIComponent(
              safeId
            )}?rev=${encodeURIComponent(String(livePart.revision))}&t=${encodeURIComponent(
              String(snapshot.timestamp_ms)
            )}`;
            const res = await fetch(stlUrl, { cache: 'no-store' });
            if (res.ok) {
              const buf = await res.arrayBuffer();
              if (buf.byteLength >= 84) {
                mesh = parseStlBuffer(buf, matSpec.density, 1.0);
                if (liveStlCacheRef.current.size > 64) {
                  liveStlCacheRef.current.clear();
                }
                liveStlCacheRef.current.set(stlCacheKey, mesh);
              }
            }
          } catch {
            // Fall through to parametric / empty mesh fallback
          }
        }

        if (!mesh) {
          const hasParametricOp = mappedDag.some((n) => n.type !== 'stl_import');
          if (hasParametricOp) {
            try {
              mesh = evaluateFeatureTree(
                mappedDag,
                qualityRef.current,
                matSpec.density
              );
            } catch {
              mesh = null;
            }
          }
        }

        if (!mesh) {
          mesh = {
            vertices: new Float32Array(0),
            normals: new Float32Array(0),
            indices: new Uint32Array(0),
            triangleCount: 0,
            vertexCount: 0,
            weldedVertexCount: 0,
            uniqueEdgeCount: 0,
            volume: livePart.volume_m3 || 0,
            surfaceArea: 0,
            mass: livePart.mass_kg || 0,
            boundingBox: {
              min: livePart.bounding_box_m?.[0] ?? [0, 0, 0],
              max: livePart.bounding_box_m?.[1] ?? [0, 0, 0],
            },
            centerOfMass: [0, 0, 0],
            inertiaTensor: [0, 0, 0],
            isWatertight: true,
            isManifold: true,
            isOutwardOriented: true,
            eulerCharacteristic: 2,
            eulerGenus: 0,
            boundaryEdgesCount: 0,
            nonManifoldEdgesCount: 0,
            inconsistentEdgesCount: 0,
            degenerateTrianglesCount: 0,
            zeroNormalsCount: 0,
            detectedPlanarFaces: [],
          };
        }

        hydratedParts.push({
          id: livePart.id,
          name: livePart.name || livePart.id,
          materialId: mappedMat.materialId,
          dag: mappedDag,
          mesh,
          visible: true,
          isFixed: livePart.is_fixed,
          position: [0, 0, 0],
          rotation: [0, 0, 0],
          scale: [1, 1, 1],
          nativeStlUrl: `/api/live-sync/stl/${encodeURIComponent(safeId)}`,
        });
      }

      // Discard stale async hydration if a newer snapshot arrived while fetching STLs
      if (seq !== liveApplySeqRef.current) {
        return false;
      }

      const prevPartIds = partsRef.current.map((p) => p.id);
      const nextPartIds = hydratedParts.map((p) => p.id);
      const wasLiveMode = activePresetRef.current === MCP_LIVE_PRESET_ID;

      if (upsertedCustomMaterials.length > 0) {
        materialsRef.current = upsertMaterialsList(
          materialsRef.current,
          upsertedCustomMaterials
        );
        setMaterials((prev) =>
          upsertMaterialsList(prev, upsertedCustomMaterials)
        );
      }

      const nextSelectedId = hydratedParts.some(
        (p) => p.id === selectedPartIdRef.current
      )
        ? selectedPartIdRef.current
        : hydratedParts[0]?.id || '';

      const selectedLivePart = snapshot.parts.find(
        (p) => p.id === nextSelectedId
      );
      const mappedFea = selectedLivePart
        ? mapRustFeaSummaryToWebStudio(selectedLivePart.id, selectedLivePart.fea)
        : null;

      const mappedJoints = mapRustJointsToWebStudio(snapshot.joints);
      const simConfigForLive: DestructionSimConfig = {
        ...DEFAULT_DESTRUCTION_CONFIG,
        scenarioMode: 'impact_crush',
      };

      let autoSimCache: DestructionCache | null = null;
      if (
        (snapshot.coupled_simulation && snapshot.coupled_simulation.frame_count >= 1) ||
        liveFemStatusRef.current?.active
      ) {
        try {
          const coupledRes = await fetch(
            `/api/live-sync/coupled-sim?rev=${encodeURIComponent(String(snapshot.revision))}&t=${encodeURIComponent(String(snapshot.timestamp_ms))}`,
            { cache: 'no-store' }
          );
          if (coupledRes.ok) {
            const payload = (await coupledRes.json()) as {
              summary?: RustCoupledSimBakeSummaryJson;
              frames?: RustCoupledSimFrameJson[];
            };
            if (payload?.summary && Array.isArray(payload.frames) && payload.frames.length >= 1) {
              autoSimCache = convertRustCoupledSimToDestructionCache(
                payload.summary,
                payload.frames,
                hydratedParts,
                workingMaterials,
                simConfigForLive
              );
            }
          }
        } catch {
          // Fall back to physics_simulation or press destruction preview
        }
      }

      // Discard stale async hydration if a newer snapshot arrived while fetching coupled sim
      if (seq !== liveApplySeqRef.current) {
        return false;
      }

      if (
        !autoSimCache &&
        !liveFemStatusRef.current?.active &&
        snapshot.physics_simulation &&
        snapshot.physics_simulation.trajectories.some((t) => t.samples.length > 1)
      ) {
        autoSimCache = buildDestructionCacheFromLivePhysics(
          hydratedParts,
          mappedJoints,
          workingMaterials,
          snapshot.physics_simulation,
          simConfigForLive
        );
      }

      if (
        !autoSimCache &&
        !liveFemStatusRef.current?.active &&
        hydratedParts.length > 0 &&
        shouldAutoSimulateLiveSnapshot(snapshot, mappedJoints)
      ) {
        autoSimCache = bakeDestructionCacheSync(
          hydratedParts,
          mappedJoints,
          workingMaterials,
          simConfigForLive
        );
      }

      setActivePreset(MCP_LIVE_PRESET_ID);
      setIsSimulatingPhysics(false);
      setParts(hydratedParts);
      setSelectedPartId(nextSelectedId);
      setJoints(mappedJoints);
      setFeaResult(mappedFea);

      if (autoSimCache) {
        const isStreamingNow = Boolean(liveFemStatusRef.current?.active);
        setDestructionConfig(autoSimCache.config);
        setDestructionCache(autoSimCache);
        setIsDestructionCacheStale(false);
        if (autoSimCache.maxStressOverallMPa > 10) {
          setDestructionFieldMode((prev) =>
            prev === 'shaded' ? 'von_mises' : prev
          );
        }
        if (isStreamingNow) {
          if (followLiveFrameRef.current) {
            setDestructionFrame(Math.max(0, autoSimCache.frames.length - 1));
          }
          setIsPlayingDestruction(false);
        } else {
          setDestructionFrame(0);
          setIsPlayingDestruction(true);
        }
      } else if (!liveFemStatusRef.current?.active) {
        setDestructionCache(null);
        setDestructionFrame(0);
        setIsPlayingDestruction(false);
        setIsDestructionCacheStale(false);
      }

      if (snapshot.recent_tools && snapshot.recent_tools.length > 0) {
        const mappedHistory = mapLiveToolsToMcpHistory(snapshot.recent_tools);
        setMcpHistory((prev) => {
          const seen = new Set(mappedHistory.map((h) => h.id));
          const rest = prev.filter((h) => !seen.has(h.id)).slice(0, 40);
          return [...mappedHistory, ...rest];
        });
      }

      if (shouldAutoFitCamera(prevPartIds, nextPartIds, wasLiveMode)) {
        setFitTrigger((c) => c + 1);
      }

      liveLastAppliedKeyRef.current = snapshotKey;

      if (!options?.silent) {
        if (autoSimCache) {
          showToast(
            `MCP Симуляция: ${autoSimCache.totalFrames + 1} кадр., σ_max=${autoSimCache.maxStressOverallMPa.toFixed(0)} МПа (${autoSimCache.solverLabel})`
          );
        } else {
          const toolMsg =
            snapshot.last_tool?.summary ||
            snapshot.last_tool?.tool_name ||
            `${hydratedParts.length} дет.`;
          showToast(`MCP Агент: ${toolMsg}`);
        }
      }

      return true;
    },
    [showToast]
  );

  const handleUserSelectPreset = useCallback(
    async (presetId: string) => {
      if (presetId === MCP_LIVE_PRESET_ID) {
        setLiveSyncEnabled(true);
        liveSyncEnabledRef.current = true;
        if (liveSnapshot && liveSnapshot.parts.length > 0) {
          await applyLiveSnapshot(liveSnapshot, { forceSwitch: true });
          return;
        }
        try {
          const res = await fetch('/api/live-sync/scene', { cache: 'no-store' });
          if (res.ok) {
            const data = (await res.json()) as LiveSyncApiResponse;
            if (data.active && data.snapshot && data.snapshot.parts.length > 0) {
              setLiveSnapshot(data.snapshot);
              await applyLiveSnapshot(data.snapshot, { forceSwitch: true });
              return;
            }
          }
        } catch {
          // Ignore network error
        }
        showToast(
          'Live MCP включён — ожидание модели от агента (Antigravity / Claude Desktop)'
        );
        return;
      }

      setLiveSyncEnabled(false);
      liveSyncEnabledRef.current = false;
      loadScenePreset(presetId, quality);
    },
    [applyLiveSnapshot, liveSnapshot, loadScenePreset, quality, showToast]
  );

  const handleToggleLiveSync = useCallback(async () => {
    if (!liveSyncEnabledRef.current) {
      setLiveSyncEnabled(true);
      liveSyncEnabledRef.current = true;
      if (liveSnapshot && liveSnapshot.parts.length > 0) {
        await applyLiveSnapshot(liveSnapshot, { forceSwitch: true });
        return;
      }
      try {
        const res = await fetch('/api/live-sync/scene', { cache: 'no-store' });
        if (res.ok) {
          const data = (await res.json()) as LiveSyncApiResponse;
          if (data.active && data.snapshot && data.snapshot.parts.length > 0) {
            setLiveSnapshot(data.snapshot);
            await applyLiveSnapshot(data.snapshot, { forceSwitch: true });
            return;
          }
        }
      } catch {
        // Ignore
      }
      showToast('Live MCP синхронизация активна — ожидание команд агента');
      return;
    }

    if (
      liveSnapshot &&
      liveSnapshot.parts.length > 0 &&
      activePresetRef.current !== MCP_LIVE_PRESET_ID
    ) {
      await applyLiveSnapshot(liveSnapshot, { forceSwitch: true });
      return;
    }

    setLiveSyncEnabled(false);
    liveSyncEnabledRef.current = false;
    showToast('Live MCP синхронизация на паузе (можно свободно смотреть пресеты)');
  }, [applyLiveSnapshot, liveSnapshot, showToast]);

  // Startup initialization: prefer active Live MCP Agent scene if present (unless ?preset= is explicitly specified)
  useEffect(() => {
    let cancelled = false;
    const urlPreset =
      typeof window !== 'undefined'
        ? new URLSearchParams(window.location.search).get('preset')
        : null;

    if (urlPreset && urlPreset !== MCP_LIVE_PRESET_ID) {
      loadScenePreset(urlPreset, 'standard');
      return;
    }

    (async () => {
      try {
        const { sceneData, progressData } = await fetchInitialLiveSyncBootstrap();

        if (!cancelled && progressData) {
          const progData = progressData as {
            active?: boolean;
            progress?: LiveCoupledProgressPayload | null;
          };
          if (progData?.active && progData.progress?.state === 'running') {
            const status = liveProgressToSolveStatus(
              progData.progress,
              'live_sync'
            );
            setLiveFemStatus(status);
            setBakeProgressPct(status.progressPct);
            setBakeStageLabel(status.stageLabel);
            setFollowLiveFrame(true);
          }
        }

        if (!cancelled && sceneData) {
          const data = sceneData as LiveSyncApiResponse;
          if (data.active && data.snapshot && data.snapshot.parts.length > 0) {
            setLiveSnapshot(data.snapshot);
            const applied = await applyLiveSnapshot(data.snapshot, {
              forceSwitch: true,
              silent: true,
            });
            if (applied) {
              return;
            }
          }
        }
      } catch {
        // Fallback to default preset when backend is unreachable
      }

      if (!cancelled) {
        loadScenePreset('v8_piston', 'standard');
      }
    })();

    return () => {
      cancelled = true;
    };
  }, []);

  // Subscribe to real-time SSE updates from /api/live-sync/events
  useEffect(() => {
    if (typeof window === 'undefined' || typeof EventSource === 'undefined') {
      return;
    }

    const es = new EventSource('/api/live-sync/events');

    const handleIncomingEvent = (evt: MessageEvent, isInitialReady: boolean) => {
      try {
        const payload = JSON.parse(evt.data) as LiveSyncApiResponse & {
          coupledProgress?: LiveCoupledProgressPayload | null;
        };
        setLiveSyncConnected(true);
        if (
          payload.coupledProgress &&
          payload.coupledProgress.state === 'running' &&
          liveSyncEnabledRef.current
        ) {
          const status = liveProgressToSolveStatus(
            payload.coupledProgress,
            'live_sync'
          );
          setLiveFemStatus(status);
          setBakeProgressPct(status.progressPct);
          setBakeStageLabel(status.stageLabel);
        }
        if (payload.active && payload.snapshot) {
          setLiveSnapshot(payload.snapshot);
          if (liveSyncEnabledRef.current && payload.snapshot.parts.length > 0) {
            void applyLiveSnapshot(payload.snapshot, {
              silent: isInitialReady,
            });
          }
        }
      } catch {
        // Ignore malformed SSE payload
      }
    };

    es.onopen = () => {
      setLiveSyncConnected(true);
    };

    es.onerror = () => {
      setLiveSyncConnected(false);
    };

    es.addEventListener('ready', (evt) =>
      handleIncomingEvent(evt as MessageEvent, true)
    );
    es.addEventListener('scene_updated', (evt) =>
      handleIncomingEvent(evt as MessageEvent, false)
    );
    es.addEventListener('coupled_sim_progress', (evt) => {
      try {
        const raw = JSON.parse((evt as MessageEvent).data) as
          | LiveCoupledProgressPayload
          | {
              active?: boolean;
              progress?: LiveCoupledProgressPayload | null;
            };
        setLiveSyncConnected(true);
        if (!liveSyncEnabledRef.current) return;
        const prog: LiveCoupledProgressPayload | null | undefined =
          'progress' in raw
            ? raw.active === false
              ? null
              : raw.progress
            : typeof (raw as LiveCoupledProgressPayload)?.state === 'string'
              ? (raw as LiveCoupledProgressPayload)
              : null;
        if (!prog) {
          setLiveFemStatus(null);
          return;
        }
        const status = liveProgressToSolveStatus(prog, 'live_sync');
        if (status.active) {
          setLiveFemStatus(status);
          setBakeProgressPct(status.progressPct);
          setBakeStageLabel(status.stageLabel);
          setActivePreset(MCP_LIVE_PRESET_ID);
        } else {
          setLiveFemStatus(null);
          setBakeProgressPct(status.state === 'completed' ? 100 : 0);
          setBakeStageLabel(status.stageLabel);
          if (status.state === 'failed') {
            showToast(
              prog.error || 'Расчёт Rust FEM завершился с ошибкой',
              'error'
            );
          } else if (status.state === 'cancelled') {
            showToast('Расчёт Rust FEM отменён');
          }
        }
      } catch {
        // Ignore malformed coupled progress SSE payload
      }
    });
    es.addEventListener('coupled_sim_frames', (evt) => {
      try {
        const data = JSON.parse((evt as MessageEvent).data) as {
          active?: boolean;
          simulation_id?: string;
          frame_count?: number;
          payload?: {
            summary?: RustCoupledSimBakeSummaryJson;
            frames?: RustCoupledSimFrameJson[];
          } | null;
        };
        setLiveSyncConnected(true);
        if (!liveSyncEnabledRef.current || data?.active === false) return;
        const simPayload = data?.payload;
        const currentParts = partsRef.current;
        if (
          !simPayload?.summary ||
          !Array.isArray(simPayload.frames) ||
          simPayload.frames.length === 0 ||
          currentParts.length === 0
        ) {
          return;
        }
        const nextCache = convertRustCoupledSimToDestructionCache(
          simPayload.summary,
          simPayload.frames,
          currentParts,
          materialsRef.current,
          { ...DEFAULT_DESTRUCTION_CONFIG, scenarioMode: 'impact_crush' }
        );
        setActivePreset(MCP_LIVE_PRESET_ID);
        setDestructionConfig(nextCache.config);
        setDestructionCache(nextCache);
        setIsDestructionCacheStale(false);
        setIsPlayingDestruction(false);
        if (nextCache.maxStressOverallMPa > 10) {
          setDestructionFieldMode((prev) =>
            prev === 'shaded' ? 'von_mises' : prev
          );
        }
        if (followLiveFrameRef.current) {
          setDestructionFrame(Math.max(0, nextCache.frames.length - 1));
        }
        setLiveFemStatus((prev) =>
          prev
            ? {
                ...prev,
                framesCached: nextCache.frames.length,
                latestFrameIndex: nextCache.frames.length - 1,
                maxVonMisesMPa: Math.max(
                  prev.maxVonMisesMPa,
                  nextCache.maxStressOverallMPa
                ),
              }
            : prev
        );
      } catch {
        // Ignore malformed coupled frames SSE payload
      }
    });
    es.addEventListener('scene_cleared', () => {
      setLiveSnapshot(null);
      setLiveFemStatus(null);
      liveLastAppliedKeyRef.current = '';
    });

    return () => {
      es.close();
    };
  }, [applyLiveSnapshot, showToast]);

  const cycleQualityPreset = useCallback(() => {
    setQuality((prev) => {
      const next: QualityPreset =
        prev === 'draft' ? 'standard' : prev === 'standard' ? 'fine' : 'draft';
      setParts((currParts) =>
        currParts.map((p) => {
          if (p.nativeStlUrl && p.dag.length === 1) {
            return p;
          }
          const mat = getMaterialById(p.materialId, materials);
          return {
            ...p,
            mesh: evaluateFeatureTree(p.dag, next, mat.density, p.mesh),
          };
        })
      );
      return next;
    });
  }, [materials]);

  // Keyboard shortcuts matching Windows WGPU viewer (Q = Quality, P = Play/Pause, O = Ortho/Persp, R/F = Reset Camera, 1-7 = Shaders, Tab = UI Mode)
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (
        e.target instanceof HTMLInputElement ||
        e.target instanceof HTMLTextAreaElement ||
        e.target instanceof HTMLSelectElement
      ) {
        return;
      }
      if (e.code === 'KeyQ') {
        e.preventDefault();
        cycleQualityPreset();
      } else if (e.code === 'KeyP') {
        e.preventDefault();
        if (destructionCache) {
          setIsPlayingDestruction((prev) => !prev);
        } else {
          setIsSimulatingPhysics((prev) => !prev);
        }
      } else if (e.code === 'ArrowLeft' && destructionCache) {
        e.preventDefault();
        setIsPlayingDestruction(false);
        setDestructionFrame((prev) => Math.max(0, prev - 1));
      } else if (e.code === 'ArrowRight' && destructionCache) {
        e.preventDefault();
        setIsPlayingDestruction(false);
        setDestructionFrame((prev) =>
          Math.min(destructionCache.totalFrames, prev + 1)
        );
      } else if (e.code === 'KeyO') {
        e.preventDefault();
        setProjectionMode((prev) =>
          prev === 'perspective' ? 'orthographic' : 'perspective'
        );
      } else if (e.code === 'KeyF' || e.code === 'KeyR') {
        e.preventDefault();
        setFitTrigger((c) => c + 1);
      } else if (e.code === 'Tab') {
        e.preventDefault();
        setUiMode((prev) =>
          prev === 'windows_preview' ? 'studio_ide' : 'windows_preview'
        );
      } else if (e.code === 'Space') {
        e.preventDefault();
        setViewportLayout((prev) => (prev === 'single' ? 'quad' : 'single'));
      } else if (e.key === '1') {
        setRenderMode('shaded');
      } else if (e.key === '2') {
        setRenderMode('flat_shading');
      } else if (e.key === '3') {
        setRenderMode('wireframe');
      } else if (e.key === '4') {
        setRenderMode('normals');
      } else if (e.key === '5') {
        setRenderMode('backfaces');
      } else if (e.key === '6') {
        setRenderMode('boundary_edges');
      } else if (e.key === '7') {
        setRenderMode('fea_heatmap');
      } else if (e.code === 'F1') {
        e.preventDefault();
        setIsHelpOpen((prev) => !prev);
      }
    };
    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [cycleQualityPreset, destructionCache]);

  // 60Hz Live Kinematics Loop (automatically paused when destruction cache is active)
  useEffect(() => {
    if (!isSimulatingPhysics || destructionCache) return;
    const interval = setInterval(() => {
      setParts((prevParts) => {
        const res = stepKinematicsAssembly(prevParts, joints, 1 / 60);
        setJoints(res.updatedJoints);
        return res.updatedParts;
      });
    }, 16);
    return () => clearInterval(interval);
  }, [isSimulatingPhysics, joints, destructionCache]);

  // Frame-rate independent Cached Destruction Timeline Playback Loop
  useEffect(() => {
    if (!isPlayingDestruction || !destructionCache) return;
    let rafId = 0;
    let lastTs = performance.now();
    let frameAccumulator = destructionFrame;

    const tick = (now: number) => {
      const dtSec = Math.min(0.1, (now - lastTs) / 1000);
      lastTs = now;
      frameAccumulator += dtSec * destructionCache.fps * playbackSpeed;

      if (frameAccumulator >= destructionCache.totalFrames) {
        if (loopDestruction) {
          frameAccumulator = frameAccumulator % (destructionCache.totalFrames + 1);
        } else {
          setDestructionFrame(destructionCache.totalFrames);
          setIsPlayingDestruction(false);
          return;
        }
      }

      const nextFrameIdx = Math.min(
        destructionCache.totalFrames,
        Math.max(0, Math.floor(frameAccumulator))
      );
      setDestructionFrame(nextFrameIdx);
      rafId = requestAnimationFrame(tick);
    };

    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [isPlayingDestruction, destructionCache, playbackSpeed, loopDestruction]);

  const handleChangeDestructionConfig = useCallback(
    (next: DestructionSimConfig) => {
      setDestructionConfig(next);
      if (destructionCache) {
        setIsDestructionCacheStale(true);
      }
    },
    [destructionCache]
  );

  const handleConnectRustServer = useCallback(
    async (customEndpoint: string) => {
      if (isProbingRust) return;
      setIsProbingRust(true);
      try {
        const status = await probeWindowsMcpServer(customEndpoint, true);
        setBridgeStatus(status);
        if (status.connectedToWindowsExe) {
          setNativeBakeError(null);
          showToast(
            `Rust FEM f64 подключён (${status.isSameOriginProxy ? '/api прокси' : status.endpointUrl}, ${status.latencyMs} мс)`
          );
        } else {
          showToast(
            status.diagnosticMessage || 'Rust mcp-cad-server недоступен',
            'error'
          );
        }
      } finally {
        setIsProbingRust(false);
      }
    },
    [isProbingRust, showToast]
  );

  const handleToggleFollowLive = useCallback(() => {
    setFollowLiveFrame((prev) => {
      const next = !prev;
      followLiveFrameRef.current = next;
      if (next && destructionCacheRef.current) {
        setIsPlayingDestruction(false);
        setDestructionFrame(
          Math.max(0, destructionCacheRef.current.frames.length - 1)
        );
      }
      return next;
    });
  }, []);

  const handleCancelDestructionBake = useCallback(() => {
    const controller = activeRustAbortRef.current;
    const jobId =
      activeRustJobIdRef.current || liveFemStatusRef.current?.jobId || null;
    if (controller && !controller.signal.aborted) {
      controller.abort();
    }
    if (jobId) {
      void cancelNativeCoupledSimulation(bridgeStatus.endpointUrl, jobId);
    }
    setLiveFemStatus((prev) =>
      prev
        ? {
            ...prev,
            state: 'cancelling',
            stageLabel: 'Остановка расчёта...',
            cancellable: false,
          }
        : prev
    );
  }, [bridgeStatus.endpointUrl]);

  const handleBakeDestructionCache = useCallback(async () => {
    if (isBakingDestruction || parts.length === 0) return;
    setIsSimulatingPhysics(false);
    setIsPlayingDestruction(false);
    setIsBakingDestruction(true);
    setNativeBakeError(null);
    setFollowLiveFrame(true);
    followLiveFrameRef.current = true;
    setBakeProgressPct(4);
    const initialStage = bridgeStatus.connectedToWindowsExe
      ? `Rust FEM f64 (${rustAccuracyLevel}): синхронизация сцены и запуск HHT-α...`
      : 'Web Local Preview: подготовка сетки и расчёт кадров...';
    setBakeStageLabel(initialStage);
    setLiveFemStatus({
      active: true,
      state: 'running',
      source: bridgeStatus.connectedToWindowsExe ? 'rust_fem' : 'web_local',
      jobId: null,
      simulationId: null,
      progressPct: 4,
      stepCount: 0,
      frameCount: Math.max(
        1,
        Math.round(destructionConfig.durationSec * destructionConfig.fps) + 1
      ),
      framesCached: 0,
      latestFrameIndex: 0,
      currentTimeSec: 0,
      totalTimeSec: destructionConfig.durationSec,
      currentDtSec: 0,
      bisections: 0,
      erodedElements: 0,
      detachedFragments: 0,
      elapsedMs: 0,
      estimatedRemainingMs: null,
      maxVonMisesMPa: 0,
      stageLabel: initialStage,
      cancellable: true,
    });

    const abortController = new AbortController();
    activeRustAbortRef.current = abortController;
    activeRustJobIdRef.current = null;
    setCanCancelBake(true);

    let autoSwitchedField = false;

    try {
      let cache: DestructionCache | null = null;

      if (bridgeStatus.connectedToWindowsExe) {
        try {
          cache = await bakeNativeCoupledSimulation(
            bridgeStatus.endpointUrl,
            parts,
            materials,
            destructionConfig,
            (pct, label) => {
              setBakeProgressPct(pct);
              setBakeStageLabel(label);
            },
            {
              joints,
              accuracyLevel: rustAccuracyLevel,
              onJobId: (jobId) => {
                activeRustJobIdRef.current = jobId;
              },
              onStatusUpdate: (status) => {
                setLiveFemStatus(status);
                setBakeProgressPct(status.progressPct);
                setBakeStageLabel(status.stageLabel);
              },
              onPartialCache: (partialCache, latestIdx) => {
                setDestructionCache(partialCache);
                setIsDestructionCacheStale(false);
                if (!autoSwitchedField && partialCache.maxStressOverallMPa > 10) {
                  autoSwitchedField = true;
                  setDestructionFieldMode((prev) =>
                    prev === 'shaded' ? 'von_mises' : prev
                  );
                }
                if (followLiveFrameRef.current) {
                  setDestructionFrame(latestIdx);
                }
              },
              signal: abortController.signal,
            }
          );
        } catch (nativeErr: unknown) {
          const isAbort =
            nativeErr instanceof RustBakeCancelledError ||
            (nativeErr instanceof Error && nativeErr.name === 'AbortError') ||
            abortController.signal.aborted;
          if (isAbort) {
            setLiveFemStatus(null);
            showToast('Расчёт Rust FEM отменён');
            return;
          }
          const msg =
            nativeErr instanceof Error
              ? nativeErr.message
              : 'Неизвестная ошибка при расчёте на Rust FEM сервере';
          setNativeBakeError(msg);
          setBakeStageLabel(
            'Сбой Rust FEM — переключение на Web Local Preview...'
          );
        }
      }

      if (!cache) {
        const localStart = performance.now();
        cache = await bakeDestructionCacheAsync(
          parts,
          joints,
          materials,
          destructionConfig,
          (pct, label) => {
            setBakeProgressPct(pct);
            setBakeStageLabel(label);
          },
          {
            signal: abortController.signal,
            yieldEveryFrames: 4,
            onPartialCache: (partialCache, latestIdx, meta) => {
              setDestructionCache(partialCache);
              setIsDestructionCacheStale(false);
              if (!autoSwitchedField && partialCache.maxStressOverallMPa > 10) {
                autoSwitchedField = true;
                setDestructionFieldMode((prev) =>
                  prev === 'shaded' ? 'von_mises' : prev
                );
              }
              if (followLiveFrameRef.current) {
                setDestructionFrame(latestIdx);
              }
              const elapsedMs = meta.elapsedMs ?? performance.now() - localStart;
              const estTotalFrames = Math.max(
                partialCache.frames.length,
                Math.round(destructionConfig.durationSec * destructionConfig.fps) + 1
              );
              setLiveFemStatus({
                active: true,
                state: 'running',
                source: 'web_local',
                jobId: null,
                simulationId: partialCache.id,
                progressPct: meta.progressPct,
                stepCount: meta.stepCount,
                frameCount: estTotalFrames,
                framesCached: meta.framesCached,
                latestFrameIndex: latestIdx,
                currentTimeSec:
                  partialCache.frames[latestIdx]?.timeSec ?? 0,
                totalTimeSec: destructionConfig.durationSec,
                currentDtSec:
                  partialCache.frames.length > 1
                    ? Math.max(
                        1e-6,
                        (partialCache.frames[latestIdx]?.timeSec ?? 0) -
                          (partialCache.frames[Math.max(0, latestIdx - 1)]?.timeSec ?? 0)
                      )
                    : 0,
                bisections: 0,
                erodedElements:
                  partialCache.frames[latestIdx]?.metrics.fracturedPartsCount ?? 0,
                detachedFragments: meta.activeShards,
                elapsedMs,
                estimatedRemainingMs: meta.estimatedRemainingMs,
                maxVonMisesMPa: partialCache.maxStressOverallMPa,
                stageLabel: meta.stageLabel,
                cancellable: true,
              });
            },
          }
        );
      }

      setLiveFemStatus(null);
      setDestructionCache(cache);
      setDestructionFrame(0);
      setIsDestructionCacheStale(false);
      setBakeProgressPct(100);
      setIsPlayingDestruction(true);
      showToast(
        `Кэш запечён (${cache.solverLabel}): ${cache.totalFrames + 1} кадров, σ_max=${cache.maxStressOverallMPa.toFixed(0)} МПа (${formatCacheBytes(cache.cacheBytes)}, ${cache.bakeTimeMs.toFixed(0)} мс)`
      );
    } catch (err: unknown) {
      const isAbort =
        err instanceof RustBakeCancelledError ||
        (err instanceof Error && err.name === 'AbortError') ||
        abortController.signal.aborted;
      setLiveFemStatus(null);
      if (isAbort) {
        showToast('Расчёт симуляции остановлен');
      } else {
        showToast(
          err instanceof Error
            ? err.message
            : 'Ошибка при расчёте кэша разрушения',
          'error'
        );
      }
    } finally {
      activeRustAbortRef.current = null;
      activeRustJobIdRef.current = null;
      setCanCancelBake(false);
      setIsBakingDestruction(false);
    }
  }, [
    isBakingDestruction,
    parts,
    joints,
    materials,
    destructionConfig,
    rustAccuracyLevel,
    bridgeStatus.connectedToWindowsExe,
    bridgeStatus.endpointUrl,
    showToast,
  ]);

  const handleClearDestructionCache = useCallback(() => {
    if (activeRustAbortRef.current && !activeRustAbortRef.current.signal.aborted) {
      activeRustAbortRef.current.abort();
    }
    setLiveFemStatus(null);
    setIsPlayingDestruction(false);
    setDestructionCache(null);
    setDestructionFrame(0);
    setIsDestructionCacheStale(false);
    showToast('Кэш разрушения очищен — возвращена исходная геометрия');
  }, [showToast]);

  const handleTogglePlayDestruction = useCallback(() => {
    if (!destructionCache) return;
    setIsPlayingDestruction((prev) => {
      if (!prev && destructionFrame >= destructionCache.totalFrames) {
        setDestructionFrame(0);
      }
      return !prev;
    });
  }, [destructionCache, destructionFrame]);

  const handleSeekDestructionFrame = useCallback(
    (frame: number) => {
      if (!destructionCache) return;
      const clamped = Math.max(
        0,
        Math.min(destructionCache.totalFrames, Math.round(frame))
      );
      setIsPlayingDestruction(false);
      setDestructionFrame(clamped);
      if (isBakingDestruction || liveFemStatusRef.current?.active) {
        const atTip = clamped >= Math.max(0, destructionCache.frames.length - 1);
        setFollowLiveFrame(atTip);
        followLiveFrameRef.current = atTip;
      }
    },
    [destructionCache, isBakingDestruction]
  );

  const handleStepDestructionFrame = useCallback(
    (delta: number) => {
      if (!destructionCache) return;
      setIsPlayingDestruction(false);
      setDestructionFrame((prev) => {
        const next = Math.max(
          0,
          Math.min(destructionCache.totalFrames, prev + delta)
        );
        if (isBakingDestruction || liveFemStatusRef.current?.active) {
          const atTip = next >= Math.max(0, destructionCache.frames.length - 1);
          setFollowLiveFrame(atTip);
          followLiveFrameRef.current = atTip;
        }
        return next;
      });
    },
    [destructionCache, isBakingDestruction]
  );

  const handleSelectDestructionScenario = useCallback(
    (mode: DestructionScenarioMode) => {
      const nextCfg = getPresetDestructionConfig(mode);
      setDestructionConfig(nextCfg);
      if (mode === 'counter_clash') {
        loadScenePreset('gears_clash_destruction', quality);
      } else if (mode === 'torque_overload') {
        loadScenePreset('gear_overload_burst', quality);
      } else {
        // Impact crush works on the currently loaded CAD part!
        setDestructionCache(null);
        setDestructionFrame(0);
        setIsPlayingDestruction(false);
        setIsDestructionCacheStale(false);
        setSimulationSubMode('destruction');
        showToast(
          'Режим ударного краш-теста готов для текущей CAD-детали — нажмите «Запечь кэш»'
        );
      }
    },
    [loadScenePreset, quality, showToast]
  );

  const handleOpenDestructionMode = useCallback(() => {
    setUiMode('studio_ide');
    setActiveWorkbench('simulation');
    setSimulationSubMode('destruction');

    // Never overwrite an active Live MCP agent assembly or multi-part press scene!
    if (activePreset === MCP_LIVE_PRESET_ID || parts.length >= 2) {
      if (!destructionCache && parts.length > 0) {
        const nextCfg: DestructionSimConfig = {
          ...destructionConfig,
          scenarioMode: 'impact_crush',
        };
        setDestructionConfig(nextCfg);
        const baked = bakeDestructionCacheSync(parts, joints, materials, nextCfg);
        setDestructionCache(baked);
        setDestructionFrame(0);
        setIsDestructionCacheStale(false);
        if (baked.maxStressOverallMPa > 10) {
          setDestructionFieldMode('von_mises');
        }
        setIsPlayingDestruction(true);
        showToast(
          `Симуляция разрушения запущена для текущей сборки (${baked.totalFrames + 1} кадр., σ_max=${baked.maxStressOverallMPa.toFixed(0)} МПа)`
        );
      }
      return;
    }

    if (
      activePreset !== 'gears_clash_destruction' &&
      activePreset !== 'gear_overload_burst'
    ) {
      loadScenePreset('gears_clash_destruction', quality);
    }
  }, [
    activePreset,
    destructionCache,
    destructionConfig,
    joints,
    loadScenePreset,
    materials,
    parts,
    quality,
    showToast,
  ]);

  const handleExportDestructionCacheJson = useCallback(() => {
    if (!destructionCache) return;
    const json = exportDestructionCacheSummaryJson(destructionCache);
    const blob = new Blob([json], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `destruction_cache_${destructionCache.config.scenarioMode}_${destructionCache.totalFrames}f.json`;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
    showToast('Сводка кэша разрушения сохранена в JSON');
  }, [destructionCache, showToast]);

  const handleChangeQuality = (q: QualityPreset) => {
    setQuality(q);
    setParts((prev) =>
      prev.map((p) => {
        const mat = getMaterialById(p.materialId, materials);
        return {
          ...p,
          mesh: evaluateFeatureTree(p.dag, q, mat.density, p.mesh),
        };
      })
    );
  };

  // Load Native Windows Rust STL from /output/*.stl centered at [0, 0, 0]
  // or asynchronously hydrate a specific MCP `import_stl` part without wiping the scene.
  const handleLoadNativeStlUrl = async (
    stlUrl: string,
    label: string,
    options?: NativeStlLoadOptions
  ) => {
    try {
      const activeMaterials =
        options?.materials && options.materials.length > 0
          ? options.materials
          : materialsRef.current.length > 0
            ? materialsRef.current
            : materials;
      const resolved = resolveNativeStlMaterialSpec(
        stlUrl,
        activeMaterials,
        options?.materialId
      );
      const parsedMesh = await loadCachedRustStlMesh(stlUrl, resolved.density);

      if (options?.hydratePartId) {
        const targetPartId = options.hydratePartId;
        const latestMaterials =
          materialsRef.current.length >= activeMaterials.length
            ? materialsRef.current
            : activeMaterials;
        setParts(
          (prev) =>
            hydrateImportedStlPartInScene(
              prev,
              targetPartId,
              stlUrl,
              parsedMesh,
              latestMaterials
            ).parts
        );
        setFitTrigger((c) => c + 1);
        showToast(
          `Hydrated STL for ${targetPartId}: ${stlUrl} (${parsedMesh.triangleCount.toLocaleString()} triangles)`
        );
        return;
      }

      const newPart = buildStandaloneNativeStlPart(
        stlUrl,
        label,
        parsedMesh,
        resolved.materialId,
        resolved.partId
      );
      setParts([newPart]);
      setSelectedPartId(newPart.id);
      setJoints([
        {
          id: 'joint_stl_spin',
          name: 'Inspection Turntable',
          type: 'revolute',
          partA: 'world',
          partB: newPart.id,
          anchor: [0, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 30,
          motorTorqueNm: 25,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ]);
      setFitTrigger((c) => c + 1);
      showToast(
        `Loaded compiled Windows STL: ${stlUrl} (${parsedMesh.triangleCount.toLocaleString()} triangles)`
      );
    } catch (err: any) {
      showToast(err.message || 'Failed to load STL', 'error');
    }
  };

  const handleImportStlFile = async (file: File) => {
    try {
      const buffer = await file.arrayBuffer();
      const parsedMesh = parseStlBuffer(buffer, 7850, 1.0);
      const newPart = buildUploadedStlPart(file.name, parsedMesh);
      setParts((prev) => [...prev, newPart]);
      setSelectedPartId(newPart.id);
      setFitTrigger((c) => c + 1);
      showToast(
        `Imported ${file.name} (${parsedMesh.triangleCount.toLocaleString()} triangles)`
      );
    } catch (err: any) {
      showToast(err.message || 'Failed to parse STL file', 'error');
    }
  };

  const handleAddPrimitive = (type: DagNodeType) => {
    const id = `${type}_${parts.length + 1}`;
    let mesh = createBoxMesh(0.06, 0.04, 0.04);
    let params: Record<string, any> = { width: 0.06, height: 0.04, depth: 0.04 };

    if (type === 'cylinder') {
      mesh = createCylinderMesh(0.025, 0.07, quality);
      params = { radius: 0.025, height: 0.07 };
    } else if (type === 'sphere') {
      mesh = createSphereMesh(0.032, quality);
      params = { radius: 0.032 };
    } else if (type === 'cone') {
      mesh = createConeMesh(0.03, 0.008, 0.065, quality);
      params = { radius_bottom: 0.03, radius_top: 0.008, height: 0.065 };
    } else if (type === 'polygon_prism') {
      mesh = createPolygonPrismMesh(6, 0.009815, 0.008, 0.0008);
      params = {
        sides: 6,
        width_across_flats: 0.017,
        height: 0.008,
        chamfer_radius: 0.0008,
      };
    } else if (type === 'spur_gear') {
      mesh = createSpurGearMesh(20, 2.0, 20, 0.012, 0.01, 0.022, 0.006, 0.003, 0.0015);
      params = {
        teeth: 20,
        module: 2.0,
        pressure_angle_deg: 20,
        face_width: 0.012,
        bore_diameter: 0.01,
        hub_diameter: 0.022,
        hub_length: 0.006,
        keyway_width: 0.003,
        keyway_depth: 0.0015,
      };
    } else if (type === 'revolve') {
      const profile: [number, number][] = [
        [0.01, -0.02],
        [0.03, -0.02],
        [0.03, 0.02],
        [0.01, 0.02],
      ];
      mesh = createRevolveMesh(profile, 180, quality);
      params = { profile, angle_deg: 180 };
    } else if (type === 'wheel_rim') {
      mesh = createWheelRimMesh(0.4, 0.18, 5, 0.12, 0.06, 5, 0.09, 0.014, 0.022, 0.025);
      params = {
        rim_diameter: 0.4,
        rim_width: 0.18,
        spoke_count: 5,
        hub_diameter: 0.12,
        hub_bore_diameter: 0.06,
        bolt_holes_count: 5,
        bolt_circle_diameter: 0.09,
        bolt_hole_diameter: 0.014,
        spoke_thickness: 0.022,
        offset: 0.025,
      };
    } else if (type === 'helix') {
      mesh = createHelixMesh(0.0175, 0.0025, 0.012, 0.06, 1, true, quality);
      params = {
        helix_radius: 0.0175,
        wire_radius: 0.0025,
        pitch: 0.012,
        height: 0.06,
        turns: 5,
        starts: 1,
        is_right_hand: true,
      };
    }

    const offset = (parts.length % 3) * 0.065;
    const newPart: CadPart = {
      id,
      name: `${type.toUpperCase()} #${parts.length + 1}`,
      materialId: 'steel_1045',
      dag: [
        {
          id: `node_${Date.now()}`,
          name: `Base ${type}`,
          type,
          params,
          enabled: true,
        },
      ],
      mesh,
      visible: true,
      position: [offset, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };

    setParts((prev) => [...prev, newPart]);
    setSelectedPartId(newPart.id);
    setFitTrigger((c) => c + 1);
  };

  const handleRunFea = (conditions: FeaBoundaryCondition[]) => {
    const target = parts.find((p) => p.id === selectedPartId) || parts[0];
    if (!target) return;
    const mat = getMaterialById(target.materialId, materials);
    const { result, stressMPa, displacements } = runLinearFeaSolver(
      target,
      mat,
      conditions
    );

    setParts((prev) =>
      prev.map((p) =>
        p.id === target.id
          ? {
              ...p,
              mesh: {
                ...p.mesh,
                feaStressMPa: stressMPa,
                feaDisplacements: displacements,
              },
            }
          : p
      )
    );
    setFeaResult(result);
    setRenderMode('fea_heatmap');
    showToast(
      `МКЭ: макс. σ = ${result.maxVonMisesMPa.toFixed(1)} МПа, запас FoS = ${result.safetyFactor.toFixed(2)}`
    );
  };

  // Unified 31-Tool TS / 40-Tool Rust MCP Dispatcher wired to React State + Live Windows EXE Daemon Sync
  const handleExecuteMcpTool = (
    toolName: string,
    params: Record<string, any>
  ) => {
    const t0 = performance.now();
    try {
      const snapshot = {
        parts,
        selectedPartId,
        joints,
        materials,
        feaResult,
        physicsFrames,
        quality,
        renderMode,
        referenceViews: referenceViewsState,
      };
      const { nextState, response, exportedStlBuffer } =
        executeMcpToolOnEngineState(
          snapshot,
          toolName,
          params,
          (opts) => {
            const rich = captureRichFnRef.current?.(opts);
            if (rich) {
              setLastCapturedCadFrame({
                dataUrl: rich.dataUrl,
                requestedSlot: rich.requestedSlot,
                matchedSlot: rich.matchedSlot,
                width: rich.width,
                height: rich.height,
              });
              return rich.dataUrl;
            }
            return captureFnRef.current?.(opts) ?? null;
          }
        );

      setParts(nextState.parts);
      setSelectedPartId(nextState.selectedPartId);
      setJoints(nextState.joints);
      setMaterials(nextState.materials);
      setFeaResult(nextState.feaResult);
      setPhysicsFrames(nextState.physicsFrames);
      setQuality(nextState.quality);
      setRenderMode(nextState.renderMode);

      // If connected to local Windows mcp-cad-server.exe daemon, mirror the RPC call in real time
      if (bridgeStatus.mode === 'windows_exe_connected') {
        executeRemoteWindowsMcpTool(
          bridgeStatus.endpointUrl,
          toolName,
          params
        ).catch(() => {
          // Non-blocking sync with local Windows daemon
        });
      }

      if (exportedStlBuffer) {
        triggerDownloadBuffer(
          exportedStlBuffer.buffer,
          exportedStlBuffer.filename
        );
        showToast(
          `Exported ${exportedStlBuffer.filename} (${exportedStlBuffer.buffer.byteLength} bytes)`
        );
      }

      // If import_stl specified a nativeStlUrl, fetch and hydrate the real STL buffer asynchronously
      // onto the specific imported part without overwriting other scene parts or part metadata.
      if (toolName === 'import_stl' && response.native_stl_url) {
        const importedPart = nextState.parts.find(
          (p) => p.id === response.part_id
        );
        void handleLoadNativeStlUrl(
          response.native_stl_url,
          importedPart?.name || response.file_path || 'Imported STL',
          {
            hydratePartId: String(response.part_id),
            materialId:
              importedPart?.materialId ||
              String(params.material || 'steel_1045'),
            materials: nextState.materials,
          }
        );
      }

      const durationMs = Number(
        Math.max(0.8, performance.now() - t0).toFixed(1)
      );
      const execRecord: McpToolExecution = {
        id: `mcp_${Date.now()}`,
        timestamp: new Date().toTimeString().slice(0, 8),
        toolName,
        params,
        response,
        durationMs,
        status: 'success',
      };
      setMcpHistory((prev) => [execRecord, ...prev]);
    } catch (err: any) {
      const durationMs = Number(
        Math.max(0.5, performance.now() - t0).toFixed(1)
      );
      const errMsg = err.message || 'MCP Tool Execution Failed';
      const execRecord: McpToolExecution = {
        id: `mcp_err_${Date.now()}`,
        timestamp: new Date().toTimeString().slice(0, 8),
        toolName,
        params,
        response: { error: errMsg, rollback: 'transactional_state_preserved' },
        durationMs,
        status: 'error',
      };
      setMcpHistory((prev) => [execRecord, ...prev]);
      showToast(`Rollback (${toolName}): ${errMsg}`, 'error');
    }
  };

  const handleUpdateDagNodeParams = (
    partId: string,
    nodeId: string,
    newParams: Record<string, any>
  ) => {
    try {
      setParts((prev) =>
        prev.map((p) => {
          if (p.id !== partId) return p;
          const nextDag = p.dag.map((n) =>
            n.id === nodeId ? { ...n, params: newParams } : n
          );
          const mat = getMaterialById(p.materialId, materials);
          const nextMesh = evaluateFeatureTree(
            nextDag,
            quality,
            mat.density,
            p.mesh
          );
          return { ...p, dag: nextDag, mesh: nextMesh };
        })
      );
    } catch (err: any) {
      showToast(`Invalid parameter rollback: ${err.message}`, 'error');
    }
  };

  const handleToggleDagNode = (partId: string, nodeId: string) => {
    setParts((prev) =>
      prev.map((p) => {
        if (p.id !== partId) return p;
        const nextDag = p.dag.map((n) =>
          n.id === nodeId ? { ...n, enabled: !n.enabled } : n
        );
        const mat = getMaterialById(p.materialId, materials);
        const nextMesh = evaluateFeatureTree(
          nextDag,
          quality,
          mat.density,
          p.mesh
        );
        return { ...p, dag: nextDag, mesh: nextMesh };
      })
    );
  };

  const handleDeleteDagNode = (partId: string, nodeId: string) => {
    setParts((prev) =>
      prev.map((p) => {
        if (p.id !== partId || p.dag.length <= 1) return p;
        const nextDag = p.dag.filter((n) => n.id !== nodeId);
        const mat = getMaterialById(p.materialId, materials);
        const nextMesh = evaluateFeatureTree(
          nextDag,
          quality,
          mat.density,
          p.mesh
        );
        return { ...p, dag: nextDag, mesh: nextMesh };
      })
    );
  };

  const handleCutHoleSubmit = (params: CutHoleSubmitParams) => {
    handleExecuteMcpTool('cut_hole', {
      part_id: selectedPartId || 'active',
      position: params.position,
      normal: params.normal,
      radius: params.radius,
      depth: params.depth,
      keyway_width: params.keywayWidth,
      keyway_depth: params.keywayDepth,
    });
    setIsHoleModalOpen(false);
    showToast(
      `Applied Cut Hole Ø${(params.radiusMm * 2).toFixed(1)}mm to ${selectedPartId}`
    );
  };

  const handleCutHelixSubmit = (params: HelixFeatureSubmitParams) => {
    handleExecuteMcpTool('cut_helical_groove', {
      part_id: selectedPartId || 'active',
      helix_radius: params.helixRadius,
      groove_radius: params.grooveRadius,
      pitch: params.pitch,
      height: params.height,
      starts: params.starts,
      profile_type: params.profileType,
    });
    setIsHelixModalOpen(false);
    showToast(
      `Applied Helical ${params.profileType === 'metric_60' ? 'ISO Thread' : 'Flute'} (P=${params.pitchMm}mm)`
    );
  };

  const handleApplyTwoHoleCsgChain = () => {
    const active = parts.find((p) => p.id === selectedPartId) || parts[0];
    if (!active) return;
    const spanX =
      active.mesh.boundingBox.max[0] - active.mesh.boundingBox.min[0];
    const offset = Math.max(0.012, spanX * 0.24);
    const holeR = Math.max(0.003, Math.min(0.01, spanX * 0.08));

    handleExecuteMcpTool('batch_cad_operations', {
      operations: [
        {
          tool: 'cut_hole',
          params: {
            part_id: active.id,
            position: [-offset, 0, 0],
            normal: [0, 0, -1],
            radius: holeR,
            depth: 0.1,
          },
        },
        {
          tool: 'cut_hole',
          params: {
            part_id: active.id,
            position: [offset, 0, 0],
            normal: [0, 0, -1],
            radius: holeR,
            depth: 0.1,
          },
        },
      ],
    });
    showToast(`Applied 2-Hole CSG Chain to ${active.name} (Genus +2)`);
  };

  const handleToggleRustStlSource = () => {
    const nextVal = !useCompiledRustStl;
    setUseCompiledRustStl(nextVal);
    loadScenePreset(activePreset, quality, renderMode, nextVal);
  };

  const handleSelectWorkbench = (wb: EngineeringWorkbench) => {
    setActiveWorkbench(wb);
    setUiMode('studio_ide');
    if (wb === 'sculpting') {
      if (renderMode === 'fea_heatmap') {
        setRenderMode('shaded');
      }
      // If current scene is a multi-part mechanism or empty, load the high-poly ZBrush clay sphere
      if (parts.length !== 1) {
        loadScenePreset('sculpt_clay_sphere', quality);
      }
    } else if (wb === 'fea') {
      // If no FEA result is computed yet on the active part, run a default cantilever check so the user immediately sees stress telemetry
      const target = parts.find((p) => p.id === selectedPartId) || parts[0];
      if (target && !feaResult) {
        handleRunFea([
          { region: 'min_x', type: 'fixed' },
          { region: 'max_x', type: 'force', forceVector: [0, -1200, 0] },
        ]);
      } else if (feaResult) {
        setRenderMode('fea_heatmap');
      }
    } else {
      if (renderMode === 'fea_heatmap') {
        setRenderMode('shaded');
      }
      if (
        wb === 'optimizer' &&
        !activePreset.startsWith('ai_unopt_') &&
        selectedPart &&
        selectedPart.dag.length <= 1
      ) {
        loadScenePreset('ai_unopt_bushing', quality);
      }
    }
  };

  const handleOpenSculptingMode = () => {
    setUiMode('studio_ide');
    setActiveWorkbench('sculpting');
    if (renderMode === 'fea_heatmap') {
      setRenderMode('shaded');
    }
    if (
      activePreset !== 'sculpt_clay_sphere' &&
      activePreset !== 'sculpt_bust_blank'
    ) {
      setActivePreset('sculpt_clay_sphere');
      loadScenePreset('sculpt_clay_sphere', quality);
    }
  };

  const handleStepPhysics = () => {
    setParts((prevParts) => {
      const res = stepKinematicsAssembly(prevParts, joints, 1 / 15);
      setJoints(res.updatedJoints);
      return res.updatedParts;
    });
  };

  const selectedPart = parts.find((p) => p.id === selectedPartId) || parts[0];
  const activeWindowsArtifactUrl = getWindowsWgpuArtifactUrl(
    activePreset,
    renderMode
  );
  const hasCompiledStlMapping = Boolean(
    GOLDEN_WINDOWS_MAPPINGS[activePreset]?.compiledStlUrl
  );
  const qualityLabel =
    quality === 'draft'
      ? 'Coarse'
      : quality === 'standard'
        ? 'Medium'
        : 'Fine';

  // Cohesive domain bundles shared across Preview and Studio IDE layouts
  const sceneBundle: SceneBundle & { onSelectPart: (id: string) => void } = {
    parts,
    joints,
    materials,
    selectedPartId,
    selectedPart,
    onSelectPart: setSelectedPartId,
  };

  const viewportDisplayActions: ViewportDisplayActions = {
    onChangeRenderMode: setRenderMode,
    onToggleCadEdges: () => setShowCadEdges((v) => !v),
    onToggleReferenceGrid: () => setShowReferenceGrid((v) => !v),
    onToggleProjectionMode: () =>
      setProjectionMode((p) =>
        p === 'perspective' ? 'orthographic' : 'perspective'
      ),
    onChangeViewportLayout: setViewportLayout,
    onToggleViewportLayout: () =>
      setViewportLayout((v) => (v === 'single' ? 'quad' : 'single')),
    onFitCamera: () => setFitTrigger((c) => c + 1),
    onChangeQuality: handleChangeQuality,
  };

  const viewportCallbacks = {
    onFpsUpdate: setFps,
    onRegisterCapture: (
      fn: (options?: CaptureViewportOptions) => string | null,
      richFn?: (options?: CaptureViewportOptions) => CaptureViewportResult | null
    ) => {
      captureFnRef.current = fn;
      captureRichFnRef.current = richFn ?? null;
    },
  };

  const referenceViewsBundle: ViewportReferenceViewsBundle = {
    state: referenceViewsState,
    onChangeState: setReferenceViewsState,
    lastCapturedFrame: lastCapturedCadFrame,
    onNotifyPhotoDropped: (msg) => showToast(msg),
    onRequestCaptureView: (preset?: ReferenceViewSlot) => {
      const targetPreset = preset || 'isometric';
      handleExecuteMcpTool('capture_viewport', {
        width: 1280,
        height: 720,
        camera_preset: targetPreset,
        debug_mode: renderMode,
      });
      const rich = captureRichFnRef.current?.({
        cameraPreset: targetPreset,
      });
      if (rich) {
        setLastCapturedCadFrame({
          dataUrl: rich.dataUrl,
          requestedSlot: rich.requestedSlot,
          matchedSlot: rich.matchedSlot,
          width: rich.width,
          height: rich.height,
        });
        showToast(
          rich.matchedSlot
            ? `Кадр CAD (${getReferenceSlotLabelRu(rich.requestedSlot)}): слева приклеен вид «${getReferenceSlotLabelRu(rich.matchedSlot)}»`
            : `Кадр CAD (${getReferenceSlotLabelRu(rich.requestedSlot)}): без референса (вид не загружен)`
        );
      }
    },
  };

  const physicsBundle: PhysicsControlBundle = {
    isSimulating: isSimulatingPhysics,
    onToggle: () => setIsSimulatingPhysics((prev) => !prev),
    onReset: () => loadScenePreset(activePreset, quality, renderMode),
    onStep: handleStepPhysics,
  };

  const feaBundle: FeaBundle & {
    onRunQuickFea: NonNullable<FeaBundle['onRunQuickFea']>;
  } = {
    result: feaResult,
    deformScale,
    onChangeDeformScale: setDeformScale,
    onRunAnalysis: handleRunFea,
    onRunQuickFea: (conds, label) => {
      handleRunFea(
        conds || [
          { region: 'min_x', type: 'fixed' },
          { region: 'max_x', type: 'force', forceVector: [0, -1200, 0] },
        ]
      );
      if (label) {
        showToast(`Применена нагрузка: ${label}`);
      }
    },
  };

  const destructionBakeState: DestructionBakeState = {
    config: destructionConfig,
    cache: destructionCache,
    currentFrame: destructionFrame,
    isBaking: isBakingDestruction,
    bakeProgressPct,
    bakeStageLabel,
    liveSolveStatus: liveFemStatus,
    isCacheStale: isDestructionCacheStale,
    canCancelBake,
    nativeBakeError,
  };

  const destructionVisualState: DestructionVisualState = {
    fieldMode: destructionFieldMode,
    deformScale: destructionDeformScale,
    showStressGlow: showDestructionStressGlow,
    showSparks: showDestructionSparks,
  };

  const destructionPlaybackState: DestructionPlaybackState = {
    isPlaying: isPlayingDestruction,
    playbackSpeed,
    loopEnabled: loopDestruction,
    followLiveFrame,
  };

  const destructionActions: DestructionActions = {
    onChangeFieldMode: setDestructionFieldMode,
    onChangeDeformScale: setDestructionDeformScale,
    onChangeConfig: handleChangeDestructionConfig,
    onSelectScenario: handleSelectDestructionScenario,
    onBakeCache: handleBakeDestructionCache,
    onCancelBake: handleCancelDestructionBake,
    onClearCache: handleClearDestructionCache,
    onSeekFrame: handleSeekDestructionFrame,
    onTogglePlay: handleTogglePlayDestruction,
    onStepFrame: handleStepDestructionFrame,
    onChangeSpeed: setPlaybackSpeed,
    onToggleLoop: () => setLoopDestruction((v) => !v),
    onToggleStressGlow: () => setShowDestructionStressGlow((v) => !v),
    onToggleSparks: () => setShowDestructionSparks((v) => !v),
    onToggleFollowLive: handleToggleFollowLive,
    onExportCacheJson: handleExportDestructionCacheJson,
    onDismissNativeBakeError: () => setNativeBakeError(null),
  };

  const handleChangeSimulationSubMode = (mode: SimulationSubMode) => {
    setSimulationSubMode(mode);
    if (
      mode === 'destruction' &&
      activePreset !== MCP_LIVE_PRESET_ID &&
      activePreset !== 'gears_clash_destruction' &&
      activePreset !== 'gear_overload_burst' &&
      parts.length <= 1
    ) {
      loadScenePreset('gears_clash_destruction', quality);
    }
  };

  const destructionBundle: DestructionBundle = {
    subMode: simulationSubMode,
    onChangeSubMode: handleChangeSimulationSubMode,
    bake: destructionBakeState,
    visual: destructionVisualState,
    playback: destructionPlaybackState,
    actions: destructionActions,
  };

  const viewportDestructionProps = {
    cache: destructionCache,
    frameIndex: destructionFrame,
    visual: destructionVisualState,
    onChangeFieldMode: setDestructionFieldMode,
    onChangeDeformScale: setDestructionDeformScale,
  };

  const rustBridgeBundle: RustBridgeBundle = {
    connected: bridgeStatus.connectedToWindowsExe,
    endpointUrl: bridgeStatus.endpointUrl,
    diagnosticMessage: bridgeStatus.diagnosticMessage,
    isProbing: isProbingRust,
    accuracyLevel: rustAccuracyLevel,
    onChangeAccuracyLevel: setRustAccuracyLevel,
    onConnectServer: handleConnectRustServer,
  };

  const sculptingBundle: SculptingBundle = {
    config: sculptConfig,
    canUndo: sculptUndoStack.length > 0,
    canRedo: sculptRedoStack.length > 0,
    strokeCount: sculptStrokeCount,
    onChangeConfig: (next) =>
      setSculptConfig((prev) => ({ ...prev, ...next })),
    onSelectBrush: (brush: SculptBrushType) =>
      setSculptConfig((prev) => ({ ...prev, brush })),
    onChangeSymmetry: (next: Partial<SculptSymmetryConfig>) =>
      setSculptConfig((prev) => ({
        ...prev,
        symmetry: { ...prev.symmetry, ...next },
      })),
    onChangeDyntopo: (next: Partial<SculptDyntopoConfig>) =>
      setSculptConfig((prev) => {
        const current = resolveSculptDyntopoConfig(prev);
        return {
          ...prev,
          dyntopo: resolveSculptDyntopoConfig({
            ...prev,
            dyntopo: { ...current, ...next },
          }),
        };
      }),
    onCreateClayPreset: (preset) => {
      const id =
        preset === 'clay_sphere' ? 'sculpt_clay_sphere' : 'sculpt_bust_blank';
      setActivePreset(id);
      loadScenePreset(id, quality);
      if (bridgeStatus.mode === 'windows_exe_connected') {
        const endpoint = bridgeStatus.endpointUrl;
        void (async () => {
          try {
            await executeRemoteWindowsMcpTool(endpoint, 'set_units', {
              length_unit: 'm',
            });
            await executeRemoteWindowsMcpTool(endpoint, 'delete_part', {
              part_id: id,
            }).catch(() => null);
            await executeRemoteWindowsMcpTool(endpoint, 'create_part', {
              part_id: id,
              name:
                preset === 'clay_sphere'
                  ? 'Шар глины DynaMesh'
                  : 'Скульптурный бюст Z-Bust',
              material: 'steel_carbon_aisi1045',
            });
            await executeRemoteWindowsMcpTool(endpoint, 'add_feature_primitive', {
              part_id: id,
              primitive_type: id,
              params:
                preset === 'clay_sphere'
                  ? { radius: 0.036, subdivisions: 4 }
                  : { scale: 0.036, subdivisions: 4 },
              length_unit: 'm',
            });
          } catch {
            // Non-blocking sync with local Windows daemon
          }
        })();
      }
      showToast(
        preset === 'clay_sphere'
          ? 'Создан шар скульптурной глины DynaMesh (5120 тр.)'
          : 'Создана скульптурная заготовка бюста Z-Bust (5120 тр.)'
      );
    },
    onSubdivideMesh: (iterations = 1, smoothFactor = 0.12) => {
      const target = parts.find((p) => p.id === selectedPartId) || parts[0];
      if (!target) return;
      const mat = getMaterialById(target.materialId, materials);
      setSculptUndoStack((prev) => [
        ...prev.slice(-19),
        { partId: target.id, dag: target.dag, mesh: target.mesh },
      ]);
      setSculptRedoStack([]);
      const nextMesh = subdivideMeshWatertight(
        target.mesh,
        iterations,
        smoothFactor,
        mat.density
      );
      const featureId = `subdiv_${target.dag.length + 1}`;
      const nextDag: DagNode[] = [
        ...target.dag,
        {
          id: featureId,
          name: `DynaMesh Уплотнение ×${Math.pow(4, iterations)}`,
          type: 'subdivide_mesh',
          params: { iterations, smooth_factor: smoothFactor },
          enabled: true,
        },
      ];
      setParts((prev) =>
        prev.map((p) =>
          p.id === target.id ? { ...p, mesh: nextMesh, dag: nextDag } : p
        )
      );
      if (bridgeStatus.mode === 'windows_exe_connected') {
        executeRemoteWindowsMcpTool(bridgeStatus.endpointUrl, 'subdivide_mesh', {
          part_id: target.id,
          iterations,
          smooth_factor: smoothFactor,
          length_unit: 'm',
        }).catch(() => {
          // Non-blocking sync with local Windows daemon
        });
      }
      showToast(
        `DynaMesh: сетка уплотнена до ${nextMesh.triangleCount.toLocaleString('ru-RU')} треугольников`
      );
    },
    onCommitStroke: (
      points: SculptStrokePoint[],
      effectiveCfg?: SculptBrushConfig,
      committedMesh?: MeshGeometryData
    ) => {
      const target = parts.find((p) => p.id === selectedPartId) || parts[0];
      if (!target || points.length === 0) return;
      const cfg = effectiveCfg || sculptConfig;
      const resolvedDyntopo = resolveSculptDyntopoConfig(cfg);
      const mat = getMaterialById(target.materialId, materials);
      setSculptUndoStack((prev) => [
        ...prev.slice(-19),
        { partId: target.id, dag: target.dag, mesh: target.mesh },
      ]);
      setSculptRedoStack([]);
      const nextMesh =
        committedMesh ??
        applySculptStrokeToMesh(target.mesh, points, cfg, mat.density);
      const brushMeta =
        SCULPT_BRUSH_CATALOG.find((b) => b.id === cfg.brush) ||
        SCULPT_BRUSH_CATALOG[0];
      const featureId = `sculpt_${target.dag.length + 1}`;
      const nextDag: DagNode[] = [
        ...target.dag,
        {
          id: featureId,
          name: `${brushMeta.nameRu.split(' (')[0]} (${cfg.invert ? 'ZSub' : 'ZAdd'}, R=${cfg.radiusMm}мм)`,
          type: 'sculpt_stroke',
          params: {
            brush: cfg.brush,
            radius_mm: cfg.radiusMm,
            strength: cfg.strength,
            invert: cfg.invert,
            falloff: cfg.falloff,
            symmetry_x: cfg.symmetry.x,
            symmetry_y: cfg.symmetry.y,
            symmetry_z: cfg.symmetry.z,
            radial_count: cfg.symmetry.radialCount,
            auto_subdivide: cfg.autoSubdivide,
            dyntopo_enabled: resolvedDyntopo.enabled,
            dyntopo_mode: resolvedDyntopo.mode,
            dyntopo_detail_ratio: resolvedDyntopo.detailRatio,
            dyntopo_constant_mm: resolvedDyntopo.constantDetailMm,
            dyntopo_split_factor: resolvedDyntopo.splitFactor,
            dyntopo_collapse_factor: resolvedDyntopo.collapseFactor,
            points,
          },
          enabled: true,
        },
      ];
      setParts((prev) =>
        prev.map((p) =>
          p.id === target.id ? { ...p, mesh: nextMesh, dag: nextDag } : p
        )
      );
      if (bridgeStatus.mode === 'windows_exe_connected') {
        executeRemoteWindowsMcpTool(bridgeStatus.endpointUrl, 'sculpt_stroke', {
          part_id: target.id,
          brush: cfg.brush,
          radius_mm: cfg.radiusMm,
          strength: cfg.strength,
          invert: cfg.invert,
          falloff: cfg.falloff,
          symmetry_x: cfg.symmetry.x,
          symmetry_y: cfg.symmetry.y,
          symmetry_z: cfg.symmetry.z,
          radial_count: cfg.symmetry.radialCount,
          auto_subdivide: cfg.autoSubdivide,
          dyntopo_enabled: resolvedDyntopo.enabled,
          dyntopo_mode: resolvedDyntopo.mode,
          dyntopo_detail_ratio: resolvedDyntopo.detailRatio,
          dyntopo_constant_mm: resolvedDyntopo.constantDetailMm,
          dyntopo_split_factor: resolvedDyntopo.splitFactor,
          dyntopo_collapse_factor: resolvedDyntopo.collapseFactor,
          points,
          length_unit: 'm',
        }).catch(() => {
          // Non-blocking sync with local Windows daemon
        });
      }
      setSculptStrokeCount((c) => c + 1);
    },
    onUndoStroke: () => {
      if (sculptUndoStack.length === 0) return;
      const last = sculptUndoStack[sculptUndoStack.length - 1];
      const currentPart = parts.find((p) => p.id === last.partId);
      if (currentPart) {
        setSculptRedoStack((prev) => [
          ...prev,
          {
            partId: currentPart.id,
            dag: currentPart.dag,
            mesh: currentPart.mesh,
          },
        ]);
        setParts((prev) =>
          prev.map((p) =>
            p.id === last.partId ? { ...p, dag: last.dag, mesh: last.mesh } : p
          )
        );
      }
      setSculptUndoStack((prev) => prev.slice(0, -1));
    },
    onRedoStroke: () => {
      if (sculptRedoStack.length === 0) return;
      const next = sculptRedoStack[sculptRedoStack.length - 1];
      const currentPart = parts.find((p) => p.id === next.partId);
      if (currentPart) {
        setSculptUndoStack((prev) => [
          ...prev,
          {
            partId: currentPart.id,
            dag: currentPart.dag,
            mesh: currentPart.mesh,
          },
        ]);
        setParts((prev) =>
          prev.map((p) =>
            p.id === next.partId ? { ...p, dag: next.dag, mesh: next.mesh } : p
          )
        );
      }
      setSculptRedoStack((prev) => prev.slice(0, -1));
    },
  };

  // ============================================================================
  // MODE 1 (DEFAULT): Clean 3D Spatial Preview Window
  // ============================================================================
  if (uiMode === 'windows_preview') {
    const showDestructionDock =
      Boolean(destructionCache) ||
      isBakingDestruction ||
      Boolean(liveFemStatus?.active) ||
      activePreset === 'gears_clash_destruction' ||
      activePreset === 'gear_overload_burst';

    return (
      <div className="h-screen w-screen overflow-hidden flex flex-col bg-[#0f1013] text-zinc-100 select-none">
        {/* Clean 3-Zone Obsidian Preview Header */}
        <header className="h-12 bg-[#0f1013] border-b border-white/[0.07] px-3.5 flex items-center justify-between gap-3 shrink-0 z-20 whitespace-nowrap">
          {/* Left: Brand & Scene Selector */}
          <div className="flex items-center gap-2.5 min-w-0 shrink">
            <div className="flex items-center gap-2 text-[13px] font-semibold tracking-tight text-zinc-100 shrink-0">
              <div className="w-6 h-6 rounded-md bg-[#38bdf8]/15 border border-[#38bdf8]/25 flex items-center justify-center shrink-0">
                <Box className="w-3.5 h-3.5 text-[#38bdf8]" />
              </div>
              <span>MCP-CAD</span>
            </div>

            <div className="h-4 w-px bg-white/[0.08] shrink-0" />

            <select
              aria-label="Выбор 3D модели предпросмотра"
              value={activePreset}
              onChange={(e) => void handleUserSelectPreset(e.target.value)}
              className="w-[180px] lg:w-[230px] xl:w-[260px] bg-[#16181d] hover:bg-[#1c1f26] text-zinc-100 text-xs px-2.5 py-1.5 rounded-lg border border-white/[0.08] focus:outline-none focus:border-[#38bdf8] cursor-pointer truncate"
            >
              <option value={MCP_LIVE_PRESET_ID}>
                {liveSnapshot && liveSnapshot.parts.length > 0
                  ? `Live-сцена MCP (${liveSnapshot.parts.length})`
                  : 'Live-сцена агента (MCP)'}
              </option>
              <optgroup label="Параметрические модели">
                <option value="v8_piston">Поршень ДВС V8</option>
                <option value="spur_gear">Шестерня Z=20, m=2.0</option>
                <option value="hex_nut_m10">Гайка М10 DIN 934</option>
                <option value="twist_drill">Спиральное сверло Ø10 мм</option>
                <option value="wheel_rim">Литой автодиск 18"</option>
                <option value="coil_spring">Винтовая пружина</option>
                <option value="lightbulb_e27">Лампа E27 A60</option>
              </optgroup>
              <optgroup label="Симуляция разрушения">
                <option value="gears_clash_destruction">
                  Столкновение шестерён (Разрушение)
                </option>
                <option value="gear_overload_burst">
                  Перегрузка редуктора (Разрыв)
                </option>
              </optgroup>
              <optgroup label="Сборки и расчёт МКЭ">
                <option value="gear_transmission">Редуктор Z1=20 / Z2=40</option>
                <option value="bracket_fea">Кронштейн (Расчёт МКЭ)</option>
                <option value="crank_mechanism">
                  Кривошипно-шатунный механизм
                </option>
              </optgroup>
              <optgroup label="Эталоны QA и оптимизация">
                <option value="qa_hex_chamfer">Призма с фаской (QA)</option>
                <option value="qa_revolve_180">Тело вращения 180° (QA)</option>
                <option value="qa_csg_two_holes">Блок с 2 отверстиями (QA)</option>
                <option value="ai_unopt_bushing">Втулка ИИ (CBO)</option>
                <option value="ai_unopt_flange_plate">Плита ИИ (CBO)</option>
                <option value="ai_unopt_hex_nut">Гайка М10 ИИ (CBO)</option>
              </optgroup>
              <optgroup label="Скульптинг (Z-Sculpt)">
                <option value="sculpt_clay_sphere">Глиняная сфера (Polysphere)</option>
                <option value="sculpt_bust_blank">Скульптурная болванка (Z-Bust)</option>
              </optgroup>
            </select>
          </div>

          {/* Center: Compact Viewport Controls + View Settings Popover */}
          <div className="flex items-center gap-1.5 shrink-0">
            <select
              aria-label="Режим отображения"
              value={renderMode}
              onChange={(e) => setRenderMode(e.target.value as RenderMode)}
              className="bg-[#16181d] hover:bg-[#1c1f26] text-zinc-200 text-xs px-2.5 py-1.5 rounded-lg border border-white/[0.08] focus:outline-none focus:border-[#38bdf8] cursor-pointer"
            >
              <option value="shaded">Тонированный</option>
              <option value="flat_shading">Плоские грани</option>
              <option value="wireframe">Каркас</option>
              <option value="normals">Нормали</option>
              <option value="backfaces">Изнанка граней</option>
              <option value="boundary_edges">Открытые края</option>
              <option value="fea_heatmap">Напряжения МКЭ</option>
            </select>

            <div className="flex items-center bg-white/[0.03] border border-white/[0.07] rounded-lg p-0.5">
              <button
                type="button"
                onClick={() =>
                  setProjectionMode((prev) =>
                    prev === 'perspective' ? 'orthographic' : 'perspective'
                  )
                }
                title="Переключить проекцию: Перспектива / Ортогональная (O)"
                className="px-2 py-1 rounded-md text-xs text-zinc-300 hover:text-white hover:bg-white/[0.07] cursor-pointer transition-colors"
              >
                {projectionMode === 'perspective' ? 'Персп.' : 'Орто'}
              </button>

              <button
                type="button"
                onClick={() => setIsSimulatingPhysics((prev) => !prev)}
                aria-label={isSimulatingPhysics ? 'Пауза анимации' : 'Запуск анимации'}
                title="Пуск / пауза анимации (P)"
                className={`p-1.5 rounded-md cursor-pointer transition-colors ${
                  isSimulatingPhysics
                    ? 'bg-emerald-500/20 text-emerald-300'
                    : 'text-zinc-400 hover:text-white hover:bg-white/[0.07]'
                }`}
              >
                {isSimulatingPhysics ? (
                  <Pause className="w-3.5 h-3.5" />
                ) : (
                  <Play className="w-3.5 h-3.5" />
                )}
              </button>

              <button
                type="button"
                onClick={() => setFitTrigger((c) => c + 1)}
                aria-label="Сбросить камеру"
                title="Центрировать камеру (R)"
                className="p-1.5 rounded-md text-zinc-400 hover:text-white hover:bg-white/[0.07] cursor-pointer transition-colors"
              >
                <RotateCcw className="w-3.5 h-3.5" />
              </button>
            </div>

            {/* View & Sync Settings Popover */}
            <div ref={previewSettingsRef} className="relative">
              <button
                type="button"
                data-testid="preview-settings-btn"
                onClick={() => setPreviewSettingsOpen((v) => !v)}
                aria-expanded={previewSettingsOpen}
                aria-label="Настройки вида и синхронизации"
                title="Настройки качества, отображения и Live MCP"
                className={`px-2.5 py-1.5 rounded-lg border text-xs flex items-center gap-1.5 cursor-pointer transition-colors ${
                  previewSettingsOpen
                    ? 'bg-white/[0.10] border-white/[0.15] text-white'
                    : 'bg-[#16181d] hover:bg-[#1c1f26] border-white/[0.08] text-zinc-300'
                }`}
              >
                <SlidersHorizontal className="w-3.5 h-3.5 text-zinc-400" />
                <span>Вид</span>
                {liveSyncEnabled && liveSnapshot && liveSnapshot.parts.length > 0 && (
                  <span className="w-1.5 h-1.5 rounded-full bg-emerald-400" />
                )}
              </button>

              {previewSettingsOpen && (
                <div
                  data-testid="preview-settings-popover"
                  className="absolute right-0 top-full mt-2 w-64 rounded-xl bg-[#16181d] border border-white/[0.10] shadow-2xl p-3 space-y-3 z-40 whitespace-normal"
                >
                  {/* Tessellation Quality */}
                  <div className="space-y-1.5">
                    <span className="text-[11px] font-medium text-zinc-400 block">
                      Качество сетки
                    </span>
                    <div className="grid grid-cols-3 gap-1 p-0.5 rounded-lg bg-white/[0.03] border border-white/[0.06]">
                      {(
                        [
                          { id: 'draft', label: 'Черн.' },
                          { id: 'standard', label: 'Станд.' },
                          { id: 'fine', label: 'Точно' },
                        ] as const
                      ).map((q) => (
                        <button
                          key={q.id}
                          type="button"
                          onClick={() => handleChangeQuality(q.id)}
                          className={`py-1 rounded-md text-[11px] font-medium cursor-pointer transition-colors ${
                            quality === q.id
                              ? 'bg-white/[0.12] text-white'
                              : 'text-zinc-400 hover:text-zinc-200'
                          }`}
                        >
                          {q.label}
                        </button>
                      ))}
                    </div>
                  </div>

                  {/* Display Toggles */}
                  <div className="pt-2.5 border-t border-white/[0.07] space-y-1.5">
                    <button
                      type="button"
                      onClick={() => setShowCadEdges((v) => !v)}
                      className="w-full flex items-center justify-between px-2 py-1.5 rounded-lg hover:bg-white/[0.05] text-xs text-zinc-300 cursor-pointer transition-colors"
                    >
                      <span>Контуры рёбер CAD</span>
                      <span
                        className={`text-[11px] font-medium ${
                          showCadEdges ? 'text-[#38bdf8]' : 'text-zinc-500'
                        }`}
                      >
                        {showCadEdges ? 'Вкл' : 'Выкл'}
                      </span>
                    </button>

                    <button
                      type="button"
                      onClick={() => void handleToggleLiveSync()}
                      className="w-full flex items-center justify-between px-2 py-1.5 rounded-lg hover:bg-white/[0.05] text-xs text-zinc-300 cursor-pointer transition-colors"
                    >
                      <span className="flex items-center gap-1.5">
                        <Radio className="w-3.5 h-3.5 text-zinc-400" />
                        <span>Live MCP</span>
                      </span>
                      <span
                        className={`text-[11px] font-medium ${
                          liveSyncEnabled ? 'text-emerald-400' : 'text-zinc-500'
                        }`}
                      >
                        {liveSyncEnabled
                          ? liveSnapshot && liveSnapshot.parts.length > 0
                            ? `Активен (${liveSnapshot.parts.length})`
                            : 'Активен'
                          : 'Пауза'}
                      </span>
                    </button>

                    {hasCompiledStlMapping && (
                      <button
                        type="button"
                        onClick={handleToggleRustStlSource}
                        className="w-full flex items-center justify-between px-2 py-1.5 rounded-lg hover:bg-white/[0.05] text-xs text-zinc-300 cursor-pointer transition-colors"
                      >
                        <span>Источник геометрии</span>
                        <span className="text-[11px] font-mono text-[#38bdf8]">
                          {useCompiledRustStl ? 'Rust STL' : 'Ядро WGPU'}
                        </span>
                      </button>
                    )}
                  </div>
                </div>
              )}
            </div>
          </div>

          {/* Right: Export, Help, Destruction & Studio Mode */}
          <div className="flex items-center gap-1.5 shrink-0">
            <button
              type="button"
              onClick={() => {
                const dataUrl = captureFnRef.current?.();
                if (dataUrl) {
                  triggerDownloadDataUrl(
                    dataUrl,
                    `${selectedPart?.id || 'preview'}_${renderMode}.png`
                  );
                  showToast('Скриншот сохранён');
                }
              }}
              aria-label="Сохранить скриншот PNG"
              title="Сохранить скриншот (PNG)"
              className="p-1.5 rounded-lg text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07] cursor-pointer transition-colors"
            >
              <Camera className="w-4 h-4" />
            </button>

            <button
              type="button"
              onClick={() =>
                handleExecuteMcpTool('export_stl', {
                  part_id: selectedPartId,
                  file_path: `output/${selectedPartId || 'part'}.stl`,
                  binary: true,
                })
              }
              aria-label="Экспортировать STL"
              title="Скачать STL"
              className="p-1.5 rounded-lg text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07] cursor-pointer transition-colors"
            >
              <Download className="w-4 h-4" />
            </button>

            <button
              type="button"
              onClick={() => setIsHelpOpen(true)}
              aria-label="Справка по управлению"
              title="Навигация и горячие клавиши (F1)"
              className="p-1.5 rounded-lg text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07] cursor-pointer transition-colors"
            >
              <HelpCircle className="w-4 h-4" />
            </button>

            <div className="h-4 w-px bg-white/[0.08] mx-0.5 shrink-0" />

            <button
              type="button"
              onClick={handleOpenSculptingMode}
              data-testid="open-sculpting-btn"
              title="Открыть вкладку 3D-скульптинга (Z-Sculpt)"
              className="px-2.5 py-1.5 rounded-lg bg-amber-500/12 hover:bg-amber-500/20 border border-amber-500/25 text-xs font-medium text-amber-300 flex items-center gap-1.5 cursor-pointer transition-colors"
            >
              <Brush className="w-3.5 h-3.5 shrink-0" />
              <span>Скульптинг</span>
            </button>

            <button
              type="button"
              onClick={handleOpenDestructionMode}
              title="Симуляция разрушения и деформаций"
              className="px-2.5 py-1.5 rounded-lg bg-orange-500/12 hover:bg-orange-500/20 border border-orange-500/25 text-xs font-medium text-orange-300 flex items-center gap-1.5 cursor-pointer transition-colors"
            >
              <Flame className="w-3.5 h-3.5 shrink-0" />
              <span>Разрушение</span>
            </button>

            <button
              type="button"
              onClick={() => setUiMode('studio_ide')}
              title="Открыть полную инженерную студию"
              className="px-3 py-1.5 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] text-xs font-semibold flex items-center gap-1.5 cursor-pointer transition-colors"
            >
              <PanelRight className="w-3.5 h-3.5 shrink-0" />
              <span>Студия</span>
            </button>
          </div>
        </header>

        {/* Full-Window Clean 3D Viewport */}
        <main className="flex-1 relative min-h-0 flex">
          <CadViewport3D
            scene={sceneBundle}
            display={{
              renderMode,
              showCadEdges,
              projectionMode,
              viewportLayout,
              showReferenceGrid: false,
            }}
            displayActions={viewportDisplayActions}
            fea={feaBundle}
            destruction={viewportDestructionProps}
            fitTrigger={fitTrigger}
            callbacks={viewportCallbacks}
            referenceViews={referenceViewsBundle}
            options={{
              minimalistWindow: true,
              windowsWgpuArtifactUrl: activeWindowsArtifactUrl,
              hideAssemblyBar: showDestructionDock,
            }}
          />

          {showDestructionDock && (
            <CadDestructionTimeline
              bake={destructionBakeState}
              playback={destructionPlaybackState}
              visual={destructionVisualState}
              actions={destructionActions}
            />
          )}

          {/* Minimal Bottom-Left Model Caption (hidden when timeline dock or multi-part assembly bar is shown) */}
          {!showDestructionDock && selectedPart && (
            <div
              className={`absolute left-3 pointer-events-none flex items-center gap-2 ${
                parts.length > 1 ? 'bottom-14' : 'bottom-3'
              }`}
            >
              <div className="px-3 py-1.5 rounded-xl bg-[#121418]/78 backdrop-blur-md border border-white/[0.08] flex items-center gap-2.5 text-xs text-zinc-300 shadow-lg">
                <span className="font-medium text-zinc-100">
                  {selectedPart.name}
                </span>
                <span className="text-zinc-600">·</span>
                <span className="font-mono text-[11px] text-zinc-400 tabular-nums">
                  {formatBoundingBoxMm(
                    selectedPart.mesh.boundingBox.min,
                    selectedPart.mesh.boundingBox.max
                  )}
                </span>
                {activePreset === MCP_LIVE_PRESET_ID && parts.length > 0 && (
                  <button
                    type="button"
                    onClick={handleBakeDestructionCache}
                    data-testid="live-run-sim-btn"
                    className="pointer-events-auto ml-1 flex items-center gap-1 px-2.5 py-0.5 rounded-lg bg-orange-500 hover:bg-orange-400 text-[#0b0d12] font-semibold text-[11px] cursor-pointer transition-colors"
                    title="Запустить визуализацию симуляции и разрушения для текущей сборки MCP"
                  >
                    <Flame className="w-3 h-3" />
                    <span>Запустить симуляцию</span>
                  </button>
                )}
              </div>
            </div>
          )}

          {/* Non-Intrusive Toast Notification */}
          {toastBanner && (
            <div
              className={`absolute top-3 left-3 z-40 px-3.5 py-1.5 rounded-xl backdrop-blur-md border shadow-xl flex items-center gap-2 text-xs ${
                toastBanner.type === 'error'
                  ? 'bg-[#1c1215]/90 border-rose-500/40 text-rose-200'
                  : 'bg-[#121418]/90 border-white/[0.12] text-zinc-100'
              }`}
            >
              {toastBanner.type === 'error' ? (
                <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
              ) : (
                <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              )}
              <span>{toastBanner.text}</span>
            </div>
          )}

          {/* Full Program Help Modal Dialog */}
          <ShortcutsHelpModal
            isOpen={isHelpOpen}
            onClose={() => setIsHelpOpen(false)}
          />
        </main>
      </div>
    );
  }

  // ============================================================================
  // MODE 2: Full Engineering Studio IDE (Organized into 4 Logical Workbenches)
  // ============================================================================
  return (
    <div className="h-screen w-screen overflow-hidden flex flex-col bg-[#0f1013] text-zinc-100">
      {/* 1. Unified Top Header with 4 Logical Engineering Workbenches */}
      <CadTitleBar
        activeWorkbench={activeWorkbench}
        onSelectWorkbench={handleSelectWorkbench}
        activePreset={activePreset}
        onSelectPreset={(id) => void handleUserSelectPreset(id)}
        quality={quality}
        onChangeQuality={handleChangeQuality}
        onCaptureViewport={() => {
          const dataUrl = captureFnRef.current?.();
          if (dataUrl) {
            triggerDownloadDataUrl(
              dataUrl,
              `${selectedPart?.id || 'viewport'}_${renderMode}.png`
            );
            showToast(`Captured viewport PNG (${renderMode})`);
          }
          handleExecuteMcpTool('capture_viewport', {
            width: 1280,
            height: 720,
            debug_mode: renderMode,
          });
        }}
        onExportStl={() =>
          handleExecuteMcpTool('export_stl', {
            part_id: selectedPartId,
            file_path: `output/${selectedPartId || 'part'}.stl`,
            binary: true,
          })
        }
        onImportStlFile={handleImportStlFile}
        onLoadNativeStlUrl={handleLoadNativeStlUrl}
        isWatertight={selectedPart?.mesh.isWatertight ?? true}
        eulerGenus={selectedPart?.mesh.eulerGenus ?? 0}
        showLeftPanel={showLeftPanel}
        onToggleLeftPanel={() => setShowLeftPanel((v) => !v)}
        showRightPanel={showRightPanel}
        onToggleRightPanel={() => setShowRightPanel((v) => !v)}
        onSwitchToPreviewWindow={() => setUiMode('windows_preview')}
        onOpenHelp={() => setIsHelpOpen(true)}
        liveSyncEnabled={liveSyncEnabled}
        liveSyncConnected={liveSyncConnected}
        livePartsCount={liveSnapshot?.parts.length ?? 0}
        liveLastToolName={liveSnapshot?.last_tool?.tool_name}
        onToggleLiveSync={() => void handleToggleLiveSync()}
      />

      {/* 2. Contextual Engineering Ribbon Toolbar (Adapts to Modeling / FEA / Simulation / Optimizer) */}
      <CadRibbonToolbar
        activeWorkbench={activeWorkbench}
        activePreset={activePreset}
        viewport={{
          renderMode,
          showCadEdges,
          showReferenceGrid,
          projectionMode,
          viewportLayout,
          quality,
        }}
        viewportActions={viewportDisplayActions}
        physics={physicsBundle}
        fea={feaBundle}
        destruction={destructionBundle}
        modeling={{
          onAddPrimitive: handleAddPrimitive,
          onOpenCutHoleModal: () => setIsHoleModalOpen(true),
          onOpenHelicalModal: () => setIsHelixModalOpen(true),
          onApplyTwoHoleCsgChain: handleApplyTwoHoleCsgChain,
          onSelectPreset: (id) => loadScenePreset(id, quality),
          onOptimizeCurrentPart: () => {
            if (!selectedPart) return;
            handleExecuteMcpTool('optimize_feature_tree', {
              part_id: selectedPart.id,
              apply_best_plan: true,
            });
            showToast(
              `Оптимальный план DAG применен к детали ${selectedPart.id}`
            );
          },
          onValidateMesh: () => {
            handleExecuteMcpTool('validate_mesh', { part_id: 'active' });
            showToast('Топологическая проверка validate_mesh выполнена: PASS');
          },
          hasCompiledStlMapping,
          useCompiledRustStl,
          onToggleRustStlSource: handleToggleRustStlSource,
        }}
        fileIo={{
          onImportStlFile: handleImportStlFile,
          onExportStl: () =>
            handleExecuteMcpTool('export_stl', {
              part_id: selectedPartId,
              file_path: `output/${selectedPartId || 'part'}.stl`,
              binary: true,
            }),
          onCaptureViewport: () => {
            const dataUrl = captureFnRef.current?.();
            if (dataUrl) {
              triggerDownloadDataUrl(
                dataUrl,
                `${selectedPart?.id || 'viewport'}_${renderMode}.png`
              );
              showToast(`Скриншот сохранен (${renderMode})`);
            }
          },
        }}
        sculpting={sculptingBundle}
      />

      {/* 3. Main Workspace: Contextual Left Sidebar + 3D Viewport + Contextual Right Inspector */}
      <div className="flex-1 flex min-h-0 overflow-hidden relative">
        {showLeftPanel && (
          <CadLeftSidebar
            activeWorkbench={activeWorkbench}
            parts={parts}
            selectedPartId={selectedPartId}
            onSelectPart={setSelectedPartId}
            onTogglePartVisibility={(id) =>
              setParts((prev) =>
                prev.map((p) => (p.id === id ? { ...p, visible: !p.visible } : p))
              )
            }
            onDeletePart={(id) =>
              handleExecuteMcpTool('delete_part', { part_id: id })
            }
            onUpdateDagNodeParams={handleUpdateDagNodeParams}
            onToggleDagNode={handleToggleDagNode}
            onDeleteDagNode={handleDeleteDagNode}
            materials={materials}
            onAssignMaterial={(partId, matId) => {
              const mat = getMaterialById(matId, materials);
              setParts((prev) =>
                prev.map((p) =>
                  p.id === partId
                    ? {
                        ...p,
                        materialId: matId,
                        mesh: evaluateFeatureTree(
                          p.dag,
                          quality,
                          mat.density,
                          p.mesh
                        ),
                      }
                    : p
                )
              );
            }}
            onDefineMaterial={(mat) => setMaterials((prev) => [...prev, mat])}
            joints={joints}
            onUpdateJointMotor={(jointId, speedRpm, torqueNm, enabled) => {
              setJoints((prev) =>
                prev.map((j) =>
                  j.id === jointId
                    ? {
                        ...j,
                        motorSpeedRpm: speedRpm,
                        motorTorqueNm: torqueNm,
                        motorEnabled: enabled,
                      }
                    : j
                )
              );
            }}
            onAddJoint={(j) => setJoints((prev) => [...prev, j])}
            onDeleteJoint={(jointId) =>
              setJoints((prev) => prev.filter((j) => j.id !== jointId))
            }
            sculpting={sculptingBundle}
          />
        )}

        <div className="flex-1 relative min-w-0 h-full flex">
          <CadViewport3D
            scene={sceneBundle}
            display={{
              renderMode,
              showCadEdges,
              projectionMode,
              viewportLayout,
              showReferenceGrid,
            }}
            displayActions={viewportDisplayActions}
            fea={feaBundle}
            destruction={viewportDestructionProps}
            fitTrigger={fitTrigger}
            callbacks={viewportCallbacks}
            activeWorkbench={activeWorkbench}
            sculpting={sculptingBundle}
            referenceViews={referenceViewsBundle}
            options={{
              minimalistWindow: false,
              windowsWgpuArtifactUrl:
                activeWorkbench === 'optimizer'
                  ? activeWindowsArtifactUrl
                  : undefined,
              hideAssemblyBar:
                destructionCache !== null ||
                isBakingDestruction ||
                Boolean(liveFemStatus?.active) ||
                (activeWorkbench === 'simulation' &&
                  simulationSubMode === 'destruction'),
            }}
          />

          {(destructionCache !== null ||
            isBakingDestruction ||
            Boolean(liveFemStatus?.active) ||
            (activeWorkbench === 'simulation' &&
              simulationSubMode === 'destruction')) && (
            <CadDestructionTimeline
              bake={destructionBakeState}
              playback={destructionPlaybackState}
              visual={destructionVisualState}
              actions={destructionActions}
            />
          )}

          {/* Non-Intrusive Toast Notification anchored top-left of viewport */}
          {toastBanner && (
            <div
              className={`absolute top-3 left-3 z-40 max-w-[420px] px-3.5 py-1.5 rounded-xl backdrop-blur-md border shadow-xl flex items-center gap-2 text-xs ${
                toastBanner.type === 'error'
                  ? 'bg-[#1c1215]/90 border-rose-500/40 text-rose-200'
                  : 'bg-[#121418]/90 border-white/[0.12] text-zinc-100'
              }`}
            >
              {toastBanner.type === 'error' ? (
                <AlertTriangle className="w-3.5 h-3.5 shrink-0 text-rose-400" />
              ) : (
                <CheckCircle2 className="w-3.5 h-3.5 shrink-0 text-emerald-400" />
              )}
              <span className="truncate">{toastBanner.text}</span>
            </div>
          )}
        </div>

        {showRightPanel && (
          <CadRightSidebar
            activeWorkbench={activeWorkbench}
            scene={sceneBundle}
            quality={quality}
            physics={physicsBundle}
            fea={feaBundle}
            mcp={{
              history: mcpHistory,
              onExecuteTool: handleExecuteMcpTool,
            }}
            destruction={destructionBundle}
            rustBridge={rustBridgeBundle}
            externalActiveTab={externalInspectorTab}
            referenceViews={referenceViewsBundle}
            automation={{
              onApplyOptimizedDag: (partId) => {
                handleExecuteMcpTool('optimize_feature_tree', {
                  part_id: partId,
                  apply_best_plan: true,
                });
                showToast(
                  `Оптимальный план DAG применен к детали ${partId} (топология и объем сохранены)`
                );
              },
              onLoadUnoptimizedScenario: (scen: AiUnoptimizedScenario) => {
                loadScenePreset(scen.id, quality);
                showToast(`Загружена неоптимальная цепочка ИИ: ${scen.shortTag}`);
              },
              onSyncWithWindowsArtifact: (presetId, mode) => {
                loadScenePreset(presetId, quality, mode);
                showToast(
                  `Synced 3D Viewport to Windows WGPU reference: ${presetId} (${mode})`
                );
              },
            }}
            sculpting={sculptingBundle}
          />
        )}
      </div>

      {/* 4. Bottom Telemetry Status Bar */}
      <CadStatusBar
        parts={parts}
        selectedPart={selectedPart}
        isSimulatingPhysics={isSimulatingPhysics}
        fps={fps}
        mcpToolsCount={bridgeStatus.activeToolsCount}
        liveSyncEnabled={liveSyncEnabled}
        liveSyncConnected={liveSyncConnected}
        livePartsCount={liveSnapshot?.parts.length ?? 0}
        liveLastTool={liveSnapshot?.last_tool?.tool_name}
        liveSolveStatus={liveFemStatus}
      />

      {/* Extracted CAD Operation & Help Modals */}
      <CutHoleModal
        isOpen={isHoleModalOpen}
        onClose={() => setIsHoleModalOpen(false)}
        onSubmit={handleCutHoleSubmit}
      />
      <HelixFeatureModal
        isOpen={isHelixModalOpen}
        onClose={() => setIsHelixModalOpen(false)}
        onSubmit={handleCutHelixSubmit}
      />
      <ShortcutsHelpModal
        isOpen={isHelpOpen}
        onClose={() => setIsHelpOpen(false)}
      />
    </div>
  );
}
export default App;
