import type {
  CadPart,
  DagNode,
  DagNodeType,
  DeformationScalePreset,
  DestructionCache,
  DestructionFieldMode,
  DestructionScenarioMode,
  DestructionSimConfig,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  McpToolExecution,
  MeshGeometryData,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  SectionPlaneConfig,
  SimulationSubMode,
  ViewportLayout,
} from './cad';
import type { RustAccuracyLevel } from '../cad/rust_scene_sync';
import type { LiveFemSolveStatus } from '../cad/coupled_sim_stream';
import type { AiUnoptimizedScenario } from '../cad/optimizer_scenarios';
import type {
  SculptBrushConfig,
  SculptBrushType,
  SculptDyntopoConfig,
  SculptStrokePoint,
  SculptSymmetryConfig,
} from '../cad/sculpt_ui_catalog';

export type PlaybackSpeed = 0.1 | 0.25 | 0.5 | 1 | 2;

export interface ViewportDisplayState {
  renderMode: RenderMode;
  showCadEdges: boolean;
  showReferenceGrid?: boolean;
  showForceVectors?: boolean;
  projectionMode: ProjectionMode;
  viewportLayout: ViewportLayout;
  quality?: QualityPreset;
  sectionPlane?: SectionPlaneConfig;
}

export interface ViewportDisplayActions {
  onChangeRenderMode: (mode: RenderMode) => void;
  onToggleCadEdges: () => void;
  onToggleReferenceGrid?: () => void;
  onToggleForceVectors?: () => void;
  onToggleProjectionMode: () => void;
  onChangeViewportLayout?: (layout: ViewportLayout) => void;
  onToggleViewportLayout?: () => void;
  onFitCamera: () => void;
  onChangeQuality: (q: QualityPreset) => void;
  onChangeSectionPlane?: (
    next:
      | SectionPlaneConfig
      | ((prev: SectionPlaneConfig) => SectionPlaneConfig)
  ) => void;
}

export interface PhysicsControlBundle {
  isSimulating: boolean;
  onToggle: () => void;
  onReset: () => void;
  onStep?: () => void;
}

export interface DestructionBakeState {
  config: DestructionSimConfig;
  cache: DestructionCache | null;
  currentFrame: number;
  isBaking: boolean;
  bakeProgressPct: number;
  bakeStageLabel: string;
  liveSolveStatus?: LiveFemSolveStatus | null;
  isCacheStale: boolean;
  canCancelBake?: boolean;
  nativeBakeError?: string | null;
}

export interface DestructionVisualState {
  fieldMode: DestructionFieldMode;
  deformScale: DeformationScalePreset;
  showStressGlow: boolean;
  showSparks: boolean;
}

export interface DestructionPlaybackState {
  isPlaying: boolean;
  playbackSpeed: PlaybackSpeed;
  loopEnabled: boolean;
  followLiveFrame?: boolean;
}

export interface DestructionActions {
  onChangeFieldMode: (mode: DestructionFieldMode) => void;
  onChangeDeformScale: (scale: DeformationScalePreset) => void;
  onChangeConfig: (next: DestructionSimConfig) => void;
  onSelectScenario: (mode: DestructionScenarioMode) => void;
  onBakeCache: () => void;
  onCancelBake?: () => void;
  onClearCache: () => void;
  onSeekFrame: (frame: number) => void;
  onTogglePlay: () => void;
  onStepFrame: (delta: number) => void;
  onChangeSpeed: (speed: PlaybackSpeed) => void;
  onToggleLoop: () => void;
  onToggleStressGlow: () => void;
  onToggleSparks: () => void;
  onToggleFollowLive?: () => void;
  onExportCacheJson: () => void;
  onDismissNativeBakeError?: () => void;
}

export interface DestructionBundle {
  subMode: SimulationSubMode;
  onChangeSubMode?: (mode: SimulationSubMode) => void;
  bake: DestructionBakeState;
  visual: DestructionVisualState;
  playback: DestructionPlaybackState;
  actions: DestructionActions;
}

export interface RustBridgeBundle {
  connected: boolean;
  endpointUrl: string;
  diagnosticMessage?: string;
  isProbing: boolean;
  accuracyLevel: RustAccuracyLevel;
  onChangeAccuracyLevel?: (level: RustAccuracyLevel) => void;
  onConnectServer?: (endpointUrl: string) => void;
}

export interface ModelingToolbarActions {
  onAddPrimitive: (type: DagNodeType) => void;
  onOpenCutHoleModal: () => void;
  onOpenHelicalModal: () => void;
  onApplyTwoHoleCsgChain: () => void;
  onSelectPreset: (presetId: string) => void;
  onOptimizeCurrentPart?: () => void;
  onValidateMesh?: () => void;
  hasCompiledStlMapping?: boolean;
  useCompiledRustStl?: boolean;
  onToggleRustStlSource?: () => void;
}

export interface FileIoToolbarActions {
  onImportStlFile: (file: File) => void;
  onExportStl: () => void;
  onCaptureViewport: () => void;
  onSaveProject?: () => void;
  onLoadProjectFile?: (file: File) => void;
}

export interface SceneBundle {
  parts: CadPart[];
  joints: KinematicJoint[];
  materials: MaterialSpec[];
  selectedPartId: string;
  selectedPart?: CadPart;
  onSelectPart?: (id: string) => void;
  onAssignPartColor?: (partId: string, colorHex: string | null) => void;
}

export interface FeaBundle {
  result: FeaSimulationResult | null;
  deformScale: number;
  onChangeDeformScale: (scale: number) => void;
  onRunAnalysis: (conditions: FeaBoundaryCondition[]) => void;
  onRunQuickFea?: (conditions?: FeaBoundaryCondition[], label?: string) => void;
  draftConditions?: FeaBoundaryCondition[];
  onChangeDraftConditions?: (conditions: FeaBoundaryCondition[]) => void;
}

export interface McpInspectorBundle {
  history: McpToolExecution[];
  onExecuteTool: (toolName: string, params: Record<string, any>) => void;
}

export interface InspectorAutomationCallbacks {
  onApplyOptimizedDag?: (partId: string, optimizedDag: DagNode[]) => void;
  onLoadUnoptimizedScenario?: (scenario: AiUnoptimizedScenario) => void;
  onSyncWithWindowsArtifact?: (presetId: string, mode: RenderMode) => void;
}

export interface SculptingBundle {
  config: SculptBrushConfig;
  canUndo: boolean;
  canRedo: boolean;
  strokeCount: number;
  onChangeConfig: (next: Partial<SculptBrushConfig>) => void;
  onSelectBrush: (brush: SculptBrushType) => void;
  onChangeSymmetry: (next: Partial<SculptSymmetryConfig>) => void;
  onChangeDyntopo?: (next: Partial<SculptDyntopoConfig>) => void;
  onSubdivideMesh: (iterations?: number, smoothFactor?: number) => void;
  onCreateClayPreset: (preset: 'clay_sphere' | 'bust_blank') => void;
  onCommitStroke: (
    points: SculptStrokePoint[],
    effectiveConfig?: SculptBrushConfig,
    committedMesh?: MeshGeometryData
  ) => void;
  onUndoStroke: () => void;
  onRedoStroke: () => void;
}

