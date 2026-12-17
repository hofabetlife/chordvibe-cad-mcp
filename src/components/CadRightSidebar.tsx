import React, { useEffect, useState } from 'react';
import {
  Ruler,
  Activity,
  Terminal,
  ShieldCheck,
  Play,
  Pause,
  RotateCcw,
  CheckCircle2,
  AlertTriangle,
  Sparkles,
  Image as ImageIcon,
  ExternalLink,
  Cpu,
  Gauge,
  Flame,
  ChevronRight,
  ChevronDown,
  Brush,
  Undo2,
  Redo2,
} from 'lucide-react';
import {
  EngineeringWorkbench,
  FeaBoundaryCondition,
  QualityPreset,
} from '../types/cad';
import type {
  DestructionBundle,
  FeaBundle,
  InspectorAutomationCallbacks,
  McpInspectorBundle,
  PhysicsControlBundle,
  RustBridgeBundle,
  SceneBundle,
  SculptingBundle,
} from '../types/ui_contracts';
import {
  computeDyntopoEdgeThresholds,
  SCULPT_MATCAP_CATALOG,
  SculptFalloffType,
  SculptMatcapId,
} from '../cad/sculpt_ui_catalog';
import {
  DEFAULT_MCP_TOOLS_CATALOG,
  fetchRustMcpToolsCatalog,
  type McpToolUiMeta,
} from '../cad/mcp_catalog_ui';
import { RUST_MCP_TOOLS_COUNT } from '../cad/native_bridge';
import { getMaterialById } from '../cad/materials';
import { formatBoundingBoxMm, formatMassMetric } from '../cad/ui_formatters';
import { CadQueryOptimizerPanel } from './CadQueryOptimizerPanel';
import { CadDestructionPanel } from './CadDestructionPanel';
import { CadReferenceViewsPanel } from './CadReferenceViewsPanel';
import type { ViewportReferenceViewsBundle } from './CadViewport3D';
import { FEA_QUICK_LOAD_PRESETS } from '../cad/workbenches';

export type RightInspectorTab =
  | 'geometry'
  | 'optimizer'
  | 'fea'
  | 'mcp'
  | 'qa';

export interface CadRightSidebarProps {
  activeWorkbench: EngineeringWorkbench;
  scene: SceneBundle;
  quality?: QualityPreset;
  physics?: Pick<PhysicsControlBundle, 'isSimulating' | 'onToggle' | 'onReset'>;
  fea: Pick<
    FeaBundle,
    'result' | 'onRunAnalysis' | 'draftConditions' | 'onChangeDraftConditions'
  >;
  mcp: McpInspectorBundle;
  destruction?: DestructionBundle;
  rustBridge?: RustBridgeBundle;
  automation?: InspectorAutomationCallbacks;
  externalActiveTab?: RightInspectorTab | null;
  sculpting?: SculptingBundle;
  referenceViews?: ViewportReferenceViewsBundle;
}

const WINDOWS_WGPU_ARTIFACTS = [
  {
    id: 'spur_gear_hub_keyway',
    title: 'Шестерня со ступицей и пазом DIN 6885',
    presetId: 'spur_gear',
    bugRef: 'BUG-002',
    modes: ['shaded', 'wireframe', 'normals', 'backfaces', 'boundary_edges'] as const,
  },
  {
    id: 'wheel_rim_5spoke',
    title: 'Литой автодиск 18" (5 спиц)',
    presetId: 'wheel_rim',
    bugRef: 'BUG-004',
    modes: ['shaded', 'wireframe', 'normals', 'backfaces', 'boundary_edges'] as const,
  },
  {
    id: 'polygon_prism_hex_chamfer',
    title: 'Шестигранная призма с фаской DIN 934',
    presetId: 'hex_nut_m10',
    bugRef: 'BUG-005',
    modes: ['shaded', 'wireframe', 'normals', 'backfaces', 'boundary_edges'] as const,
  },
  {
    id: 'csg_chain_two_holes',
    title: 'Блок с двумя отверстиями (CSG, g=2)',
    presetId: 'qa_csg_two_holes',
    bugRef: 'BUG-006',
    modes: ['shaded', 'wireframe', 'normals', 'backfaces', 'boundary_edges'] as const,
  },
  {
    id: 'revolve_partial_180',
    title: 'Тело вращения 180° с торцами',
    presetId: 'qa_revolve_180',
    bugRef: 'BUG-003',
    modes: ['shaded', 'wireframe', 'normals', 'backfaces', 'boundary_edges'] as const,
  },
];

export interface QaArtifactPreviewProps {
  artifactImgUrl: string;
  title: string;
  shaderMode: string;
  imgError: boolean;
  onImageError: () => void;
  onImageLoad?: () => void;
}

/**
 * Renders either the Windows WGPU golden PNG or a clean engineering fallback
 * when `/qa/artifacts/*.png` is absent on disk (P5-T68).
 */
export const QaArtifactPreview: React.FC<QaArtifactPreviewProps> = ({
  artifactImgUrl,
  title,
  shaderMode,
  imgError,
  onImageError,
  onImageLoad,
}) => (
  <div
    className={`relative rounded-lg overflow-hidden border border-white/[0.08] bg-[#181b21] flex items-center justify-center ${
      imgError ? 'min-h-[162px]' : 'aspect-video'
    }`}
  >
    {imgError ? (
      <div
        data-testid="qa-artifact-fallback"
        className="w-full h-full p-3 flex flex-col items-center justify-center text-center gap-1.5"
      >
        <ImageIcon className="w-4 h-4 text-zinc-500 shrink-0" />
        <div className="text-[11px] font-medium text-zinc-300">
          Эталонный PNG не найден
        </div>
        <code
          title={artifactImgUrl}
          className="max-w-full truncate px-1.5 py-0.5 rounded bg-black/30 border border-white/[0.06] text-[10px] font-mono text-zinc-400"
        >
          {artifactImgUrl}
        </code>
        <p className="text-[10px] text-zinc-500 leading-snug max-w-[260px]">
          Сгенерируйте локальные рендеры Windows WGPU:{' '}
          <code className="font-mono text-zinc-400">
            MCP_CAD_QA_WRITE_REPO=1 cargo test -p mcp-cad-server --test qa_wide_scan
          </code>
        </p>
      </div>
    ) : (
      <img
        key={artifactImgUrl}
        src={artifactImgUrl}
        alt={`${title} (${shaderMode})`}
        referrerPolicy="no-referrer"
        onError={onImageError}
        onLoad={onImageLoad}
        className="w-full h-full object-contain"
      />
    )}
  </div>
);

export const CadRightSidebar: React.FC<CadRightSidebarProps> = ({
  activeWorkbench,
  scene,
  quality = 'standard',
  physics,
  fea,
  mcp,
  destruction,
  rustBridge,
  automation,
  externalActiveTab,
  sculpting,
  referenceViews,
}) => {
  const { selectedPart, parts = [], joints = [], materials } = scene;
  const isSimulatingPhysics = physics?.isSimulating ?? false;
  const onTogglePhysics = physics?.onToggle;
  const onResetPhysics = physics?.onReset;
  const {
    result: feaResult,
    onRunAnalysis: onRunFeaAnalysis,
    onChangeDraftConditions,
  } = fea;
  const { history: mcpHistory, onExecuteTool: onExecuteMcpTool } = mcp;
  const onSyncWithWindowsArtifact = automation?.onSyncWithWindowsArtifact;
  const onApplyOptimizedDag = automation?.onApplyOptimizedDag;
  const onLoadUnoptimizedScenario = automation?.onLoadUnoptimizedScenario;
  const simulationSubMode = destruction?.subMode ?? 'kinematics';
  const onChangeSimulationSubMode = destruction?.onChangeSubMode;
  const [optimizerSubTab, setOptimizerSubTab] = useState<
    'optimizer' | 'mcp' | 'qa'
  >('optimizer');
  const [topologyExpanded, setTopologyExpanded] = useState(false);

  useEffect(() => {
    if (
      externalActiveTab === 'optimizer' ||
      externalActiveTab === 'mcp' ||
      externalActiveTab === 'qa'
    ) {
      setOptimizerSubTab(externalActiveTab);
    }
  }, [externalActiveTab]);

  // FEA Form State
  const [fixedRegion, setFixedRegion] =
    useState<FeaBoundaryCondition['region']>('min_x');
  const [loadRegion, setLoadRegion] =
    useState<FeaBoundaryCondition['region']>('max_x');
  const [forceX, setForceX] = useState(0);
  const [forceY, setForceY] = useState(-1200);
  const [forceZ, setForceZ] = useState(0);

  useEffect(() => {
    if (!feaResult?.conditions || feaResult.conditions.length === 0) return;
    const fixed = feaResult.conditions.find(
      (c) =>
        c.type === 'fixed' &&
        c.region !== 'point' &&
        c.region !== 'edge'
    );
    const force = feaResult.conditions.find(
      (c) =>
        c.type === 'force' &&
        c.region !== 'point' &&
        c.region !== 'edge' &&
        Array.isArray(c.forceVector)
    );
    if (fixed) setFixedRegion(fixed.region);
    if (force && force.forceVector) {
      setLoadRegion(force.region);
      setForceX(force.forceVector[0]);
      setForceY(force.forceVector[1]);
      setForceZ(force.forceVector[2]);
    }
  }, [feaResult]);

  useEffect(() => {
    onChangeDraftConditions?.([
      { region: fixedRegion, type: 'fixed' },
      {
        region: loadRegion,
        type: 'force',
        forceVector: [forceX, forceY, forceZ],
      },
    ]);
  }, [fixedRegion, loadRegion, forceX, forceY, forceZ, onChangeDraftConditions]);

  // MCP Tool Console State
  const [toolsCatalog, setToolsCatalog] = useState<McpToolUiMeta[]>(
    DEFAULT_MCP_TOOLS_CATALOG
  );
  const [selectedCategory, setSelectedCategory] = useState<string>('All');
  const [selectedToolName, setSelectedToolName] = useState(
    DEFAULT_MCP_TOOLS_CATALOG[0].name
  );
  const [toolParamsJson, setToolParamsJson] = useState(
    JSON.stringify(DEFAULT_MCP_TOOLS_CATALOG[0].defaultParams, null, 2)
  );
  const [jsonError, setJsonError] = useState<string | null>(null);

  useEffect(() => {
    if (typeof fetch !== 'function') return;
    const ac = new AbortController();
    void fetchRustMcpToolsCatalog(rustBridge?.endpointUrl ?? '', ac.signal)
      .then((list) => {
        if (!ac.signal.aborted && list.length > 0) {
          setToolsCatalog(list);
        }
      })
      .catch(() => null);
    return () => ac.abort();
  }, [rustBridge?.connected, rustBridge?.endpointUrl]);

  // Windows WGPU Artifact Comparator State
  const [selectedArtifactIdx, setSelectedArtifactIdx] = useState(0);
  const [selectedArtifactShader, setSelectedArtifactShader] = useState<
    'shaded' | 'wireframe' | 'normals' | 'backfaces' | 'boundary_edges'
  >('shaded');
  const [imgError, setImgError] = useState(false);

  const filteredTools =
    selectedCategory === 'All'
      ? toolsCatalog
      : toolsCatalog.filter((t) => t.category === selectedCategory);

  const handleSelectTool = (name: string) => {
    setSelectedToolName(name);
    const def = toolsCatalog.find((t) => t.name === name);
    if (def) {
      setToolParamsJson(JSON.stringify(def.defaultParams, null, 2));
      setJsonError(null);
    }
  };

  const handleRunMcp = () => {
    try {
      const parsed = JSON.parse(toolParamsJson);
      setJsonError(null);
      onExecuteMcpTool(selectedToolName, parsed);
    } catch (e: any) {
      setJsonError(e.message || 'Некорректный JSON');
    }
  };

  const matSpec = selectedPart
    ? getMaterialById(selectedPart.materialId, materials)
    : materials[0];

  const currentArtifact = WINDOWS_WGPU_ARTIFACTS[selectedArtifactIdx];
  const artifactImgUrl = `/qa/artifacts/${currentArtifact.id}_${selectedArtifactShader}.png`;

  useEffect(() => {
    setImgError(false);
  }, [artifactImgUrl]);

  return (
    <aside className="w-[320px] bg-[#131519] border-l border-white/[0.07] flex flex-col select-none shrink-0">
      {/* Contextual Header per Active Engineering Workbench */}
      {activeWorkbench === 'modeling' && (
        <div className="px-4 h-10 border-b border-white/[0.07] flex items-center justify-between shrink-0">
          <div className="flex items-center gap-2 text-xs font-medium text-zinc-100">
            <Ruler className="w-3.5 h-3.5 text-zinc-400" />
            <span>Свойства детали</span>
          </div>
          {selectedPart && (
            <span
              className={`text-[11px] font-medium ${
                selectedPart.mesh.isWatertight
                  ? 'text-emerald-400'
                  : 'text-amber-400'
              }`}
            >
              {selectedPart.mesh.isWatertight ? 'Твёрдое тело' : 'Открытая сетка'}
            </span>
          )}
        </div>
      )}

      {activeWorkbench === 'sculpting' && (
        <div className="px-4 h-10 border-b border-white/[0.07] flex items-center justify-between shrink-0">
          <div className="flex items-center gap-2 text-xs font-medium text-zinc-100">
            <Brush className="w-3.5 h-3.5 text-fuchsia-400" />
            <span>Инспектор Z-Sculpt</span>
          </div>
          {selectedPart && (
            <span className="text-[11px] font-mono text-fuchsia-300">
              {selectedPart.mesh.triangleCount.toLocaleString('ru-RU')} тр.
            </span>
          )}
        </div>
      )}

      {activeWorkbench === 'fea' && (
        <div className="px-4 h-10 border-b border-white/[0.07] flex items-center justify-between shrink-0">
          <div className="flex items-center gap-2 text-xs font-medium text-zinc-100">
            <Activity className="w-3.5 h-3.5 text-rose-400" />
            <span>Нагрузки и расчёт МКЭ</span>
          </div>
          <span className="text-[11px] font-mono text-zinc-500">TET4</span>
        </div>
      )}

      {activeWorkbench === 'simulation' && (
        <div className="px-4 h-10 border-b border-white/[0.07] flex items-center justify-between shrink-0">
          <div className="flex items-center gap-2 text-xs font-medium text-zinc-100">
            {simulationSubMode === 'destruction' ? (
              <>
                <Flame className="w-3.5 h-3.5 text-orange-400" />
                <span>Параметры разрушения</span>
              </>
            ) : (
              <>
                <Gauge className="w-3.5 h-3.5 text-emerald-400" />
                <span>Кинематика сборки</span>
              </>
            )}
          </div>
          <span className="text-[11px] font-mono text-zinc-500">
            {simulationSubMode === 'destruction' ? 'FEM' : 'DAE'}
          </span>
        </div>
      )}

      {activeWorkbench === 'optimizer' && (
        <div className="px-3 py-2 border-b border-white/[0.07] shrink-0">
          <div className="grid grid-cols-3 gap-1 p-0.5 rounded-lg bg-white/[0.03] border border-white/[0.06]">
            <button
              type="button"
              onClick={() => setOptimizerSubTab('optimizer')}
              className={`flex items-center justify-center gap-1 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
                optimizerSubTab === 'optimizer'
                  ? 'bg-white/[0.10] text-white'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              <Cpu className="w-3.5 h-3.5" />
              <span>План</span>
            </button>

            <button
              type="button"
              onClick={() => setOptimizerSubTab('mcp')}
              className={`flex items-center justify-center gap-1 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
                optimizerSubTab === 'mcp'
                  ? 'bg-white/[0.10] text-white'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              <Terminal className="w-3.5 h-3.5" />
              <span>MCP</span>
            </button>

            <button
              type="button"
              onClick={() => setOptimizerSubTab('qa')}
              className={`flex items-center justify-center gap-1 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
                optimizerSubTab === 'qa'
                  ? 'bg-white/[0.10] text-white'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              <ShieldCheck className="w-3.5 h-3.5" />
              <span>Эталоны</span>
            </button>
          </div>
        </div>
      )}

      {/* Contextual Body Content */}
      <div className="flex-1 overflow-y-auto px-4 py-3.5 space-y-5">
        {/* SECTION: ZBRUSH SCULPTING INSPECTOR */}
        {activeWorkbench === 'sculpting' && sculpting && selectedPart && (
          <div className="space-y-4">
            {/* Stroke Parameters */}
            <section className="space-y-3">
              <div className="flex items-center justify-between">
                <span className="text-xs font-semibold text-zinc-100">
                  Параметры мазка (Brush)
                </span>
                <div className="flex items-center gap-1">
                  <button
                    type="button"
                    onClick={sculpting.onUndoStroke}
                    disabled={!sculpting.canUndo}
                    title="Отменить мазок (Ctrl+Z)"
                    className={`p-1 rounded border text-xs ${
                      sculpting.canUndo
                        ? 'bg-white/[0.04] hover:bg-white/[0.09] text-zinc-200 border-white/[0.08] cursor-pointer'
                        : 'text-zinc-600 border-white/[0.04] cursor-not-allowed'
                    }`}
                  >
                    <Undo2 className="w-3.5 h-3.5" />
                  </button>
                  <button
                    type="button"
                    onClick={sculpting.onRedoStroke}
                    disabled={!sculpting.canRedo}
                    title="Повторить мазок (Ctrl+Y)"
                    className={`p-1 rounded border text-xs ${
                      sculpting.canRedo
                        ? 'bg-white/[0.04] hover:bg-white/[0.09] text-zinc-200 border-white/[0.08] cursor-pointer'
                        : 'text-zinc-600 border-white/[0.04] cursor-not-allowed'
                    }`}
                  >
                    <Redo2 className="w-3.5 h-3.5" />
                  </button>
                </div>
              </div>

              {/* ZAdd / ZSub */}
              <div className="grid grid-cols-2 gap-1.5 p-0.5 rounded-lg bg-white/[0.03] border border-white/[0.07]">
                <button
                  type="button"
                  onClick={() => sculpting.onChangeConfig({ invert: false })}
                  className={`py-1.5 rounded-md text-xs font-semibold transition-colors cursor-pointer ${
                    !sculpting.config.invert
                      ? 'bg-fuchsia-500 text-[#0b0d12]'
                      : 'text-zinc-400 hover:text-zinc-200'
                  }`}
                >
                  ZAdd (+ Объём)
                </button>
                <button
                  type="button"
                  onClick={() => sculpting.onChangeConfig({ invert: true })}
                  className={`py-1.5 rounded-md text-xs font-semibold transition-colors cursor-pointer ${
                    sculpting.config.invert
                      ? 'bg-amber-400 text-[#0b0d12]'
                      : 'text-zinc-400 hover:text-zinc-200'
                  }`}
                >
                  ZSub (− Выемка)
                </button>
              </div>

              {/* Radius Slider */}
              <div className="space-y-1">
                <div className="flex justify-between text-xs">
                  <span className="text-zinc-400">Draw Size (Радиус)</span>
                  <span className="font-mono text-zinc-100 tabular-nums">
                    {sculpting.config.radiusMm} мм
                  </span>
                </div>
                <input
                  type="range"
                  min={2}
                  max={45}
                  step={1}
                  value={sculpting.config.radiusMm}
                  onChange={(e) =>
                    sculpting.onChangeConfig({
                      radiusMm: Number(e.target.value),
                    })
                  }
                  className="w-full h-1.5 cursor-pointer accent-fuchsia-400"
                />
              </div>

              {/* Z Intensity Slider */}
              <div className="space-y-1">
                <div className="flex justify-between text-xs">
                  <span className="text-zinc-400">Z Intensity (Нажим)</span>
                  <span className="font-mono text-zinc-100 tabular-nums">
                    {Math.round(sculpting.config.strength * 100)}%
                  </span>
                </div>
                <input
                  type="range"
                  min={5}
                  max={100}
                  step={5}
                  value={Math.round(sculpting.config.strength * 100)}
                  onChange={(e) =>
                    sculpting.onChangeConfig({
                      strength: Number(e.target.value) / 100,
                    })
                  }
                  className="w-full h-1.5 cursor-pointer accent-fuchsia-400"
                />
              </div>

              {/* Falloff Profile */}
              <div className="space-y-1.5">
                <span className="text-xs text-zinc-400 block">
                  Профиль спада кисти (Focal Shift)
                </span>
                <div className="grid grid-cols-4 gap-1">
                  {(
                    [
                      { id: 'smooth', label: 'Плавный' },
                      { id: 'plateau', label: 'Плато' },
                      { id: 'linear', label: 'Конус' },
                      { id: 'sharp', label: 'Острый' },
                    ] as { id: SculptFalloffType; label: string }[]
                  ).map((f) => (
                    <button
                      type="button"
                      key={f.id}
                      onClick={() =>
                        sculpting.onChangeConfig({ falloff: f.id })
                      }
                      className={`py-1 rounded text-[11px] font-medium border transition-colors cursor-pointer ${
                        sculpting.config.falloff === f.id
                          ? 'bg-fuchsia-500/20 border-fuchsia-400/50 text-fuchsia-200'
                          : 'bg-white/[0.02] border-white/[0.07] text-zinc-400 hover:text-zinc-200'
                      }`}
                    >
                      {f.label}
                    </button>
                  ))}
                </div>
              </div>
            </section>

            {/* Symmetry Section */}
            <section className="pt-3 border-t border-white/[0.07] space-y-2.5">
              <div className="flex items-center justify-between">
                <span className="text-xs font-semibold text-zinc-100">
                  Симметрия (Mirror & Radial)
                </span>
                <span className="text-[11px] font-mono text-fuchsia-300">
                  {[
                    sculpting.config.symmetry.x ? 'X' : '',
                    sculpting.config.symmetry.y ? 'Y' : '',
                    sculpting.config.symmetry.z ? 'Z' : '',
                  ]
                    .filter(Boolean)
                    .join('+') || 'Выкл'}
                </span>
              </div>

              <div className="grid grid-cols-3 gap-1.5">
                {(['x', 'y', 'z'] as const).map((axis) => {
                  const active = sculpting.config.symmetry[axis];
                  return (
                    <button
                      type="button"
                      key={axis}
                      onClick={() =>
                        sculpting.onChangeSymmetry({ [axis]: !active })
                      }
                      className={`py-1.5 rounded-lg text-xs font-mono font-semibold uppercase border transition-colors cursor-pointer ${
                        active
                          ? 'bg-fuchsia-500/20 border-fuchsia-400/50 text-fuchsia-200'
                          : 'bg-white/[0.025] border-white/[0.07] text-zinc-400 hover:text-zinc-200'
                      }`}
                    >
                      Ось {axis.toUpperCase()}
                    </button>
                  );
                })}
              </div>

              <div className="space-y-1">
                <div className="flex justify-between text-xs">
                  <span className="text-zinc-400">Радиальная (лучи Z)</span>
                  <span className="font-mono text-zinc-100 tabular-nums">
                    {sculpting.config.symmetry.radialCount > 1
                      ? `${sculpting.config.symmetry.radialCount}×`
                      : 'Выкл (1×)'}
                  </span>
                </div>
                <input
                  type="range"
                  min={1}
                  max={12}
                  step={1}
                  value={sculpting.config.symmetry.radialCount}
                  onChange={(e) =>
                    sculpting.onChangeSymmetry({
                      radialCount: Number(e.target.value),
                    })
                  }
                  className="w-full h-1.5 cursor-pointer accent-fuchsia-400"
                />
              </div>
            </section>

            {/* Dyntopo & DynaMesh Topology Section */}
            <section className="pt-3 border-t border-white/[0.07] space-y-2.5">
              <div className="flex items-center justify-between">
                <span className="text-xs font-semibold text-zinc-100">
                  Динамическая топология (Dyntopo)
                </span>
                <span
                  className={`text-[11px] font-medium ${
                    selectedPart.mesh.isWatertight
                      ? 'text-emerald-400'
                      : 'text-amber-400'
                  }`}
                >
                  {selectedPart.mesh.isWatertight
                    ? 'Водонепроницаема'
                    : 'Открытая сетка'}
                </span>
              </div>

              {(() => {
                const { targetEdgeM, lMinM, lMaxM, dyntopo } =
                  computeDyntopoEdgeThresholds(sculpting.config);
                return (
                  <div className="rounded-lg bg-white/[0.025] border border-white/[0.07] p-2.5 space-y-2.5">
                    <label className="flex items-center justify-between gap-2 text-xs text-zinc-200 font-medium cursor-pointer">
                      <span>Адаптивная перестройка (Dyntopo)</span>
                      <input
                        type="checkbox"
                        data-testid="sidebar-dyntopo-toggle"
                        checked={dyntopo.enabled}
                        onChange={(e) =>
                          sculpting.onChangeDyntopo?.({
                            enabled: e.target.checked,
                          })
                        }
                        className="accent-emerald-400 cursor-pointer"
                      />
                    </label>

                    {dyntopo.enabled && (
                      <>
                        <div className="grid grid-cols-2 gap-1 bg-[#0b0d12] p-0.5 rounded-md border border-white/[0.06]">
                          <button
                            type="button"
                            onClick={() =>
                              sculpting.onChangeDyntopo?.({ mode: 'relative' })
                            }
                            className={`py-1 px-2 rounded text-[11px] font-medium transition-colors cursor-pointer ${
                              dyntopo.mode === 'relative'
                                ? 'bg-emerald-500/25 text-emerald-200 border border-emerald-400/35'
                                : 'text-zinc-400 hover:text-zinc-200'
                            }`}
                          >
                            Отн. кисти
                          </button>
                          <button
                            type="button"
                            onClick={() =>
                              sculpting.onChangeDyntopo?.({ mode: 'constant' })
                            }
                            className={`py-1 px-2 rounded text-[11px] font-medium transition-colors cursor-pointer ${
                              dyntopo.mode === 'constant'
                                ? 'bg-emerald-500/25 text-emerald-200 border border-emerald-400/35'
                                : 'text-zinc-400 hover:text-zinc-200'
                            }`}
                          >
                            Фикс. шаг (мм)
                          </button>
                        </div>

                        {dyntopo.mode === 'relative' ? (
                          <div className="space-y-1">
                            <div className="flex items-center justify-between text-[11px]">
                              <span className="text-zinc-400">
                                Плотность к радиусу
                              </span>
                              <span className="font-mono text-emerald-300 tabular-nums">
                                {(dyntopo.detailRatio * 100).toFixed(0)}% (
                                {(targetEdgeM * 1000).toFixed(2)} мм)
                              </span>
                            </div>
                            <input
                              type="range"
                              aria-label="Относительная детализация Dyntopo"
                              min={10}
                              max={45}
                              step={1}
                              value={Math.round(dyntopo.detailRatio * 100)}
                              onChange={(e) =>
                                sculpting.onChangeDyntopo?.({
                                  detailRatio: Number(e.target.value) / 100,
                                })
                              }
                              className="w-full h-1.5 cursor-pointer accent-emerald-400"
                            />
                          </div>
                        ) : (
                          <div className="space-y-1">
                            <div className="flex items-center justify-between text-[11px]">
                              <span className="text-zinc-400">
                                Целевое ребро L₀
                              </span>
                              <span className="font-mono text-emerald-300 tabular-nums">
                                {dyntopo.constantDetailMm.toFixed(1)} мм
                              </span>
                            </div>
                            <input
                              type="range"
                              aria-label="Фиксированный шаг детализации Dyntopo (мм)"
                              min={0.6}
                              max={6.0}
                              step={0.2}
                              value={dyntopo.constantDetailMm}
                              onChange={(e) =>
                                sculpting.onChangeDyntopo?.({
                                  constantDetailMm: Number(e.target.value),
                                })
                              }
                              className="w-full h-1.5 cursor-pointer accent-emerald-400"
                            />
                          </div>
                        )}

                        <div className="flex items-center justify-between text-[10px] text-zinc-400 pt-0.5 tabular-nums">
                          <span>Гистерезис L_min / L_max</span>
                          <span className="font-mono text-zinc-200">
                            {(lMinM * 1000).toFixed(2)} / {(lMaxM * 1000).toFixed(2)} мм
                          </span>
                        </div>
                      </>
                    )}
                  </div>
                );
              })()}

              <div className="grid grid-cols-2 gap-1.5">
                <button
                  type="button"
                  onClick={() => sculpting.onSubdivideMesh(1, 0.0)}
                  className="py-2 px-2.5 rounded-lg bg-fuchsia-500 hover:bg-fuchsia-400 text-[#0b0d12] text-xs font-semibold transition-colors cursor-pointer text-center"
                >
                  DynaMesh ×4
                </button>
                <button
                  type="button"
                  onClick={() => sculpting.onSubdivideMesh(1, 0.35)}
                  className="py-2 px-2.5 rounded-lg bg-white/[0.05] hover:bg-white/[0.10] text-zinc-100 border border-white/[0.09] text-xs font-medium transition-colors cursor-pointer text-center"
                >
                  Сгладить ×4
                </button>
              </div>

              <label className="flex items-center justify-between gap-2 text-xs text-zinc-300 cursor-pointer pt-1">
                <span>Поликаркас (Polyframe Shift+F)</span>
                <input
                  type="checkbox"
                  checked={sculpting.config.wireframeOverlay}
                  onChange={(e) =>
                    sculpting.onChangeConfig({
                      wireframeOverlay: e.target.checked,
                    })
                  }
                  className="accent-fuchsia-400 cursor-pointer"
                />
              </label>

              {/* MatCap Clay Shader */}
              <div className="space-y-1 pt-1">
                <span className="text-xs text-zinc-400 block">
                  Материал глины (MatCap)
                </span>
                <select
                  value={sculpting.config.clayMatcap}
                  onChange={(e) =>
                    sculpting.onChangeConfig({
                      clayMatcap: e.target.value as SculptMatcapId,
                    })
                  }
                  className="w-full bg-[#0f1013] border border-white/[0.09] rounded-lg px-2.5 py-1.5 text-xs text-zinc-100"
                >
                  {SCULPT_MATCAP_CATALOG.map((m) => (
                    <option key={m.id} value={m.id}>
                      {m.nameRu}
                    </option>
                  ))}
                </select>
              </div>
            </section>

            {/* Mesh Telemetry & One-Click Procedural Relief Test */}
            <section className="pt-3 border-t border-white/[0.07] space-y-2.5">
              <div className="grid grid-cols-2 gap-2 text-xs tabular-nums">
                <div className="bg-white/[0.025] rounded-lg px-2.5 py-2">
                  <span className="text-[10px] text-zinc-500 block">
                    Треугольники
                  </span>
                  <span className="font-mono font-semibold text-zinc-100">
                    {selectedPart.mesh.triangleCount.toLocaleString('ru-RU')}
                  </span>
                </div>
                <div className="bg-white/[0.025] rounded-lg px-2.5 py-2">
                  <span className="text-[10px] text-zinc-500 block">
                    Сшитые вершины
                  </span>
                  <span className="font-mono font-semibold text-fuchsia-300">
                    {selectedPart.mesh.weldedVertexCount.toLocaleString('ru-RU')}
                  </span>
                </div>
                <div className="bg-white/[0.025] rounded-lg px-2.5 py-2">
                  <span className="text-[10px] text-zinc-500 block">
                    Объём тела
                  </span>
                  <span className="font-mono font-semibold text-zinc-100">
                    {(selectedPart.mesh.volume * 1e6).toFixed(2)} см³
                  </span>
                </div>
                <div className="bg-white/[0.025] rounded-lg px-2.5 py-2">
                  <span className="text-[10px] text-zinc-500 block">
                    Открытые края
                  </span>
                  <span className="font-mono font-semibold text-emerald-400">
                    {selectedPart.mesh.boundaryEdgesCount}
                  </span>
                </div>
              </div>

              <button
                type="button"
                onClick={() => {
                  const bbox = selectedPart.mesh.boundingBox;
                  const cx = (bbox.min[0] + bbox.max[0]) * 0.5;
                  const cy = (bbox.min[1] + bbox.max[1]) * 0.5;
                  const cz = bbox.max[2];
                  const rx = Math.max(0.008, (bbox.max[0] - bbox.min[0]) * 0.22);
                  const ry = Math.max(0.008, (bbox.max[1] - bbox.min[1]) * 0.18);
                  sculpting.onCommitStroke([
                    {
                      position: [cx + rx * 0.6, cy + ry * 0.4, cz * 0.85],
                      normal: [0.35, 0.25, 0.9],
                      delta: [0.003, 0.004, 0.006],
                    },
                    {
                      position: [cx + rx * 0.8, cy, cz * 0.88],
                      normal: [0.45, 0.0, 0.89],
                      delta: [0.003, 0.0, 0.006],
                    },
                    {
                      position: [cx + rx * 0.6, cy - ry * 0.4, cz * 0.85],
                      normal: [0.35, -0.25, 0.9],
                      delta: [0.003, -0.004, 0.006],
                    },
                  ]);
                }}
                className="w-full py-2 px-3 rounded-lg bg-white/[0.05] hover:bg-white/[0.10] border border-white/[0.09] text-xs font-medium text-zinc-100 flex items-center justify-center gap-1.5 transition-colors cursor-pointer"
              >
                <Sparkles className="w-3.5 h-3.5 text-fuchsia-400" />
                <span>Нанести симметричный мазок-рельеф</span>
              </button>
            </section>

            {referenceViews && (
              <section className="pt-3 border-t border-white/[0.07]">
                <CadReferenceViewsPanel
                  referenceState={referenceViews.state}
                  onChangeReferenceState={referenceViews.onChangeState}
                  onRequestCaptureView={referenceViews.onRequestCaptureView}
                  lastCapturedFrame={referenceViews.lastCapturedFrame}
                  compact
                />
              </section>
            )}
          </div>
        )}

        {/* SECTION 1: MODELING & PROPERTIES */}
        {activeWorkbench === 'modeling' && selectedPart && (
          <>
            {/* Part Identity & Core Metrics */}
            <section className="space-y-3">
              <div>
                <h2 className="text-[13px] font-semibold text-zinc-100 truncate">
                  {selectedPart.name}
                </h2>
                <p className="text-[11px] text-zinc-400 mt-0.5">
                  {matSpec.name}
                </p>
              </div>

              {scene.onAssignPartColor && (
                <div className="bg-white/[0.025] rounded-lg px-3 py-2 space-y-2">
                  <div className="flex items-center justify-between gap-2">
                    <span className="text-[11px] text-zinc-400">Цвет детали</span>
                    <div className="flex items-center gap-2">
                      {selectedPart.colorHex && (
                        <button
                          type="button"
                          onClick={() =>
                            scene.onAssignPartColor?.(selectedPart.id, null)
                          }
                          className="text-[10px] text-zinc-400 hover:text-zinc-100 underline cursor-pointer"
                          title="Сбросить цвет к цвету материала"
                        >
                          По материалу
                        </button>
                      )}
                      <label className="flex items-center gap-1.5 cursor-pointer">
                        <input
                          type="color"
                          aria-label="Цвет детали"
                          value={(selectedPart.colorHex || matSpec.colorHex).slice(0, 7)}
                          onChange={(e) =>
                            scene.onAssignPartColor?.(
                              selectedPart.id,
                              e.target.value
                            )
                          }
                          className="w-5 h-5 rounded border border-white/15 bg-transparent cursor-pointer p-0"
                        />
                        <span className="text-[11px] font-mono text-zinc-300 uppercase">
                          {(selectedPart.colorHex || matSpec.colorHex).slice(0, 7)}
                        </span>
                      </label>
                    </div>
                  </div>
                  <div className="flex items-center justify-between gap-1">
                    {[
                      '#E53935',
                      '#F97316',
                      '#EAB308',
                      '#22C55E',
                      '#06B6D4',
                      '#3B82F6',
                      '#A855F7',
                      '#EC4899',
                      '#FFFFFF',
                      '#181A1F',
                    ].map((swatch) => {
                      const active =
                        selectedPart.colorHex?.toUpperCase() === swatch;
                      return (
                        <button
                          key={swatch}
                          type="button"
                          onClick={() =>
                            scene.onAssignPartColor?.(selectedPart.id, swatch)
                          }
                          aria-label={`Цвет ${swatch}`}
                          title={swatch}
                          style={{ backgroundColor: swatch }}
                          className={`w-4 h-4 rounded-full border transition-transform cursor-pointer ${
                            active
                              ? 'border-white scale-115 ring-1 ring-[#38bdf8]'
                              : 'border-white/20 hover:scale-110'
                          }`}
                        />
                      );
                    })}
                  </div>
                </div>
              )}

              <div className="grid grid-cols-2 gap-2.5 tabular-nums">
                <div className="bg-white/[0.025] rounded-lg px-3 py-2">
                  <span className="text-[11px] text-zinc-500 block">Масса</span>
                  <span className="text-sm font-mono font-semibold text-zinc-100">
                    {formatMassMetric(selectedPart.mesh.mass)}
                  </span>
                </div>

                <div className="bg-white/[0.025] rounded-lg px-3 py-2">
                  <span className="text-[11px] text-zinc-500 block">Объём</span>
                  <span className="text-sm font-mono font-semibold text-[#38bdf8]">
                    {(selectedPart.mesh.volume * 1e6).toFixed(2)} см³
                  </span>
                </div>

                <div className="bg-white/[0.025] rounded-lg px-3 py-2">
                  <span className="text-[11px] text-zinc-500 block">Площадь</span>
                  <span className="text-sm font-mono font-semibold text-zinc-100">
                    {(selectedPart.mesh.surfaceArea * 1e4).toFixed(1)} см²
                  </span>
                </div>

                <div className="bg-white/[0.025] rounded-lg px-3 py-2">
                  <span className="text-[11px] text-zinc-500 block">Полигоны</span>
                  <span className="text-sm font-mono font-semibold text-zinc-100">
                    {selectedPart.mesh.triangleCount.toLocaleString('ru-RU')}
                  </span>
                </div>
              </div>

              <div className="space-y-1.5 pt-1 border-t border-white/[0.06] text-xs tabular-nums">
                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-500">Габариты</span>
                  <span className="font-mono text-zinc-200 text-[11px]">
                    {formatBoundingBoxMm(
                      selectedPart.mesh.boundingBox.min,
                      selectedPart.mesh.boundingBox.max
                    )}
                  </span>
                </div>
                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-500">Центр масс</span>
                  <span className="font-mono text-zinc-300 text-[11px]">
                    {selectedPart.mesh.centerOfMass
                      .map((v) => {
                        const mm = v * 1000;
                        return Math.abs(mm) < 0.05 ? '0.0' : mm.toFixed(1);
                      })
                      .join(', ')}{' '}
                    мм
                  </span>
                </div>
              </div>
            </section>

            {/* Collapsible Advanced Topology & Planar Faces */}
            <section className="pt-3 border-t border-white/[0.06]">
              <button
                type="button"
                onClick={() => setTopologyExpanded((prev) => !prev)}
                aria-expanded={topologyExpanded}
                data-testid="topology-disclosure-btn"
                className="w-full flex items-center justify-between py-1 text-left text-xs font-medium text-zinc-300 hover:text-white transition-colors cursor-pointer"
              >
                <span className="flex items-center gap-1.5">
                  {topologyExpanded ? (
                    <ChevronDown className="w-3.5 h-3.5 text-zinc-400" />
                  ) : (
                    <ChevronRight className="w-3.5 h-3.5 text-zinc-400" />
                  )}
                  <span>
                    Топология и плоские грани (
                    {selectedPart.mesh.detectedPlanarFaces.length})
                  </span>
                </span>
                <span className="text-[11px] font-mono text-emerald-400">
                  g={selectedPart.mesh.eulerGenus}
                </span>
              </button>

              {topologyExpanded && (
                <div className="mt-2.5 space-y-3">
                  <div className="grid grid-cols-2 gap-x-3 gap-y-1.5 text-[11px] font-mono tabular-nums bg-white/[0.025] rounded-lg p-2.5">
                    <div className="flex justify-between">
                      <span className="text-zinc-500 font-sans">Вершины</span>
                      <span className="text-zinc-200">
                        {selectedPart.mesh.weldedVertexCount}
                      </span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-zinc-500 font-sans">Рёбра</span>
                      <span className="text-zinc-200">
                        {selectedPart.mesh.uniqueEdgeCount}
                      </span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-zinc-500 font-sans">Края</span>
                      <span
                        className={
                          selectedPart.mesh.boundaryEdgesCount === 0
                            ? 'text-emerald-400'
                            : 'text-amber-400'
                        }
                      >
                        {selectedPart.mesh.boundaryEdgesCount}
                      </span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-zinc-500 font-sans">Не-маниф.</span>
                      <span
                        className={
                          selectedPart.mesh.nonManifoldEdgesCount === 0
                            ? 'text-emerald-400'
                            : 'text-rose-400'
                        }
                      >
                        {selectedPart.mesh.nonManifoldEdgesCount}
                      </span>
                    </div>
                    <div className="col-span-2 flex justify-between pt-1 border-t border-white/[0.06]">
                      <span className="text-zinc-500 font-sans">
                        Характеристика Эйлера
                      </span>
                      <span className="text-zinc-300">
                        χ = {selectedPart.mesh.eulerCharacteristic}
                      </span>
                    </div>
                  </div>

                  {selectedPart.mesh.detectedPlanarFaces.length > 0 && (
                    <div className="space-y-1 max-h-56 overflow-y-auto pr-0.5">
                      {selectedPart.mesh.detectedPlanarFaces.map((face) => (
                        <div
                          key={face.id}
                          className="flex items-center justify-between px-2.5 py-1.5 rounded-md bg-white/[0.02] text-[11px] font-mono tabular-nums"
                        >
                          <div className="truncate">
                            <span className="text-[#38bdf8] mr-2">
                              {face.id}
                            </span>
                            <span className="text-zinc-500">
                              [{face.normal.join(', ')}]
                            </span>
                          </div>
                          <span className="text-zinc-300 shrink-0 ml-2">
                            {(face.area * 1e4).toFixed(2)} см²
                          </span>
                        </div>
                      ))}
                    </div>
                  )}
                </div>
              )}
            </section>

            {referenceViews && (
              <section className="pt-3 border-t border-white/[0.07]">
                <CadReferenceViewsPanel
                  referenceState={referenceViews.state}
                  onChangeReferenceState={referenceViews.onChangeState}
                  onRequestCaptureView={referenceViews.onRequestCaptureView}
                  lastCapturedFrame={referenceViews.lastCapturedFrame}
                  compact
                />
              </section>
            )}
          </>
        )}

        {/* SECTION 2: FEA STRUCTURAL LOADS & RESULTS */}
        {activeWorkbench === 'fea' && (
          <div className="space-y-4">
            <section className="space-y-3">
              <div className="text-xs font-medium text-zinc-300">
                Быстрые сценарии нагрузки
              </div>

              <div className="grid grid-cols-2 gap-1.5">
                {FEA_QUICK_LOAD_PRESETS.map((preset, idx) => (
                  <button
                    key={preset.id}
                    type="button"
                    onClick={() => {
                      setFixedRegion(preset.fixedRegion);
                      setLoadRegion(preset.loadRegion);
                      setForceX(preset.forceVector[0]);
                      setForceY(preset.forceVector[1]);
                      setForceZ(preset.forceVector[2]);
                      onRunFeaAnalysis([
                        { region: preset.fixedRegion, type: 'fixed' },
                        {
                          region: preset.loadRegion,
                          type: 'force',
                          forceVector: preset.forceVector,
                        },
                      ]);
                    }}
                    className={`text-left px-2.5 py-2 rounded-lg bg-white/[0.03] hover:bg-white/[0.07] border border-white/[0.07] text-[11px] text-zinc-200 transition-colors cursor-pointer truncate ${
                      idx === 0 && FEA_QUICK_LOAD_PRESETS.length % 2 === 1
                        ? 'col-span-2'
                        : ''
                    }`}
                  >
                    {preset.label}
                  </button>
                ))}
              </div>

              <div className="space-y-2.5 pt-2 border-t border-white/[0.06] text-xs">
                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-400">Опора (u = 0)</span>
                  <select
                    value={fixedRegion}
                    onChange={(e) => setFixedRegion(e.target.value as any)}
                    className="bg-[#181b21] border border-white/[0.09] rounded-md px-2 py-1 text-xs text-zinc-100 focus:outline-none focus:border-[#38bdf8]"
                  >
                    <option value="min_x">Левый торец (−X)</option>
                    <option value="max_x">Правый торец (+X)</option>
                    <option value="min_y">Нижняя грань (−Y)</option>
                    <option value="max_y">Верхняя грань (+Y)</option>
                    <option value="min_z">Задняя грань (−Z)</option>
                    <option value="max_z">Передняя грань (+Z)</option>
                  </select>
                </div>

                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-400">Точка силы</span>
                  <select
                    value={loadRegion}
                    onChange={(e) => setLoadRegion(e.target.value as any)}
                    className="bg-[#181b21] border border-white/[0.09] rounded-md px-2 py-1 text-xs text-zinc-100 focus:outline-none focus:border-[#38bdf8]"
                  >
                    <option value="max_x">Правый торец (+X)</option>
                    <option value="max_y">Верхняя грань (+Y)</option>
                    <option value="min_x">Левый торец (−X)</option>
                    <option value="min_y">Нижняя грань (−Y)</option>
                    <option value="max_z">Передняя грань (+Z)</option>
                    <option value="min_z">Задняя грань (−Z)</option>
                  </select>
                </div>

                <div className="space-y-1.5 pt-1">
                  <span className="text-[11px] text-zinc-400 block">
                    Вектор силы F (Н)
                  </span>
                  <div className="grid grid-cols-3 gap-2 font-mono text-xs">
                    <div>
                      <label className="text-[10px] text-zinc-500 block mb-0.5">
                        Fx
                      </label>
                      <input
                        type="number"
                        value={forceX}
                        onChange={(e) =>
                          setForceX(parseFloat(e.target.value) || 0)
                        }
                        className="w-full bg-[#181b21] border border-white/[0.09] rounded-md px-2 py-1 text-zinc-100 tabular-nums focus:outline-none focus:border-[#38bdf8]"
                      />
                    </div>
                    <div>
                      <label className="text-[10px] text-zinc-500 block mb-0.5">
                        Fy
                      </label>
                      <input
                        type="number"
                        value={forceY}
                        onChange={(e) =>
                          setForceY(parseFloat(e.target.value) || 0)
                        }
                        className="w-full bg-[#181b21] border border-white/[0.09] rounded-md px-2 py-1 text-zinc-100 tabular-nums focus:outline-none focus:border-[#38bdf8]"
                      />
                    </div>
                    <div>
                      <label className="text-[10px] text-zinc-500 block mb-0.5">
                        Fz
                      </label>
                      <input
                        type="number"
                        value={forceZ}
                        onChange={(e) =>
                          setForceZ(parseFloat(e.target.value) || 0)
                        }
                        className="w-full bg-[#181b21] border border-white/[0.09] rounded-md px-2 py-1 text-zinc-100 tabular-nums focus:outline-none focus:border-[#38bdf8]"
                      />
                    </div>
                  </div>
                </div>
              </div>

              <button
                type="button"
                onClick={() =>
                  onRunFeaAnalysis([
                    { region: fixedRegion, type: 'fixed' },
                    {
                      region: loadRegion,
                      type: 'force',
                      forceVector: [forceX, forceY, forceZ],
                    },
                  ])
                }
                className="w-full py-2 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] font-semibold text-xs flex items-center justify-center gap-1.5 transition-colors cursor-pointer"
              >
                <Sparkles className="w-3.5 h-3.5" />
                <span>Рассчитать прочность</span>
              </button>
            </section>

            {feaResult ? (
              <section className="pt-4 border-t border-white/[0.07] space-y-3 text-xs tabular-nums">
                <div className="flex items-center justify-between">
                  <span className="font-medium text-zinc-100">
                    Результаты МКЭ
                  </span>
                  <span
                    className={`text-[11px] font-semibold ${
                      feaResult.status === 'SAFE'
                        ? 'text-emerald-400'
                        : feaResult.status === 'WARNING_HIGH_STRESS'
                          ? 'text-amber-400'
                          : 'text-rose-400'
                    }`}
                  >
                    {feaResult.status === 'SAFE'
                      ? 'В норме'
                      : feaResult.status === 'WARNING_HIGH_STRESS'
                        ? 'Высокая нагрузка'
                        : 'Превышен предел'}
                  </span>
                </div>

                {/* Stress vs Yield Bar */}
                <div className="space-y-1.5">
                  <div className="flex justify-between text-[11px] font-mono">
                    <span className="text-zinc-400 font-sans">
                      Мизес / σy
                    </span>
                    <span className="text-zinc-100">
                      {feaResult.maxVonMisesMPa.toFixed(1)} /{' '}
                      {feaResult.yieldStrengthMPa.toFixed(0)} МПа
                    </span>
                  </div>
                  <div className="w-full h-1.5 bg-white/[0.06] rounded-full overflow-hidden">
                    <div
                      className={`h-full rounded-full transition-all ${
                        feaResult.status === 'SAFE'
                          ? 'bg-emerald-400'
                          : feaResult.status === 'WARNING_HIGH_STRESS'
                            ? 'bg-amber-400'
                            : 'bg-rose-500'
                      }`}
                      style={{
                        width: `${Math.min(
                          100,
                          Math.max(
                            5,
                            (feaResult.maxVonMisesMPa /
                              Math.max(1, feaResult.yieldStrengthMPa)) *
                              100
                          )
                        )}%`,
                      }}
                    />
                  </div>
                </div>

                <div className="space-y-1.5 font-mono text-[11px]">
                  <div className="flex justify-between">
                    <span className="text-zinc-500 font-sans">
                      Макс. напряжение
                    </span>
                    <span className="text-rose-400 font-semibold">
                      {feaResult.maxVonMisesMPa.toFixed(2)} МПа
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-zinc-500 font-sans">
                      Макс. прогиб
                    </span>
                    <span className="text-[#38bdf8]">
                      {feaResult.maxDisplacementMm.toFixed(4)} мм
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-zinc-500 font-sans">
                      Запас прочности
                    </span>
                    <span className="text-emerald-400 font-semibold">
                      {feaResult.safetyFactor.toFixed(2)}
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-zinc-500 font-sans">
                      Элементов TET4
                    </span>
                    <span className="text-zinc-300">
                      {feaResult.tetrahedraCount.toLocaleString('ru-RU')}
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-zinc-500 font-sans">
                      Время расчёта
                    </span>
                    <span className="text-zinc-400">
                      {feaResult.solveTimeMs.toFixed(1)} мс
                    </span>
                  </div>
                </div>

                {feaResult.kirschMetrics && (
                  <div className="bg-white/[0.03] border border-[#38bdf8]/25 rounded-lg p-3 space-y-2 text-[11px] font-mono">
                    <div className="flex items-center justify-between">
                      <span className="text-[#38bdf8] font-sans font-medium">
                        Концентратор Кирша
                      </span>
                      <span className="text-[#38bdf8] font-semibold">
                        Kt ≈ {feaResult.kirschMetrics.theoreticalKtGross}
                      </span>
                    </div>
                    <div className="space-y-1 text-zinc-300">
                      <div className="flex justify-between">
                        <span className="text-zinc-500 font-sans">σ₀ брутто</span>
                        <span>
                          {feaResult.kirschMetrics.grossNominalStressMPa.toFixed(1)} МПа
                        </span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-zinc-500 font-sans">σ нетто</span>
                        <span className="text-[#38bdf8]">
                          {feaResult.kirschMetrics.netNominalStressMPa.toFixed(1)} МПа
                        </span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-zinc-500 font-sans">Пик Howland</span>
                        <span>
                          {feaResult.kirschMetrics.theoreticalPeakStressMPa.toFixed(1)} МПа
                        </span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-zinc-500 font-sans">МКЭ Kt</span>
                        <span className="text-rose-400 font-semibold">
                          {feaResult.kirschMetrics.feaKtGross.toFixed(3)}
                        </span>
                      </div>
                    </div>
                  </div>
                )}
              </section>
            ) : (
              <p className="text-xs text-zinc-500 leading-relaxed pt-2 border-t border-white/[0.06]">
                Выберите типовую нагрузку или нажмите «Рассчитать прочность», чтобы построить эпюру напряжений.
              </p>
            )}
          </div>
        )}

        {/* SECTION 3: KINEMATICS & DESTRUCTION SIMULATION */}
        {activeWorkbench === 'simulation' &&
          simulationSubMode === 'destruction' &&
          destruction && (
            <CadDestructionPanel
              bake={destruction.bake}
              visual={destruction.visual}
              rustBridge={rustBridge}
              actions={destruction.actions}
            />
          )}

        {activeWorkbench === 'simulation' &&
          simulationSubMode !== 'destruction' && (
            <div className="space-y-5">
              <section className="space-y-3">
                <div className="flex items-center justify-between">
                  <span className="text-xs font-medium text-zinc-200">
                    Кинематика сборки
                  </span>
                  <span
                    className={`text-[11px] font-medium ${
                      isSimulatingPhysics ? 'text-emerald-400' : 'text-zinc-500'
                    }`}
                  >
                    {isSimulatingPhysics ? 'Запущено' : 'Пауза'}
                  </span>
                </div>

                <div className="flex items-center gap-2">
                  {onTogglePhysics && (
                    <button
                      type="button"
                      onClick={onTogglePhysics}
                      className={`flex-1 py-2 rounded-lg font-semibold text-xs flex items-center justify-center gap-1.5 transition-colors cursor-pointer ${
                        isSimulatingPhysics
                          ? 'bg-emerald-500 text-[#0b0d12]'
                          : 'bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12]'
                      }`}
                    >
                      {isSimulatingPhysics ? (
                        <>
                          <Pause className="w-3.5 h-3.5 fill-current" />
                          <span>Пауза</span>
                        </>
                      ) : (
                        <>
                          <Play className="w-3.5 h-3.5 fill-current" />
                          <span>Запустить</span>
                        </>
                      )}
                    </button>
                  )}

                  {onResetPhysics && (
                    <button
                      type="button"
                      onClick={onResetPhysics}
                      title="Сбросить углы"
                      className="px-3 py-2 rounded-lg bg-white/[0.04] hover:bg-white/[0.08] border border-white/[0.07] text-zinc-300 text-xs flex items-center gap-1.5 cursor-pointer"
                    >
                      <RotateCcw className="w-3.5 h-3.5" />
                      <span>Сброс</span>
                    </button>
                  )}
                </div>

                <div className="grid grid-cols-2 gap-2.5 text-xs tabular-nums">
                  <div className="bg-white/[0.025] rounded-lg px-3 py-2">
                    <span className="text-[11px] text-zinc-500 block">
                      Звеньев
                    </span>
                    <span className="font-mono font-semibold text-zinc-100">
                      {parts.length}
                    </span>
                  </div>
                  <div className="bg-white/[0.025] rounded-lg px-3 py-2">
                    <span className="text-[11px] text-zinc-500 block">
                      Шарниров
                    </span>
                    <span className="font-mono font-semibold text-emerald-400">
                      {joints.length}
                    </span>
                  </div>
                </div>
              </section>

              {/* Joint Telemetry */}
              <section className="pt-4 border-t border-white/[0.06] space-y-2.5">
                <span className="text-xs font-medium text-zinc-300 block">
                  Шарниры и передачи
                </span>

                {joints.length === 0 ? (
                  <p className="text-xs text-zinc-500">Нет активных шарниров.</p>
                ) : (
                  <div className="space-y-2">
                    {joints.map((j) => {
                      const deg = ((j.currentAngleRad * 180) / Math.PI) % 360;
                      const omegaRadS = (j.motorSpeedRpm * 2 * Math.PI) / 60;
                      return (
                        <div
                          key={j.id}
                          className="bg-white/[0.025] rounded-lg p-2.5 text-[11px] font-mono space-y-1 tabular-nums"
                        >
                          <div className="flex items-center justify-between">
                            <span className="font-sans text-xs font-medium text-zinc-100 truncate">
                              {j.name}
                            </span>
                            <span className="text-[#38bdf8] text-[10px]">
                              {j.type}
                            </span>
                          </div>
                          <div className="flex justify-between text-zinc-400">
                            <span className="font-sans">Угол θ</span>
                            <span className="text-emerald-400">
                              {deg.toFixed(1)}°
                            </span>
                          </div>
                          <div className="flex justify-between text-zinc-400">
                            <span className="font-sans">Скорость ω</span>
                            <span className="text-amber-300">
                              {j.motorSpeedRpm} об/мин ({omegaRadS.toFixed(1)} рад/с)
                            </span>
                          </div>
                          {j.gearRatio !== undefined && (
                            <div className="flex justify-between text-zinc-400">
                              <span className="font-sans">Передача</span>
                              <span className="text-[#38bdf8]">
                                i = -{j.gearRatio}
                              </span>
                            </div>
                          )}
                        </div>
                      );
                    })}
                  </div>
                )}
              </section>

              {/* Assembly Bodies Pose */}
              <section className="pt-4 border-t border-white/[0.06] space-y-2">
                <span className="text-xs font-medium text-zinc-300 block">
                  Положение звеньев
                </span>
                <div className="space-y-1.5">
                  {parts.map((p) => (
                    <div
                      key={p.id}
                      className="bg-white/[0.025] rounded-lg px-2.5 py-2 text-[11px] font-mono tabular-nums space-y-0.5"
                    >
                      <div className="flex justify-between text-zinc-200 font-sans font-medium">
                        <span className="truncate">{p.name}</span>
                        <span className="text-zinc-500 font-mono">
                          {formatMassMetric(p.mesh.mass)}
                        </span>
                      </div>
                      <div className="flex justify-between text-zinc-400">
                        <span>
                          [{p.position.map((v) => (v * 1000).toFixed(1)).join(', ')}] мм
                        </span>
                        <span className="text-[#38bdf8]">
                          {((p.rotation[2] * 180) / Math.PI).toFixed(1)}°
                        </span>
                      </div>
                    </div>
                  ))}
                </div>
              </section>
            </div>
          )}

        {/* SECTION 4: OPTIMIZER CBO, MCP CONSOLE & WGPU QA */}
        {activeWorkbench === 'optimizer' && (
          <>
            {optimizerSubTab === 'optimizer' && (
              <CadQueryOptimizerPanel
                selectedPart={selectedPart}
                quality={quality}
                density={matSpec.density}
                endpointUrl={rustBridge?.endpointUrl}
                onApplyOptimizedDag={(partId, optimizedDag) => {
                  if (onApplyOptimizedDag) {
                    onApplyOptimizedDag(partId, optimizedDag);
                  } else {
                    onExecuteMcpTool('optimize_feature_tree', {
                      part_id: partId,
                      apply_best_plan: true,
                    });
                  }
                }}
                onLoadUnoptimizedScenario={(scenario) => {
                  onLoadUnoptimizedScenario?.(scenario);
                }}
              />
            )}

            {optimizerSubTab === 'mcp' && (
              <div className="space-y-4">
                <div className="flex items-center justify-between">
                  <span className="text-xs font-medium text-zinc-200">
                    Консоль MCP (JSON-RPC)
                  </span>
                  <span className="text-[11px] font-mono text-zinc-500">
                    {toolsCatalog.length} инстр.
                  </span>
                </div>

                <div className="space-y-2.5">
                  <div className="flex items-center gap-1 overflow-x-auto pb-1">
                    {[
                      'All',
                      'Lifecycle',
                      'Features & CSG',
                      'Geometry & Mesh',
                      'Physics & Kinematics',
                      'FEA Structural',
                      'Viewport & IO',
                    ].map((cat) => (
                      <button
                        key={cat}
                        type="button"
                        onClick={() => setSelectedCategory(cat)}
                        className={`px-2 py-1 rounded-md text-[10px] font-medium whitespace-nowrap cursor-pointer transition-colors ${
                          selectedCategory === cat
                            ? 'bg-white/[0.12] text-white'
                            : 'text-zinc-400 hover:text-zinc-200 hover:bg-white/[0.04]'
                        }`}
                      >
                        {cat}
                      </button>
                    ))}
                  </div>

                  <select
                    aria-label="Выбор MCP инструмента"
                    value={selectedToolName}
                    onChange={(e) => handleSelectTool(e.target.value)}
                    className="w-full bg-[#181b21] border border-white/[0.09] rounded-lg px-2.5 py-1.5 text-xs font-mono text-amber-300 focus:outline-none focus:border-[#38bdf8]"
                  >
                    {filteredTools.map((tool) => (
                      <option key={tool.name} value={tool.name}>
                        {tool.name} ({tool.category})
                      </option>
                    ))}
                  </select>

                  <p className="text-[11px] text-zinc-400 leading-snug">
                    {
                      toolsCatalog.find((t) => t.name === selectedToolName)
                        ?.description
                    }
                  </p>

                  <textarea
                    rows={6}
                    value={toolParamsJson}
                    onChange={(e) => setToolParamsJson(e.target.value)}
                    className="w-full bg-[#0f1013] border border-white/[0.08] rounded-lg p-2.5 text-[11px] font-mono text-zinc-200 focus:outline-none focus:border-[#38bdf8]"
                  />

                  {jsonError && (
                    <div className="text-[11px] text-rose-400 flex items-center gap-1.5">
                      <AlertTriangle className="w-3.5 h-3.5 shrink-0" />
                      <span>{jsonError}</span>
                    </div>
                  )}

                  <button
                    type="button"
                    onClick={handleRunMcp}
                    className="w-full py-2 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] font-semibold text-xs flex items-center justify-center gap-1.5 transition-colors cursor-pointer"
                  >
                    <Play className="w-3.5 h-3.5 fill-current" />
                    <span>Выполнить</span>
                  </button>
                </div>

                {/* Execution Log */}
                <div className="pt-3 border-t border-white/[0.06] space-y-2">
                  <span className="text-xs font-medium text-zinc-300 block">
                    Журнал вызовов ({mcpHistory.length})
                  </span>
                  {mcpHistory.slice(0, 6).map((item) => (
                    <div
                      key={item.id}
                      className={`bg-white/[0.025] border rounded-lg p-2.5 text-[10px] font-mono space-y-1.5 ${
                        item.status === 'error'
                          ? 'border-rose-500/40'
                          : 'border-white/[0.06]'
                      }`}
                    >
                      <div className="flex items-center justify-between">
                        <span
                          className={
                            item.status === 'error'
                              ? 'text-rose-400 font-semibold'
                              : 'text-[#38bdf8] font-semibold'
                          }
                        >
                          {item.toolName}
                        </span>
                        <span className="text-emerald-400">
                          {item.durationMs} мс
                        </span>
                      </div>
                      <pre className="text-zinc-400 overflow-x-auto max-h-24 text-[10px] bg-[#0f1013] p-2 rounded">
                        {JSON.stringify(item.response, null, 2)}
                      </pre>
                    </div>
                  ))}
                </div>
              </div>
            )}

            {optimizerSubTab === 'qa' && (
              <div className="space-y-4">
                <section className="space-y-2.5">
                  <div className="flex items-center justify-between">
                    <div className="flex items-center gap-1.5 text-xs font-medium text-zinc-200">
                      <ImageIcon className="w-3.5 h-3.5 text-[#38bdf8]" />
                      <span>Эталоны Windows WGPU</span>
                    </div>
                    <span className="text-[11px] font-mono text-emerald-400">
                      {currentArtifact.bugRef}
                    </span>
                  </div>

                  <select
                    value={selectedArtifactIdx}
                    onChange={(e) =>
                      setSelectedArtifactIdx(Number(e.target.value))
                    }
                    className="w-full bg-[#181b21] border border-white/[0.09] rounded-lg px-2.5 py-1.5 text-xs text-zinc-100 focus:outline-none focus:border-[#38bdf8]"
                  >
                    {WINDOWS_WGPU_ARTIFACTS.map((art, i) => (
                      <option key={art.id} value={i}>
                        {art.title}
                      </option>
                    ))}
                  </select>

                  <div className="grid grid-cols-5 gap-1 p-0.5 rounded-lg bg-white/[0.03] border border-white/[0.06]">
                    {currentArtifact.modes.map((m) => (
                      <button
                        key={m}
                        type="button"
                        onClick={() => setSelectedArtifactShader(m)}
                        className={`py-1 rounded-md text-[10px] font-mono cursor-pointer transition-colors ${
                          selectedArtifactShader === m
                            ? 'bg-white/[0.12] text-white font-semibold'
                            : 'text-zinc-400 hover:text-zinc-200'
                        }`}
                      >
                        {m === 'boundary_edges' ? 'edges' : m.slice(0, 5)}
                      </button>
                    ))}
                  </div>

                  <QaArtifactPreview
                    artifactImgUrl={artifactImgUrl}
                    title={currentArtifact.title}
                    shaderMode={selectedArtifactShader}
                    imgError={imgError}
                    onImageError={() => setImgError(true)}
                    onImageLoad={() => setImgError(false)}
                  />

                  {onSyncWithWindowsArtifact && (
                    <button
                      type="button"
                      onClick={() =>
                        onSyncWithWindowsArtifact(
                          currentArtifact.presetId,
                          selectedArtifactShader
                        )
                      }
                      className="w-full py-2 rounded-lg bg-white/[0.06] hover:bg-white/[0.10] text-zinc-100 border border-white/[0.08] text-xs font-medium flex items-center justify-center gap-1.5 cursor-pointer transition-colors"
                    >
                      <ExternalLink className="w-3.5 h-3.5 text-[#38bdf8]" />
                      <span>Синхронизировать с 3D окном</span>
                    </button>
                  )}
                </section>

                {/* Topological Audit Runner */}
                <section className="pt-4 border-t border-white/[0.06] space-y-2">
                  <div className="flex items-center justify-between">
                    <div className="flex items-center gap-1.5 text-xs font-medium text-emerald-400">
                      <CheckCircle2 className="w-3.5 h-3.5" />
                      <span>Проверка сетки</span>
                    </div>
                    <button
                      type="button"
                      onClick={() =>
                        onExecuteMcpTool('validate_mesh', { part_id: 'active' })
                      }
                      className="px-2.5 py-1 rounded-md bg-emerald-500/15 hover:bg-emerald-500/25 text-emerald-300 font-medium text-[11px] cursor-pointer transition-colors"
                    >
                      Проверить
                    </button>
                  </div>
                  <p className="text-[11px] text-zinc-400 leading-relaxed">
                    Доступно {toolsCatalog.length} UI ({RUST_MCP_TOOLS_COUNT} Rust) инструментов в ядре MCP.
                  </p>
                </section>
              </div>
            )}
          </>
        )}
      </div>
    </aside>
  );
};
