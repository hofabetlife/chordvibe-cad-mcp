import React, { useEffect, useRef, useState } from 'react';
import {
  AlertTriangle,
  Box,
  Brush,
  Camera,
  CheckCircle2,
  Download,
  Flame,
  FolderOpen,
  HelpCircle,
  PanelRight,
  Pause,
  Play,
  Radio,
  RotateCcw,
  Save,
  Scissors,
  SlidersHorizontal,
  Trash2,
} from 'lucide-react';
import {
  CadPart,
  ProjectionMode,
  QualityPreset,
  RenderMode,
  SectionPlaneConfig,
  ViewportLayout,
} from '../types/cad';
import type {
  DestructionActions,
  DestructionBakeState,
  DestructionPlaybackState,
  DestructionVisualState,
  FeaBundle,
  SceneBundle,
  ViewportDisplayActions,
} from '../types/ui_contracts';
import {
  CadViewport3D,
  type CaptureViewportOptions,
  type CaptureViewportResult,
  type ViewportReferenceViewsBundle,
} from './CadViewport3D';
import { CadDestructionTimeline } from './CadDestructionTimeline';
import { ShortcutsHelpModal } from './ShortcutsHelpModal';
import {
  EMPTY_SCENE_PRESET_ID,
  MCP_LIVE_PRESET_ID,
  type LivePhysicsSimulation,
  type LiveSceneSnapshot,
} from '../cad/live_sync_adapter';
import {
  hasPlayablePhysicsSimulation,
  resolvePhysicsPlaybackDurationSec,
} from '../cad/live_physics_playback';
import { formatBoundingBoxMm } from '../cad/ui_formatters';
import { triggerDownloadDataUrl } from '../hooks/useCadWorkspaceActions';

export interface PreviewWindowViewProps {
  activePreset: string;
  liveSnapshot: LiveSceneSnapshot | null;
  liveSyncEnabled: boolean;
  livePhysicsSimulation?: LivePhysicsSimulation | null;
  livePhysicsTimeSec?: number;
  onSeekLivePhysicsTime?: (timeSec: number) => void;
  onResetLivePhysics?: () => void;
  renderMode: RenderMode;
  projectionMode: ProjectionMode;
  viewportLayout: ViewportLayout;
  showCadEdges: boolean;
  showForceVectors?: boolean;
  sectionPlane?: SectionPlaneConfig;
  quality: QualityPreset;
  isSimulatingPhysics: boolean;
  hasCompiledStlMapping: boolean;
  useCompiledRustStl: boolean;
  parts: CadPart[];
  selectedPart?: CadPart;
  selectedPartId: string;
  fitTrigger: number;
  activeWindowsArtifactUrl?: string | null;
  isHelpOpen: boolean;
  toastBanner: { type: 'success' | 'error'; text: string } | null;
  sceneBundle: SceneBundle & { onSelectPart: (id: string) => void };
  viewportDisplayActions: ViewportDisplayActions;
  feaBundle: FeaBundle;
  viewportDestructionProps: {
    cache: DestructionBakeState['cache'];
    frameIndex: number;
    visual: DestructionVisualState;
    onChangeFieldMode: DestructionActions['onChangeFieldMode'];
    onChangeDeformScale: DestructionActions['onChangeDeformScale'];
  };
  viewportCallbacks: {
    onFpsUpdate: (fps: number) => void;
    onRegisterCapture: (
      fn: (options?: CaptureViewportOptions) => string | null,
      richFn?: (options?: CaptureViewportOptions) => CaptureViewportResult | null
    ) => void;
  };
  referenceViewsBundle: ViewportReferenceViewsBundle;
  destructionBakeState: DestructionBakeState;
  destructionPlaybackState: DestructionPlaybackState;
  destructionVisualState: DestructionVisualState;
  destructionActions: DestructionActions;
  captureFnRef: React.MutableRefObject<
    ((options?: CaptureViewportOptions) => string | null) | null
  >;
  onSelectPreset: (presetId: string) => Promise<void> | void;
  onChangeRenderMode: (mode: RenderMode) => void;
  onToggleProjectionMode: () => void;
  onToggleSimulatingPhysics: () => void;
  onFitCamera: () => void;
  onChangeQuality: (q: QualityPreset) => void;
  onToggleCadEdges: () => void;
  onToggleLiveSync: () => Promise<void> | void;
  onToggleRustStlSource: () => void;
  onExecuteMcpTool: (toolName: string, params: Record<string, any>) => void;
  onOpenHelp: () => void;
  onCloseHelp: () => void;
  onOpenSculptingMode: () => void;
  onOpenDestructionMode: () => void;
  onSwitchToStudioIde: () => void;
  onBakeDestructionCache: () => void;
  onClearScene?: () => void;
  onSaveProject?: () => void;
  onLoadProjectFile?: (file: File) => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Mode 1 (Default): Clean 3D Spatial Preview Window with minimal header,
 * view/sync settings popover, full-window viewport, and optional destruction timeline dock.
 */
export function PreviewWindowView({
  activePreset,
  liveSnapshot,
  liveSyncEnabled,
  livePhysicsSimulation = null,
  livePhysicsTimeSec = 0,
  onSeekLivePhysicsTime,
  onResetLivePhysics,
  renderMode,
  projectionMode,
  viewportLayout,
  showCadEdges,
  showForceVectors = true,
  sectionPlane,
  quality,
  isSimulatingPhysics,
  hasCompiledStlMapping,
  useCompiledRustStl,
  parts,
  selectedPart,
  selectedPartId,
  fitTrigger,
  activeWindowsArtifactUrl,
  isHelpOpen,
  toastBanner,
  sceneBundle,
  viewportDisplayActions,
  feaBundle,
  viewportDestructionProps,
  viewportCallbacks,
  referenceViewsBundle,
  destructionBakeState,
  destructionPlaybackState,
  destructionVisualState,
  destructionActions,
  captureFnRef,
  onSelectPreset,
  onChangeRenderMode,
  onToggleProjectionMode,
  onToggleSimulatingPhysics,
  onFitCamera,
  onChangeQuality,
  onToggleCadEdges,
  onToggleLiveSync,
  onToggleRustStlSource,
  onExecuteMcpTool,
  onOpenHelp,
  onCloseHelp,
  onOpenSculptingMode,
  onOpenDestructionMode,
  onSwitchToStudioIde,
  onBakeDestructionCache,
  onClearScene,
  onSaveProject,
  onLoadProjectFile,
  showToast,
}: PreviewWindowViewProps) {
  const [previewSettingsOpen, setPreviewSettingsOpen] = useState<boolean>(false);
  const previewSettingsRef = useRef<HTMLDivElement | null>(null);
  const projectFileInputRef = useRef<HTMLInputElement | null>(null);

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

  const showDestructionDock =
    Boolean(destructionBakeState.cache) ||
    destructionBakeState.isBaking ||
    Boolean(destructionBakeState.liveSolveStatus?.active) ||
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
            onChange={(e) => void onSelectPreset(e.target.value)}
            className="w-[180px] lg:w-[230px] xl:w-[260px] bg-[#16181d] hover:bg-[#1c1f26] text-zinc-100 text-xs px-2.5 py-1.5 rounded-lg border border-white/[0.08] focus:outline-none focus:border-[#38bdf8] cursor-pointer truncate"
          >
            <option value={MCP_LIVE_PRESET_ID}>
              {liveSnapshot && liveSnapshot.parts.length > 0
                ? `Live-сцена MCP (${liveSnapshot.parts.length})`
                : 'Live-сцена агента (MCP)'}
            </option>
            <option value={EMPTY_SCENE_PRESET_ID}>Пустая сцена</option>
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

          {onClearScene && (
            <button
              type="button"
              data-testid="preview-clear-scene-btn"
              onClick={onClearScene}
              aria-label="Очистить сцену"
              title="Очистить сцену от всего (удалить все детали, шарниры, МКЭ, симуляции и референсы)"
              className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-[#16181d] hover:bg-rose-500/15 text-zinc-400 hover:text-rose-300 border border-white/[0.08] hover:border-rose-500/35 cursor-pointer transition-colors shrink-0"
            >
              <Trash2 className="w-3.5 h-3.5 shrink-0" />
              <span className="hidden xl:inline">Очистить</span>
            </button>
          )}
        </div>

        {/* Center: Compact Viewport Controls + View Settings Popover */}
        <div className="flex items-center gap-1.5 shrink-0">
          <select
            aria-label="Режим отображения"
            value={renderMode}
            onChange={(e) => onChangeRenderMode(e.target.value as RenderMode)}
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
              onClick={onToggleProjectionMode}
              title="Переключить проекцию: Перспектива / Ортогональная (O)"
              className="px-2 py-1 rounded-md text-xs text-zinc-300 hover:text-white hover:bg-white/[0.07] cursor-pointer transition-colors"
            >
              {projectionMode === 'perspective' ? 'Персп.' : 'Орто'}
            </button>

            <button
              type="button"
              onClick={onToggleSimulatingPhysics}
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
              onClick={onFitCamera}
              aria-label="Сбросить камеру"
              title="Центрировать камеру (R)"
              className="p-1.5 rounded-md text-zinc-400 hover:text-white hover:bg-white/[0.07] cursor-pointer transition-colors"
            >
              <RotateCcw className="w-3.5 h-3.5" />
            </button>
          </div>

          {viewportDisplayActions.onChangeSectionPlane && (
            <button
              type="button"
              data-testid="preview-section-toggle-btn"
              aria-pressed={Boolean(sectionPlane?.enabled)}
              onClick={() =>
                viewportDisplayActions.onChangeSectionPlane?.((prev) => ({
                  ...prev,
                  enabled: !prev.enabled,
                }))
              }
              title="Включить / выключить плоскость сечения (разрез детали)"
              className={`px-2.5 py-1.5 rounded-lg border text-xs flex items-center gap-1.5 cursor-pointer transition-colors ${
                sectionPlane?.enabled
                  ? 'bg-orange-500/20 border-orange-400/50 text-orange-200'
                  : 'bg-[#16181d] hover:bg-[#1c1f26] border-white/[0.08] text-zinc-300'
              }`}
            >
              <Scissors className="w-3.5 h-3.5" />
              <span>Разрез</span>
            </button>
          )}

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
                        onClick={() => onChangeQuality(q.id)}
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
                    onClick={onToggleCadEdges}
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

                  {viewportDisplayActions.onToggleForceVectors && (
                    <button
                      type="button"
                      data-testid="preview-force-vectors-toggle"
                      onClick={viewportDisplayActions.onToggleForceVectors}
                      className="w-full flex items-center justify-between px-2 py-1.5 rounded-lg hover:bg-white/[0.05] text-xs text-zinc-300 cursor-pointer transition-colors"
                    >
                      <span>Векторы сил</span>
                      <span
                        className={`text-[11px] font-medium ${
                          showForceVectors ? 'text-orange-400' : 'text-zinc-500'
                        }`}
                      >
                        {showForceVectors ? 'Вкл' : 'Выкл'}
                      </span>
                    </button>
                  )}

                  <button
                    type="button"
                    onClick={() => void onToggleLiveSync()}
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
                      onClick={onToggleRustStlSource}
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
              onExecuteMcpTool('export_stl', {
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

          {onLoadProjectFile && (
            <>
              <input
                ref={projectFileInputRef}
                type="file"
                accept=".json,.mcpcad.json"
                className="hidden"
                onChange={(e) => {
                  const file = e.target.files?.[0];
                  if (file) {
                    onLoadProjectFile(file);
                    e.target.value = '';
                  }
                }}
              />
              <button
                type="button"
                onClick={() => projectFileInputRef.current?.click()}
                aria-label="Открыть проект"
                title="Открыть сохранённый проект (.mcpcad.json)"
                className="p-1.5 rounded-lg text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07] cursor-pointer transition-colors"
              >
                <FolderOpen className="w-4 h-4" />
              </button>
            </>
          )}

          {onSaveProject && (
            <button
              type="button"
              onClick={onSaveProject}
              aria-label="Сохранить проект"
              title="Сохранить проект целиком (.mcpcad.json)"
              className="p-1.5 rounded-lg text-[#7dd3fc] hover:text-white hover:bg-[#38bdf8]/20 cursor-pointer transition-colors"
            >
              <Save className="w-4 h-4" />
            </button>
          )}

          <button
            type="button"
            onClick={onOpenHelp}
            aria-label="Справка по управлению"
            title="Навигация и горячие клавиши (F1)"
            className="p-1.5 rounded-lg text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07] cursor-pointer transition-colors"
          >
            <HelpCircle className="w-4 h-4" />
          </button>

          <div className="h-4 w-px bg-white/[0.08] mx-0.5 shrink-0" />

          <button
            type="button"
            onClick={onOpenSculptingMode}
            data-testid="open-sculpting-btn"
            title="Открыть вкладку 3D-скульптинга (Z-Sculpt)"
            className="px-2.5 py-1.5 rounded-lg bg-amber-500/12 hover:bg-amber-500/20 border border-amber-500/25 text-xs font-medium text-amber-300 flex items-center gap-1.5 cursor-pointer transition-colors"
          >
            <Brush className="w-3.5 h-3.5 shrink-0" />
            <span>Скульптинг</span>
          </button>

          <button
            type="button"
            onClick={onOpenDestructionMode}
            title="Симуляция разрушения и деформаций"
            className="px-2.5 py-1.5 rounded-lg bg-orange-500/12 hover:bg-orange-500/20 border border-orange-500/25 text-xs font-medium text-orange-300 flex items-center gap-1.5 cursor-pointer transition-colors"
          >
            <Flame className="w-3.5 h-3.5 shrink-0" />
            <span>Разрушение</span>
          </button>

          <button
            type="button"
            onClick={onSwitchToStudioIde}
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
            showForceVectors,
            sectionPlane,
          }}
          displayActions={viewportDisplayActions}
          fea={feaBundle}
          physics={{
            liveSimulation: livePhysicsSimulation,
            liveTimeSec: livePhysicsTimeSec,
            isSimulating: isSimulatingPhysics,
          }}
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

        {/* Rigid-Body Physics Trajectory Scrubber Bar (MCP run_physics_simulation) */}
        {!showDestructionDock &&
          activePreset === MCP_LIVE_PRESET_ID &&
          hasPlayablePhysicsSimulation(livePhysicsSimulation) && (() => {
            const totalDur = Math.max(
              0.001,
              resolvePhysicsPlaybackDurationSec(livePhysicsSimulation)
            );
            const clampedT = Math.max(0, Math.min(totalDur, livePhysicsTimeSec));
            return (
              <div
                data-testid="live-physics-timeline"
                className={`absolute right-3 z-20 flex items-center gap-2.5 px-3 py-1.5 rounded-xl bg-[#121418]/85 backdrop-blur-md border border-white/[0.10] shadow-xl text-xs text-zinc-200 ${
                  parts.length > 1 ? 'bottom-14' : 'bottom-3'
                }`}
              >
                <button
                  type="button"
                  onClick={onToggleSimulatingPhysics}
                  aria-label={
                    isSimulatingPhysics
                      ? 'Пауза кинематики'
                      : 'Воспроизведение кинематики'
                  }
                  title={isSimulatingPhysics ? 'Пауза (P)' : 'Воспроизведение (P)'}
                  className={`p-1 rounded-md cursor-pointer transition-colors ${
                    isSimulatingPhysics
                      ? 'bg-emerald-500/20 text-emerald-300'
                      : 'bg-white/[0.06] text-zinc-200 hover:bg-white/[0.12]'
                  }`}
                >
                  {isSimulatingPhysics ? (
                    <Pause className="w-3.5 h-3.5" />
                  ) : (
                    <Play className="w-3.5 h-3.5" />
                  )}
                </button>
                {onResetLivePhysics && (
                  <button
                    type="button"
                    onClick={onResetLivePhysics}
                    aria-label="Сбросить симуляцию к t=0"
                    title="В начало (t = 0)"
                    className="p-1 rounded-md text-zinc-400 hover:text-white hover:bg-white/[0.08] cursor-pointer transition-colors"
                  >
                    <RotateCcw className="w-3.5 h-3.5" />
                  </button>
                )}
                <input
                  type="range"
                  aria-label="Время симуляции физики"
                  min={0}
                  max={totalDur}
                  step={Math.max(0.001, totalDur / 240)}
                  value={clampedT}
                  onChange={(e) => {
                    onSeekLivePhysicsTime?.(Number(e.target.value));
                  }}
                  className="w-36 sm:w-48 accent-emerald-400 cursor-pointer"
                />
                <span className="font-mono text-[11px] text-zinc-300 tabular-nums whitespace-nowrap">
                  {clampedT.toFixed(2)} / {totalDur.toFixed(2)} с
                </span>
                <span className="hidden md:inline text-[10px] font-mono text-zinc-500">
                  {livePhysicsSimulation.step_count} ш.
                </span>
              </div>
            );
          })()}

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
                  onClick={onBakeDestructionCache}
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
        <ShortcutsHelpModal isOpen={isHelpOpen} onClose={onCloseHelp} />
      </main>
    </div>
  );
}
