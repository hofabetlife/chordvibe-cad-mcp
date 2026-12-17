import React, { useRef, useState, useEffect } from 'react';
import {
  Box,
  ChevronDown,
  Scissors,
  Eye,
  Activity,
  Play,
  Pause,
  RotateCcw,
  Layers,
  Sparkles,
  Maximize2,
  Upload,
  Download,
  Camera,
  Save,
  FolderOpen,
  ShieldCheck,
  FastForward,
  Grid,
  Flame,
  Zap,
  Brush,
  Undo2,
  Redo2,
  ArrowUpRight,
} from 'lucide-react';
import {
  DagNodeType,
  EngineeringWorkbench,
  QualityPreset,
  RenderMode,
} from '../types/cad';
import {
  resolveSculptDyntopoConfig,
  SCULPT_BRUSH_CATALOG,
  SCULPT_MATCAP_CATALOG,
  SculptMatcapId,
} from '../cad/sculpt_ui_catalog';
import type {
  DestructionBundle,
  FeaBundle,
  FileIoToolbarActions,
  ModelingToolbarActions,
  PhysicsControlBundle,
  SculptingBundle,
  ViewportDisplayActions,
  ViewportDisplayState,
} from '../types/ui_contracts';

export interface CadRibbonToolbarProps {
  activeWorkbench: EngineeringWorkbench;
  activePreset?: string;
  viewport: ViewportDisplayState & { quality: QualityPreset };
  viewportActions: ViewportDisplayActions;
  physics: PhysicsControlBundle;
  fea: Pick<FeaBundle, 'deformScale' | 'onChangeDeformScale'> & {
    onRunQuickFea: NonNullable<FeaBundle['onRunQuickFea']>;
  };
  modeling: ModelingToolbarActions;
  fileIo: FileIoToolbarActions;
  destruction?: Pick<
    DestructionBundle,
    'subMode' | 'onChangeSubMode' | 'bake' | 'playback' | 'actions'
  >;
  sculpting?: SculptingBundle;
}

const RENDER_MODES: {
  id: RenderMode;
  label: string;
}[] = [
  { id: 'shaded', label: 'Тонированный' },
  { id: 'flat_shading', label: 'Плоские грани' },
  { id: 'wireframe', label: 'Каркас' },
  { id: 'normals', label: 'Нормали' },
  { id: 'backfaces', label: 'Изнанка граней' },
  { id: 'boundary_edges', label: 'Открытые края' },
  { id: 'fea_heatmap', label: 'Карта напряжений' },
];

export interface PrimitiveMatrixItem {
  type: DagNodeType;
  label: string;
  title: string;
  icon: React.ReactNode;
}

const PRIMITIVE_MATRIX_ITEMS: PrimitiveMatrixItem[] = [
  {
    type: 'box',
    label: 'Блок',
    title: 'Добавить параметрический параллелепипед',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <path d="M12 2.5L3.5 7.5v9L12 21.5l8.5-5v-9L12 2.5z" strokeLinecap="round" strokeLinejoin="round" />
        <path d="M12 21.5V12" strokeLinecap="round" strokeLinejoin="round" />
        <path d="M20.5 7.5L12 12 3.5 7.5" strokeLinecap="round" strokeLinejoin="round" />
      </svg>
    ),
  },
  {
    type: 'cylinder',
    label: 'Цилиндр',
    title: 'Добавить параметрический цилиндр',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <ellipse cx="12" cy="6" rx="8" ry="3.2" />
        <path d="M4 6v12c0 1.77 3.58 3.2 8 3.2s8-1.43 8-3.2V6" strokeLinecap="round" strokeLinejoin="round" />
      </svg>
    ),
  },
  {
    type: 'sphere',
    label: 'Сфера',
    title: 'Добавить параметрическую сферу',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <circle cx="12" cy="12" r="9" />
        <path d="M3 12c0 2.5 4 4.5 9 4.5s9-2 9-4.5-4-4.5-9-4.5-9 2-9 4.5z" strokeDasharray="2 2" />
        <path d="M12 3c-2.5 0-4.5 4-4.5 9s2 9 4.5 9 4.5-4 4.5-9-2-9-4.5-9z" strokeDasharray="2 2" />
      </svg>
    ),
  },
  {
    type: 'cone',
    label: 'Конус',
    title: 'Добавить параметрический конус',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <ellipse cx="12" cy="18" rx="8" ry="3" />
        <path d="M4 18L12 3l8 15" strokeLinecap="round" strokeLinejoin="round" />
      </svg>
    ),
  },
  {
    type: 'polygon_prism',
    label: 'Призма',
    title: 'Добавить шестигранную призму с фаской DIN 934',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <path d="M12 2.5L18.5 5.5v5L12 13.5L5.5 10.5v-5L12 2.5z" strokeLinecap="round" strokeLinejoin="round" />
        <path d="M12 13.5v8" strokeLinecap="round" strokeLinejoin="round" />
        <path d="M18.5 10.5v8L12 21.5L5.5 18.5v-8" strokeLinecap="round" strokeLinejoin="round" />
      </svg>
    ),
  },
  {
    type: 'spur_gear',
    label: 'Шестерня',
    title: 'Добавить эвольвентную шестерню со ступицей и шпонкой',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <circle cx="12" cy="12" r="3" />
        <path d="M12 2v2.5M12 19.5V22M2 12h2.5M19.5 12H22M4.93 4.93l1.77 1.77M17.3 17.3l1.77 1.77M4.93 19.07l1.77-1.77M17.3 6.7l1.77-1.77" strokeLinecap="round" />
        <circle cx="12" cy="12" r="7.5" />
      </svg>
    ),
  },
  {
    type: 'revolve',
    label: 'Вращение',
    title: 'Добавить тело вращения по замкнутому профилю',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <path d="M12 3v18" strokeDasharray="3 2" />
        <path d="M6 8c0-2.2 2.7-4 6-4s6 1.8 6 4-2.7 4-6 4" strokeLinecap="round" />
        <path d="M18 16c0 2.2-2.7 4-6 4s-6-1.8-6-4 2.7-4 6-4" strokeLinecap="round" />
        <path d="M15 14l3 2-3 2" strokeLinecap="round" strokeLinejoin="round" />
      </svg>
    ),
  },
  {
    type: 'wheel_rim',
    label: 'Автодиск',
    title: 'Добавить параметрический автомобильный диск',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
        <circle cx="12" cy="12" r="9.5" />
        <circle cx="12" cy="12" r="7.5" opacity="0.6" />
        <circle cx="12" cy="12" r="2.8" />
        <path d="M12 4.5v4.7M19.1 9.7l-4.5 1.5M16.4 18.1l-3.8-2.8M7.6 18.1l3.8-2.8M4.9 9.7l4.5 1.5" strokeLinecap="round" strokeWidth="1.6" />
      </svg>
    ),
  },
  {
    type: 'helix',
    label: 'Спираль',
    title: 'Добавить винтовую спираль / пружину',
    icon: (
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.6" className="w-5 h-5">
        <path
          d="M6.5 5.5c0-1.4 2.5-2.5 5.5-2.5s5.5 1.1 5.5 2.5-2.5 2.5-5.5 2.5-5.5 1.1-5.5 2.5 2.5 2.5 5.5 2.5 5.5 1.1 5.5 2.5-2.5 2.5-5.5 2.5-5.5 1.1-5.5 2.5 2.5 2.5 5.5 2.5 5.5-1.1 5.5-2.5"
          strokeLinecap="round"
          strokeLinejoin="round"
        />
      </svg>
    ),
  },
];

export interface AssemblyPresetItem {
  id: string;
  label: string;
  description: string;
  icon: React.ReactNode;
}

const ASSEMBLY_PRESETS: AssemblyPresetItem[] = [
  {
    id: 'gears_clash_destruction',
    label: 'Столкновение шестерён',
    description: 'Встречное вращение Z1=18 / Z2=22, скол зубьев и осколки',
    icon: <Flame className="w-4 h-4 text-orange-400" />,
  },
  {
    id: 'gear_overload_burst',
    label: 'Разрыв редуктора',
    description: 'Критический момент > σy, фрагментация шестерён',
    icon: <Zap className="w-4 h-4 text-rose-400" />,
  },
  {
    id: 'gear_transmission',
    label: 'Редуктор Z1=20 / Z2=40',
    description: 'Двухступенчатая зубчатая передача',
    icon: <Layers className="w-4 h-4 text-emerald-400" />,
  },
  {
    id: 'crank_mechanism',
    label: 'Кривошипно-шатунный',
    description: 'Кривошипно-ползунный механизм (DAE)',
    icon: <Activity className="w-4 h-4 text-[#38bdf8]" />,
  },
  {
    id: 'spur_gear',
    label: 'Привод шестерни',
    description: 'Эвольвентная шестерня со ступицей',
    icon: <Box className="w-4 h-4 text-amber-400" />,
  },
  {
    id: 'twist_drill',
    label: 'Шпиндель сверла',
    description: 'Спиральное сверло со шпинделем',
    icon: <Sparkles className="w-4 h-4 text-violet-400" />,
  },
];

export const CadRibbonToolbar: React.FC<CadRibbonToolbarProps> = ({
  activeWorkbench,
  activePreset,
  viewport,
  viewportActions,
  physics,
  fea,
  modeling,
  fileIo,
  destruction,
  sculpting,
}) => {
  const {
    renderMode,
    showCadEdges,
    showReferenceGrid,
    showForceVectors = true,
    projectionMode,
    viewportLayout,
    quality,
    sectionPlane,
  } = viewport;
  const {
    onChangeRenderMode,
    onToggleCadEdges,
    onToggleReferenceGrid,
    onToggleForceVectors,
    onToggleProjectionMode,
    onChangeViewportLayout,
    onFitCamera,
    onChangeQuality,
    onChangeSectionPlane,
  } = viewportActions;
  const {
    isSimulating: isSimulatingPhysics,
    onToggle: onTogglePhysics,
    onReset: onResetPhysics,
    onStep: onStepPhysics,
  } = physics;
  const { onRunQuickFea, deformScale, onChangeDeformScale } = fea;
  const {
    onAddPrimitive,
    onOpenCutHoleModal,
    onOpenHelicalModal,
    onApplyTwoHoleCsgChain,
    onSelectPreset,
    onOptimizeCurrentPart,
    onValidateMesh,
    hasCompiledStlMapping,
    useCompiledRustStl,
    onToggleRustStlSource,
  } = modeling;
  const { onImportStlFile, onExportStl, onCaptureViewport } = fileIo;
  const simulationSubMode = destruction?.subMode ?? 'kinematics';
  const onChangeSimulationSubMode = destruction?.onChangeSubMode;
  const destructionCache = destruction?.bake.cache ?? null;
  const isBakingDestruction = destruction?.bake.isBaking ?? false;
  const isPlayingDestruction = destruction?.playback.isPlaying ?? false;
  const onTogglePlayDestruction = destruction?.actions.onTogglePlay;
  const onBakeDestructionCache = destruction?.actions.onBakeCache;
  const onClearDestructionCache = destruction?.actions.onClearCache;
  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const projectFileInputRef = useRef<HTMLInputElement | null>(null);

  const [isAssembliesOpen, setIsAssembliesOpen] = useState(false);
  const [assembliesMenuCoords, setAssembliesMenuCoords] = useState<{ top: number; left: number } | null>(null);
  const assembliesMenuRef = useRef<HTMLDivElement | null>(null);

  const [isBodiesOpen, setIsBodiesOpen] = useState(false);
  const [menuCoords, setMenuCoords] = useState<{ top: number; left: number } | null>(null);
  const bodiesMenuRef = useRef<HTMLDivElement | null>(null);

  const [isCsgOpen, setIsCsgOpen] = useState(false);
  const [csgMenuCoords, setCsgMenuCoords] = useState<{ top: number; left: number } | null>(null);
  const csgMenuRef = useRef<HTMLDivElement | null>(null);

  const handleToggleBodies = () => {
    if (!isBodiesOpen && bodiesMenuRef.current) {
      const rect = bodiesMenuRef.current.getBoundingClientRect();
      setMenuCoords({ top: rect.bottom + 6, left: rect.left });
    }
    setIsBodiesOpen((prev) => !prev);
    setIsCsgOpen(false);
    setIsAssembliesOpen(false);
  };

  const handleToggleCsg = () => {
    if (!isCsgOpen && csgMenuRef.current) {
      const rect = csgMenuRef.current.getBoundingClientRect();
      setCsgMenuCoords({ top: rect.bottom + 6, left: rect.left });
    }
    setIsCsgOpen((prev) => !prev);
    setIsBodiesOpen(false);
    setIsAssembliesOpen(false);
  };

  const handleToggleAssemblies = () => {
    if (!isAssembliesOpen && assembliesMenuRef.current) {
      const rect = assembliesMenuRef.current.getBoundingClientRect();
      setAssembliesMenuCoords({ top: rect.bottom + 6, left: rect.left });
    }
    setIsAssembliesOpen((prev) => !prev);
    setIsBodiesOpen(false);
    setIsCsgOpen(false);
  };

  useEffect(() => {
    const handleClickOutside = (event: MouseEvent) => {
      const target = event.target as Node;
      if (bodiesMenuRef.current && !bodiesMenuRef.current.contains(target)) {
        setIsBodiesOpen(false);
      }
      if (csgMenuRef.current && !csgMenuRef.current.contains(target)) {
        setIsCsgOpen(false);
      }
      if (assembliesMenuRef.current && !assembliesMenuRef.current.contains(target)) {
        setIsAssembliesOpen(false);
      }
    };
    if (isBodiesOpen || isCsgOpen || isAssembliesOpen) {
      document.addEventListener('mousedown', handleClickOutside);
    }
    return () => {
      document.removeEventListener('mousedown', handleClickOutside);
    };
  }, [isBodiesOpen, isCsgOpen, isAssembliesOpen]);

  const activeAssemblyLabel =
    ASSEMBLY_PRESETS.find((p) => p.id === activePreset)?.label ?? 'Сборки';

  return (
    <div className="h-11 bg-[#131519] border-b border-white/[0.07] px-3.5 flex items-center justify-between gap-3 select-none shrink-0 overflow-x-auto">
      {/* Contextual Left Controls depending on activeWorkbench */}
      {activeWorkbench === 'modeling' && (
        <div className="flex items-center gap-1.5 shrink-0">
          <div className="relative shrink-0" ref={bodiesMenuRef}>
            <button
              type="button"
              onClick={handleToggleBodies}
              title="Добавить параметрическое тело"
              className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
                isBodiesOpen
                  ? 'bg-[#38bdf8]/15 border-[#38bdf8]/40 text-[#7dd3fc]'
                  : 'bg-white/[0.04] hover:bg-white/[0.08] border-white/[0.08] text-zinc-100'
              }`}
            >
              <Box className="w-3.5 h-3.5 text-[#38bdf8]" />
              <span>Тела</span>
              <ChevronDown
                className={`w-3 h-3 text-zinc-400 transition-transform duration-150 ${
                  isBodiesOpen ? 'rotate-180 text-[#38bdf8]' : ''
                }`}
              />
            </button>

            {isBodiesOpen && (
              <div
                style={{
                  top: menuCoords ? `${menuCoords.top}px` : '92px',
                  left: menuCoords ? `${menuCoords.left}px` : '14px',
                }}
                className="fixed z-[9999] bg-[#16181d] border border-white/[0.10] rounded-xl shadow-[0_16px_40px_rgba(0,0,0,0.65)] p-1.5 select-none"
              >
                <div className="grid grid-cols-3 gap-1">
                  {PRIMITIVE_MATRIX_ITEMS.map((item) => (
                    <button
                      type="button"
                      key={item.type}
                      onClick={() => {
                        onAddPrimitive(item.type);
                        setIsBodiesOpen(false);
                      }}
                      title={item.title}
                      className="group flex flex-col items-center justify-center w-22 h-16 rounded-lg hover:bg-white/[0.07] transition-colors cursor-pointer text-center"
                    >
                      <div className="text-zinc-400 group-hover:text-[#38bdf8] transition-colors mb-1">
                        {item.icon}
                      </div>
                      <span className="text-[11px] font-medium text-zinc-300 group-hover:text-white truncate w-full px-1">
                        {item.label}
                      </span>
                    </button>
                  ))}
                </div>
              </div>
            )}
          </div>

          <div className="relative shrink-0" ref={csgMenuRef}>
            <button
              type="button"
              onClick={handleToggleCsg}
              title="Булевы операции: отверстия, резьба, вырезы"
              className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
                isCsgOpen
                  ? 'bg-white/[0.12] border-white/[0.18] text-white'
                  : 'bg-white/[0.04] hover:bg-white/[0.08] border-white/[0.08] text-zinc-100'
              }`}
            >
              <Scissors className="w-3.5 h-3.5 text-zinc-300" />
              <span>Вырезы</span>
              <ChevronDown
                className={`w-3 h-3 text-zinc-400 transition-transform duration-150 ${
                  isCsgOpen ? 'rotate-180' : ''
                }`}
              />
            </button>

            {isCsgOpen && (
              <div
                style={{
                  top: csgMenuCoords ? `${csgMenuCoords.top}px` : '92px',
                  left: csgMenuCoords ? `${csgMenuCoords.left}px` : '96px',
                }}
                className="fixed z-[9999] bg-[#16181d] border border-white/[0.10] rounded-xl shadow-[0_16px_40px_rgba(0,0,0,0.65)] p-1.5 select-none"
              >
                <div className="grid grid-cols-3 gap-1">
                  <button
                    type="button"
                    onClick={() => {
                      onOpenCutHoleModal();
                      setIsCsgOpen(false);
                    }}
                    title="Вырезать отверстие со шпоночным пазом DIN 6885"
                    className="group flex flex-col items-center justify-center w-22 h-16 rounded-lg hover:bg-white/[0.07] transition-colors cursor-pointer text-center"
                  >
                    <div className="text-zinc-400 group-hover:text-rose-400 transition-colors mb-1">
                      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
                        <path d="M10 4.5h4v3h-4v-3z" strokeLinecap="round" strokeLinejoin="round" />
                        <circle cx="12" cy="13.5" r="7" />
                      </svg>
                    </div>
                    <span className="text-[11px] font-medium text-zinc-300 group-hover:text-white">
                      Отверстие
                    </span>
                  </button>

                  <button
                    type="button"
                    onClick={() => {
                      onOpenHelicalModal();
                      setIsCsgOpen(false);
                    }}
                    title="Нарезать метрическую резьбу ISO 68-1 или спиральную канавку"
                    className="group flex flex-col items-center justify-center w-22 h-16 rounded-lg hover:bg-white/[0.07] transition-colors cursor-pointer text-center"
                  >
                    <div className="text-zinc-400 group-hover:text-violet-400 transition-colors mb-1">
                      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
                        <path d="M7 4.5h10v15H7z" strokeLinecap="round" strokeLinejoin="round" />
                        <path d="M7 8.5l10-2M7 12.5l10-2M7 16.5l10-2" strokeLinecap="round" />
                      </svg>
                    </div>
                    <span className="text-[11px] font-medium text-zinc-300 group-hover:text-white">
                      Резьба
                    </span>
                  </button>

                  <button
                    type="button"
                    onClick={() => {
                      onApplyTwoHoleCsgChain();
                      setIsCsgOpen(false);
                    }}
                    title="Применить цепочку из 2 сквозных отверстий"
                    className="group flex flex-col items-center justify-center w-22 h-16 rounded-lg hover:bg-white/[0.07] transition-colors cursor-pointer text-center"
                  >
                    <div className="text-zinc-400 group-hover:text-[#38bdf8] transition-colors mb-1">
                      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" className="w-5 h-5">
                        <rect x="3" y="6" width="18" height="12" rx="2" />
                        <circle cx="8.5" cy="12" r="2.5" />
                        <circle cx="15.5" cy="12" r="2.5" />
                      </svg>
                    </div>
                    <span className="text-[11px] font-medium text-zinc-300 group-hover:text-white">
                      2 отверстия
                    </span>
                  </button>
                </div>
              </div>
            )}
          </div>

          <div className="h-4 w-px bg-white/[0.08] mx-1 shrink-0" />

          {/* Quality segmented control */}
          <div
            role="group"
            aria-label="Качество сетки"
            className="flex items-center bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.07] shrink-0"
          >
            {(
              [
                { id: 'draft', label: 'Черн.' },
                { id: 'standard', label: 'Станд.' },
                { id: 'fine', label: 'Точно' },
              ] as { id: QualityPreset; label: string }[]
            ).map((q) => (
              <button
                type="button"
                key={q.id}
                onClick={() => onChangeQuality(q.id)}
                className={`px-2 py-1 text-[11px] font-medium rounded-md transition-colors cursor-pointer whitespace-nowrap ${
                  quality === q.id
                    ? 'bg-white/[0.11] text-white'
                    : 'text-zinc-400 hover:text-zinc-200'
                }`}
              >
                {q.label}
              </button>
            ))}
          </div>

          <div className="h-4 w-px bg-white/[0.08] mx-1 shrink-0" />

          <input
            ref={fileInputRef}
            type="file"
            accept=".stl"
            className="hidden"
            onChange={(e) => {
              const file = e.target.files?.[0];
              if (file) {
                onImportStlFile(file);
                e.target.value = '';
              }
            }}
          />
          <button
            type="button"
            onClick={() => fileInputRef.current?.click()}
            title="Импортировать локальный STL файл"
            className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-white/[0.03] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.07] transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            <Upload className="w-3.5 h-3.5 text-zinc-400" />
            <span>Импорт</span>
          </button>

          <button
            type="button"
            onClick={onExportStl}
            title="Экспортировать текущую деталь в STL"
            className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-white/[0.03] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.07] transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            <Download className="w-3.5 h-3.5 text-zinc-400" />
            <span>STL</span>
          </button>

          {(fileIo.onSaveProject || fileIo.onLoadProjectFile) && (
            <>
              <div className="h-4 w-px bg-white/[0.08] mx-0.5 shrink-0" />
              {fileIo.onLoadProjectFile && (
                <>
                  <input
                    ref={projectFileInputRef}
                    type="file"
                    accept=".json,.mcpcad.json"
                    className="hidden"
                    onChange={(e) => {
                      const file = e.target.files?.[0];
                      if (file) {
                        fileIo.onLoadProjectFile?.(file);
                        e.target.value = '';
                      }
                    }}
                  />
                  <button
                    type="button"
                    onClick={() => projectFileInputRef.current?.click()}
                    title="Открыть сохранённый проект (.mcpcad.json)"
                    className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-white/[0.03] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.07] transition-colors cursor-pointer whitespace-nowrap shrink-0"
                  >
                    <FolderOpen className="w-3.5 h-3.5 text-zinc-400" />
                    <span>Открыть</span>
                  </button>
                </>
              )}
              {fileIo.onSaveProject && (
                <button
                  type="button"
                  onClick={fileIo.onSaveProject}
                  title="Сохранить проект целиком (CAD, материалы, шарниры, МКЭ и симуляции)"
                  className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-[#38bdf8]/12 hover:bg-[#38bdf8]/20 text-[#7dd3fc] border border-[#38bdf8]/25 transition-colors cursor-pointer whitespace-nowrap shrink-0"
                >
                  <Save className="w-3.5 h-3.5" />
                  <span>Проект</span>
                </button>
              )}
            </>
          )}
        </div>
      )}

      {activeWorkbench === 'sculpting' && sculpting && (
        <div className="flex items-center gap-1.5 shrink-0 overflow-x-auto">
          {/* ZBrush Quick Brush Selector */}
          <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.08] shrink-0">
            {SCULPT_BRUSH_CATALOG.map((b) => {
              const isSelected = sculpting.config.brush === b.id;
              const shortTitle =
                b.id === 'standard'
                  ? 'Standard'
                  : b.id === 'clay_buildup'
                    ? 'Clay'
                    : b.id === 'inflate'
                      ? 'Inflate'
                      : b.id === 'smooth'
                        ? 'Smooth'
                        : b.id === 'flatten'
                          ? 'Flatten'
                          : b.id === 'crease'
                            ? 'DamStd'
                            : b.id === 'move'
                              ? 'Move'
                              : 'Snake';
              return (
                <button
                  type="button"
                  key={b.id}
                  onClick={() => sculpting.onSelectBrush(b.id)}
                  title={`${b.nameRu} [${b.hotkey}] — ${b.descriptionRu}`}
                  className={`px-2 py-1 rounded-md text-[11px] font-medium transition-colors cursor-pointer whitespace-nowrap ${
                    isSelected
                      ? 'bg-fuchsia-500/25 text-fuchsia-200 border border-fuchsia-400/40'
                      : 'text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.05]'
                  }`}
                >
                  {shortTitle}
                </button>
              );
            })}
          </div>

          {/* ZAdd / ZSub Toggle */}
          <div className="flex items-center bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.08] shrink-0">
            <button
              type="button"
              onClick={() => sculpting.onChangeConfig({ invert: false })}
              title="ZAdd — Наращивание материала (по умолчанию)"
              className={`px-2 py-1 rounded-md text-[11px] font-semibold transition-colors cursor-pointer ${
                !sculpting.config.invert
                  ? 'bg-fuchsia-500 text-[#0b0d12]'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              ZAdd
            </button>
            <button
              type="button"
              onClick={() => sculpting.onChangeConfig({ invert: true })}
              title="ZSub — Вычитание / вдавливание (или зажмите Alt)"
              className={`px-2 py-1 rounded-md text-[11px] font-semibold transition-colors cursor-pointer ${
                sculpting.config.invert
                  ? 'bg-amber-400 text-[#0b0d12]'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              ZSub
            </button>
          </div>

          {/* Draw Size (Radius mm) */}
          <div className="flex items-center gap-1.5 bg-white/[0.03] px-2 py-1 rounded-lg border border-white/[0.07] shrink-0">
            <span className="text-[11px] text-zinc-400 whitespace-nowrap">Размер</span>
            <input
              type="range"
              aria-label="Радиус кисти скульптинга (мм)"
              min={2}
              max={40}
              step={1}
              value={sculpting.config.radiusMm}
              onChange={(e) =>
                sculpting.onChangeConfig({ radiusMm: Number(e.target.value) })
              }
              className="w-16 h-1 cursor-pointer accent-fuchsia-400"
            />
            <span className="text-[11px] font-mono text-zinc-200 tabular-nums w-9 text-right">
              {sculpting.config.radiusMm}мм
            </span>
          </div>

          {/* Z Intensity (Strength) */}
          <div className="flex items-center gap-1.5 bg-white/[0.03] px-2 py-1 rounded-lg border border-white/[0.07] shrink-0">
            <span className="text-[11px] text-zinc-400 whitespace-nowrap">Нажим</span>
            <input
              type="range"
              aria-label="Интенсивность кисти Z Intensity"
              min={5}
              max={100}
              step={5}
              value={Math.round(sculpting.config.strength * 100)}
              onChange={(e) =>
                sculpting.onChangeConfig({
                  strength: Number(e.target.value) / 100,
                })
              }
              className="w-14 h-1 cursor-pointer accent-fuchsia-400"
            />
            <span className="text-[11px] font-mono text-zinc-200 tabular-nums w-8 text-right">
              {Math.round(sculpting.config.strength * 100)}%
            </span>
          </div>

          {/* Symmetry X / Y / Z */}
          <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.07] shrink-0">
            <span className="text-[10px] text-zinc-500 px-1.5">Симм.</span>
            {(['x', 'y', 'z'] as const).map((axis) => {
              const active = sculpting.config.symmetry[axis];
              return (
                <button
                  type="button"
                  key={axis}
                  onClick={() =>
                    sculpting.onChangeSymmetry({ [axis]: !active })
                  }
                  title={`Зеркальная симметрия по оси ${axis.toUpperCase()}`}
                  className={`px-1.5 py-0.5 rounded text-[11px] font-mono font-semibold uppercase transition-colors cursor-pointer ${
                    active
                      ? 'bg-fuchsia-500/25 text-fuchsia-200 border border-fuchsia-400/40'
                      : 'text-zinc-500 hover:text-zinc-200'
                  }`}
                >
                  {axis}
                </button>
              );
            })}
          </div>

          {/* Dyntopo Adaptive Topology Toggle */}
          <button
            type="button"
            data-testid="sculpt-dyntopo-toggle"
            onClick={() => {
              const curr = resolveSculptDyntopoConfig(sculpting.config);
              sculpting.onChangeDyntopo?.({ enabled: !curr.enabled });
            }}
            title="Dyntopo — Динамическая топология: локальное дробление при растяжении и схлопывание при сжатии"
            className={`flex items-center gap-1 px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0 ${
              resolveSculptDyntopoConfig(sculpting.config).enabled
                ? 'bg-emerald-500/20 hover:bg-emerald-500/30 text-emerald-200 border-emerald-400/40'
                : 'bg-white/[0.03] hover:bg-white/[0.08] text-zinc-400 border-white/[0.08]'
            }`}
          >
            <Sparkles className="w-3.5 h-3.5" />
            <span>Dyntopo</span>
          </button>

          {/* Polyframe Wireframe Toggle */}
          <button
            type="button"
            data-testid="sculpt-wireframe-toggle"
            onClick={() =>
              sculpting.onChangeConfig({
                wireframeOverlay: !sculpting.config.wireframeOverlay,
              })
            }
            title="Поликаркас (Shift+F) — Отображать адаптивную триангуляцию поверх глины"
            className={`flex items-center gap-1 px-2 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0 ${
              sculpting.config.wireframeOverlay
                ? 'bg-fuchsia-500/25 text-fuchsia-200 border-fuchsia-400/40'
                : 'bg-white/[0.03] hover:bg-white/[0.08] text-zinc-400 border-white/[0.08]'
            }`}
          >
            <Grid className="w-3.5 h-3.5" />
            <span>Каркас</span>
          </button>

          {/* DynaMesh / Subdivide x4 */}
          <button
            type="button"
            onClick={() => sculpting.onSubdivideMesh(1, 0.12)}
            title="DynaMesh / Subdivide ×4 — Уплотнить полигональную сетку в 4 раза без потери водонепроницаемости"
            className="flex items-center gap-1 px-2.5 py-1.5 rounded-lg bg-fuchsia-500/20 hover:bg-fuchsia-500/30 text-fuchsia-200 border border-fuchsia-400/35 text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            <Brush className="w-3.5 h-3.5" />
            <span>DynaMesh ×4</span>
          </button>

          {/* MatCap Material Selector */}
          <div className="relative flex items-center shrink-0">
            <select
              aria-label="Материал глины MatCap"
              value={sculpting.config.clayMatcap}
              onChange={(e) =>
                sculpting.onChangeConfig({
                  clayMatcap: e.target.value as SculptMatcapId,
                })
              }
              className="appearance-none bg-white/[0.04] hover:bg-white/[0.08] text-zinc-100 text-xs font-medium pl-2.5 pr-6 py-1.5 rounded-lg border border-white/[0.08] focus:outline-none focus:border-fuchsia-400/60 cursor-pointer transition-colors max-w-[140px] truncate"
            >
              {SCULPT_MATCAP_CATALOG.map((m) => (
                <option key={m.id} value={m.id}>
                  {m.nameRu}
                </option>
              ))}
            </select>
            <ChevronDown className="w-3 h-3 text-zinc-400 pointer-events-none absolute right-2" />
          </div>

          {/* Undo / Redo */}
          <div className="flex items-center gap-0.5 shrink-0">
            <button
              type="button"
              onClick={sculpting.onUndoStroke}
              disabled={!sculpting.canUndo}
              title="Отменить последний мазок (Ctrl+Z)"
              className={`p-1.5 rounded-lg border transition-colors ${
                sculpting.canUndo
                  ? 'bg-white/[0.04] hover:bg-white/[0.09] text-zinc-200 border-white/[0.08] cursor-pointer'
                  : 'bg-white/[0.01] text-zinc-600 border-white/[0.04] cursor-not-allowed'
              }`}
            >
              <Undo2 className="w-3.5 h-3.5" />
            </button>
            <button
              type="button"
              onClick={sculpting.onRedoStroke}
              disabled={!sculpting.canRedo}
              title="Повторить мазок (Ctrl+Y)"
              className={`p-1.5 rounded-lg border transition-colors ${
                sculpting.canRedo
                  ? 'bg-white/[0.04] hover:bg-white/[0.09] text-zinc-200 border-white/[0.08] cursor-pointer'
                  : 'bg-white/[0.01] text-zinc-600 border-white/[0.04] cursor-not-allowed'
              }`}
            >
              <Redo2 className="w-3.5 h-3.5" />
            </button>
          </div>
        </div>
      )}

      {activeWorkbench === 'fea' && (
        <div className="flex items-center gap-2 shrink-0">
          <button
            type="button"
            onClick={() => onRunQuickFea()}
            title="Рассчитать прочность и построить карту напряжений по Мизесу"
            className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] text-xs font-semibold transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            <Sparkles className="w-3.5 h-3.5" />
            <span>Рассчитать МКЭ</span>
          </button>

          <button
            type="button"
            onClick={() => onSelectPreset('kirsch_plate')}
            title="Загрузить эталонную стальную пластину 200×200×10 мм с отверстием R=20 мм"
            className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg bg-white/[0.04] hover:bg-white/[0.08] border border-white/[0.08] text-zinc-200 text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            <Activity className="w-3.5 h-3.5 text-zinc-400" />
            <span>Пластина Кирша</span>
          </button>

          <div className="flex items-center gap-2 bg-white/[0.03] px-2.5 py-1 rounded-lg border border-white/[0.07] shrink-0">
            <span className="text-[11px] text-zinc-400 whitespace-nowrap">
              Деформация
            </span>
            <input
              type="range"
              aria-label="Масштаб деформации МКЭ"
              min={1}
              max={50}
              step={1}
              value={deformScale}
              onChange={(e) => onChangeDeformScale(Number(e.target.value))}
              className="w-16 h-1 cursor-pointer"
            />
            <span className="text-[11px] font-mono text-zinc-200 tabular-nums w-7 text-right">
              {deformScale}×
            </span>
          </div>

          <button
            type="button"
            onClick={() =>
              onChangeRenderMode(
                renderMode === 'fea_heatmap' ? 'shaded' : 'fea_heatmap'
              )
            }
            className={`px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0 ${
              renderMode === 'fea_heatmap'
                ? 'bg-[#38bdf8]/15 border-[#38bdf8]/40 text-[#7dd3fc]'
                : 'bg-white/[0.03] border-white/[0.07] text-zinc-300 hover:bg-white/[0.08]'
            }`}
          >
            {renderMode === 'fea_heatmap' ? 'Карта: вкл.' : 'Карта напряжений'}
          </button>
        </div>
      )}

      {activeWorkbench === 'simulation' && (
        <div className="flex items-center gap-2 shrink-0">
          {onChangeSimulationSubMode && (
            <div className="flex items-center bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.07] shrink-0">
              <button
                type="button"
                onClick={() => onChangeSimulationSubMode('kinematics')}
                className={`px-2.5 py-1 rounded-md text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
                  simulationSubMode === 'kinematics'
                    ? 'bg-white/[0.11] text-white'
                    : 'text-zinc-400 hover:text-zinc-200'
                }`}
              >
                Кинематика
              </button>
              <button
                type="button"
                onClick={() => onChangeSimulationSubMode('destruction')}
                className={`flex items-center gap-1 px-2.5 py-1 rounded-md text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
                  simulationSubMode === 'destruction'
                    ? 'bg-orange-500/20 text-orange-300'
                    : 'text-zinc-400 hover:text-zinc-200'
                }`}
              >
                <Flame className="w-3.5 h-3.5" />
                <span>Разрушение</span>
              </button>
            </div>
          )}

          {simulationSubMode === 'destruction' ? (
            <div className="flex items-center gap-1.5 shrink-0">
              {onBakeDestructionCache && (
                <button
                  type="button"
                  onClick={onBakeDestructionCache}
                  disabled={isBakingDestruction}
                  title="Запечь физику разрушения в кэш кадров"
                  className={`flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-xs font-semibold transition-colors cursor-pointer whitespace-nowrap ${
                    isBakingDestruction
                      ? 'bg-white/[0.06] text-zinc-400 cursor-wait'
                      : 'bg-orange-500 hover:bg-orange-400 text-[#0b0d12]'
                  }`}
                >
                  <Zap className="w-3.5 h-3.5" />
                  <span>
                    {isBakingDestruction
                      ? 'Расчёт...'
                      : destructionCache
                        ? 'Перезапечь'
                        : 'Запечь кэш'}
                  </span>
                </button>
              )}

              {destructionCache && onTogglePlayDestruction && (
                <button
                  type="button"
                  onClick={onTogglePlayDestruction}
                  title="Воспроизвести / Пауза (P)"
                  className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-white/[0.06] hover:bg-white/[0.10] text-zinc-100 border border-white/[0.08] transition-colors cursor-pointer whitespace-nowrap"
                >
                  {isPlayingDestruction ? (
                    <>
                      <Pause className="w-3.5 h-3.5 fill-current" />
                      <span>Пауза</span>
                    </>
                  ) : (
                    <>
                      <Play className="w-3.5 h-3.5 fill-current" />
                      <span>Пуск</span>
                    </>
                  )}
                </button>
              )}

              {destructionCache && onClearDestructionCache && (
                <button
                  type="button"
                  onClick={onClearDestructionCache}
                  title="Очистить кэш разрушения"
                  className="p-1.5 rounded-lg text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.06] transition-colors cursor-pointer"
                >
                  <RotateCcw className="w-3.5 h-3.5" />
                </button>
              )}
            </div>
          ) : (
            <div className="flex items-center gap-1.5 shrink-0">
              <button
                type="button"
                onClick={onTogglePhysics}
                title="Запуск / Пауза кинематики (P)"
                className={`flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-xs font-semibold transition-colors cursor-pointer whitespace-nowrap ${
                  isSimulatingPhysics
                    ? 'bg-emerald-500 text-[#0b0d12] hover:bg-emerald-400'
                    : 'bg-[#38bdf8] text-[#0b0d12] hover:bg-[#7dd3fc]'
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

              {onStepPhysics && (
                <button
                  type="button"
                  onClick={onStepPhysics}
                  title="Один шаг кинематики (+1/15 сек)"
                  className="flex items-center gap-1 px-2.5 py-1.5 rounded-lg text-xs font-medium bg-white/[0.04] hover:bg-white/[0.08] border border-white/[0.08] text-zinc-200 transition-colors cursor-pointer whitespace-nowrap"
                >
                  <FastForward className="w-3.5 h-3.5 text-zinc-400" />
                  <span>Шаг</span>
                </button>
              )}

              <button
                type="button"
                onClick={onResetPhysics}
                title="Сбросить положения звеньев"
                className="flex items-center gap-1 px-2.5 py-1.5 rounded-lg text-xs font-medium text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.06] transition-colors cursor-pointer whitespace-nowrap"
              >
                <RotateCcw className="w-3.5 h-3.5" />
                <span>Сброс</span>
              </button>
            </div>
          )}

          <div className="h-4 w-px bg-white/[0.08] mx-0.5 shrink-0" />

          {/* Single clean Assemblies Popover Dropdown (removed duplicate native <select>) */}
          <div className="relative shrink-0" ref={assembliesMenuRef}>
            <button
              type="button"
              onClick={handleToggleAssemblies}
              title="Выбрать готовую сборку или механизм"
              className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
                isAssembliesOpen
                  ? 'bg-white/[0.11] border-white/[0.16] text-white'
                  : 'bg-white/[0.04] hover:bg-white/[0.08] border-white/[0.08] text-zinc-200'
              }`}
            >
              <Layers className="w-3.5 h-3.5 text-[#38bdf8]" />
              <span className="max-w-[170px] truncate">{activeAssemblyLabel}</span>
              <ChevronDown
                className={`w-3 h-3 text-zinc-400 transition-transform duration-150 ${
                  isAssembliesOpen ? 'rotate-180' : ''
                }`}
              />
            </button>

            {isAssembliesOpen && (
              <div
                style={{
                  top: assembliesMenuCoords ? `${assembliesMenuCoords.top}px` : '92px',
                  left: assembliesMenuCoords ? `${assembliesMenuCoords.left}px` : '220px',
                }}
                className="fixed z-[9999] bg-[#16181d] border border-white/[0.10] rounded-xl shadow-[0_16px_40px_rgba(0,0,0,0.65)] p-1.5 w-68 select-none"
              >
                <div className="text-[11px] font-medium text-zinc-500 px-2.5 py-1.5">
                  Сборки и механизмы
                </div>
                <div className="space-y-0.5">
                  {ASSEMBLY_PRESETS.map((item) => {
                    const isSelected = activePreset === item.id;
                    return (
                      <button
                        type="button"
                        key={item.id}
                        onClick={() => {
                          onSelectPreset(item.id);
                          setIsAssembliesOpen(false);
                        }}
                        className={`w-full flex items-start gap-2.5 px-2.5 py-2 rounded-lg transition-colors cursor-pointer text-left ${
                          isSelected
                            ? 'bg-white/[0.09] text-white'
                            : 'hover:bg-white/[0.05] text-zinc-300'
                        }`}
                      >
                        <div className="mt-0.5 shrink-0">{item.icon}</div>
                        <div className="flex-1 min-w-0">
                          <div className="text-xs font-medium truncate">
                            {item.label}
                          </div>
                          <div className="text-[11px] text-zinc-500 truncate mt-0.5">
                            {item.description}
                          </div>
                        </div>
                      </button>
                    );
                  })}
                </div>
              </div>
            )}
          </div>
        </div>
      )}

      {activeWorkbench === 'optimizer' && (
        <div className="flex items-center gap-1.5 shrink-0">
          {onOptimizeCurrentPart && (
            <button
              type="button"
              onClick={onOptimizeCurrentPart}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] text-xs font-semibold transition-colors cursor-pointer whitespace-nowrap shrink-0"
            >
              <Sparkles className="w-3.5 h-3.5" />
              <span>Применить план CBO</span>
            </button>
          )}

          {onValidateMesh && (
            <button
              type="button"
              onClick={onValidateMesh}
              className="flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg bg-white/[0.04] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.08] text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0"
            >
              <ShieldCheck className="w-3.5 h-3.5 text-emerald-400" />
              <span>Проверить сетку</span>
            </button>
          )}

          <div className="h-4 w-px bg-white/[0.08] mx-0.5 shrink-0" />

          <button
            type="button"
            onClick={() => onSelectPreset('ai_unopt_bushing')}
            className="px-2.5 py-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-300 border border-white/[0.07] text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            Втулка (5→1)
          </button>
          <button
            type="button"
            onClick={() => onSelectPreset('ai_unopt_flange_plate')}
            className="px-2.5 py-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-300 border border-white/[0.07] text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            Плита (8→3)
          </button>
          <button
            type="button"
            onClick={() => onSelectPreset('ai_unopt_hex_nut')}
            className="px-2.5 py-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-300 border border-white/[0.07] text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            Гайка (5→1)
          </button>

          {hasCompiledStlMapping && onToggleRustStlSource && (
            <button
              type="button"
              onClick={onToggleRustStlSource}
              className={`px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0 ${
                useCompiledRustStl
                  ? 'bg-amber-500/15 border-amber-500/40 text-amber-300'
                  : 'bg-white/[0.03] border-white/[0.07] text-zinc-300 hover:bg-white/[0.08]'
              }`}
            >
              {useCompiledRustStl ? 'Rust STL' : 'WGPU ядро'}
            </button>
          )}
        </div>
      )}

      {/* Right Zone: Clean Compact Viewport Display Controls */}
      <div className="flex items-center gap-1.5 shrink-0">
        <div className="relative flex items-center">
          <Eye className="w-3.5 h-3.5 text-zinc-400 pointer-events-none absolute left-2.5" />
          <select
            aria-label="Шейдер отображения"
            value={renderMode}
            onChange={(e) => onChangeRenderMode(e.target.value as RenderMode)}
            className="appearance-none bg-white/[0.04] hover:bg-white/[0.07] text-zinc-100 text-xs font-medium pl-7 pr-6 py-1.5 rounded-lg border border-white/[0.08] focus:outline-none focus:border-[#38bdf8]/60 cursor-pointer transition-colors"
          >
            {RENDER_MODES.map((m) => (
              <option key={m.id} value={m.id}>
                {m.label}
              </option>
            ))}
          </select>
          <ChevronDown className="w-3 h-3 text-zinc-400 pointer-events-none absolute right-2" />
        </div>

        <button
          type="button"
          onClick={onToggleCadEdges}
          aria-pressed={showCadEdges}
          title="Показать / скрыть ребра модели"
          className={`px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
            showCadEdges
              ? 'bg-[#38bdf8]/15 border-[#38bdf8]/40 text-[#7dd3fc]'
              : 'bg-white/[0.03] border-white/[0.07] text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07]'
          }`}
        >
          Рёбра
        </button>

        {onChangeSectionPlane && (
          <button
            type="button"
            data-testid="ribbon-section-toggle-btn"
            aria-pressed={Boolean(sectionPlane?.enabled)}
            onClick={() =>
              onChangeSectionPlane((prev) => ({
                ...prev,
                enabled: !prev.enabled,
              }))
            }
            title="Включить / выключить плоскость сечения (разрез с цветовой заливкой)"
            className={`px-2.5 py-1.5 rounded-lg border text-xs font-medium flex items-center gap-1 transition-colors cursor-pointer whitespace-nowrap ${
              sectionPlane?.enabled
                ? 'bg-orange-500/20 border-orange-400/50 text-orange-200'
                : 'bg-white/[0.03] border-white/[0.07] text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07]'
            }`}
          >
            <Scissors className="w-3.5 h-3.5" />
            <span>Разрез</span>
          </button>
        )}

        {onToggleForceVectors && (
          <button
            type="button"
            data-testid="ribbon-force-vectors-toggle-btn"
            onClick={onToggleForceVectors}
            aria-pressed={showForceVectors}
            title="Показать / скрыть 3D векторы действия сил и опор"
            className={`px-2.5 py-1.5 rounded-lg border text-xs font-medium flex items-center gap-1 transition-colors cursor-pointer whitespace-nowrap ${
              showForceVectors
                ? 'bg-orange-500/15 border-orange-400/45 text-orange-200'
                : 'bg-white/[0.03] border-white/[0.07] text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07]'
            }`}
          >
            <ArrowUpRight className="w-3.5 h-3.5" />
            <span>Силы</span>
          </button>
        )}

        {onToggleReferenceGrid && (
          <button
            type="button"
            onClick={onToggleReferenceGrid}
            aria-pressed={showReferenceGrid}
            aria-label="Показать / скрыть координатную сетку и оси"
            title="Показать / скрыть сетку и оси"
            className={`p-1.5 rounded-lg border transition-colors cursor-pointer ${
              showReferenceGrid
                ? 'bg-[#38bdf8]/15 border-[#38bdf8]/40 text-[#7dd3fc]'
                : 'bg-white/[0.03] border-white/[0.07] text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07]'
            }`}
          >
            <Grid className="w-3.5 h-3.5" />
          </button>
        )}

        <button
          type="button"
          onClick={onToggleProjectionMode}
          title="Переключить проекцию: Перспектива / Ортогональная (O)"
          className="px-2.5 py-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.07] text-xs font-medium transition-colors cursor-pointer whitespace-nowrap"
        >
          {projectionMode === 'perspective' ? 'Персп.' : 'Орто'}
        </button>

        {onChangeViewportLayout && (
          <button
            type="button"
            onClick={() =>
              onChangeViewportLayout(
                viewportLayout === 'quad' ? 'single' : 'quad'
              )
            }
            title="Раскладка: 1 вид / 4 вида (СКМ)"
            className={`px-2.5 py-1.5 rounded-lg border text-xs font-medium transition-colors cursor-pointer whitespace-nowrap ${
              viewportLayout === 'quad'
                ? 'bg-[#38bdf8]/15 border-[#38bdf8]/40 text-[#7dd3fc]'
                : 'bg-white/[0.03] border-white/[0.07] text-zinc-300 hover:bg-white/[0.08]'
            }`}
          >
            {viewportLayout === 'quad' ? '4 вида' : '1 вид'}
          </button>
        )}

        <button
          type="button"
          onClick={onFitCamera}
          aria-label="Центрировать камеру по габаритам модели"
          title="Центрировать камеру (F / R)"
          className="p-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-300 hover:text-white border border-white/[0.07] transition-colors cursor-pointer"
        >
          <Maximize2 className="w-3.5 h-3.5" />
        </button>

        <button
          type="button"
          onClick={onCaptureViewport}
          aria-label="Сохранить PNG скриншот"
          title="Сохранить скриншот PNG"
          className="p-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-300 hover:text-white border border-white/[0.07] transition-colors cursor-pointer"
        >
          <Camera className="w-3.5 h-3.5" />
        </button>
      </div>
    </div>
  );
};
