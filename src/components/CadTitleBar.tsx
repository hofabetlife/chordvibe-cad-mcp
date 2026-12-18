import React, { useRef } from 'react';
import {
  Cpu,
  HelpCircle,
  Box,
  Activity,
  Play,
  Monitor,
  PanelLeft,
  PanelRight,
  Radio,
  ChevronDown,
  Brush,
  Save,
  FolderOpen,
  Trash2,
} from 'lucide-react';
import { EngineeringWorkbench, QualityPreset } from '../types/cad';
import { ENGINEERING_WORKBENCHES } from '../cad/workbenches';
import {
  EMPTY_SCENE_PRESET_ID,
  MCP_LIVE_PRESET_ID,
} from '../cad/live_sync_adapter';

interface CadTitleBarProps {
  activeWorkbench: EngineeringWorkbench;
  onSelectWorkbench: (wb: EngineeringWorkbench) => void;
  activePreset: string;
  onSelectPreset: (presetId: string) => void;
  quality: QualityPreset;
  onChangeQuality: (q: QualityPreset) => void;
  onCaptureViewport: () => void;
  onExportStl: () => void;
  onImportStlFile: (file: File) => void;
  onLoadNativeStlUrl: (stlUrl: string, label: string) => void;
  isWatertight: boolean;
  eulerGenus: number;
  showLeftPanel: boolean;
  onToggleLeftPanel: () => void;
  showRightPanel: boolean;
  onToggleRightPanel: () => void;
  onSwitchToPreviewWindow: () => void;
  onOpenHelp?: () => void;
  liveSyncEnabled?: boolean;
  liveSyncConnected?: boolean;
  livePartsCount?: number;
  liveLastToolName?: string;
  onToggleLiveSync?: () => void;
  onClearScene?: () => void;
  onSaveProject?: () => void;
  onLoadProjectFile?: (file: File) => void;
}

const PRESET_GROUPS: {
  group: string;
  items: { id: string; label: string }[];
}[] = [
  {
    group: 'Детали и примитивы',
    items: [
      { id: 'v8_piston', label: 'Поршень ДВС V8' },
      { id: 'spur_gear', label: 'Шестерня Z=20, m=2.0' },
      { id: 'hex_nut_m10', label: 'Гайка М10 DIN 934' },
      { id: 'twist_drill', label: 'Спиральное сверло Ø10 мм' },
      { id: 'wheel_rim', label: 'Литой автодиск 18"' },
      { id: 'coil_spring', label: 'Винтовая пружина' },
      { id: 'lightbulb_e27', label: 'Лампа E27 A60' },
    ],
  },
  {
    group: 'Сборки, прочность и разрушение',
    items: [
      { id: 'gear_transmission', label: 'Редуктор Z1=20 / Z2=40' },
      { id: 'bracket_fea', label: 'Консольная балка (МКЭ)' },
      { id: 'crank_mechanism', label: 'Кривошипно-шатунный механизм' },
      { id: 'gears_clash_destruction', label: 'Столкновение шестерён' },
      { id: 'gear_overload_burst', label: 'Перегрузка редуктора' },
    ],
  },
  {
    group: 'Скульптинг (Z-Sculpt)',
    items: [
      { id: 'sculpt_clay_sphere', label: 'Шар глины DynaMesh (Polysphere)' },
      { id: 'sculpt_bust_blank', label: 'Скульптурный бюст (Z-Bust)' },
    ],
  },
  {
    group: 'Оптимизация DAG и эталоны QA',
    items: [
      { id: 'ai_unopt_bushing', label: 'Втулка ИИ (5 → 1 оп.)' },
      { id: 'ai_unopt_flange_plate', label: 'Плита ИИ (8 → 3 оп.)' },
      { id: 'ai_unopt_hex_nut', label: 'Гайка М10 ИИ (5 → 1 оп.)' },
      { id: 'qa_hex_chamfer', label: 'Призма с фаской (QA)' },
      { id: 'qa_revolve_180', label: 'Тело вращения 180° (QA)' },
      { id: 'qa_csg_two_holes', label: 'Блок с 2 отверстиями (QA)' },
    ],
  },
];

const WORKBENCH_SHORT_LABELS: Record<EngineeringWorkbench, string> = {
  modeling: 'Моделирование',
  sculpting: 'Скульптинг',
  fea: 'Прочность',
  simulation: 'Симуляция',
  optimizer: 'Оптимизатор',
};

export const CadTitleBar: React.FC<CadTitleBarProps> = ({
  activeWorkbench,
  onSelectWorkbench,
  activePreset,
  onSelectPreset,
  showLeftPanel,
  onToggleLeftPanel,
  showRightPanel,
  onToggleRightPanel,
  onSwitchToPreviewWindow,
  onOpenHelp,
  liveSyncEnabled = true,
  liveSyncConnected = false,
  livePartsCount = 0,
  liveLastToolName,
  onToggleLiveSync,
  onClearScene,
  onSaveProject,
  onLoadProjectFile,
}) => {
  const projectInputRef = useRef<HTMLInputElement>(null);
  const getWorkbenchIcon = (id: EngineeringWorkbench) => {
    switch (id) {
      case 'modeling':
        return <Box className="w-3.5 h-3.5 shrink-0" />;
      case 'sculpting':
        return <Brush className="w-3.5 h-3.5 shrink-0" />;
      case 'fea':
        return <Activity className="w-3.5 h-3.5 shrink-0" />;
      case 'simulation':
        return <Play className="w-3.5 h-3.5 shrink-0" />;
      case 'optimizer':
        return <Cpu className="w-3.5 h-3.5 shrink-0" />;
    }
  };

  const isViewingLive = activePreset === MCP_LIVE_PRESET_ID;
  const liveLabel = !liveSyncEnabled
    ? livePartsCount > 0
      ? `MCP (${livePartsCount})`
      : 'MCP пауза'
    : livePartsCount > 0
      ? `MCP · ${livePartsCount}`
      : 'MCP';

  const liveTooltip = !liveSyncEnabled
    ? livePartsCount > 0
      ? `Live MCP на паузе. Нажмите, чтобы открыть сцену агента (${livePartsCount} дет.)`
      : 'Live MCP на паузе. Нажмите, чтобы включить синхронизацию с агентом'
    : livePartsCount > 0
      ? `Подключено к MCP-агенту (${livePartsCount} дет.${liveLastToolName ? `, последняя команда: ${liveLastToolName}` : ''}). Нажмите для паузы`
      : 'Ожидание команд от MCP-агента. Модели будут появляться автоматически';

  return (
    <header className="min-h-12 lg:h-12 bg-[#0f1013] border-b border-white/[0.07] px-2.5 sm:px-3.5 py-1.5 lg:py-0 flex flex-wrap lg:flex-nowrap items-center justify-between gap-2 lg:gap-4 select-none shrink-0 z-30">
      {/* Zone 1: Brand + Scene Selector + Compact Live MCP Toggle */}
      <div className="flex items-center gap-2.5 min-w-0 shrink">
        <div className="flex items-center gap-2 shrink-0">
          <div className="w-7 h-7 rounded-lg bg-white/[0.06] border border-white/[0.08] flex items-center justify-center text-[#38bdf8]">
            <Box className="w-4 h-4" />
          </div>
          <span className="font-semibold text-[13px] tracking-tight text-zinc-100 whitespace-nowrap">
            MCP-CAD
          </span>
        </div>

        <div className="h-4 w-px bg-white/[0.08] shrink-0" />

        <div className="relative flex items-center min-w-0">
          <select
            aria-label="Выбор инженерной сцены"
            value={activePreset}
            onChange={(e) => onSelectPreset(e.target.value)}
            className="appearance-none bg-white/[0.04] hover:bg-white/[0.07] text-zinc-100 text-xs font-medium pl-2.5 pr-7 py-1.5 rounded-lg border border-white/[0.08] focus:outline-none focus:border-[#38bdf8]/60 transition-colors cursor-pointer max-w-[190px] xl:max-w-[220px] truncate"
          >
            <option value={MCP_LIVE_PRESET_ID}>
              {livePartsCount > 0
                ? `Live-сцена MCP (${livePartsCount} дет.)`
                : 'Live-сцена MCP'}
            </option>
            <option value={EMPTY_SCENE_PRESET_ID}>Пустая сцена</option>
            {PRESET_GROUPS.map((g) => (
              <optgroup key={g.group} label={g.group}>
                {g.items.map((s) => (
                  <option key={s.id} value={s.id}>
                    {s.label}
                  </option>
                ))}
              </optgroup>
            ))}
          </select>
          <ChevronDown className="w-3.5 h-3.5 text-zinc-400 pointer-events-none absolute right-2" />
        </div>

        {onClearScene && (
          <button
            type="button"
            data-testid="studio-clear-scene-btn"
            onClick={onClearScene}
            aria-label="Очистить сцену"
            title="Очистить сцену от всего (удалить все детали, шарниры, МКЭ, симуляции и референсы)"
            className="flex items-center gap-1.5 px-2 py-1.5 rounded-lg text-xs font-medium bg-white/[0.04] hover:bg-rose-500/15 text-zinc-400 hover:text-rose-300 border border-white/[0.08] hover:border-rose-500/35 transition-colors cursor-pointer whitespace-nowrap shrink-0"
          >
            <Trash2 className="w-3.5 h-3.5 shrink-0" />
            <span className="hidden 2xl:inline">Очистить</span>
          </button>
        )}

        {onToggleLiveSync && (
          <button
            type="button"
            onClick={onToggleLiveSync}
            aria-pressed={liveSyncEnabled}
            aria-label="Переключить Live MCP синхронизацию с агентом"
            title={liveTooltip}
            className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-xs font-medium border transition-colors cursor-pointer whitespace-nowrap shrink-0 ${
              !liveSyncEnabled
                ? 'bg-transparent border-white/[0.08] text-zinc-400 hover:text-zinc-200 hover:bg-white/[0.04]'
                : livePartsCount > 0 || isViewingLive
                  ? 'bg-emerald-500/12 border-emerald-500/30 text-emerald-300 hover:bg-emerald-500/20'
                  : liveSyncConnected
                    ? 'bg-[#38bdf8]/10 border-[#38bdf8]/25 text-[#7dd3fc] hover:bg-[#38bdf8]/15'
                    : 'bg-white/[0.04] border-white/[0.08] text-zinc-300 hover:bg-white/[0.07]'
            }`}
          >
            <Radio className="w-3.5 h-3.5 shrink-0" />
            <span>{liveLabel}</span>
          </button>
        )}
      </div>

      {/* Zone 2: Unified Neutral Segmented Workbench Switcher */}
      <nav
        aria-label="Инженерные разделы"
        className="order-3 lg:order-2 w-full lg:w-auto flex items-center gap-0.5 bg-white/[0.03] p-1 rounded-xl border border-white/[0.07] overflow-x-auto shrink-0"
      >
        {ENGINEERING_WORKBENCHES.map((wb) => {
          const isActive = activeWorkbench === wb.id;
          return (
            <button
              key={wb.id}
              type="button"
              onClick={() => onSelectWorkbench(wb.id)}
              title={wb.subtitle}
              className={`flex items-center gap-1.5 px-3 py-1 rounded-lg text-xs font-medium transition-colors cursor-pointer whitespace-nowrap shrink-0 ${
                isActive
                  ? 'bg-white/[0.11] text-white shadow-[inset_0_1px_0_rgba(255,255,255,0.08)]'
                  : 'text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.04]'
              }`}
            >
              <span className={isActive ? 'text-[#38bdf8]' : 'text-zinc-500'}>
                {getWorkbenchIcon(wb.id)}
              </span>
              <span>{WORKBENCH_SHORT_LABELS[wb.id]}</span>
            </button>
          );
        })}
      </nav>

      {/* Zone 3: Panel Toggles, Help & Clean Preview Switch */}
      <div className="order-2 lg:order-3 flex items-center gap-2 shrink-0">
        <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.07]">
          <button
            type="button"
            onClick={onToggleLeftPanel}
            title={showLeftPanel ? 'Скрыть левую панель' : 'Показать левую панель'}
            aria-label="Переключить левую панель"
            aria-pressed={showLeftPanel}
            className={`p-1.5 rounded-md transition-colors cursor-pointer ${
              showLeftPanel
                ? 'bg-white/[0.09] text-zinc-100'
                : 'text-zinc-500 hover:text-zinc-200'
            }`}
          >
            <PanelLeft className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={onToggleRightPanel}
            title={showRightPanel ? 'Скрыть инспектор' : 'Показать инспектор'}
            aria-label="Переключить правую панель"
            aria-pressed={showRightPanel}
            className={`p-1.5 rounded-md transition-colors cursor-pointer ${
              showRightPanel
                ? 'bg-white/[0.09] text-zinc-100'
                : 'text-zinc-500 hover:text-zinc-200'
            }`}
          >
            <PanelRight className="w-3.5 h-3.5" />
          </button>
        </div>

        {(onSaveProject || onLoadProjectFile) && (
          <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.07]">
            {onLoadProjectFile && (
              <>
                <input
                  ref={projectInputRef}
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
                  onClick={() => projectInputRef.current?.click()}
                  title="Открыть сохранённый проект (.mcpcad.json)"
                  aria-label="Открыть проект"
                  className="p-1.5 rounded-md text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.07] transition-colors cursor-pointer"
                >
                  <FolderOpen className="w-3.5 h-3.5" />
                </button>
              </>
            )}
            {onSaveProject && (
              <button
                type="button"
                onClick={onSaveProject}
                title="Сохранить проект (.mcpcad.json)"
                aria-label="Сохранить проект"
                className="p-1.5 rounded-md text-[#7dd3fc] hover:text-white hover:bg-[#38bdf8]/20 transition-colors cursor-pointer"
              >
                <Save className="w-3.5 h-3.5" />
              </button>
            )}
          </div>
        )}

        {onOpenHelp && (
          <button
            type="button"
            onClick={onOpenHelp}
            aria-label="Справка по управлению и горячим клавишам"
            title="Справка и горячие клавиши (F1)"
            className="p-1.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.08] text-zinc-400 hover:text-zinc-100 border border-white/[0.07] transition-colors cursor-pointer shrink-0"
          >
            <HelpCircle className="w-4 h-4" />
          </button>
        )}

        <button
          type="button"
          onClick={onSwitchToPreviewWindow}
          title="Переключиться в чистый режим 3D просмотра (Tab)"
          className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-xs font-medium bg-white/[0.07] hover:bg-white/[0.12] text-zinc-100 border border-white/[0.09] transition-colors cursor-pointer whitespace-nowrap shrink-0"
        >
          <Monitor className="w-3.5 h-3.5 text-[#38bdf8]" />
          <span>Просмотр</span>
        </button>
      </div>
    </header>
  );
};
