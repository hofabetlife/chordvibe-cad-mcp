import React, { useEffect, useMemo, useState } from 'react';
import {
  Flame,
  Zap,
  RotateCcw,
  Download,
  ArrowLeftRight,
  AlertTriangle,
  Database,
  Clock,
  Activity,
  Layers,
  Cpu,
  Plug,
  Square,
  X,
} from 'lucide-react';
import type {
  DestructionFieldMode,
  DestructionScenarioMode,
  DestructionTimelineEvent,
  SimulationSolverBackend,
} from '../types/cad';
import type { RustAccuracyLevel } from '../cad/rust_scene_sync';
import { formatCacheBytes } from '../cad/destruction_ui_config';
import {
  buildEnergyBalanceSeries,
  DEFORMATION_SCALE_PRESETS,
} from '../cad/field_colormaps';
import { formatDurationMsRu } from '../cad/coupled_sim_stream';
import type {
  DestructionBakeState,
  DestructionVisualState,
  DestructionActions,
  RustBridgeBundle,
} from '../types/ui_contracts';

export interface CadDestructionPanelProps {
  bake: DestructionBakeState;
  visual: Pick<DestructionVisualState, 'fieldMode' | 'deformScale'>;
  rustBridge?: RustBridgeBundle;
  actions: Pick<
    DestructionActions,
    | 'onChangeFieldMode'
    | 'onChangeDeformScale'
    | 'onChangeConfig'
    | 'onSelectScenario'
    | 'onBakeCache'
    | 'onClearCache'
    | 'onSeekFrame'
    | 'onExportCacheJson'
    | 'onCancelBake'
    | 'onDismissNativeBakeError'
  >;
}

const SCENARIO_OPTIONS: {
  id: DestructionScenarioMode;
  title: string;
  subtitle: string;
}[] = [
  {
    id: 'counter_clash',
    title: 'Встречное вращение шестерён',
    subtitle: 'Лобовой удар зубьев, пластическое смятие и локальный скол',
  },
  {
    id: 'torque_overload',
    title: 'Перегрузка редуктора',
    subtitle: 'Вращение в зацеплении с критическим моментом > σy',
  },
  {
    id: 'impact_crush',
    title: 'Ударный краш-тест детали',
    subtitle: 'Динамическое деформирование и разрушение CAD-модели',
  },
];

const FIELD_MODE_OPTIONS: {
  id: DestructionFieldMode;
  short: string;
  label: string;
}[] = [
  {
    id: 'shaded',
    short: 'Shaded',
    label: 'Реальная деформация',
  },
  {
    id: 'von_mises',
    short: 'σ_vM',
    label: 'Напряжения Von Mises (МПа)',
  },
  {
    id: 'plastic_strain',
    short: 'ε_p',
    label: 'Пластическая деформация (%)',
  },
  {
    id: 'damage',
    short: 'D',
    label: 'Повреждаемость (0..1)',
  },
];

function eventBadgeMeta(type: DestructionTimelineEvent['type']): {
  tag: string;
  colorClass: string;
} {
  switch (type) {
    case 'contact':
      return {
        tag: 'Контакт',
        colorClass: 'bg-sky-500/15 text-sky-300',
      };
    case 'yield_onset':
      return {
        tag: 'Текучесть',
        colorClass: 'bg-amber-500/15 text-amber-300',
      };
    case 'tooth_shear':
      return {
        tag: 'Скол',
        colorClass: 'bg-orange-500/15 text-orange-300',
      };
    case 'fragment_detachment':
      return {
        tag: 'Фрагмент',
        colorClass: 'bg-orange-400/15 text-orange-200',
      };
    case 'body_fracture':
      return {
        tag: 'Раскол',
        colorClass: 'bg-rose-500/15 text-rose-300',
      };
    case 'floor_bounce':
      return {
        tag: 'Стенд',
        colorClass: 'bg-cyan-500/15 text-cyan-300',
      };
  }
}

const RUST_ACCURACY_OPTIONS: {
  id: RustAccuracyLevel;
  label: string;
  hint: string;
}[] = [
  { id: 'standard', label: 'Станд.', hint: 'TET4 + быстрый контакт' },
  { id: 'high', label: 'Высок.', hint: 'Сглаженная сетка (Snap)' },
  { id: 'ultra', label: 'Ультра', hint: 'Квадратичные TET10 (точнее)' },
];

export const CadDestructionPanel: React.FC<CadDestructionPanelProps> = ({
  bake,
  visual,
  rustBridge,
  actions,
}) => {
  const {
    config,
    cache,
    currentFrame,
    isBaking,
    bakeProgressPct,
    bakeStageLabel,
    liveSolveStatus = null,
    isCacheStale,
    nativeBakeError = null,
    canCancelBake = false,
  } = bake;
  const { fieldMode, deformScale } = visual;
  const nativeRustConnected = rustBridge?.connected ?? false;
  const rustEndpointUrl = rustBridge?.endpointUrl ?? '';
  const rustDiagnosticMessage = rustBridge?.diagnosticMessage;
  const isProbingRust = rustBridge?.isProbing ?? false;
  const rustAccuracyLevel = rustBridge?.accuracyLevel ?? 'standard';
  const onChangeRustAccuracyLevel = rustBridge?.onChangeAccuracyLevel;
  const onConnectRustServer = rustBridge?.onConnectServer;
  const {
    onChangeFieldMode,
    onChangeDeformScale,
    onChangeConfig,
    onSelectScenario,
    onBakeCache,
    onClearCache,
    onSeekFrame,
    onExportCacheJson,
    onCancelBake,
    onDismissNativeBakeError,
  } = actions;
  const [endpointDraft, setEndpointDraft] = useState<string>(rustEndpointUrl);

  useEffect(() => {
    setEndpointDraft(rustEndpointUrl);
  }, [rustEndpointUrl]);

  const frameData = cache
    ? cache.frames[Math.max(0, Math.min(cache.frames.length - 1, currentFrame))]
    : null;

  const activeSolverBackend: SimulationSolverBackend =
    cache?.solverBackend ??
    (nativeRustConnected ? 'rust_fem_f64' : 'web_local_preview');
  const activeSolverLabel =
    cache?.solverLabel ??
    (nativeRustConnected ? 'Rust FEM f64' : 'Web Preview');

  const isHeadOnClash =
    Math.sign(config.motorRpmLeft) !== 0 &&
    Math.sign(config.motorRpmLeft) === Math.sign(config.motorRpmRight);

  const stressPct = frameData
    ? Math.min(
        100,
        Math.max(
          2,
          (frameData.metrics.peakStressMPa /
            Math.max(1, frameData.metrics.yieldLimitMPa)) *
            100
        )
      )
    : 0;

  const energySeries = useMemo(
    () => (cache ? buildEnergyBalanceSeries(cache.frames, 100, 48, 4) : null),
    [cache]
  );

  const playheadX =
    cache && cache.totalFrames > 0
      ? (currentFrame / cache.totalFrames) * 100
      : 0;

  return (
    <div className="space-y-4">
      {/* 0. Solver Backend & Rust Server Bridge */}
      <section className="space-y-2.5">
        <div className="flex items-center justify-between gap-2">
          <div className="flex items-center gap-1.5 min-w-0">
            <Cpu
              className={`w-3.5 h-3.5 shrink-0 ${
                activeSolverBackend === 'rust_fem_f64'
                  ? 'text-emerald-400'
                  : 'text-amber-400'
              }`}
            />
            <span className="text-xs font-medium text-zinc-200 truncate">
              Решатель FEM
            </span>
          </div>
          <span
            data-testid="solver-backend-badge"
            className={`text-[11px] font-mono font-medium shrink-0 ${
              activeSolverBackend === 'rust_fem_f64'
                ? 'text-emerald-400'
                : 'text-amber-400'
            }`}
          >
            {activeSolverLabel}
          </span>
        </div>

        {onConnectRustServer && (
          <div className="space-y-1.5">
            <div className="flex items-center gap-1.5">
              <input
                type="text"
                data-testid="rust-endpoint-input"
                aria-label="URL сервера Rust mcp-cad-server"
                placeholder="auto (/api) или http://127.0.0.1:8080"
                value={endpointDraft}
                onChange={(e) => setEndpointDraft(e.target.value)}
                onKeyDown={(e) => {
                  if (e.key === 'Enter' && !isProbingRust) {
                    onConnectRustServer(endpointDraft);
                  }
                }}
                className="flex-1 min-w-0 bg-[#181b21] border border-white/[0.08] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-[11px] font-mono text-zinc-200 placeholder:text-zinc-600"
              />
              <button
                type="button"
                data-testid="rust-connect-btn"
                disabled={isProbingRust}
                onClick={() => onConnectRustServer(endpointDraft)}
                className="px-2.5 py-1.5 rounded-lg bg-white/[0.05] hover:bg-white/[0.09] border border-white/[0.08] text-[11px] font-medium text-zinc-200 flex items-center gap-1 shrink-0 cursor-pointer disabled:opacity-60 transition-colors"
              >
                <Plug className="w-3 h-3 text-[#38bdf8]" />
                <span>
                  {isProbingRust
                    ? '...'
                    : nativeRustConnected
                      ? 'Обновить'
                      : 'Связать'}
                </span>
              </button>
            </div>

            {rustDiagnosticMessage && (
              <div
                data-testid="rust-diagnostic-msg"
                className={`text-[11px] leading-snug ${
                  nativeRustConnected ? 'text-emerald-400' : 'text-zinc-500'
                }`}
              >
                {rustDiagnosticMessage}
              </div>
            )}
          </div>
        )}

        {onChangeRustAccuracyLevel && (
          <div className="flex items-center justify-between gap-2 text-xs pt-1">
            <span className="text-zinc-400 shrink-0">Точность</span>
            <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.06]">
              {RUST_ACCURACY_OPTIONS.map((opt) => (
                <button
                  key={opt.id}
                  type="button"
                  title={opt.hint}
                  data-testid={`rust-accuracy-${opt.id}`}
                  onClick={() => onChangeRustAccuracyLevel(opt.id)}
                  className={`px-2 py-1 rounded-md text-[11px] font-medium cursor-pointer transition-colors ${
                    rustAccuracyLevel === opt.id
                      ? 'bg-white/[0.12] text-white'
                      : 'text-zinc-400 hover:text-zinc-200'
                  }`}
                >
                  {opt.label}
                </button>
              ))}
            </div>
          </div>
        )}
      </section>

      {/* Native Rust Bake Error / Fallback Banner */}
      {nativeBakeError && (
        <div
          data-testid="native-bake-error-banner"
          className="bg-rose-500/10 border border-rose-500/30 rounded-lg p-2.5 text-[11px] text-rose-200 flex items-start justify-between gap-2"
        >
          <div className="flex items-start gap-2 min-w-0">
            <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0 mt-0.5" />
            <div className="leading-snug break-words">
              <span className="text-rose-300 font-medium block">
                Переход на локальный расчёт:
              </span>
              <span className="text-rose-200/80">{nativeBakeError}</span>
            </div>
          </div>
          {onDismissNativeBakeError && (
            <button
              type="button"
              aria-label="Скрыть предупреждение"
              onClick={onDismissNativeBakeError}
              className="text-rose-300 hover:text-white shrink-0 cursor-pointer"
            >
              <X className="w-3.5 h-3.5" />
            </button>
          )}
        </div>
      )}

      {/* 1. Scenario Mode Selection */}
      <section className="pt-3 border-t border-white/[0.06] space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-xs font-medium text-zinc-200 flex items-center gap-1.5">
            <Flame className="w-3.5 h-3.5 text-orange-400" />
            <span>Сценарий</span>
          </span>
          <span className="text-[11px] font-mono text-zinc-500">480 Гц</span>
        </div>

        <div className="space-y-1.5">
          {SCENARIO_OPTIONS.map((sc) => {
            const active = config.scenarioMode === sc.id;
            return (
              <button
                key={sc.id}
                type="button"
                onClick={() => onSelectScenario(sc.id)}
                className={`w-full text-left px-3 py-2 rounded-lg border transition-colors cursor-pointer ${
                  active
                    ? 'bg-orange-500/10 border-orange-500/40 text-zinc-100'
                    : 'bg-white/[0.02] border-white/[0.06] text-zinc-300 hover:bg-white/[0.05]'
                }`}
              >
                <div className="text-xs font-medium">{sc.title}</div>
                <div className="text-[11px] text-zinc-500 mt-0.5 leading-snug">
                  {sc.subtitle}
                </div>
              </button>
            );
          })}
        </div>
      </section>

      {/* 2. Field Colormap & Deformation Scale */}
      <section className="pt-3 border-t border-white/[0.06] space-y-2.5 text-xs">
        <div className="flex items-center justify-between">
          <span className="font-medium text-zinc-200 flex items-center gap-1.5">
            <Layers className="w-3.5 h-3.5 text-[#38bdf8]" />
            <span>Поле визуализации</span>
          </span>
          <span className="text-[11px] font-mono text-[#38bdf8] tabular-nums">
            {deformScale}×
          </span>
        </div>

        <div className="space-y-1">
          {FIELD_MODE_OPTIONS.map((opt) => {
            const active = fieldMode === opt.id;
            return (
              <button
                key={opt.id}
                type="button"
                data-testid={`field-mode-${opt.id}`}
                onClick={() => onChangeFieldMode(opt.id)}
                className={`w-full text-left px-2.5 py-1.5 rounded-lg border text-[11px] flex items-center justify-between transition-colors cursor-pointer ${
                  active
                    ? 'bg-orange-500/10 border-orange-500/40 text-zinc-100 font-medium'
                    : 'bg-white/[0.02] border-white/[0.06] text-zinc-300 hover:bg-white/[0.05]'
                }`}
              >
                <span className="truncate">{opt.label}</span>
                <span
                  className={`font-mono text-[10px] shrink-0 ml-2 ${
                    active ? 'text-orange-400' : 'text-zinc-500'
                  }`}
                >
                  {opt.short}
                </span>
              </button>
            );
          })}
        </div>

        <div className="flex items-center justify-between pt-1">
          <span className="text-zinc-400">Масштаб u(t)</span>
          <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.06]">
            {DEFORMATION_SCALE_PRESETS.map((sc) => (
              <button
                key={sc}
                type="button"
                data-testid={`deform-scale-${sc}`}
                onClick={() => onChangeDeformScale(sc)}
                className={`px-2 py-0.5 rounded-md text-[11px] font-mono tabular-nums cursor-pointer transition-colors ${
                  deformScale === sc
                    ? 'bg-white/[0.12] text-white font-semibold'
                    : 'text-zinc-400 hover:text-zinc-200'
                }`}
              >
                {sc}×
              </button>
            ))}
          </div>
        </div>
      </section>

      {/* 3. Solver Parameters & Bake Action */}
      <section className="pt-3 border-t border-white/[0.06] space-y-3 text-xs">
        <div className="flex items-center justify-between">
          <span className="font-medium text-zinc-200">Параметры расчёта</span>
          <span className="text-[11px] font-mono text-zinc-500 tabular-nums">
            {Math.round(config.durationSec * config.fps)} кадр.
          </span>
        </div>

        {config.scenarioMode !== 'impact_crush' && (
          <div className="space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-zinc-400">Приводы (об/мин)</span>
              <button
                type="button"
                onClick={() =>
                  onChangeConfig({
                    ...config,
                    motorRpmRight: -config.motorRpmRight || -120,
                  })
                }
                title="Инвертировать направление правой шестерни"
                className="flex items-center gap-1 px-2 py-0.5 rounded-md bg-white/[0.04] hover:bg-white/[0.08] text-[11px] text-[#38bdf8] cursor-pointer transition-colors"
              >
                <ArrowLeftRight className="w-3 h-3" />
                <span>Инверт. ω₂</span>
              </button>
            </div>
            <div className="grid grid-cols-2 gap-2 font-mono tabular-nums">
              <div>
                <label className="text-[10px] font-sans text-zinc-500 block mb-0.5">
                  Левая ω₁
                </label>
                <input
                  type="number"
                  step={15}
                  value={config.motorRpmLeft}
                  onChange={(e) =>
                    onChangeConfig({
                      ...config,
                      motorRpmLeft: Number(e.target.value) || 0,
                    })
                  }
                  className="w-full bg-[#181b21] border border-white/[0.08] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2 py-1 text-zinc-100"
                />
              </div>
              <div>
                <label className="text-[10px] font-sans text-zinc-500 block mb-0.5">
                  Правая ω₂
                </label>
                <input
                  type="number"
                  step={15}
                  value={config.motorRpmRight}
                  onChange={(e) =>
                    onChangeConfig({
                      ...config,
                      motorRpmRight: Number(e.target.value) || 0,
                    })
                  }
                  className="w-full bg-[#181b21] border border-white/[0.08] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2 py-1 text-zinc-100"
                />
              </div>
            </div>
            <div className="text-[11px] text-zinc-500">
              Режим:{' '}
              <span className={isHeadOnClash ? 'text-orange-400' : 'text-[#38bdf8]'}>
                {isHeadOnClash
                  ? 'Встречный удар (зуб в зуб)'
                  : 'Перегрузка в зацеплении'}
              </span>
            </div>
          </div>
        )}

        {/* Impact Torque */}
        <div className="space-y-1">
          <div className="flex justify-between tabular-nums">
            <label htmlFor="destr-torque" className="text-zinc-400">
              Момент / Удар
            </label>
            <span className="font-mono text-orange-400 font-medium">
              {config.impactTorqueNm} Н·м
            </span>
          </div>
          <input
            id="destr-torque"
            type="range"
            min={60}
            max={450}
            step={10}
            value={config.impactTorqueNm}
            onChange={(e) =>
              onChangeConfig({
                ...config,
                impactTorqueNm: Number(e.target.value),
              })
            }
            className="w-full accent-orange-500 h-1 bg-white/[0.08] rounded cursor-pointer"
          />
        </div>

        {/* Brittleness */}
        <div className="space-y-1">
          <div className="flex justify-between tabular-nums">
            <label htmlFor="destr-brittleness" className="text-zinc-400">
              Хрупкость материала
            </label>
            <span className="font-mono text-zinc-200">
              {Math.round(config.brittleness * 100)}%
            </span>
          </div>
          <input
            id="destr-brittleness"
            type="range"
            min={20}
            max={98}
            step={2}
            value={Math.round(config.brittleness * 100)}
            onChange={(e) =>
              onChangeConfig({
                ...config,
                brittleness: Number(e.target.value) / 100,
              })
            }
            className="w-full accent-orange-500 h-1 bg-white/[0.08] rounded cursor-pointer"
          />
        </div>

        {/* Shard Count & Duration */}
        <div className="grid grid-cols-2 gap-2">
          <div>
            <label
              htmlFor="destr-shards"
              className="text-[11px] text-zinc-500 block mb-1"
            >
              Осколков / деталь
            </label>
            <select
              id="destr-shards"
              value={config.shardCountPerPart}
              onChange={(e) =>
                onChangeConfig({
                  ...config,
                  shardCountPerPart: Number(e.target.value),
                })
              }
              className="w-full bg-[#181b21] border border-white/[0.08] rounded-lg px-2 py-1 text-xs text-zinc-100 cursor-pointer"
            >
              <option value={14}>14 (быстро)</option>
              <option value={24}>24 (стандарт)</option>
              <option value={32}>32 (высоко)</option>
              <option value={42}>42 (детально)</option>
            </select>
          </div>
          <div>
            <label
              htmlFor="destr-duration"
              className="text-[11px] text-zinc-500 block mb-1"
            >
              Длительность
            </label>
            <select
              id="destr-duration"
              value={config.durationSec}
              onChange={(e) =>
                onChangeConfig({
                  ...config,
                  durationSec: Number(e.target.value),
                })
              }
              className="w-full bg-[#181b21] border border-white/[0.08] rounded-lg px-2 py-1 text-xs text-zinc-100 cursor-pointer"
            >
              <option value={1.5}>1.5 с (90 кадр.)</option>
              <option value={2.5}>2.5 с (150 кадр.)</option>
              <option value={4.0}>4.0 с (240 кадр.)</option>
            </select>
          </div>
        </div>

        {/* Gravity Switch */}
        <div className="flex items-center justify-between">
          <span className="text-zinc-400">Гравитация</span>
          <div className="flex items-center gap-0.5 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.06]">
            <button
              type="button"
              onClick={() => onChangeConfig({ ...config, gravityY: -9.81 })}
              className={`px-2 py-0.5 rounded-md text-[11px] font-mono cursor-pointer transition-colors ${
                config.gravityY < -1
                  ? 'bg-white/[0.12] text-white font-semibold'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              9.81 м/с²
            </button>
            <button
              type="button"
              onClick={() => onChangeConfig({ ...config, gravityY: 0 })}
              className={`px-2 py-0.5 rounded-md text-[11px] font-mono cursor-pointer transition-colors ${
                Math.abs(config.gravityY) < 0.1
                  ? 'bg-white/[0.12] text-white font-semibold'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              0 G
            </button>
          </div>
        </div>

        {/* Primary Bake CTA */}
        <div className="pt-1 space-y-2">
          <button
            type="button"
            data-testid="bake-destruction-btn"
            disabled={isBaking}
            onClick={onBakeCache}
            className={`w-full py-2 rounded-lg font-semibold text-xs flex items-center justify-center gap-1.5 transition-colors cursor-pointer disabled:opacity-60 ${
              isCacheStale && cache
                ? 'bg-amber-400 hover:bg-amber-300 text-[#0b0d12]'
                : 'bg-orange-500 hover:bg-orange-400 text-[#0b0d12]'
            }`}
          >
            <Zap className="w-3.5 h-3.5" />
            <span>
              {isBaking
                ? `Расчёт (${bakeProgressPct}%)...`
                : cache
                  ? isCacheStale
                    ? 'Перезапечь (изменено)'
                    : 'Перезапечь симуляцию'
                  : 'Запечь симуляцию'}
            </span>
          </button>

          {(isBaking || liveSolveStatus?.active) && (
            <div className="space-y-1.5 bg-white/[0.03] border border-white/[0.07] rounded-lg p-2.5">
              <div className="w-full h-1.5 rounded-full bg-white/[0.07] overflow-hidden">
                <div
                  className="h-full bg-[#38bdf8] rounded-full transition-all duration-150"
                  style={{
                    width: `${
                      liveSolveStatus?.active
                        ? liveSolveStatus.progressPct
                        : bakeProgressPct
                    }%`,
                  }}
                />
              </div>
              <div className="flex items-center justify-between gap-2">
                <div className="text-[11px] font-mono text-zinc-200 truncate">
                  {liveSolveStatus?.stageLabel || bakeStageLabel}
                </div>
                {(canCancelBake || liveSolveStatus?.cancellable) &&
                  onCancelBake && (
                    <button
                      type="button"
                      data-testid="cancel-bake-btn"
                      onClick={onCancelBake}
                      className="px-2 py-0.5 rounded-md bg-rose-500/15 hover:bg-rose-500/25 text-rose-300 text-[11px] flex items-center gap-1 shrink-0 cursor-pointer"
                    >
                      <Square className="w-2.5 h-2.5 fill-current" />
                      <span>Отмена</span>
                    </button>
                  )}
              </div>
              {liveSolveStatus && (
                <div className="grid grid-cols-2 gap-1 text-[10px] font-mono tabular-nums text-zinc-400">
                  <span>
                    Кадр{' '}
                    <strong className="text-orange-400">
                      {liveSolveStatus.framesCached}
                    </strong>
                    {liveSolveStatus.frameCount > 0
                      ? `/${liveSolveStatus.frameCount}`
                      : ''}
                  </span>
                  <span className="text-right">
                    σ=
                    <strong className="text-orange-300">
                      {liveSolveStatus.maxVonMisesMPa.toFixed(0)}
                    </strong>{' '}
                    МПа
                  </span>
                  <span>{formatDurationMsRu(liveSolveStatus.elapsedMs)}</span>
                  <span className="text-right text-[#38bdf8]">
                    ~{formatDurationMsRu(liveSolveStatus.estimatedRemainingMs)}
                  </span>
                </div>
              )}
            </div>
          )}

          {cache && !isBaking && (
            <div className="grid grid-cols-2 gap-1.5">
              <button
                type="button"
                onClick={onExportCacheJson}
                className="py-1.5 px-2 rounded-lg bg-white/[0.04] hover:bg-white/[0.08] border border-white/[0.07] text-[11px] text-zinc-300 flex items-center justify-center gap-1.5 cursor-pointer transition-colors"
              >
                <Download className="w-3 h-3 text-[#38bdf8]" />
                <span>JSON</span>
              </button>
              <button
                type="button"
                onClick={onClearCache}
                className="py-1.5 px-2 rounded-lg bg-white/[0.04] hover:bg-rose-500/15 border border-white/[0.07] text-[11px] text-zinc-400 hover:text-rose-300 flex items-center justify-center gap-1.5 cursor-pointer transition-colors"
              >
                <RotateCcw className="w-3 h-3" />
                <span>Очистить</span>
              </button>
            </div>
          )}
        </div>
      </section>

      {/* 4. Cached Frame Metrics, Energy Chart & Event Log */}
      {cache && frameData ? (
        <>
          <section className="pt-3 border-t border-white/[0.06] space-y-2.5 text-xs tabular-nums">
            <div className="flex items-center justify-between">
              <span className="font-medium text-zinc-200 flex items-center gap-1.5">
                <Activity className="w-3.5 h-3.5 text-orange-400" />
                <span>Кадр #{frameData.frameIndex}</span>
              </span>
              <span className="text-[11px] font-mono text-[#38bdf8]">
                {frameData.timeSec.toFixed(2)} с
              </span>
            </div>

            <div className="space-y-1">
              <div className="flex justify-between text-[11px] font-mono">
                <span className="text-zinc-400 font-sans">σ_vM / σ_y</span>
                <span
                  className={
                    frameData.metrics.peakStressMPa >=
                    frameData.metrics.yieldLimitMPa
                      ? 'text-rose-400 font-semibold'
                      : 'text-zinc-100'
                  }
                >
                  {frameData.metrics.peakStressMPa.toFixed(0)} /{' '}
                  {frameData.metrics.yieldLimitMPa.toFixed(0)} МПа
                </span>
              </div>
              <div className="w-full h-1.5 bg-white/[0.06] rounded-full overflow-hidden">
                <div
                  className={`h-full rounded-full transition-all duration-75 ${
                    stressPct >= 95
                      ? 'bg-rose-500'
                      : stressPct >= 65
                        ? 'bg-orange-400'
                        : 'bg-emerald-400'
                  }`}
                  style={{ width: `${stressPct}%` }}
                />
              </div>
            </div>

            <div className="grid grid-cols-2 gap-2 text-[11px] font-mono">
              <div className="bg-white/[0.025] px-2.5 py-2 rounded-lg">
                <span className="text-zinc-500 font-sans block text-[10px]">
                  Прогиб u_max
                </span>
                <span className="text-[#38bdf8] font-semibold">
                  {frameData.metrics.maxDisplacementMm.toFixed(3)} мм
                </span>
              </div>
              <div className="bg-white/[0.025] px-2.5 py-2 rounded-lg">
                <span className="text-zinc-500 font-sans block text-[10px]">
                  Пластичность ε_p
                </span>
                <span className="text-fuchsia-400 font-semibold">
                  {frameData.metrics.maxPlasticStrainPct.toFixed(2)} %
                </span>
              </div>
              <div className="bg-white/[0.025] px-2.5 py-2 rounded-lg">
                <span className="text-zinc-500 font-sans block text-[10px]">
                  Повреждаемость D
                </span>
                <span className="text-rose-400 font-semibold">
                  {frameData.metrics.maxDamage.toFixed(3)}
                </span>
              </div>
              <div className="bg-white/[0.025] px-2.5 py-2 rounded-lg">
                <span className="text-zinc-500 font-sans block text-[10px]">
                  Фрагменты
                </span>
                <span className="text-orange-400 font-semibold">
                  {frameData.metrics.activeShardsCount}/
                  {frameData.metrics.totalShardsCount} ·{' '}
                  {formatCacheBytes(cache.cacheBytes)}
                </span>
              </div>
            </div>
          </section>

          {/* 5. Energy Balance Chart */}
          {energySeries && (
            <section
              data-testid="energy-balance-chart"
              className="pt-3 border-t border-white/[0.06] space-y-2 text-[11px] font-mono tabular-nums"
            >
              <div className="flex items-center justify-between">
                <span className="font-sans text-xs font-medium text-zinc-200">
                  Баланс энергий
                </span>
                <span className="text-zinc-500">
                  max {energySeries.maxEnergyJ.toFixed(2)} Дж
                </span>
              </div>

              <div className="relative h-14 rounded-lg bg-[#0f1013] border border-white/[0.06] overflow-hidden">
                <svg
                  viewBox="0 0 100 48"
                  preserveAspectRatio="none"
                  className="w-full h-full"
                  aria-label="График баланса энергий"
                >
                  <line
                    x1="0"
                    y1="24"
                    x2="100"
                    y2="24"
                    stroke="rgba(255,255,255,0.06)"
                    strokeWidth="0.6"
                  />
                  {energySeries.kineticPoints && (
                    <polyline
                      fill="none"
                      stroke="#38bdf8"
                      strokeWidth="1.5"
                      vectorEffect="non-scaling-stroke"
                      points={energySeries.kineticPoints}
                    />
                  )}
                  {energySeries.elasticPoints && (
                    <polyline
                      fill="none"
                      stroke="#10b981"
                      strokeWidth="1.5"
                      vectorEffect="non-scaling-stroke"
                      points={energySeries.elasticPoints}
                    />
                  )}
                  {energySeries.plasticPoints && (
                    <polyline
                      fill="none"
                      stroke="#f59e0b"
                      strokeWidth="1.5"
                      vectorEffect="non-scaling-stroke"
                      points={energySeries.plasticPoints}
                    />
                  )}
                  {energySeries.fracturePoints && (
                    <polyline
                      fill="none"
                      stroke="#f43f5e"
                      strokeWidth="1.5"
                      vectorEffect="non-scaling-stroke"
                      points={energySeries.fracturePoints}
                    />
                  )}
                  <line
                    x1={playheadX}
                    y1="0"
                    x2={playheadX}
                    y2="48"
                    stroke="#f8fafc"
                    strokeOpacity="0.85"
                    strokeWidth="0.9"
                    vectorEffect="non-scaling-stroke"
                  />
                </svg>
              </div>

              <div className="grid grid-cols-2 gap-1.5 text-[10px]">
                <div className="flex items-center justify-between bg-white/[0.025] px-2 py-1 rounded-md">
                  <span className="text-[#38bdf8]">E_k</span>
                  <span className="text-zinc-200">
                    {frameData.metrics.kineticEnergyJ.toFixed(3)} Дж
                  </span>
                </div>
                <div className="flex items-center justify-between bg-white/[0.025] px-2 py-1 rounded-md">
                  <span className="text-emerald-400">E_e</span>
                  <span className="text-zinc-200">
                    {frameData.metrics.elasticEnergyJ.toFixed(3)} Дж
                  </span>
                </div>
                <div className="flex items-center justify-between bg-white/[0.025] px-2 py-1 rounded-md">
                  <span className="text-amber-400">E_p</span>
                  <span className="text-zinc-200">
                    {frameData.metrics.plasticEnergyJ.toFixed(3)} Дж
                  </span>
                </div>
                <div className="flex items-center justify-between bg-white/[0.025] px-2 py-1 rounded-md">
                  <span className="text-rose-400">E_f</span>
                  <span className="text-zinc-200">
                    {frameData.metrics.fractureEnergyJ.toFixed(3)} Дж
                  </span>
                </div>
              </div>
            </section>
          )}

          {/* 6. Event Log */}
          <section
            data-testid="destruction-event-log"
            className="pt-3 border-t border-white/[0.06] space-y-2"
          >
            <div className="flex items-center justify-between text-xs text-zinc-300">
              <span className="flex items-center gap-1.5 font-medium">
                <Clock className="w-3.5 h-3.5 text-orange-400" />
                <span>События ({cache.events.length})</span>
              </span>
            </div>

            {cache.events.length === 0 ? (
              <div className="text-xs text-zinc-500 flex items-center gap-1.5">
                <AlertTriangle className="w-3.5 h-3.5 text-amber-400 shrink-0" />
                <span>
                  Детали выдержали нагрузку. Увеличьте момент или хрупкость.
                </span>
              </div>
            ) : (
              <div className="space-y-1 max-h-48 overflow-y-auto pr-0.5">
                {cache.events.map((ev, idx) => {
                  const isCurrent = Math.abs(ev.frameIndex - currentFrame) <= 2;
                  const meta = eventBadgeMeta(ev.type);
                  return (
                    <button
                      key={`${ev.type}_${ev.frameIndex}_${idx}`}
                      type="button"
                      onClick={() => onSeekFrame(ev.frameIndex)}
                      className={`w-full text-left px-2.5 py-1.5 rounded-lg border text-[11px] flex items-center justify-between gap-2 transition-colors cursor-pointer ${
                        isCurrent
                          ? 'bg-orange-500/10 border-orange-500/40 text-zinc-100'
                          : 'bg-white/[0.02] border-transparent text-zinc-300 hover:bg-white/[0.05]'
                      }`}
                    >
                      <div className="flex items-center gap-1.5 min-w-0">
                        <span
                          className={`px-1.5 py-0.5 rounded text-[10px] font-medium shrink-0 ${meta.colorClass}`}
                        >
                          {meta.tag}
                        </span>
                        <span className="truncate">{ev.label}</span>
                      </div>
                      <span className="font-mono text-[10px] text-orange-400 tabular-nums shrink-0">
                        #{ev.frameIndex}
                      </span>
                    </button>
                  );
                })}
              </div>
            )}
          </section>
        </>
      ) : (
        <div className="pt-3 border-t border-white/[0.06] text-xs text-zinc-500 space-y-1">
          <div className="flex items-center gap-1.5 text-zinc-300 font-medium">
            <Database className="w-3.5 h-3.5 text-orange-400" />
            <span>Кэш не рассчитан</span>
          </div>
          <p className="leading-relaxed">
            Задайте параметры и нажмите «Запечь симуляцию» для расчёта полей σ_vM, ε_p, D и локального разрушения.
          </p>
        </div>
      )}
    </div>
  );
};
