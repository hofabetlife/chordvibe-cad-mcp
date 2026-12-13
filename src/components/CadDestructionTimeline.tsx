import React, { useMemo, useState } from 'react';
import {
  Play,
  Pause,
  SkipBack,
  SkipForward,
  ChevronLeft,
  ChevronRight,
  Repeat,
  Flame,
  Sparkles,
  ChevronDown,
  ChevronUp,
  Database,
  Zap,
  RotateCcw,
  Radio,
  Square,
} from 'lucide-react';
import type { DestructionTimelineEvent } from '../types/cad';
import { formatCacheBytes } from '../cad/destruction_ui_config';
import { buildEnergyBalanceSeries } from '../cad/field_colormaps';
import { formatDurationMsRu } from '../cad/coupled_sim_stream';

import type {
  DestructionActions,
  DestructionBakeState,
  DestructionPlaybackState,
  DestructionVisualState,
  PlaybackSpeed,
} from '../types/ui_contracts';

export type { PlaybackSpeed };

const PLAYBACK_SPEEDS: PlaybackSpeed[] = [0.1, 0.25, 0.5, 1, 2];

export interface CadDestructionTimelineProps {
  bake: Pick<
    DestructionBakeState,
    | 'cache'
    | 'currentFrame'
    | 'isBaking'
    | 'bakeProgressPct'
    | 'bakeStageLabel'
    | 'liveSolveStatus'
    | 'isCacheStale'
  >;
  playback: DestructionPlaybackState;
  visual: Partial<DestructionVisualState> &
    Pick<DestructionVisualState, 'showStressGlow' | 'showSparks'>;
  actions: Pick<
    DestructionActions,
    | 'onSeekFrame'
    | 'onTogglePlay'
    | 'onStepFrame'
    | 'onChangeSpeed'
    | 'onToggleLoop'
    | 'onToggleStressGlow'
    | 'onToggleSparks'
    | 'onBakeCache'
  > &
    Partial<
      Pick<
        DestructionActions,
        | 'onChangeFieldMode'
        | 'onChangeDeformScale'
        | 'onToggleFollowLive'
        | 'onCancelBake'
        | 'onClearCache'
      >
    >;
}

export const CadDestructionTimeline: React.FC<CadDestructionTimelineProps> = ({
  bake,
  playback,
  visual,
  actions,
}) => {
  const {
    cache,
    isBaking,
    bakeProgressPct,
    bakeStageLabel,
    liveSolveStatus = null,
    isCacheStale,
    currentFrame,
  } = bake;
  const {
    isPlaying,
    playbackSpeed,
    loopEnabled,
    followLiveFrame = true,
  } = playback;
  const { showStressGlow, showSparks, fieldMode = 'shaded' } = visual;
  const {
    onChangeFieldMode,
    onSeekFrame,
    onTogglePlay,
    onStepFrame,
    onChangeSpeed,
    onToggleLoop,
    onToggleStressGlow,
    onToggleSparks,
    onToggleFollowLive,
    onBakeCache,
    onCancelBake,
    onClearCache,
  } = actions;
  const [collapsed, setCollapsed] = useState(false);
  const [trackOverlayMode, setTrackOverlayMode] = useState<'energy' | 'stress'>(
    'energy'
  );

  const isSolveActive = isBaking || Boolean(liveSolveStatus?.active);
  const effectivePct = Math.max(
    0,
    Math.min(
      100,
      liveSolveStatus?.active ? liveSolveStatus.progressPct : bakeProgressPct
    )
  );
  const effectiveStage = liveSolveStatus?.stageLabel || bakeStageLabel;
  const maxPlayableFrame = cache ? Math.max(0, cache.frames.length - 1) : 0;

  const stressSparklinePoints = useMemo(() => {
    if (!cache || cache.frames.length < 2) return '';
    const maxS = Math.max(1, cache.maxStressOverallMPa);
    const total = cache.frames.length - 1;
    const pts: string[] = [];
    for (let i = 0; i < cache.frames.length; i++) {
      const x = (i / total) * 100;
      const norm = Math.min(1, cache.frames[i].metrics.peakStressMPa / maxS);
      const y = 30 - norm * 24;
      pts.push(`${x.toFixed(2)},${y.toFixed(2)}`);
    }
    return pts.join(' ');
  }, [cache]);

  const energyTrackSeries = useMemo(
    () => (cache ? buildEnergyBalanceSeries(cache.frames, 100, 32, 3) : null),
    [cache]
  );

  const activeFrameData = cache
    ? cache.frames[Math.max(0, Math.min(cache.frames.length - 1, currentFrame))]
    : null;

  const progressPct =
    cache && cache.totalFrames > 0
      ? (currentFrame / cache.totalFrames) * 100
      : 0;

  const eventColor = (type: DestructionTimelineEvent['type']) => {
    switch (type) {
      case 'contact':
        return '#38bdf8';
      case 'yield_onset':
        return '#eab308';
      case 'tooth_shear':
        return '#f97316';
      case 'fragment_detachment':
        return '#fb923c';
      case 'body_fracture':
        return '#ef4444';
      case 'floor_bounce':
        return '#22d3ee';
    }
  };

  const etaStr = liveSolveStatus
    ? formatDurationMsRu(liveSolveStatus.estimatedRemainingMs)
    : '—';
  const elapsedStr = liveSolveStatus
    ? formatDurationMsRu(liveSolveStatus.elapsedMs)
    : '—';

  if (collapsed) {
    return (
      <div
        data-testid="destruction-timeline-collapsed"
        className="absolute bottom-3 left-1/2 -translate-x-1/2 z-30 flex items-center gap-2 px-3 py-1.5 rounded-xl bg-[#121418]/90 backdrop-blur-md border border-white/[0.10] shadow-xl text-xs font-mono text-zinc-200"
      >
        <Database className="w-3.5 h-3.5 text-orange-400" />
        <span className="tabular-nums">
          {isSolveActive
            ? `FEM ${effectivePct}% · Кадр ${
                liveSolveStatus?.framesCached ?? (cache ? cache.frames.length : 0)
              }${
                liveSolveStatus?.frameCount ? `/${liveSolveStatus.frameCount}` : ''
              }${liveSolveStatus?.estimatedRemainingMs != null ? ` · ~${etaStr}` : ''}`
            : cache
              ? `${cache.solverLabel} · Кадр ${currentFrame}/${maxPlayableFrame}`
              : 'Симуляция разрушения'}
        </span>
        {isSolveActive && liveSolveStatus?.cancellable && onCancelBake && (
          <button
            type="button"
            onClick={onCancelBake}
            className="px-2 py-0.5 rounded-md bg-rose-500/15 hover:bg-rose-500/25 text-rose-300 font-medium cursor-pointer"
          >
            Отмена
          </button>
        )}
        {cache && !isSolveActive && (
          <button
            type="button"
            onClick={onTogglePlay}
            aria-label={
              isPlaying ? 'Пауза воспроизведения кэша' : 'Воспроизвести кэш'
            }
            className="px-2.5 py-0.5 rounded-md bg-orange-500 hover:bg-orange-400 text-[#0b0d12] font-sans font-semibold cursor-pointer"
          >
            {isPlaying ? 'Пауза' : 'Пуск'}
          </button>
        )}
        <button
          type="button"
          onClick={() => setCollapsed(false)}
          aria-label="Развернуть таймлайн разрушения"
          className="flex items-center gap-1 px-2 py-0.5 rounded-md bg-white/[0.06] hover:bg-white/[0.12] text-zinc-200 font-sans cursor-pointer"
        >
          <ChevronUp className="w-3.5 h-3.5" />
          <span>Таймлайн</span>
        </button>
      </div>
    );
  }

  return (
    <div
      data-testid="destruction-timeline"
      className="absolute bottom-3 left-1/2 -translate-x-1/2 z-30 w-[min(920px,calc(100%-24px))] rounded-xl bg-[#121418]/90 backdrop-blur-md border border-white/[0.10] shadow-2xl text-zinc-100 select-none overflow-hidden"
    >
      {/* Header */}
      <div className="flex items-center justify-between px-3.5 py-2 border-b border-white/[0.07] gap-2">
        <div className="flex items-center gap-2.5 text-xs min-w-0">
          <div className="flex items-center gap-1.5 text-orange-400 font-medium shrink-0">
            <Flame className="w-3.5 h-3.5" />
            <span>Таймлайн симуляции</span>
          </div>

          {(cache || liveSolveStatus) && (
            <span
              data-testid="timeline-solver-badge"
              className={`text-[11px] font-mono shrink-0 ${
                cache?.solverBackend === 'rust_fem_f64' ||
                liveSolveStatus?.source === 'rust_fem' ||
                liveSolveStatus?.source === 'live_sync'
                  ? 'text-emerald-400'
                  : 'text-amber-400'
              }`}
            >
              {cache?.solverLabel ??
                (liveSolveStatus?.source === 'web_local'
                  ? 'Web Preview'
                  : 'Rust FEM f64')}
            </span>
          )}

          {isSolveActive ? (
            <span className="text-[#38bdf8] text-[11px] font-mono truncate tabular-nums">
              {cache
                ? `${cache.frames.length} кадр.`
                : `Расчёт ${effectivePct}%`}
            </span>
          ) : cache ? (
            <span
              className="text-zinc-500 text-[11px] font-mono tabular-nums truncate"
              title={`Запечено за ${cache.bakeTimeMs.toFixed(0)} мс`}
            >
              {cache.frames.length} кадр. · {formatCacheBytes(cache.cacheBytes)}
              {isCacheStale ? ' · Устарел' : ''}
            </span>
          ) : (
            <span className="text-zinc-500 text-[11px] truncate">
              Кэш не рассчитан
            </span>
          )}
        </div>

        <div className="flex items-center gap-2.5 shrink-0">
          {cache && activeFrameData && (
            <span className="hidden md:inline text-[11px] font-mono tabular-nums text-zinc-400 truncate max-w-[260px]">
              σ=
              <strong className="text-orange-400">
                {activeFrameData.metrics.peakStressMPa.toFixed(0)}
              </strong>{' '}
              МПа
            </span>
          )}
          <button
            type="button"
            onClick={() => setCollapsed(true)}
            aria-label="Свернуть таймлайн разрушения"
            className="flex items-center gap-1 px-2 py-1 rounded-md hover:bg-white/[0.06] text-[11px] text-zinc-400 hover:text-zinc-100 cursor-pointer whitespace-nowrap transition-colors"
          >
            <ChevronDown className="w-3.5 h-3.5" />
            <span>Свернуть</span>
          </button>
        </div>
      </div>

      {/* Body */}
      <div className="px-3.5 py-2.5 space-y-2.5">
        {isSolveActive && (
          <div
            data-testid="live-fem-progress-hud"
            className="space-y-1.5 px-3 py-2 rounded-lg bg-white/[0.03] border border-white/[0.07]"
          >
            <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono tabular-nums">
              <div className="flex items-center gap-2 min-w-0">
                <span className="text-[#38bdf8] font-semibold shrink-0">
                  FEM
                </span>
                <span className="text-zinc-200 font-sans truncate max-w-[320px]">
                  {effectiveStage}
                </span>
              </div>

              <div className="flex items-center gap-2.5 shrink-0 flex-wrap">
                {liveSolveStatus && (
                  <>
                    <span className="text-zinc-300">
                      Кадр{' '}
                      <strong className="text-orange-400">
                        {liveSolveStatus.framesCached}
                      </strong>
                      {liveSolveStatus.frameCount > 0
                        ? `/${liveSolveStatus.frameCount}`
                        : ''}
                    </span>
                    <span className="text-[#38bdf8]">
                      t={liveSolveStatus.currentTimeSec.toFixed(3)}с
                    </span>
                    <span className="text-orange-300">
                      σ={liveSolveStatus.maxVonMisesMPa.toFixed(0)} МПа
                    </span>
                    <span className="text-zinc-500">
                      {elapsedStr}
                      {liveSolveStatus.estimatedRemainingMs != null
                        ? ` · ~${etaStr}`
                        : ''}
                    </span>
                  </>
                )}

                <span
                  data-testid="live-fem-progress-pct"
                  className="text-[#38bdf8] font-semibold"
                >
                  {effectivePct}%
                </span>

                {onToggleFollowLive && (
                  <button
                    type="button"
                    data-testid="follow-live-btn"
                    onClick={onToggleFollowLive}
                    aria-pressed={followLiveFrame}
                    className={`flex items-center gap-1 px-2 py-0.5 rounded-md text-[11px] font-sans cursor-pointer whitespace-nowrap transition-colors ${
                      followLiveFrame
                        ? 'bg-emerald-500/15 text-emerald-300'
                        : 'bg-white/[0.05] text-zinc-400 hover:text-zinc-200'
                    }`}
                  >
                    <Radio className="w-3 h-3" />
                    <span>Авто-кадр</span>
                  </button>
                )}

                {(liveSolveStatus?.cancellable || isBaking) && onCancelBake && (
                  <button
                    type="button"
                    data-testid="timeline-cancel-bake-btn"
                    onClick={onCancelBake}
                    className="flex items-center gap-1 px-2 py-0.5 rounded-md bg-rose-500/15 hover:bg-rose-500/25 text-rose-300 text-[11px] font-sans cursor-pointer whitespace-nowrap"
                  >
                    <Square className="w-2.5 h-2.5 fill-current" />
                    <span>Отмена</span>
                  </button>
                )}
              </div>
            </div>

            <div className="w-full h-1.5 rounded-full bg-white/[0.06] overflow-hidden">
              <div
                className="h-full bg-[#38bdf8] rounded-full transition-all duration-150"
                style={{ width: `${effectivePct}%` }}
              />
            </div>
          </div>
        )}

        {!cache ? (
          !isSolveActive && (
            <div className="flex flex-wrap items-center justify-between gap-2 py-0.5">
              <p className="text-xs text-zinc-400">
                Запеките расчёт деформаций, напряжений и локального разрушения для покадрового просмотра.
              </p>
              <button
                type="button"
                onClick={onBakeCache}
                className="flex items-center gap-1.5 px-3.5 py-1.5 rounded-lg bg-orange-500 hover:bg-orange-400 text-[#0b0d12] text-xs font-semibold cursor-pointer whitespace-nowrap shrink-0 transition-colors"
              >
                <Zap className="w-3.5 h-3.5" />
                <span>Запечь симуляцию</span>
              </button>
            </div>
          )
        ) : (
          <>
            {activeFrameData && (
              <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono tabular-nums">
                <div className="flex items-center gap-3 flex-wrap">
                  <span className="text-[#38bdf8]">
                    E_k {activeFrameData.metrics.kineticEnergyJ.toFixed(2)} Дж
                  </span>
                  <span className="text-emerald-400">
                    E_e {activeFrameData.metrics.elasticEnergyJ.toFixed(2)} Дж
                  </span>
                  <span className="text-amber-400">
                    E_p {activeFrameData.metrics.plasticEnergyJ.toFixed(2)} Дж
                  </span>
                  <span className="text-rose-400">
                    E_f {activeFrameData.metrics.fractureEnergyJ.toFixed(2)} Дж
                  </span>
                </div>

                <div className="flex items-center gap-1.5">
                  {onChangeFieldMode && (
                    <div
                      role="group"
                      aria-label="Поле визуализации 3D"
                      className="flex items-center gap-0.5 bg-white/[0.04] p-0.5 rounded-lg border border-white/[0.06]"
                    >
                      {(
                        [
                          { id: 'shaded', label: 'Shaded' },
                          { id: 'von_mises', label: 'σ_vM' },
                          { id: 'plastic_strain', label: 'ε_p' },
                          { id: 'damage', label: 'D' },
                        ] as const
                      ).map((item) => (
                        <button
                          key={item.id}
                          type="button"
                          onClick={() => onChangeFieldMode(item.id)}
                          data-testid={`timeline-field-${item.id}`}
                          className={`px-2 py-0.5 rounded-md text-[10px] font-mono cursor-pointer transition-colors ${
                            fieldMode === item.id
                              ? 'bg-white/[0.14] text-white font-semibold'
                              : 'text-zinc-400 hover:text-zinc-200'
                          }`}
                        >
                          {item.label}
                        </button>
                      ))}
                    </div>
                  )}

                  <div className="flex items-center gap-0.5 bg-white/[0.04] p-0.5 rounded-lg border border-white/[0.06]">
                    <button
                      type="button"
                      onClick={() => setTrackOverlayMode('energy')}
                      className={`px-2 py-0.5 rounded-md text-[10px] font-sans cursor-pointer transition-colors ${
                        trackOverlayMode === 'energy'
                          ? 'bg-white/[0.14] text-white font-medium'
                          : 'text-zinc-400 hover:text-zinc-200'
                      }`}
                    >
                      Энергии
                    </button>
                    <button
                      type="button"
                      onClick={() => setTrackOverlayMode('stress')}
                      className={`px-2 py-0.5 rounded-md text-[10px] font-sans cursor-pointer transition-colors ${
                        trackOverlayMode === 'stress'
                          ? 'bg-white/[0.14] text-white font-medium'
                          : 'text-zinc-400 hover:text-zinc-200'
                      }`}
                    >
                      График σ
                    </button>
                  </div>
                </div>
              </div>
            )}

            {/* Scrubber Track */}
            <div className="relative h-9 rounded-lg bg-[#0d0f13] border border-white/[0.07] overflow-hidden">
              <div
                className="absolute inset-y-0 left-0 bg-orange-500/12 border-r border-orange-400/75"
                style={{ width: `${progressPct}%` }}
              />

              <svg
                viewBox="0 0 100 32"
                preserveAspectRatio="none"
                className="absolute inset-0 w-full h-full pointer-events-none"
                aria-hidden="true"
              >
                {trackOverlayMode === 'energy' && energyTrackSeries ? (
                  <>
                    {energyTrackSeries.kineticPoints && (
                      <polyline
                        fill="none"
                        stroke="#38bdf8"
                        strokeOpacity="0.85"
                        strokeWidth="1.2"
                        vectorEffect="non-scaling-stroke"
                        points={energyTrackSeries.kineticPoints}
                      />
                    )}
                    {energyTrackSeries.elasticPoints && (
                      <polyline
                        fill="none"
                        stroke="#10b981"
                        strokeOpacity="0.85"
                        strokeWidth="1.2"
                        vectorEffect="non-scaling-stroke"
                        points={energyTrackSeries.elasticPoints}
                      />
                    )}
                    {energyTrackSeries.plasticPoints && (
                      <polyline
                        fill="none"
                        stroke="#f59e0b"
                        strokeOpacity="0.9"
                        strokeWidth="1.2"
                        vectorEffect="non-scaling-stroke"
                        points={energyTrackSeries.plasticPoints}
                      />
                    )}
                    {energyTrackSeries.fracturePoints && (
                      <polyline
                        fill="none"
                        stroke="#f43f5e"
                        strokeOpacity="0.9"
                        strokeWidth="1.2"
                        vectorEffect="non-scaling-stroke"
                        points={energyTrackSeries.fracturePoints}
                      />
                    )}
                  </>
                ) : (
                  stressSparklinePoints && (
                    <polyline
                      fill="none"
                      stroke="#f97316"
                      strokeOpacity="0.85"
                      strokeWidth="1.3"
                      vectorEffect="non-scaling-stroke"
                      points={stressSparklinePoints}
                    />
                  )
                )}
              </svg>

              {cache.events.map((ev, idx) => {
                const leftPct =
                  cache.totalFrames > 0
                    ? (ev.frameIndex / cache.totalFrames) * 100
                    : 0;
                return (
                  <button
                    key={`${ev.type}_${ev.frameIndex}_${idx}`}
                    type="button"
                    onClick={(e) => {
                      e.stopPropagation();
                      onSeekFrame(ev.frameIndex);
                    }}
                    title={`${ev.label} (кадр ${ev.frameIndex})`}
                    aria-label={`Перейти к событию: ${ev.label} на кадре ${ev.frameIndex}`}
                    style={{
                      left: `${Math.max(1, Math.min(99, leftPct))}%`,
                      backgroundColor: eventColor(ev.type),
                    }}
                    className="absolute top-0 bottom-0 w-1 -translate-x-1/2 z-20 opacity-85 hover:opacity-100 hover:w-1.5 transition-all cursor-pointer"
                  />
                );
              })}

              <input
                type="range"
                aria-label="Таймлайн кэша симуляции разрушения"
                min={0}
                max={cache.totalFrames}
                step={1}
                value={currentFrame}
                onChange={(e) => onSeekFrame(Number(e.target.value))}
                className="absolute inset-0 w-full h-full opacity-0 cursor-ew-resize z-10"
              />

              <div
                className="absolute top-0 bottom-0 w-0.5 bg-white pointer-events-none z-10"
                style={{ left: `${progressPct}%` }}
              />
            </div>

            {/* Transport Row */}
            <div className="flex flex-wrap items-center justify-between gap-2">
              <div className="flex items-center gap-1">
                <button
                  type="button"
                  onClick={() => onSeekFrame(0)}
                  aria-label="В начало кэша"
                  className="p-1.5 rounded-lg hover:bg-white/[0.08] text-zinc-400 hover:text-white cursor-pointer transition-colors"
                >
                  <SkipBack className="w-3.5 h-3.5" />
                </button>
                <button
                  type="button"
                  onClick={() => onStepFrame(-1)}
                  aria-label="Предыдущий кадр"
                  className="p-1.5 rounded-lg hover:bg-white/[0.08] text-zinc-400 hover:text-white cursor-pointer transition-colors"
                >
                  <ChevronLeft className="w-3.5 h-3.5" />
                </button>

                <button
                  type="button"
                  onClick={onTogglePlay}
                  aria-label={isPlaying ? 'Пауза' : 'Воспроизвести кэш'}
                  className={`flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-xs font-semibold cursor-pointer whitespace-nowrap transition-colors ${
                    isPlaying
                      ? 'bg-rose-500 hover:bg-rose-400 text-white'
                      : 'bg-orange-500 hover:bg-orange-400 text-[#0b0d12]'
                  }`}
                >
                  {isPlaying ? (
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

                <button
                  type="button"
                  onClick={() => onStepFrame(1)}
                  aria-label="Следующий кадр"
                  className="p-1.5 rounded-lg hover:bg-white/[0.08] text-zinc-400 hover:text-white cursor-pointer transition-colors"
                >
                  <ChevronRight className="w-3.5 h-3.5" />
                </button>
                <button
                  type="button"
                  onClick={() => onSeekFrame(cache.totalFrames)}
                  aria-label="В конец кэша"
                  className="p-1.5 rounded-lg hover:bg-white/[0.08] text-zinc-400 hover:text-white cursor-pointer transition-colors"
                >
                  <SkipForward className="w-3.5 h-3.5" />
                </button>

                <button
                  type="button"
                  onClick={onToggleLoop}
                  aria-label="Зациклить воспроизведение"
                  className={`p-1.5 rounded-lg cursor-pointer transition-colors ${
                    loopEnabled
                      ? 'bg-[#38bdf8]/15 text-[#38bdf8]'
                      : 'text-zinc-500 hover:text-zinc-200 hover:bg-white/[0.06]'
                  }`}
                >
                  <Repeat className="w-3.5 h-3.5" />
                </button>

                <span className="ml-2 text-xs font-mono tabular-nums text-zinc-300 whitespace-nowrap">
                  <strong className="text-orange-400">
                    {String(currentFrame).padStart(3, '0')}
                  </strong>
                  /{cache.totalFrames}
                  <span className="text-zinc-600 mx-1.5">·</span>
                  {(activeFrameData?.timeSec ?? 0).toFixed(2)} /{' '}
                  {cache.durationSec.toFixed(2)} с
                </span>
              </div>

              <div className="flex items-center gap-1.5">
                <div
                  role="group"
                  aria-label="Скорость воспроизведения"
                  className="flex items-center bg-white/[0.04] p-0.5 rounded-lg border border-white/[0.06]"
                >
                  {PLAYBACK_SPEEDS.map((spd) => (
                    <button
                      key={spd}
                      type="button"
                      onClick={() => onChangeSpeed(spd)}
                      className={`px-1.5 py-0.5 rounded-md text-[10px] font-mono tabular-nums cursor-pointer transition-colors whitespace-nowrap ${
                        playbackSpeed === spd
                          ? 'bg-white/[0.14] text-white font-semibold'
                          : 'text-zinc-400 hover:text-zinc-200'
                      }`}
                    >
                      {spd}×
                    </button>
                  ))}
                </div>

                <button
                  type="button"
                  onClick={onToggleStressGlow}
                  className={`flex items-center gap-1 px-2 py-1 rounded-lg text-[11px] cursor-pointer whitespace-nowrap transition-colors ${
                    showStressGlow
                      ? 'bg-rose-500/15 text-rose-300'
                      : 'text-zinc-400 hover:text-zinc-200 hover:bg-white/[0.05]'
                  }`}
                >
                  <Flame className="w-3 h-3" />
                  <span>Разлом</span>
                </button>

                <button
                  type="button"
                  onClick={onToggleSparks}
                  className={`flex items-center gap-1 px-2 py-1 rounded-lg text-[11px] cursor-pointer whitespace-nowrap transition-colors ${
                    showSparks
                      ? 'bg-amber-500/15 text-amber-300'
                      : 'text-zinc-400 hover:text-zinc-200 hover:bg-white/[0.05]'
                  }`}
                >
                  <Sparkles className="w-3 h-3" />
                  <span>Искры</span>
                </button>

                {isCacheStale && (
                  <button
                    type="button"
                    onClick={onBakeCache}
                    className="flex items-center gap-1 px-2.5 py-1 rounded-lg bg-orange-500 hover:bg-orange-400 text-[#0b0d12] text-[11px] font-semibold cursor-pointer whitespace-nowrap"
                  >
                    <Zap className="w-3 h-3" />
                    <span>Перезапечь</span>
                  </button>
                )}

                {onClearCache && (
                  <button
                    type="button"
                    onClick={onClearCache}
                    aria-label="Очистить кэш симуляции"
                    title="Очистить кэш"
                    className="p-1.5 rounded-lg hover:bg-rose-500/15 text-zinc-400 hover:text-rose-300 cursor-pointer transition-colors"
                  >
                    <RotateCcw className="w-3.5 h-3.5" />
                  </button>
                )}
              </div>
            </div>
          </>
        )}
      </div>
    </div>
  );
};
