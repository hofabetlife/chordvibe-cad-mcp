import { useCallback, useEffect, useRef, useState } from 'react';
import {
  CadPart,
  DeformationScalePreset,
  DestructionCache,
  DestructionFieldMode,
  DestructionScenarioMode,
  DestructionSimConfig,
  EngineeringWorkbench,
  KinematicJoint,
  MaterialSpec,
  QualityPreset,
  SimulationSubMode,
} from '../types/cad';
import type {
  DestructionActions,
  DestructionBakeState,
  DestructionBundle,
  DestructionPlaybackState,
  DestructionVisualState,
  PlaybackSpeed,
} from '../types/ui_contracts';
import {
  bakeDestructionCacheAsync,
  bakeDestructionCacheSync,
  DEFAULT_DESTRUCTION_CONFIG,
  exportDestructionCacheSummaryJson,
  formatCacheBytes,
  getPresetDestructionConfig,
} from '../cad/destruction_engine';
import type { LiveFemSolveStatus } from '../cad/coupled_sim_stream';
import {
  bakeNativeCoupledSimulation,
  cancelNativeCoupledSimulation,
  NativeBridgeStatus,
  RustBakeCancelledError,
} from '../cad/native_bridge';
import { MCP_LIVE_PRESET_ID } from '../cad/live_sync_adapter';
import type { RustAccuracyLevel } from '../cad/rust_scene_sync';

export interface UseDestructionSimOptions {
  parts: CadPart[];
  joints: KinematicJoint[];
  materials: MaterialSpec[];
  quality: QualityPreset;
  activePreset: string;
  bridgeStatus: NativeBridgeStatus;
  setIsSimulatingPhysics: React.Dispatch<React.SetStateAction<boolean>>;
  setUiMode: React.Dispatch<
    React.SetStateAction<'windows_preview' | 'studio_ide'>
  >;
  setActiveWorkbench: React.Dispatch<React.SetStateAction<EngineeringWorkbench>>;
  onLoadScenePreset: (presetId: string, q?: QualityPreset) => void;
  showToast: (text: string, type?: 'success' | 'error') => void;
}

/**
 * Manages destruction/coupled-FEM simulation configuration, baking (Rust HHT-α + Web preview fallback),
 * streaming live status, timeline playback loop, and UI contract bundles.
 */
export function useDestructionSim({
  parts,
  joints,
  materials,
  quality,
  activePreset,
  bridgeStatus,
  setIsSimulatingPhysics,
  setUiMode,
  setActiveWorkbench,
  onLoadScenePreset,
  showToast,
}: UseDestructionSimOptions) {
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
  const [nativeBakeError, setNativeBakeError] = useState<string | null>(null);
  const [canCancelBake, setCanCancelBake] = useState<boolean>(false);
  const [liveFemStatus, setLiveFemStatus] =
    useState<LiveFemSolveStatus | null>(null);
  const [followLiveFrame, setFollowLiveFrame] = useState<boolean>(true);

  const activeRustJobIdRef = useRef<string | null>(null);
  const activeRustAbortRef = useRef<AbortController | null>(null);
  const followLiveFrameRef = useRef<boolean>(followLiveFrame);
  const liveFemStatusRef = useRef<LiveFemSolveStatus | null>(liveFemStatus);
  const destructionCacheRef = useRef<DestructionCache | null>(destructionCache);

  useEffect(() => {
    followLiveFrameRef.current = followLiveFrame;
  }, [followLiveFrame]);
  useEffect(() => {
    liveFemStatusRef.current = liveFemStatus;
  }, [liveFemStatus]);
  useEffect(() => {
    destructionCacheRef.current = destructionCache;
  }, [destructionCache]);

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

  const resetForPresetLoad = useCallback(
    (overrides?: {
      config?: DestructionSimConfig;
      subMode?: SimulationSubMode;
    }) => {
      if (activeRustAbortRef.current && !activeRustAbortRef.current.signal.aborted) {
        activeRustAbortRef.current.abort();
      }
      setLiveFemStatus(null);
      setFollowLiveFrame(true);
      setDestructionCache(null);
      setDestructionFrame(0);
      setIsPlayingDestruction(false);
      setIsDestructionCacheStale(false);
      if (overrides?.config) {
        setDestructionConfig(overrides.config);
      }
      if (overrides?.subMode) {
        setSimulationSubMode(overrides.subMode);
      }
    },
    []
  );

  const handleChangeDestructionConfig = useCallback(
    (next: DestructionSimConfig) => {
      setDestructionConfig(next);
      if (destructionCache) {
        setIsDestructionCacheStale(true);
      }
    },
    [destructionCache]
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
    setIsSimulatingPhysics,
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
        onLoadScenePreset('gears_clash_destruction', quality);
      } else if (mode === 'torque_overload') {
        onLoadScenePreset('gear_overload_burst', quality);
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
    [onLoadScenePreset, quality, showToast]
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
      onLoadScenePreset('gears_clash_destruction', quality);
    }
  }, [
    activePreset,
    destructionCache,
    destructionConfig,
    joints,
    materials,
    onLoadScenePreset,
    parts,
    quality,
    setActiveWorkbench,
    setUiMode,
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

  const handleChangeSimulationSubMode = useCallback(
    (mode: SimulationSubMode) => {
      setSimulationSubMode(mode);
      if (
        mode === 'destruction' &&
        activePreset !== MCP_LIVE_PRESET_ID &&
        activePreset !== 'gears_clash_destruction' &&
        activePreset !== 'gear_overload_burst' &&
        parts.length <= 1
      ) {
        onLoadScenePreset('gears_clash_destruction', quality);
      }
    },
    [activePreset, onLoadScenePreset, parts.length, quality]
  );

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

  return {
    simulationSubMode,
    destructionCache,
    isBakingDestruction,
    liveFemStatus,
    rustAccuracyLevel,
    setRustAccuracyLevel,
    setNativeBakeError,
    setLiveFemStatus,
    setBakeProgressPct,
    setBakeStageLabel,
    setFollowLiveFrame,
    setDestructionConfig,
    setDestructionCache,
    setDestructionFrame,
    setIsPlayingDestruction,
    setIsDestructionCacheStale,
    setDestructionFieldMode,
    followLiveFrameRef,
    liveFemStatusRef,
    resetForPresetLoad,
    handleBakeDestructionCache,
    handleTogglePlayDestruction,
    handleStepDestructionFrame,
    handleOpenDestructionMode,
    destructionBakeState,
    destructionVisualState,
    destructionPlaybackState,
    destructionActions,
    destructionBundle,
    viewportDestructionProps,
  };
}
